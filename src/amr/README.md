# amr: the TurtleBot side of the battery hot-swap

This package runs everything on the TurtleBot's side of the swap station:

| Node | What it does |
|---|---|
| `amr_driver` | Drives the TurtleBot along a straight lane and handles the swap handshake with the arm station. |
| `virtual_battery` | Simulates the charge of the swappable dummy pack (the real TurtleBot battery is never swapped). |
| `fake_station` | Test stand-in for the arm: answers the handshake with fixed delays, never moves anything. Lets you test the TurtleBot side alone, in sim or on the real robot. |

Both nodes only use standard ROS topics, so they run the same way against the MuJoCo sim
(`sorter_sim`) and on the real TurtleBot.

## Flow chart

```mermaid
flowchart LR
    bot["TurtleBot<br/>(mujoco_bridge in sim)"]
    drv["amr_driver<br/>drives the lane"]
    bat["virtual_battery<br/>dummy pack charge"]
    st["arm station<br/>(fake_station for testing)"]
    you(["you, in a terminal"])

    drv -->|"/cmd_vel"| bot
    bot -->|"/odom"| drv
    bot -->|"/odom"| bat
    bat -->|"/swap_battery"| drv
    drv -->|"/swap_request"| st
    st -->|"/swap_status"| drv
    st -->|"/swap_status"| bat
    you -.->|"/drain_battery"| bat
```

Solid arrows are topics, the dotted one is a service. In short: the driver drives and talks to the
station, the battery drains from `/odom` and refills on `DONE`. The arm side of the station is
charted in [`sorter_sim/README.md`](../sorter_sim/README.md).

## Topics

| Topic | Type | Published by | Meaning |
|---|---|---|---|
| `/cmd_vel` | `geometry_msgs/Twist` | `amr_driver` | Drive command (forward speed + turn rate) |
| `/odom` | `nav_msgs/Odometry` | TurtleBot (or the sim bridge) | Where the robot is, relative to where it started |
| `/swap_battery` | `sensor_msgs/BatteryState` | `virtual_battery` | Dummy pack charge, `percentage` from 0.0 to 1.0 |
| `/swap_request` | `std_msgs/String` | `amr_driver` | TurtleBot talking to the station |
| `/swap_status` | `std_msgs/String` | Arm station | Station answering the TurtleBot |

Service: `/drain_battery` (`std_srvs/Trigger`) drops the battery straight to the low level, to trigger
a swap on cue during a demo.

## The handshake

| TurtleBot says (`/swap_request`) | When |
|---|---|
| `REQUEST` | Battery is low. Sent once a second until the station answers `READY`. |
| `ARRIVING` | Starting its pass toward the arm. |
| `STOPPED` | Stop mode only: it has halted in front of the arm. |

| Station says (`/swap_status`) | When |
|---|---|
| `READY` | The arm is holding a charged pack. |
| `SWAPPING` | The swap is in progress. |
| `CLEAR` | The arm is out of the way; the TurtleBot may drive on. |
| `DONE` | The swap worked. The virtual battery refills to 100%. |
| `FAILED` | The swap didn't work. The TurtleBot will request again. |

## How a swap works, step by step

**1. Normal work.** The TurtleBot drives back and forth along the table: forward to the far end,
backward to the start, over and over. While it drives, the virtual battery slowly drops.

**2. The battery gets low.** Below 20%, the TurtleBot **does not stop**. It keeps shuttling, and also
sends `REQUEST` once a second until the station answers. Repeating it covers a lost message or a
station that started late.

**3. The arm gets ready.** The arm grabs a charged pack from the rack and holds it, then answers
`READY`. The TurtleBot is still driving the whole time.

**4. The TurtleBot picks its moment.** It waits until it's driving **forward** with at least
`approach` (0.5 m) left before the arm, so the arm has time to spot the ArUco marker and match its
speed. If it's already too close or going the wrong way, it finishes that leg and uses the next
forward one. Then it sends `ARRIVING` and switches from cruising to passing.

**5. The pass.** The TurtleBot drives straight past the arm at a steady, known speed (`pass_speed`).
The arm tracks it, inserts the charged pack into the empty slot, pulls out the dead one, and
reports `SWAPPING`, then `CLEAR`, then `DONE`.

**6. Back to work.** `DONE` refills the virtual battery to 100%. The TurtleBot reaches the far end,
turns back, and keeps cruising. Afterward, the arm puts the dead pack in the rack's empty bay.

**7. If something goes wrong.** If the station says `FAILED`, or says nothing within
`verdict_timeout` (10 s) after the pass, the TurtleBot assumes the swap didn't happen. The battery is
still low, so step 2 starts again on its own (a retry). It never gets stuck waiting.

### Fallback: stop mode

With `stop_at_station:=true`, only step 5 changes: the TurtleBot stops in front of the arm, sends
`STOPPED`, waits for `CLEAR`, then drives on. Everything else is the same, so one switch goes from the
stop-and-swap MVP to the full no-stop version.

## How the driver code runs this

The driver doesn't run the story top to bottom. A timer calls `step()` 20 times a second, and each
call does three things:

1. **Read the inbox:** turn every station message since the last tick into a flag (`ready`,
   `released`, `got_verdict`).
2. **Check the result timer:** if a pass ended more than `verdict_timeout` ago with no `DONE`/`FAILED`,
   give up waiting so a retry can happen.
3. **Do the current state's job for 50 ms:**
   - `CRUISE`: shuttle between the lane ends; request a swap if the battery is low; start a pass if
     the station is ready and there's enough run-up.
   - `PASS`: drive through the station (or stop at it in stop mode); at the far end, go back to `CRUISE`.

The subscription callbacks only store what arrived; every decision happens in `step()`.

## Parameters

### `amr_driver`

| Parameter | Default | Meaning |
|---|---|---|
| `lane_length` | 2.4 | Lane length in meters, along odom x from where the robot starts. Measure in lab. |
| `station_x` | 1.2 | Where the arm is along the lane (m). Measure in lab. |
| `approach` | 0.5 | Minimum run-up before the station when a pass starts (m). |
| `cruise_speed` | 0.15 | Normal driving speed (m/s). Burger max is 0.22. |
| `pass_speed` | 0.15 | Speed through the station (m/s). Change this for the speed sweep. |
| `stop_at_station` | false | `true` = stop at the arm for the swap (fallback). |
| `low_battery` | 0.2 | Request a swap below this charge (0 to 1). |
| `verdict_timeout` | 10.0 | Seconds to wait for `DONE`/`FAILED` after a pass before retrying. |

### `virtual_battery`

| Parameter | Default | Meaning |
|---|---|---|
| `idle_drain_per_min` | 1.0 | Percent lost per minute, even standing still. |
| `drive_drain_per_m` | 10.0 | Percent lost per meter driven. 3.0 is recommended so a robot that just went low can't run out before its pass. |
| `low_level` | 20.0 | What `/drain_battery` sets the level to (percent). |

The robot should start at one end of the lane, facing down it: odom starts at (0, 0) facing +x
wherever the robot is powered on (or spawned in sim), and the lane is defined from there.

## Running it in sim

```bash
cd ~/ros2_ws && colcon build --packages-select amr && source install/setup.bash
```

1. Terminal 1, sim: `ros2 launch sorter_sim sim_moveit.launch.py launch_rviz:=false`
2. Terminal 2: `ros2 run amr virtual_battery`
3. Terminal 3: `ros2 run amr fake_station` (or the real arm station)
4. Terminal 4: `ros2 run amr amr_driver --ros-args -p lane_length:=1.45` (the sim lane ends before the bin)
5. Trigger a swap: `ros2 service call /drain_battery std_srvs/srv/Trigger`

Stop mode: add `--ros-args -p stop_at_station:=true` to both `amr_driver` and `fake_station`.

Speed sweep: `ros2 run amr amr_driver --ros-args -p pass_speed:=0.05`

Watch it:

```bash
ros2 topic echo /swap_battery --field percentage
```
```bash
ros2 topic echo /swap_status
```
