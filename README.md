# Autonomous AMR Hot-Swap Battery Station

*EE106A final project, Fall 2026*

A TurtleBot3 keeps working while a UR7e arm swaps its battery pack as it drives past: no charger, no
downtime.

![The MuJoCo sim: UR arm, charging rack, TurtleBot3 Burger with its two-slot tray](docs/images/sim_scene.png)

*The MuJoCo sim we develop in: the arm, the 3-bay charging rack, and the TurtleBot with its two-slot tray.*

## The idea

Warehouse robots lose hours a day driving to chargers and waiting. We want a robot that never leaves
its route: when its battery runs low, it asks a swap station for a fresh pack, and the arm swaps it
**while the robot keeps moving**, like aerial refueling.

- **The TurtleBot** carries a tray with two slots: one holds its current pack, one stays empty to
  receive the fresh one.
- **The station** is a UR7e next to a 3-bay charging rack. One bay is always empty for the dead pack.
- **The signal is event-driven:** the arm doesn't watch the robot all day. The TurtleBot calls it only
  when it needs a swap.

## How a swap goes

```mermaid
sequenceDiagram
    participant T as TurtleBot
    participant A as Arm station
    Note over T: battery low, keeps driving
    T->>A: REQUEST
    Note over A: grab a charged pack from the rack
    A->>T: READY
    T->>A: ARRIVING (drives past at a steady speed)
    Note over A: insert the charged pack, pull the dead one
    A->>T: SWAPPING, CLEAR, DONE
    Note over T: battery back to 100%
    Note over A: dead pack goes in the rack's empty bay
```

## Milestones

| | Goal |
|---|---|
| 1. Stop and swap (MVP) | The TurtleBot stops at the arm, the arm swaps, the robot drives on |
| 2. Creep | Swap while the robot crawls past |
| 3. Full speed | Swap at full driving speed, tracking an ArUco marker on the tray |
| Stretch | Camera classifier for pack states, wrist force sensing to confirm a pack is seated, LED rack |

The packs are dummy blocks reset by hand: the point is the moving handoff, not the electronics.

## What's in the repo

| Package | What it is |
|---|---|
| [`amr`](src/amr/README.md) | TurtleBot side: lane driving, the virtual battery, the swap handshake |
| [`battery_swap`](src/battery_swap/README.md) | Arm side: the swap station (two-slot and moving swaps) |
| [`sorter_sim`](src/sorter_sim/README.md) | MuJoCo sim of the arm, gripper and TurtleBot, with the lab's topic names |
| `planning`, `perception`, `ros2_aruco` | Team packages: MoveIt obstacles, camera block detection, ArUco tags |

Each package README has a flow chart of its nodes and topics.

## Try it in sim

```bash
cd ~/ros2_ws && colcon build && source install/setup.bash
ros2 launch sorter_sim sim_moveit.launch.py
```

Then start the TurtleBot side as described in [`src/amr/README.md`](src/amr/README.md#running-it-in-sim).
