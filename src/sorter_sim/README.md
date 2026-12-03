# sorter_sim: the MuJoCo stand-in for the lab

Simulates the UR arm, the Robotiq gripper, the blocks on the table and the TurtleBot, using the same
topic names as the real lab drivers. Our nodes run unchanged in sim and in lab.

## Flow chart (what `sim_moveit.launch.py` starts, plus our nodes)

```mermaid
flowchart LR
    arm["arm node<br/>pick_node, later swap_station"]
    mg["move_group<br/>MoveIt planner"]
    br["mujoco_bridge<br/>the simulated robots"]
    rsp["robot_state_publisher"]
    obs["planning_scene_obstacles<br/>(planning pkg)"]
    tb["TurtleBot nodes<br/>(amr pkg)"]

    br -->|"/joint_states"| rsp
    br -->|"/joint_states"| mg
    rsp -->|"/tf, /robot_description"| mg
    obs -.->|"/apply_planning_scene"| mg
    br -->|"/joint_states, /cube_pose"| arm
    arm -.->|"IK + planning services"| mg
    arm ==>|"trajectory action"| br
    arm -.->|"/toggle_gripper"| br
    tb -->|"/cmd_vel"| br
    br -->|"/odom"| tb
```

Solid arrows are topics, dotted ones are services, the thick one is an action. MoveIt only plans: the
arm node sends the finished trajectory to the bridge itself.

## Nodes

| Node | What it does |
|---|---|
| `mujoco_bridge` | Runs the physics. Acts as the UR driver, the gripper, the block detector and the TurtleBot. |
| `robot_state_publisher` | Turns joint angles into the `/tf` frame tree. |
| `move_group` | MoveIt: inverse kinematics and collision-free plans. Never moves the arm itself. |
| `planning_scene_obstacles` | Adds the table and walls from `config/sim_obstacles.yaml` so plans avoid them. |

## What the bridge offers

| Name | Kind | Contents |
|---|---|---|
| `/joint_states` | topic out, 100 Hz | The six arm joint angles |
| `/cube_pose` | topic out, 10 Hz | Center of a block on the table, in `base_link` |
| `/odom` | topic out, 30 Hz | TurtleBot pose and speed since it spawned |
| `/cmd_vel` | topic in | TurtleBot drive command (forward speed + turn rate) |
| `/scaled_joint_trajectory_controller/follow_joint_trajectory` | action | Plays a joint trajectory on the arm |
| `/toggle_gripper` | service | Opens or closes the gripper |

## Sim vs lab

| In sim | In lab |
|---|---|
| `mujoco_bridge` drives the arm and gripper | The UR driver and gripper driver do |
| `mujoco_bridge` publishes `/cube_pose` | The perception package does, from the camera |
| `mujoco_bridge` takes `/cmd_vel` and publishes `/odom` | The TurtleBot does, on its own computer |

## Running it

```bash
ros2 launch sorter_sim sim_moveit.launch.py
```
