# sorter: stop-and-pick arm node

`pick_node` waits for a block on `/cube_pose`, picks it up, drops it in the bin, and repeats. Its
motion helpers (`move_to`, `move_line`, `set_gripper`) will be reused by the swap station.

## Flow chart

```mermaid
flowchart LR
    cam["block detector<br/>(mujoco_bridge or perception)"]
    pick["pick_node"]
    mg["move_group<br/>MoveIt planner"]
    arm["arm + gripper<br/>(mujoco_bridge or UR driver)"]

    cam -->|"/cube_pose"| pick
    arm -->|"/joint_states"| pick
    pick -.->|"/compute_ik, /plan_kinematic_path,<br/>/compute_cartesian_path"| mg
    pick ==>|"trajectory action"| arm
    pick -.->|"/toggle_gripper"| arm
```

Solid arrows are topics, dotted ones are services, the thick one is an action.

## What it uses

| Name | Kind | Contents |
|---|---|---|
| `/cube_pose` | topic in | Where the block is (`base_link`) |
| `/joint_states` | topic in | Current arm angles, the start of every plan |
| `/compute_ik` | service | Joint angles that put the gripper at a point |
| `/plan_kinematic_path` | service | Collision-free path to those angles |
| `/compute_cartesian_path` | service | Straight-line moves (down to grab, back up) |
| `.../follow_joint_trajectory` | action | Runs the planned path on the arm |
| `/toggle_gripper` | service | Opens or closes the gripper |

## One pick

Tuck → wait for a steady block → open → hover above it → straight down → close → straight up → above
the bin → open → back up → tuck.

## Running it (with the sim up)

```bash
ros2 run sorter pick_node
```
