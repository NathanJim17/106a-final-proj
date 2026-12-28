# battery_swap

Arm side of the battery swap: the station node (two-slot and moving swaps), the visual servoing and the dashboard.

## TurtleBot tray slots relative to the ArUco tag

The station finds the TurtleBot's two tray slots from ArUco tag 2 (TF frame `ar_marker_2`). Each slot is the tag's
position plus a fixed offset, set by `tag_to_slots` in `launch/battery_swap.launch.py`:

```python
'tag_to_slots': [0.045, 0.135, -0.027, 0.135]   # slot 0 dx, dy, slot 1 dx, dy (m)
```

Offsets are in the arm's `base_link` axes, from the tag's center to the slot's center (where the gripper aims),
with the TurtleBot straight on the lane:

| Slot | Along the lane (x, + = the TurtleBot's driving direction) | Across the lane (y, + = away from the arm) |
|---|---|---|
| 0 | +4.5 cm (ahead of the tag) | +13.5 cm |
| 1 | −2.7 cm (behind the tag) | +13.5 cm |

The slots are 7.2 cm apart along the lane.

- **Heading:** in the moving swap, both offsets turn with the TurtleBot's heading, the tag's yaw minus
  `tag_lane_yaw` (2.0°, the yaw from `ros2 run tf2_ros tf2_echo base_link ar_marker_2` with the TurtleBot
  parked straight). The wrist turns by the same angle.
- **Sim defaults:** without the launch file, `station.py` uses the sim's values, `[0.043, 0.13, -0.027, 0.13]`.
