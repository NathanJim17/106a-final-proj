"""Battery swap station: the arm side of the TurtleBot battery hot-swap.

  ros2 run battery_swap main --ros-args -p swap_mode:=<mode>

swap_mode picks how the swap is done, one file each:
  two_slot (default)  swap_two_slot.py  TurtleBot stops, tray with two slots
  one_spot            swap_one_spot.py  TurtleBot stops, one pack, found by the camera
  moving              swap_moving.py    TurtleBot keeps driving, the arm rides along
What they share (parameters, pick/place, arm moves, gripper) is in station.py.
"""
import rclpy
from rclpy.node import Node

from battery_swap.station import run_node
from battery_swap.swap_moving import MovingSwap
from battery_swap.swap_one_spot import OneSpotSwap
from battery_swap.swap_two_slot import TwoSlotSwap

MODES = {'two_slot': TwoSlotSwap, 'one_spot': OneSpotSwap, 'moving': MovingSwap}


def main(args=None):
    rclpy.init(args=args)
    # Read swap_mode first, to know which node to build
    reader = Node('battery_swap')
    mode = reader.declare_parameter('swap_mode', 'two_slot').value
    reader.destroy_node()
    if mode not in MODES:
        print(f'Unknown swap_mode {mode!r}: use one of {", ".join(MODES)}')
        rclpy.try_shutdown()
        return
    run_node(MODES[mode]())


if __name__ == '__main__':
    main()
