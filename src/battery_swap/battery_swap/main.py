"""Battery swap station: the arm side of the TurtleBot battery hot-swap.

  ros2 run battery_swap main --ros-args -p swap_mode:=<mode>

swap_mode picks how the swap is done, one file each:
  two_slot (default)  swap_two_slot.py  TurtleBot stops, tray with two slots
  moving              swap_moving.py    TurtleBot keeps driving, the arm rides along
  rack_test           swap_rack_test.py no TurtleBot: pick the charged pack from the rack and put it back
What they share (parameters, pick/place, arm moves, gripper) is in station.py.
"""
import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions

from battery_swap.station import run_node
from battery_swap.swap_moving import MovingSwap
from battery_swap.swap_rack_test import RackTest
from battery_swap.swap_two_slot import TwoSlotSwap

MODES = {'two_slot': TwoSlotSwap, 'moving': MovingSwap, 'rack_test': RackTest}


def main(args=None):
    # No rclpy signal handlers: Ctrl-C must leave ROS working long enough to stop the arm (run_node)
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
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
