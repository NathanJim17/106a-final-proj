#!/usr/bin/env python3
"""Attaches the wrist RealSense to the arm: static TF wrist_3_link -> camera_link.

camera_link is the root of the RealSense's own TF tree (camera_link -> camera_depth_optical_frame, the
point cloud's frame, and -> camera_color_optical_frame, the frame the ArUco tags are published in). Attaching
the root connects ALL of them to base_link. Attaching camera_depth_optical_frame directly (planning's tf)
gives that frame two parents and leaves the colour frame, and so the tags, cut off from the arm.

The mount is lab 5's measurement, wrist_3_link -> camera_depth_optical_frame: 2.5 cm along -x, 13 cm along
+y, no rotation. On a D400 camera_link sits at the depth camera, with the usual optical turn (z forward,
x right, y down) between them, so wrist_3_link -> camera_link = that mount, then the optical turn undone.
"""
import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from scipy.spatial.transform import Rotation as R
from tf2_ros import StaticTransformBroadcaster

# Lab 5: wrist_3_link -> camera_depth_optical_frame
G_WRIST_DEPTH_OPTICAL = np.array([
    [1, 0, 0, -0.025],
    [0, 1, 0, 0.13],
    [0, 0, 1, 0.0],
    [0, 0, 0, 1.0],
])
# RealSense: camera_link -> camera_depth_optical_frame (no offset on a D400, just the optical turn)
G_LINK_DEPTH_OPTICAL = np.eye(4)
G_LINK_DEPTH_OPTICAL[:3, :3] = R.from_quat([-0.5, 0.5, -0.5, 0.5]).as_matrix()


class ConstantTransformPublisher(Node):
    def __init__(self):
        super().__init__('camera_tf')
        self.br = StaticTransformBroadcaster(self)
        G = G_WRIST_DEPTH_OPTICAL @ np.linalg.inv(G_LINK_DEPTH_OPTICAL)  # wrist_3_link -> camera_link

        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = 'wrist_3_link'
        t.child_frame_id = 'camera_link'
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = (float(v) for v in G[:3, 3])
        q = R.from_matrix(G[:3, :3]).as_quat()
        t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w = (
            float(v) for v in q)
        self.br.sendTransform(t)  # static: sent once, latched
        self.get_logger().info(f'wrist_3_link -> camera_link: translation {np.round(G[:3, 3], 4).tolist()}, '
                               f'quaternion {np.round(q, 4).tolist()}')


def main():
    rclpy.init()
    node = ConstantTransformPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
