"""Block detector: finds a block on the table in the wrist RealSense's point cloud.

Publishes the center of the block's TOP face in base_link on /cube_pose, the same thing the sim
publishes, so the same arm code works in both.

How it finds the block, every cloud:
  1. Move the points into base_link and keep the ones over the table area (x_range, y_range).
  2. Find the table's height: the most common z near table_z (a flat table is a sharp peak).
  3. Keep the points standing min_height to max_height above the table: the objects.
  4. Group them into separate objects on a 5 mm grid seen from above.
  5. Keep objects about the size of a block (min_size to max_size across) with enough points, and
     not running off the edge of the image (a partly seen block's center is off).
  6. Of those, take the one nearest the arm. Its top face is the points within 1 cm of its top;
     the center of the smallest rectangle around them is the block's x, y (and gives its yaw).

Why the top face: the camera sees the top and one or two sides of the block. The average of all
its points leans toward the sides the camera sees; the top face doesn't.

Topics out:
  /cube_pose     geometry_msgs/PointStamped  top-face center (base_link)
  /cube_height   std_msgs/Float32            block height above the table (m)
  /block_pose    geometry_msgs/PoseStamped   top-face center + yaw about z
  /block_marker  visualization_msgs/Marker   the block, for RViz
  /table_height  std_msgs/Float32            measured table z (base_link)

Run (with the RealSense and the camera TF running):
  ros2 run perception block_detector
Check: ros2 topic echo /cube_pose
"""
import math

import cv2
import numpy as np
import rclpy
import sensor_msgs_py.point_cloud2 as pc2
from geometry_msgs.msg import PointStamped, PoseStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Float32
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker

GRID = 0.005  # m, size of a grid cell when grouping points into objects


def transform_matrix(tf):
    """4x4 matrix from a geometry_msgs/TransformStamped."""
    t, q = tf.transform.translation, tf.transform.rotation
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w), t.x],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w), t.y],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y), t.z],
        [0.0, 0.0, 0.0, 1.0]])


def find_table(points, table_z, search=0.05):
    """Table height: the sharpest peak of z within `search` of the expected table_z. None if no table."""
    z = points[np.abs(points[:, 2] - table_z) < search, 2]
    if len(z) < 500:
        return None
    counts, edges = np.histogram(z, bins=np.arange(table_z - search, table_z + search + 1e-9, 0.002))
    peak = (edges[np.argmax(counts)] + edges[np.argmax(counts) + 1]) / 2
    return float(np.median(z[np.abs(z - peak) < 0.004]))


def find_blocks(points_cam, T, cfg):
    """Blocks in a camera cloud (N x 3, camera optical frame: z = forward). T = base_link <- camera (4x4).

    Returns (table_z, blocks), nearest block first. Each block: dict with x, y (top-face center, base_link),
    top, height, yaw (rad), size (long, short side), n.
    """
    points_cam = points_cam[points_cam[:, 2] > 0.05]
    # Where each point lands in the image (x/z, y/z). The cloud's extremes are the image's edges.
    view = points_cam[:, :2] / points_cam[:, 2:3]
    view_lo, view_hi = view.min(axis=0), view.max(axis=0)
    points = points_cam @ T[:3, :3].T + T[:3, 3]

    x0, x1 = cfg['x_range']
    y0, y1 = cfg['y_range']
    keep = (points[:, 0] > x0) & (points[:, 0] < x1) & (points[:, 1] > y0) & (points[:, 1] < y1)
    points, view = points[keep], view[keep]
    table = find_table(points, cfg['table_z'])
    if table is None:
        return None, []

    # Objects: points standing above the table
    h = points[:, 2] - table
    is_obj = (h > cfg['min_height']) & (h < cfg['max_height'])
    obj, obj_view = points[is_obj], view[is_obj]
    if len(obj) < cfg['min_points']:
        return table, []

    # Group into objects: mark the grid cells with points, close small gaps, label connected cells
    ij = np.floor((obj[:, :2] - [x0, y0]) / GRID).astype(int)
    shape = (int(math.ceil((x1 - x0) / GRID)) + 1, int(math.ceil((y1 - y0) / GRID)) + 1)
    occupied = np.zeros(shape, np.uint8)
    occupied[ij[:, 0], ij[:, 1]] = 1
    occupied = cv2.morphologyEx(occupied, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
    n_labels, labels = cv2.connectedComponents(occupied, connectivity=8)
    point_label = labels[ij[:, 0], ij[:, 1]]

    blocks = []
    for label in range(1, n_labels):
        pts = obj[point_label == label]
        if len(pts) < cfg['min_points']:
            continue
        # Skip it if it runs off the edge of the image: only part of it is seen, so its center is off
        pts_view = obj_view[point_label == label]
        m = cfg['edge_margin']
        if (pts_view.min(axis=0) < view_lo + m).any() or (pts_view.max(axis=0) > view_hi - m).any():
            continue
        # Top face: the points near the highest part. Its height is their median (a high percentile
        # alone reads a few mm high, because the camera's depth noise spreads the face up and down).
        face = pts[pts[:, 2] > np.percentile(pts[:, 2], 95) - 0.008]
        if len(face) < 10:
            continue
        top = float(np.median(face[:, 2]))
        (cx, cy), (w, l), angle = cv2.minAreaRect(face[:, :2].astype(np.float32))
        # Size check on the whole object's footprint (the top face can look a bit small at its edges)
        footprint = cv2.minAreaRect(pts[:, :2].astype(np.float32))
        long_side, short_side = max(footprint[1]), min(footprint[1])
        if short_side < cfg['min_size'] or long_side > cfg['max_size']:
            continue
        # Same for the edges of the search area
        corners = cv2.boxPoints(footprint)
        if (corners.min(axis=0) < [x0 + GRID, y0 + GRID]).any() or (corners.max(axis=0) > [x1 - GRID, y1 - GRID]).any():
            continue
        # Yaw of the rectangle, folded into [-45, 45) deg (a square looks the same every 90 deg)
        yaw = (math.radians(angle) + math.pi / 4) % (math.pi / 2) - math.pi / 4
        blocks.append(dict(x=float(cx), y=float(cy), top=top, height=top - table, yaw=yaw,
                           size=(float(long_side), float(short_side)), n=len(pts)))
    blocks.sort(key=lambda b: math.hypot(b['x'], b['y']))  # nearest the arm first
    return table, blocks


class BlockDetector(Node):
    def __init__(self):
        super().__init__('block_detector')
        param = self.declare_parameter
        cloud_topic = param('cloud_topic', '/camera/camera/depth/color/points').value
        # Leave empty to use the cloud's own frame. Set it if the camera TF is published under a
        # different name than the cloud's frame_id (e.g. camera_optical_frame).
        self.camera_frame = param('camera_frame', '').value
        self.cfg = dict(
            x_range=list(param('x_range', [-0.6, 0.6]).value),   # base_link x of the area to search (m)
            y_range=list(param('y_range', [0.28, 0.74]).value),  # base_link y: the table, near to far edge
            table_z=param('table_z', -0.19).value,                # expected table top (measured 12/3)
            min_height=param('min_height', 0.01).value,  # ignore anything lower than this above the table
            max_height=param('max_height', 0.12).value,  # and anything taller (the arm, the TurtleBot)
            min_size=param('min_size', 0.02).value,      # block footprint limits (m)
            max_size=param('max_size', 0.08).value,
            min_points=param('min_points', 30).value,
            # Skip blocks this close to the image's edge, in x/z, y/z units (0.02 = 2 cm at 1 m away)
            edge_margin=param('edge_margin', 0.02).value,
        )

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(PointCloud2, cloud_topic, self.cloud_callback, qos_profile_sensor_data)
        self.pose_pub = self.create_publisher(PointStamped, '/cube_pose', 1)
        self.height_pub = self.create_publisher(Float32, '/cube_height', 1)
        self.block_pub = self.create_publisher(PoseStamped, '/block_pose', 1)
        self.marker_pub = self.create_publisher(Marker, '/block_marker', 1)
        self.table_pub = self.create_publisher(Float32, '/table_height', 1)
        self.get_logger().info(f'Looking for blocks in {cloud_topic}')

    def cloud_callback(self, msg: PointCloud2):
        frame = self.camera_frame or msg.header.frame_id
        try:
            tf = self.tf_buffer.lookup_transform('base_link', frame, Time())
        except TransformException as ex:
            self.get_logger().warn(f'No transform base_link <- {frame}: {ex}', throttle_duration_sec=5.0)
            return
        points = pc2.read_points_numpy(msg, field_names=('x', 'y', 'z'), skip_nans=True)
        if len(points) == 0:
            return
        table, blocks = find_blocks(points, transform_matrix(tf), self.cfg)
        if table is None:
            self.get_logger().warn(
                f'No table near z {self.cfg["table_z"]:.3f} in the search area: is the camera pointed at '
                'the table, and is table_z right?', throttle_duration_sec=5.0)
            return
        self.table_pub.publish(Float32(data=table))
        if not blocks:
            self.get_logger().info('Table found, no block on it', throttle_duration_sec=5.0)
            return
        b = blocks[0]
        stamp = msg.header.stamp

        point = PointStamped()
        point.header.stamp, point.header.frame_id = stamp, 'base_link'
        point.point.x, point.point.y, point.point.z = b['x'], b['y'], b['top']
        self.pose_pub.publish(point)
        self.height_pub.publish(Float32(data=b['height']))

        pose = PoseStamped()
        pose.header = point.header
        pose.pose.position = point.point
        pose.pose.orientation.z, pose.pose.orientation.w = math.sin(b['yaw'] / 2), math.cos(b['yaw'] / 2)
        self.block_pub.publish(pose)

        marker = Marker()
        marker.header = point.header
        marker.ns, marker.type, marker.action = 'block', Marker.CUBE, Marker.ADD
        marker.pose = pose.pose
        marker.pose.position.z = b['top'] - b['height'] / 2
        marker.scale.x, marker.scale.y, marker.scale.z = b['size'][0], b['size'][1], b['height']
        marker.color.g, marker.color.a = 1.0, 0.6
        self.marker_pub.publish(marker)

        self.get_logger().info(
            f'Block at ({b["x"]:.3f}, {b["y"]:.3f}), top z {b["top"]:.3f}, {b["height"] * 100:.1f} cm tall, '
            f'yaw {math.degrees(b["yaw"]):.0f} deg ({len(blocks)} found)', throttle_duration_sec=1.0)


def main(args=None):
    rclpy.init(args=args)
    node = BlockDetector()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
