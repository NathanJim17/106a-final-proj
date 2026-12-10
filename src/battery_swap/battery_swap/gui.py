"""Battery swap dashboard (PyQt5).

Block 1: the battery panel. It shows the dummy pack's level from /swap_battery as a battery
icon, a percentage, and the Apple mascot. The Drain button calls /drain_battery.
Block 2: the swap stepper. It follows the handshake on /swap_request and /swap_status and
lights up each of the 7 steps as its message arrives.
Block 3: the camera panels. The UR7e wrist RealSense and the TurtleBot's Pi camera, which publishes
under the robot's name like in the labs (/apple/image_raw).
Block 4: the ArUco tag outline. Tags from /aruco_markers are drawn on the wrist view with the
camera's intrinsics from camera_info, labeled with their ID and distance.
Block 5: the pack row. Where the packs are (rack, gripper, the plate on the TurtleBot) from the station's
/pack_state, with the TurtleBot's pack showing its charge from /swap_battery.
"""
import math
import os
import sys

import cv2
import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from ros2_aruco_interfaces.msg import ArucoMarkers
from sensor_msgs.msg import BatteryState, CameraInfo, CompressedImage, Image
from std_msgs.msg import String
from std_srvs.srv import Trigger
from PyQt5.QtCore import QPointF, QRectF, Qt, QTimer
from PyQt5.QtGui import QColor, QFont, QImage, QLinearGradient, QMovie, QPainter, QPen
from PyQt5.QtWidgets import QApplication, QGridLayout, QHBoxLayout, QLabel, QPushButton, QVBoxLayout, QWidget

INK = QColor("#1B2430")
MUTED = "#6C757D"
ORANGE = "#E8590C"
TEAL = "#0B7285"
GREEN = QColor("#2F9E44")
YELLOW = QColor("#F2A900")
RED = QColor("#E03131")
GRAY_LINE = QColor("#DEE2E6")
GRAY_RING = QColor("#CED4DA")
GRAY_TEXT = QColor("#ADB5BD")

# The handshake in order: (message, who sends it, what it means)
STEPS = [
    ("REQUEST", "TurtleBot", "battery low,\nasks for a swap"),
    ("READY", "Arm", "charged pack\nin hand"),
    ("ARRIVING", "TurtleBot", "driving to\nthe station"),
    ("STOPPED", "TurtleBot", "parked at\nthe arm"),
    ("SWAPPING", "Arm", "charged in,\ndead out"),
    ("CLEAR", "Arm", "arm out\nof the way"),
    ("DONE", "Arm", "TurtleBot\ndrives on"),
]
STEP_INDEX = {name: k for k, (name, _, _) in enumerate(STEPS)}
PARTY_SECONDS = 3.0  # how long the mascot celebrates after DONE
# ros2_aruco estimates each pose with its own size table (it ignores marker_size): 5 cm for tags 1-5,
# 15 cm for 6-11. Drawing the corners with the same size puts them back on the tag in the image.
ARUCO_TAG_SIZE = {**{k: 0.05 for k in range(1, 6)}, **{k: 0.15 for k in range(6, 12)}}
# ros2_aruco only publishes when it sees a tag, so a detection this much older than the frame on screen
# means the tag is no longer in view (a stamp comparison, not a timer)
TAG_MAX_AGE = 0.5  # s


class BatteryIcon(QWidget):
    """Battery outline with a fill bar: green above 50%, yellow above the low level, red at or below it."""

    def __init__(self, low_level):
        super().__init__()
        self.low_level = low_level
        self.level = None  # percent; None until the first reading arrives
        self.setFixedSize(132, 235)

    def set_level(self, level):
        self.level = level
        self.update()  # ask Qt to repaint

    def paintEvent(self, event):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)

        # cap on top, then the body outline
        p.setPen(Qt.NoPen)
        p.setBrush(INK)
        p.drawRoundedRect(QRectF(45, 0, 42, 14), 4, 4)
        p.setPen(QPen(INK, 6))
        p.setBrush(Qt.NoBrush)
        body = QRectF(3, 17, 126, 215)
        p.drawRoundedRect(body, 18, 18)

        if self.level is None:
            return

        # fill bar grows up from the bottom of the inside
        inside = body.adjusted(9, 9, -9, -9)
        height = inside.height() * self.level / 100.0
        if self.level > 50:
            color = GREEN
        elif self.level > self.low_level:
            color = YELLOW
        else:
            color = RED
        p.setPen(Qt.NoPen)
        p.setBrush(color)
        p.drawRoundedRect(QRectF(inside.left(), inside.bottom() - height, inside.width(), height), 9, 9)


class Stepper(QWidget):
    """The 7 handshake steps in a row. Reached steps fill in the sender's color, the newest one
    gets a ring, and steps that were never sent (STOPPED in moving mode) stay gray."""

    def __init__(self):
        super().__init__()
        self.reached = set()  # indexes of steps whose message arrived this swap
        self.current = None   # index of the newest step, None before the first REQUEST
        self.failed = False   # the station said FAILED during this swap
        self.setMinimumHeight(140)

    def on_message(self, text):
        """Move forward on a handshake message. Returns True if the stepper changed."""
        cycle_over = self.current is None or self.failed or self.current == STEP_INDEX["DONE"]
        if text == "REQUEST":
            # The TurtleBot repeats REQUEST once a second; only the first one starts a new swap
            if not cycle_over:
                return False
            self.reached = {0}
            self.current = 0
            self.failed = False
        elif text == "FAILED":
            if cycle_over:
                return False
            self.failed = True
        elif text in STEP_INDEX:
            k = STEP_INDEX[text]
            if cycle_over or k <= self.current:
                return False  # only move forward, and only inside a swap
            self.reached.add(k)
            self.current = k
        else:
            return False
        self.update()
        return True

    def paintEvent(self, event):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        col = self.width() / len(STEPS)
        cx = [col * (k + 0.5) for k in range(len(STEPS))]
        y = 26  # center line of the circles

        # gray track, then the colored part up to the newest step
        p.setPen(Qt.NoPen)
        p.setBrush(GRAY_LINE)
        p.drawRoundedRect(QRectF(cx[0], y - 2, cx[-1] - cx[0], 4), 2, 2)
        if self.current:
            grad = QLinearGradient(cx[0], 0, cx[-1], 0)
            grad.setColorAt(0, QColor(ORANGE))
            grad.setColorAt(1, QColor(TEAL))
            p.setBrush(grad)
            p.drawRoundedRect(QRectF(cx[0], y - 2, cx[self.current] - cx[0], 4), 2, 2)

        for k, (name, who, desc) in enumerate(STEPS):
            actor = QColor(ORANGE if who == "TurtleBot" else TEAL)
            reached = k in self.reached
            newest = k == self.current
            failed_here = newest and self.failed
            center = QPointF(cx[k], y)

            # circle
            if newest:  # ring around the newest step
                ring = QColor(RED if failed_here else actor)
                ring.setAlpha(70)
                p.setPen(Qt.NoPen)
                p.setBrush(ring)
                p.drawEllipse(center, 24, 24)
            if failed_here:
                p.setPen(Qt.NoPen)
                p.setBrush(RED)
            elif reached:
                p.setPen(Qt.NoPen)
                p.setBrush(actor)
            else:
                p.setPen(QPen(GRAY_RING, 3))
                p.setBrush(QColor("white"))
            p.drawEllipse(center, 18, 18)

            # number, check mark for finished steps, cross for a failed one
            if failed_here:
                label = "✕"
            elif reached and not newest:
                label = "✓"
            else:
                label = str(k + 1)
            p.setPen(QColor("white") if reached else GRAY_TEXT)
            p.setFont(QFont("Montserrat", 11, QFont.Black))
            p.drawText(QRectF(cx[k] - 18, y - 18, 36, 36), Qt.AlignCenter, label)

            # name, sender, description
            box = QRectF(cx[k] - col / 2, y + 30, col, 18)
            p.setPen(INK if reached else GRAY_TEXT)
            p.setFont(QFont("Lato", 10, QFont.Bold))
            p.drawText(box, Qt.AlignCenter, name)
            p.setPen(actor)
            p.setFont(QFont("Lato", 8, QFont.Bold))
            p.drawText(box.translated(0, 18), Qt.AlignCenter, who.upper())
            p.setPen(QColor(MUTED))
            p.setFont(QFont("Lato", 9))
            p.drawText(QRectF(box.left(), box.top() + 36, col, 32), Qt.AlignHCenter | Qt.AlignTop, desc)


def image_to_qimage(msg, max_width=960):
    """sensor_msgs/Image (rgb8, bgr8, mono8 or YUYV) to a QImage, at most max_width wide. Returns None for
    other encodings. Shrinking by skipping pixels is far cheaper than letting Qt scale a 1920x1080 frame."""
    rows = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)
    if msg.encoding in ("rgb8", "bgr8"):
        pixels = rows[:, :msg.width * 3].reshape(msg.height, msg.width, 3)
        fmt = QImage.Format_RGB888 if msg.encoding == "rgb8" else QImage.Format_BGR888
    elif msg.encoding == "mono8":
        pixels = cv2.cvtColor(np.ascontiguousarray(rows[:, :msg.width]), cv2.COLOR_GRAY2RGB)
        fmt = QImage.Format_RGB888
    elif msg.encoding in ("yuv422_yuy2", "yuyv"):  # what many USB/Pi cameras send raw
        yuyv = np.ascontiguousarray(rows[:, :msg.width * 2]).reshape(msg.height, msg.width, 2)
        pixels = cv2.cvtColor(yuyv, cv2.COLOR_YUV2RGB_YUYV)
        fmt = QImage.Format_RGB888
    else:
        return None
    k = -(-msg.width // max_width)  # keep every k-th pixel (ceil division)
    pixels = np.ascontiguousarray(pixels[::k, ::k])
    h, w, _ = pixels.shape
    # .copy() so the QImage owns its pixels after the array is gone
    return QImage(pixels.data, w, h, 3 * w, fmt).copy()


def stamp_seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def rotate(q, v):
    """Rotate vector v by the quaternion q (geometry_msgs Quaternion)."""
    x, y, z, w = q.x, q.y, q.z, q.w
    vx, vy, vz = v
    # v + 2w (q x v) + 2 q x (q x v)
    cx, cy, cz = y * vz - z * vy, z * vx - x * vz, x * vy - y * vx
    ccx, ccy, ccz = y * cz - z * cy, z * cx - x * cz, x * cy - y * cx
    return (vx + 2 * (w * cx + ccx), vy + 2 * (w * cy + ccy), vz + 2 * (w * cz + ccz))


def tag_corners(pose, size, k):
    """The 4 corners of a tag (pose in the camera's optical frame) in image pixels, using the camera
    matrix k (CameraInfo.k). None if the tag is behind the camera."""
    fx, cx, fy, cy = k[0], k[2], k[4], k[5]
    h = size / 2
    corners = []
    for dx, dy in ((-h, h), (h, h), (h, -h), (-h, -h)):
        rx, ry, rz = rotate(pose.orientation, (dx, dy, 0.0))
        x, y, z = pose.position.x + rx, pose.position.y + ry, pose.position.z + rz
        if z <= 0:
            return None
        corners.append((fx * x / z + cx, fy * y / z + cy))
    return corners


def compressed_to_qimage(msg, half_size=False):
    """sensor_msgs/CompressedImage (JPEG or PNG) to a QImage. Returns None if it doesn't decode.
    half_size decodes at half the width and height, much faster for a 1920x1080 frame."""
    flag = cv2.IMREAD_REDUCED_COLOR_2 if half_size else cv2.IMREAD_COLOR
    bgr = cv2.imdecode(np.frombuffer(msg.data, np.uint8), flag)
    if bgr is None:
        return None
    h, w, _ = bgr.shape
    return QImage(bgr.data, w, h, 3 * w, QImage.Format_BGR888).copy()


def camera_topic(topic, half_size):
    """Message type and converter for a camera topic: compressed if the name ends in /compressed."""
    if topic.endswith("/compressed"):
        return CompressedImage, lambda msg: compressed_to_qimage(msg, half_size)
    return Image, image_to_qimage


class CameraView(QWidget):
    """One camera feed: title on top, the newest frame scaled to fit, the topic underneath.
    Only the newest message is kept, and it's converted when Qt paints, so frames that
    arrive faster than the screen redraws are skipped instead of piling up."""

    def __init__(self, title, topic, convert):
        super().__init__()
        self.title = title
        self.topic = topic
        self.convert = convert  # image_to_qimage or compressed_to_qimage
        self.latest = None      # newest message, not yet converted
        self.frame = None       # last converted QImage
        self.problem = None     # text to show if a frame can't be shown
        self.frame_time = None  # stamp of the frame on screen, s
        self.info = None        # CameraInfo for the tag overlay (wrist view only)
        self.tags = None        # newest ArucoMarkers
        self.setMinimumSize(320, 240)

    def on_frame(self, msg):
        self.latest = msg
        self.update()  # ask Qt to repaint

    def paintEvent(self, event):
        if self.latest is not None:
            image = self.convert(self.latest)
            if image is None:
                self.problem = f"can't show this image ({getattr(self.latest, 'encoding', None) or self.latest.format})"
            else:
                self.frame = image
                self.frame_time = stamp_seconds(self.latest.header.stamp)
                self.problem = None
            self.latest = None

        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        p.setRenderHint(QPainter.SmoothPixmapTransform)
        p.setPen(Qt.NoPen)
        p.setBrush(INK)
        p.drawRoundedRect(QRectF(self.rect()), 12, 12)

        area = QRectF(self.rect()).adjusted(8, 32, -8, -26)
        if self.frame is not None:
            size = self.frame.size().scaled(int(area.width()), int(area.height()), Qt.KeepAspectRatio)
            x = area.left() + (area.width() - size.width()) / 2
            y = area.top() + (area.height() - size.height()) / 2
            p.drawImage(QRectF(x, y, size.width(), size.height()), self.frame)
            self.draw_tags(p, x, y, size.width())
        message = self.problem or (None if self.frame is not None else f"waiting for {self.topic}")
        if message:
            p.setPen(GRAY_TEXT)
            p.setFont(QFont("Lato", 11))
            p.drawText(area, Qt.AlignCenter, message)

        p.setPen(QColor("white"))
        p.setFont(QFont("Lato", 11, QFont.Bold))
        p.drawText(QRectF(14, 6, self.width() - 28, 22), Qt.AlignLeft | Qt.AlignVCenter, self.title)

    def draw_tags(self, p, left, top, shown_width):
        """Outline each tag from the newest detection, if it belongs to (about) the frame on screen."""
        if self.tags is None or self.info is None or self.frame_time is None or not self.info.width:
            return
        if abs(self.frame_time - stamp_seconds(self.tags.header.stamp)) > TAG_MAX_AGE:
            return
        scale = shown_width / self.info.width  # camera pixels -> screen pixels
        for tag_id, pose in zip(self.tags.marker_ids, self.tags.poses):
            corners = tag_corners(pose, ARUCO_TAG_SIZE.get(tag_id, 0.05), self.info.k)
            if corners is None:
                continue
            points = [QPointF(left + u * scale, top + v * scale) for u, v in corners]
            p.setPen(QPen(QColor(TEAL), 3))
            p.setBrush(Qt.NoBrush)
            p.drawPolygon(*points)
            # label above the tag: ID and straight-line distance from the camera
            distance = math.sqrt(pose.position.x ** 2 + pose.position.y ** 2 + pose.position.z ** 2)
            label = f"tag {tag_id} \u00b7 {distance:.2f} m"
            top_y = min(pt.y() for pt in points)
            mid_x = sum(pt.x() for pt in points) / 4
            box = QRectF(mid_x - 60, top_y - 28, 120, 22)
            p.setPen(Qt.NoPen)
            p.setBrush(QColor(TEAL))
            p.drawRoundedRect(box, 6, 6)
            p.setPen(QColor("white"))
            p.setFont(QFont("Lato", 9, QFont.Bold))
            p.drawText(box, Qt.AlignCenter, label)
        p.setPen(GRAY_TEXT)
        p.setFont(QFont("Lato", 8))
        p.drawText(QRectF(14, self.height() - 24, self.width() - 28, 20), Qt.AlignLeft | Qt.AlignVCenter, self.topic)


def parse_pack_state(text):
    """'rack=charged,empty;gripper=none;tray=full,empty' -> {'rack': [...], 'gripper': 'none', 'tray': [...]}.
    None if it doesn't parse."""
    try:
        parts = dict(item.split("=", 1) for item in text.split(";"))
        return {"rack": parts["rack"].split(","), "gripper": parts["gripper"], "tray": parts["tray"].split(",")}
    except (KeyError, ValueError):
        return None


class PackRow(QWidget):
    """Charging rack -> gripper -> plate on the TurtleBot. A charged pack the arm just put on the plate
    shows as charged (100%); the TurtleBot's own pack shows /swap_battery."""

    def __init__(self, low_level):
        super().__init__()
        self.low_level = low_level
        self.state = None   # parsed /pack_state
        self.fresh = set()  # plate slots holding the charged pack from this swap
        self.level = None   # TurtleBot's pack, percent
        self.setFixedHeight(112)

    def set_state(self, text):
        new = parse_pack_state(text)
        if new is None:
            return
        old = self.state["tray"] if self.state else new["tray"]
        for k, s in enumerate(new["tray"]):
            # filled while the other slot already had the TurtleBot's pack: the arm's charged pack
            if s == "full" and k < len(old) and old[k] == "empty" and new["tray"].count("full") > 1:
                self.fresh.add(k)
        if new["gripper"] == "none" and new["tray"].count("full") <= 1:
            self.fresh.clear()  # swap over: the charged pack is the TurtleBot's pack now
        self.state = new
        self.update()

    def set_level(self, level):
        self.level = level
        self.update()

    def color(self, level):
        return GREEN if level > 50 else YELLOW if level > self.low_level else RED

    def draw_pack(self, p, rect, kind, level=None):
        """kind: 'empty', 'charged', or 'level' (fill and text from level)."""
        if kind == "empty":
            p.setPen(QPen(GRAY_RING, 2, Qt.DashLine))
            p.setBrush(Qt.NoBrush)
            p.drawRoundedRect(rect, 7, 7)
            p.setPen(Qt.NoPen)
            p.setBrush(GRAY_RING)
            p.drawRoundedRect(QRectF(rect.right() + 2, rect.center().y() - 6, 5, 12), 2, 2)
            p.setPen(GRAY_TEXT)
            p.setFont(QFont("Lato", 9))
            p.drawText(rect, Qt.AlignCenter, "empty")
            return
        value = 100 if kind == "charged" else (level if level is not None else 0)
        p.setPen(QPen(INK, 3))
        p.setBrush(Qt.NoBrush)
        p.drawRoundedRect(rect, 7, 7)
        p.setPen(Qt.NoPen)
        p.setBrush(INK)
        p.drawRoundedRect(QRectF(rect.right() + 2, rect.center().y() - 6, 5, 12), 2, 2)
        inner = rect.adjusted(5, 5, -5, -5)
        p.setBrush(self.color(value))
        p.drawRoundedRect(QRectF(inner.left(), inner.top(), inner.width() * value / 100.0, inner.height()), 3, 3)
        p.setPen(INK)
        p.setFont(QFont("Lato", 10, QFont.Bold))
        text = "charged" if kind == "charged" else ("--" if level is None else f"{level:.0f}%")
        p.drawText(rect, Qt.AlignCenter, text)

    def draw_card(self, p, rect, title, packs):
        """packs: list of (kind, level, label) side by side."""
        p.setPen(QPen(QColor("#E3E7EB"), 1))
        p.setBrush(QColor("white"))
        p.drawRoundedRect(rect, 10, 10)
        p.setPen(QColor(MUTED))
        p.setFont(QFont("Lato", 8, QFont.Bold))
        p.drawText(QRectF(rect.left() + 12, rect.top() + 6, rect.width() - 24, 16), Qt.AlignLeft | Qt.AlignVCenter,
                   title.upper())
        gap = 18
        width = min(150, (rect.width() - 24 - gap * (len(packs) - 1)) / len(packs))
        x = rect.center().x() - (width * len(packs) + gap * (len(packs) - 1)) / 2
        for kind, level, label in packs:
            box = QRectF(x, rect.top() + 34, width - 8, 34)
            self.draw_pack(p, box, kind, level)
            p.setPen(QColor(MUTED))
            p.setFont(QFont("Lato", 8))
            p.drawText(QRectF(x - 10, box.bottom() + 4, width + 12, 16), Qt.AlignHCenter | Qt.AlignTop, label)
            x += width + gap

    def paintEvent(self, event):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        if self.state is None:
            p.setPen(GRAY_TEXT)
            p.setFont(QFont("Lato", 11))
            p.drawText(QRectF(self.rect()), Qt.AlignCenter, "waiting for /pack_state (from the station)")
            return
        # card widths 1 : 0.62 : 1 with 34 px arrows between
        arrow = 34
        unit = (self.width() - 2 * arrow) / 2.62
        rack_r = QRectF(0, 0, unit, self.height())
        grip_r = QRectF(unit + arrow, 0, 0.62 * unit, self.height())
        tray_r = QRectF(grip_r.right() + arrow, 0, unit, self.height())

        rack = [("charged" if s == "charged" else "empty", None, f"bay {k}") for k, s in enumerate(self.state["rack"])]
        held = self.state["gripper"]
        grip_label = {"charged": "charged pack", "dead": "dead pack to the rack"}.get(held, "open")
        grip = [("charged" if held == "charged" else "level" if held == "dead" else "empty", self.level, grip_label)]
        tray = []
        for k, s in enumerate(self.state["tray"]):
            kind = "empty" if s != "full" else "charged" if k in self.fresh else "level"
            tray.append((kind, self.level, f"slot {k}"))
        self.draw_card(p, rack_r, "Charging rack", rack)
        self.draw_card(p, grip_r, "Gripper", grip)
        self.draw_card(p, tray_r, "Plate on Apple", tray)
        p.setPen(GRAY_TEXT)
        p.setFont(QFont("Lato", 16))
        for left in (rack_r.right(), grip_r.right()):
            p.drawText(QRectF(left, 0, arrow, self.height()), Qt.AlignCenter, "\u21c4")


class Dashboard(QWidget):
    def __init__(self, node):
        super().__init__()
        self.node = node
        self.low_level = node.declare_parameter("low_level", 20.0).value  # same default as virtual_battery
        # Raw by default. rclpy only unpacks ~5 of the RealSense's 1920x1080 raw frames a second; with
        # ros-humble-compressed-image-transport installed, wrist_topic:=/camera/camera/color/image_raw/compressed
        # gets ~25
        wrist_topic = node.declare_parameter("wrist_topic", "/camera/camera/color/image_raw").value
        # Pi camera: running on the TurtleBot once it's brought up, under its name (labs 4, 6 and 8)
        tb_topic = node.declare_parameter("tb_topic", "/apple/image_raw").value
        wrist_info_topic = node.declare_parameter("wrist_info_topic", "/camera/camera/color/camera_info").value
        gui_dir = os.path.join(get_package_share_directory("battery_swap"), "gui")

        # mascot: one looping GIF per mood
        self.movies = {
            "walk": QMovie(os.path.join(gui_dir, "m_walk.gif")),
            "low": QMovie(os.path.join(gui_dir, "m_low.gif")),
            "party": QMovie(os.path.join(gui_dir, "m_party.gif")),
        }
        for movie in self.movies.values():
            movie.setScaledSize(self.mascot_size(movie))
        self.mascot = QLabel(alignment=Qt.AlignCenter)
        self.mascot.setFixedHeight(110)
        self.mood = QLabel("Waiting for /swap_battery", alignment=Qt.AlignCenter)
        self.mood.setStyleSheet(f"color:{MUTED}; font-size:13px;")
        self.current_mascot = None
        self.level = None        # last battery reading, percent
        self.celebrating = False  # True for PARTY_SECONDS after DONE

        self.battery = BatteryIcon(self.low_level)
        self.percent = QLabel("--%", alignment=Qt.AlignCenter)
        self.percent.setFont(QFont("Montserrat", 32, QFont.Black))

        self.drain_button = QPushButton(f"Drain to {self.low_level:.0f}%")
        self.drain_button.setStyleSheet(
            f"background:{ORANGE}; color:white; border:0; border-radius:8px; padding:10px 18px; font-weight:bold;")
        self.drain_button.clicked.connect(self.on_drain_clicked)
        self.drain_note = QLabel("calls /drain_battery", alignment=Qt.AlignCenter)
        self.drain_note.setStyleSheet(f"color:{MUTED}; font-size:11px;")

        battery_panel = QWidget()
        battery_panel.setFixedWidth(330)  # same width whatever the mood text says
        left = QVBoxLayout(battery_panel)
        left.setContentsMargins(22, 16, 22, 16)
        left.addWidget(self.mascot)
        left.addWidget(self.mood)
        left.addSpacing(20)
        left.addWidget(self.battery, alignment=Qt.AlignHCenter)
        left.addWidget(self.percent)
        left.addWidget(self.drain_button, alignment=Qt.AlignHCenter)
        left.addWidget(self.drain_note)
        left.addStretch()

        self.stepper = Stepper()

        wrist_type, wrist_convert = camera_topic(wrist_topic, half_size=True)
        tb_type, tb_convert = camera_topic(tb_topic, half_size=False)
        self.wrist_view = CameraView("UR7e wrist \u00b7 RealSense", wrist_topic, wrist_convert)
        self.tb_view = CameraView("TurtleBot \u00b7 Pi camera", tb_topic, tb_convert)
        cameras = QHBoxLayout()
        cameras.addWidget(self.wrist_view)
        cameras.addWidget(self.tb_view)
        self.packs = PackRow(self.low_level)
        right = QVBoxLayout()
        right.addLayout(cameras, 1)
        right.addWidget(self.packs)

        # battery on the left, cameras on the right, stepper along the bottom
        grid = QGridLayout(self)
        grid.addWidget(battery_panel, 0, 0)
        grid.addLayout(right, 0, 1)
        grid.setColumnStretch(1, 1)
        grid.addWidget(self.stepper, 1, 0, 1, 2)
        self.setWindowTitle("Battery Hot-Swap")
        self.setStyleSheet("background:#FAFAFA;")
        self.resize(1280, 720)
        self.set_mascot("walk")

        node.create_subscription(BatteryState, "swap_battery", self.on_battery, 10)
        node.create_subscription(String, "swap_request", self.on_handshake, 10)
        node.create_subscription(String, "swap_status", self.on_handshake, 10)
        self.drain_client = node.create_client(Trigger, "drain_battery")
        # sensor-data QoS: keep only the newest frame, never wait on an old one
        node.create_subscription(wrist_type, wrist_topic, self.wrist_view.on_frame, qos_profile_sensor_data)
        node.create_subscription(tb_type, tb_topic, self.tb_view.on_frame, qos_profile_sensor_data)
        node.create_subscription(CameraInfo, wrist_info_topic, self.on_wrist_info, qos_profile_sensor_data)
        node.create_subscription(ArucoMarkers, "aruco_markers", self.on_tags, 10)
        # latched on the station's side: get the last state even if the station started first
        node.create_subscription(String, "pack_state", lambda msg: self.packs.set_state(msg.data),
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def on_wrist_info(self, msg):
        self.wrist_view.info = msg

    def on_tags(self, msg):
        self.wrist_view.tags = msg
        self.wrist_view.update()

    def set_mascot(self, name):
        if name == self.current_mascot:
            return
        if self.current_mascot is not None:
            self.movies[self.current_mascot].stop()
        self.current_mascot = name
        self.mascot.setMovie(self.movies[name])
        self.movies[name].start()

    def mascot_size(self, movie):
        """Scale a GIF to 100 px tall, keeping its shape."""
        movie.jumpToFrame(0)
        size = movie.currentImage().size()
        return size.scaled(1000, 100, Qt.KeepAspectRatio)

    def update_mood(self):
        """Pick the mascot and the line under it from the battery level (unless celebrating)."""
        if self.celebrating:
            self.set_mascot("party")
            self.mood.setText("Fresh pack! Apple is back to 100%")
        elif self.level is None:
            return
        elif self.level <= self.low_level:
            self.set_mascot("low")
            self.mood.setText("Low battery: asking the arm for a swap")
        else:
            self.set_mascot("walk")
            self.mood.setText("Apple is cruising")

    def on_battery(self, msg):
        # BatteryState uses 0.0 to 1.0 in a float32, so 0.2 arrives as 20.0000003: round to what we show
        self.level = round(msg.percentage * 100.0)
        self.battery.set_level(self.level)
        self.packs.set_level(self.level)
        self.percent.setText(f"{self.level}%")
        self.update_mood()

    def on_handshake(self, msg):
        if self.stepper.on_message(msg.data) and msg.data == "DONE":
            self.celebrating = True
            self.update_mood()
            QTimer.singleShot(int(PARTY_SECONDS * 1000), self.stop_celebrating)

    def stop_celebrating(self):
        self.celebrating = False
        self.update_mood()

    def on_drain_clicked(self):
        if not self.drain_client.service_is_ready():
            self.drain_note.setText("/drain_battery is not running")
            return
        self.drain_client.call_async(Trigger.Request())
        self.drain_note.setText("calls /drain_battery")


def main():
    rclpy.init()
    node = Node("swap_gui")
    app = QApplication(sys.argv)
    window = Dashboard(node)
    window.show()

    # Qt owns the main loop; this timer hands ROS a turn every 20 ms. Each turn runs up to 10
    # waiting callbacks, so two camera feeds plus the battery and handshake don't fall behind
    def ros_turn():
        for _ in range(10):
            rclpy.spin_once(node, timeout_sec=0)

    ros_timer = QTimer()
    ros_timer.timeout.connect(ros_turn)
    ros_timer.start(20)

    try:
        app.exec_()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
