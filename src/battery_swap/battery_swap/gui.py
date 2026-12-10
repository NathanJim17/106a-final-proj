"""Battery swap dashboard (PyQt5).

Block 1: the battery panel. It shows the dummy pack's level from /swap_battery as a battery
icon, a percentage, and the Apple mascot. The Drain button calls /drain_battery.
Block 2: the swap stepper. It follows the handshake on /swap_request and /swap_status and
lights up each of the 7 steps as its message arrives.
"""
import os
import sys

import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from sensor_msgs.msg import BatteryState
from std_msgs.msg import String
from std_srvs.srv import Trigger
from PyQt5.QtCore import QPointF, QRectF, Qt, QTimer
from PyQt5.QtGui import QColor, QFont, QLinearGradient, QMovie, QPainter, QPen
from PyQt5.QtWidgets import QApplication, QGridLayout, QLabel, QPushButton, QVBoxLayout, QWidget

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


class Dashboard(QWidget):
    def __init__(self, node):
        super().__init__()
        self.node = node
        self.low_level = node.declare_parameter("low_level", 20.0).value  # same default as virtual_battery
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

        # battery on the left, cameras on the right (blocks 3 and 4), stepper along the bottom
        grid = QGridLayout(self)
        grid.addWidget(battery_panel, 0, 0)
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

    # Qt owns the main loop; this timer hands ROS a turn every 20 ms to run callbacks
    ros_timer = QTimer()
    ros_timer.timeout.connect(lambda: rclpy.spin_once(node, timeout_sec=0))
    ros_timer.start(20)

    try:
        app.exec_()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
