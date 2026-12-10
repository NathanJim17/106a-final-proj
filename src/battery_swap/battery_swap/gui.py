"""Battery swap dashboard (PyQt5).

Block 1: the battery panel. It shows the dummy pack's level from /swap_battery as a battery
icon, a percentage, and the Apple mascot. The Drain button calls /drain_battery.
"""
import os
import sys

import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from sensor_msgs.msg import BatteryState
from std_srvs.srv import Trigger
from PyQt5.QtCore import QRectF, Qt, QTimer
from PyQt5.QtGui import QColor, QFont, QMovie, QPainter, QPen
from PyQt5.QtWidgets import QApplication, QLabel, QPushButton, QVBoxLayout, QWidget

INK = QColor("#1B2430")
MUTED = "#6C757D"
ORANGE = "#E8590C"
GREEN = QColor("#2F9E44")
YELLOW = QColor("#F2A900")
RED = QColor("#E03131")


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
        }
        for movie in self.movies.values():
            movie.setScaledSize(self.mascot_size(movie))
        self.mascot = QLabel(alignment=Qt.AlignCenter)
        self.mascot.setFixedHeight(110)
        self.mood = QLabel("Waiting for /swap_battery", alignment=Qt.AlignCenter)
        self.mood.setStyleSheet(f"color:{MUTED}; font-size:13px;")
        self.current_mascot = None

        self.battery = BatteryIcon(self.low_level)
        self.percent = QLabel("--%", alignment=Qt.AlignCenter)
        self.percent.setFont(QFont("Montserrat", 32, QFont.Black))

        self.drain_button = QPushButton(f"Drain to {self.low_level:.0f}%")
        self.drain_button.setStyleSheet(
            f"background:{ORANGE}; color:white; border:0; border-radius:8px; padding:10px 18px; font-weight:bold;")
        self.drain_button.clicked.connect(self.on_drain_clicked)
        self.drain_note = QLabel("calls /drain_battery", alignment=Qt.AlignCenter)
        self.drain_note.setStyleSheet(f"color:{MUTED}; font-size:11px;")

        layout = QVBoxLayout(self)
        layout.setContentsMargins(22, 16, 22, 16)
        layout.addWidget(self.mascot)
        layout.addWidget(self.mood)
        layout.addSpacing(20)
        layout.addWidget(self.battery, alignment=Qt.AlignHCenter)
        layout.addWidget(self.percent)
        layout.addWidget(self.drain_button, alignment=Qt.AlignHCenter)
        layout.addWidget(self.drain_note)
        layout.addStretch()
        self.setWindowTitle("Battery Hot-Swap")
        self.setStyleSheet("background:#FAFAFA;")
        self.set_mascot("walk")

        node.create_subscription(BatteryState, "swap_battery", self.on_battery, 10)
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

    def on_battery(self, msg):
        level = msg.percentage * 100.0  # BatteryState uses 0.0 to 1.0
        self.battery.set_level(level)
        self.percent.setText(f"{level:.0f}%")
        if level <= self.low_level:
            self.set_mascot("low")
            self.mood.setText("Low battery: asking the arm for a swap")
        else:
            self.set_mascot("walk")
            self.mood.setText("Apple is cruising")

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
