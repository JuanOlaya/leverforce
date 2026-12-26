"""PyQt5 Haptic Control Panel for LeverForce (MUM 2026).

Provides one-click buttons for all five haptic sensation categories from the paper
(Vibration Unpaved, Vibration Bumpy, Impact, Motion, Resistance, Weight Distribution),
plus an Intensity slider, Calibrate/Home button, and live pitch/roll/torque telemetry
from ROS 2 topics.
"""

from __future__ import annotations

import math
import sys

import rclpy
from leverforce_interfaces.msg import WeightTarget
from leverforce_interfaces.srv import SetHapticProfile
from PyQt5.QtCore import Qt, QTimer
from PyQt5.QtWidgets import (
    QApplication,
    QFrame,
    QGridLayout,
    QHBoxLayout,
    QLabel,
    QMainWindow,
    QPushButton,
    QSlider,
    QVBoxLayout,
    QWidget,
)
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger


PROFILES = [
    (
        'vibration_unpaved',
        '1a. Vibration — Unpaved Road',
        '±1.5° @ 22.28 Hz · 3.15 N · 0.63 N·m',
    ),
    (
        'vibration_bumpy',
        '1b. Vibration — Bumpy Terrain',
        '±2.7° @ 14.56 Hz · 6.18 N · 1.24 N·m',
    ),
    (
        'impact',
        '2. Impact (Cup && Ball)',
        '-78° → 0° in 332 ms · 18.9 N · 3.78 N·m peak',
    ),
    (
        'motion',
        '3. Motion (Helicopter Wind)',
        'Sustained lateral roll ±78° · 0.46 N·m',
    ),
    (
        'resistance',
        '4. Resistance (Car Steering)',
        '1.20:1 handle coupling (±65° → ±78°) · 0.46 N·m',
    ),
    (
        'weight_distribution',
        '5. Weight Distribution (Ball Release)',
        '0° → -78° smooth in 2.634 s · 52 mm CoG shift',
    ),
    (
        'idle',
        'Idle (Neutral Vertical)',
        'Rest position (0°, 0°) · 0.00 N·m',
    ),
]


DARK_STYLE = """
QMainWindow, QWidget {
    background-color: #1e222a;
    color: #e6eaf0;
    font-family: "DejaVu Sans", "Segoe UI", sans-serif;
}
QLabel#title {
    font-size: 16px;
    font-weight: bold;
    color: #ffffff;
}
QLabel#subtitle {
    font-size: 11px;
    color: #9aa4b2;
}
QFrame#telemetry {
    background-color: #282d37;
    border: 1px solid #3a4150;
    border-radius: 8px;
    padding: 6px;
}
QPushButton.profileBtn {
    background-color: #2c323e;
    border: 1px solid #3f4756;
    border-radius: 7px;
    padding: 9px 12px;
    text-align: left;
    font-size: 12px;
    color: #e6eaf0;
}
QPushButton.profileBtn:hover {
    background-color: #363e4d;
    border-color: #e6731f;
}
QPushButton.profileBtn[active="true"] {
    background-color: #3e2b1d;
    border: 2px solid #e6731f;
    color: #ffffff;
    font-weight: bold;
}
QPushButton#calibrateBtn {
    background-color: #1f5c99;
    border: none;
    border-radius: 7px;
    padding: 10px;
    font-size: 12px;
    font-weight: bold;
    color: #ffffff;
}
QPushButton#calibrateBtn:hover {
    background-color: #2870b8;
}
"""


class HapticGuiNode(Node):
    """ROS 2 node backing the PyQt5 Haptic Control Panel."""

    def __init__(self) -> None:
        super().__init__('haptic_gui_node')
        self._profile_client = self.create_client(
            SetHapticProfile,
            '/leverforce/set_haptic_profile',
        )
        self._calibrate_client = self.create_client(
            Trigger,
            '/leverforce/calibrate',
        )

        self.active_profile: str = 'resistance'
        self.pitch_deg: float = 0.0
        self.roll_deg: float = 0.0
        self.torque_nm: float = 0.0
        self.status_text: str = 'Ready'

        self.create_subscription(
            WeightTarget,
            '/leverforce/target_weight_pos',
            self._on_target,
            10,
        )
        self.create_subscription(
            JointState,
            '/leverforce/actuator_state',
            self._on_joint_state,
            10,
        )

    def _on_target(self, msg: WeightTarget) -> None:
        self.active_profile = msg.profile
        self.torque_nm = msg.estimated_torque_nm

    def _on_joint_state(self, msg: JointState) -> None:
        if len(msg.position) >= 2:
            self.pitch_deg = math.degrees(msg.position[0])
            self.roll_deg = math.degrees(msg.position[1])

    def request_profile(self, profile: str, intensity: float) -> None:
        if not self._profile_client.service_is_ready():
            self.status_text = 'Waiting for /leverforce/set_haptic_profile...'
            return
        req = SetHapticProfile.Request()
        req.profile = profile
        req.intensity = float(intensity)
        future = self._profile_client.call_async(req)
        future.add_done_callback(self._on_profile_done)

    def _on_profile_done(self, future) -> None:
        try:
            resp = future.result()
            self.status_text = resp.message
        except Exception as exc:  # noqa: BLE001
            self.status_text = f'Service error: {exc}'

    def request_calibrate(self) -> None:
        if not self._calibrate_client.service_is_ready():
            self.status_text = 'Waiting for /leverforce/calibrate...'
            return
        future = self._calibrate_client.call_async(Trigger.Request())
        future.add_done_callback(self._on_calibrate_done)

    def _on_calibrate_done(self, future) -> None:
        try:
            resp = future.result()
            self.status_text = resp.message
        except Exception as exc:  # noqa: BLE001
            self.status_text = f'Calibrate error: {exc}'


class LeverForceWindow(QMainWindow):
    """Main PyQt5 control window for triggering LeverForce haptic sensations."""

    def __init__(self, ros_node: HapticGuiNode) -> None:
        super().__init__()
        self._node = ros_node
        self._buttons: dict[str, QPushButton] = {}
        self._intensity: float = 1.0

        self.setWindowTitle('LeverForce — Haptic Control Panel (ROS 2)')
        self.setMinimumWidth(460)
        self.setStyleSheet(DARK_STYLE)

        central = QWidget()
        self.setCentralWidget(central)
        layout = QVBoxLayout(central)
        layout.setSpacing(10)
        layout.setContentsMargins(14, 14, 14, 14)

        title = QLabel('LeverForce Haptic Sensation Controller')
        title.setObjectName('title')
        subtitle = QLabel('MUM 2026 · 2-DoF Weight-Shifting VR Controller (Pitch & Roll ±78°)')
        subtitle.setObjectName('subtitle')
        layout.addWidget(title)
        layout.addWidget(subtitle)

        # Live telemetry card
        telemetry = QFrame()
        telemetry.setObjectName('telemetry')
        t_grid = QGridLayout(telemetry)
        self._lbl_profile = QLabel('Profile: resistance')
        self._lbl_pitch = QLabel('Pitch:  +0.0°')
        self._lbl_roll = QLabel('Roll:   +0.0°')
        self._lbl_torque = QLabel('Torque: 0.00 N·m')
        t_grid.addWidget(self._lbl_profile, 0, 0, 1, 2)
        t_grid.addWidget(self._lbl_pitch, 1, 0)
        t_grid.addWidget(self._lbl_roll, 1, 1)
        t_grid.addWidget(self._lbl_torque, 2, 0, 1, 2)
        layout.addWidget(telemetry)

        # Profile buttons
        for key, label, desc in PROFILES:
            btn = QPushButton(f'{label}\n    {desc}')
            btn.setProperty('class', 'profileBtn')
            btn.setProperty('active', 'false')
            btn.clicked.connect(lambda _checked, p=key: self._select_profile(p))
            layout.addWidget(btn)
            self._buttons[key] = btn

        # Intensity slider
        slider_row = QHBoxLayout()
        self._lbl_intensity = QLabel('Intensity: 1.00×')
        slider = QSlider(Qt.Horizontal)
        slider.setMinimum(10)
        slider.setMaximum(150)
        slider.setValue(100)
        slider.valueChanged.connect(self._on_intensity_changed)
        slider_row.addWidget(self._lbl_intensity)
        slider_row.addWidget(slider)
        layout.addLayout(slider_row)

        # Calibrate button
        cal_btn = QPushButton('Calibrate / Home to Vertical Neutral (0°, 0°)')
        cal_btn.setObjectName('calibrateBtn')
        cal_btn.clicked.connect(self._node.request_calibrate)
        layout.addWidget(cal_btn)

        # Status bar label
        self._lbl_status = QLabel('Status: Ready')
        self._lbl_status.setObjectName('subtitle')
        self._lbl_status.setWordWrap(True)
        layout.addWidget(self._lbl_status)

        # Spin ROS 2 non-blockingly on Qt timer (30 Hz)
        self._timer = QTimer(self)
        self._timer.timeout.connect(self._on_tick)
        self._timer.start(33)

    def _select_profile(self, profile: str) -> None:
        self._node.request_profile(profile, self._intensity)

    def _on_intensity_changed(self, value: int) -> None:
        self._intensity = value / 100.0
        self._lbl_intensity.setText(f'Intensity: {self._intensity:.2f}×')
        self._node.request_profile(self._node.active_profile, self._intensity)

    def _on_tick(self) -> None:
        rclpy.spin_once(self._node, timeout_sec=0.0)
        self._lbl_profile.setText(f'Active Profile: {self._node.active_profile}')
        self._lbl_pitch.setText(f'Pitch (Y): {self._node.pitch_deg:+6.1f}°')
        self._lbl_roll.setText(f'Roll  (X): {self._node.roll_deg:+6.1f}°')
        self._lbl_torque.setText(f'Static Torque: {self._node.torque_nm:.2f} N·m')
        self._lbl_status.setText(f'Status: {self._node.status_text}')

        for key, btn in self._buttons.items():
            is_active = 'true' if key == self._node.active_profile else 'false'
            if btn.property('active') != is_active:
                btn.setProperty('active', is_active)
                btn.style().unpolish(btn)
                btn.style().polish(btn)


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = HapticGuiNode()
    app = QApplication(sys.argv)
    window = LeverForceWindow(node)
    window.show()
    try:
        app.exec_()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
