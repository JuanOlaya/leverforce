"""ROS 2 actuator driver node for LeverForce (Mock simulation + Arduino Serial bridge).

Subscribes to:
  - /leverforce/target_weight_pos (leverforce_interfaces/WeightTarget)

Publishes:
  - /leverforce/actuator_state (sensor_msgs/JointState)

Services:
  - /leverforce/calibrate (std_srvs/Trigger)
"""

from __future__ import annotations

import rclpy
from leverforce_interfaces.msg import WeightTarget
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger

from leverforce_ros2.kinematics import (
    SERIAL_BAUDRATE,
    angles_to_serial_command,
    axis_torque_nm,
    clamp,
    clamp_angles,
)

try:
    import serial  # type: ignore[import-untyped]
except ImportError:
    serial = None


class ActuatorDriverNode(Node):
    """Drives the 2-DoF Hitec HSB-9380TH servo gimbal (real Arduino serial or simulated)."""

    def __init__(self) -> None:
        super().__init__('actuator_driver_node')

        self.declare_parameter('mock_mode', True)
        self.declare_parameter('serial_port', '/dev/ttyACM0')
        self.declare_parameter('baudrate', SERIAL_BAUDRATE)
        self.declare_parameter('publish_rate_hz', 50.0)
        self.declare_parameter('max_servo_speed_rad_s', 7.0)  # ~400 deg/s for Hitec HSB-9380TH

        self._mock_mode: bool = bool(self.get_parameter('mock_mode').value)
        self._serial_port_name: str = str(self.get_parameter('serial_port').value)
        self._baudrate: int = int(self.get_parameter('baudrate').value)
        self._rate_hz: float = float(self.get_parameter('publish_rate_hz').value)
        self._max_speed: float = float(self.get_parameter('max_servo_speed_rad_s').value)

        self._target_pitch: float = 0.0
        self._target_roll: float = 0.0
        self._current_pitch: float = 0.0
        self._current_roll: float = 0.0
        self._vel_pitch: float = 0.0
        self._vel_roll: float = 0.0

        self._serial_conn = None
        if not self._mock_mode:
            self._open_serial()

        self._sub = self.create_subscription(
            WeightTarget,
            '/leverforce/target_weight_pos',
            self._on_target,
            10,
        )
        self._pub = self.create_publisher(JointState, '/leverforce/actuator_state', 10)
        self._srv = self.create_service(Trigger, '/leverforce/calibrate', self._on_calibrate)
        self._timer = self.create_timer(1.0 / max(1.0, self._rate_hz), self._on_timer)

        mode_str = 'MOCK (simulated servo dynamics)' if self._mock_mode else f'HARDWARE ({self._serial_port_name})'
        self.get_logger().info(f'actuator_driver_node started in {mode_str} mode.')

    def _open_serial(self) -> None:
        if serial is None:
            self.get_logger().error(
                'pyserial is not installed; falling back to mock mode. Install with: pip install pyserial'
            )
            self._mock_mode = True
            return

        try:
            self._serial_conn = serial.Serial(
                port=self._serial_port_name,
                baudrate=self._baudrate,
                timeout=0.02,
            )
            self.get_logger().info(
                f'Opened Arduino serial port {self._serial_port_name} @ {self._baudrate} baud.'
            )
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(
                f'Failed to open serial port {self._serial_port_name}: {exc}. Falling back to mock mode.'
            )
            self._serial_conn = None
            self._mock_mode = True

    def _send_serial(self, pitch_rad: float, roll_rad: float) -> None:
        if self._serial_conn is None or not self._serial_conn.is_open:
            return
        cmd = angles_to_serial_command(pitch_rad, roll_rad)
        try:
            self._serial_conn.write(cmd.encode('utf-8'))
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warn(f'Serial write error: {exc}')

    def _on_target(self, msg: WeightTarget) -> None:
        clamped = clamp_angles(msg.pitch_rad, msg.roll_rad)
        self._target_pitch = clamped.pitch_rad
        self._target_roll = clamped.roll_rad

    def _on_calibrate(
        self,
        _request: Trigger.Request,
        response: Trigger.Response,
    ) -> Trigger.Response:
        self._target_pitch = 0.0
        self._target_roll = 0.0
        self._current_pitch = 0.0
        self._current_roll = 0.0
        self._vel_pitch = 0.0
        self._vel_roll = 0.0

        if not self._mock_mode:
            self._send_serial(0.0, 0.0)

        response.success = True
        response.message = 'LeverForce homed to vertical neutral (pitch=0.0 rad, roll=0.0 rad).'
        self.get_logger().info(response.message)
        return response

    def _on_timer(self) -> None:
        dt = 1.0 / max(1.0, self._rate_hz)
        max_step = self._max_speed * dt

        prev_pitch = self._current_pitch
        prev_roll = self._current_roll

        delta_pitch = clamp(self._target_pitch - self._current_pitch, -max_step, max_step)
        delta_roll = clamp(self._target_roll - self._current_roll, -max_step, max_step)

        self._current_pitch += delta_pitch
        self._current_roll += delta_roll
        self._vel_pitch = (self._current_pitch - prev_pitch) / dt
        self._vel_roll = (self._current_roll - prev_roll) / dt

        if not self._mock_mode:
            self._send_serial(self._current_pitch, self._current_roll)

        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.name = ['lever_pitch_joint', 'lever_roll_joint']
        js.position = [self._current_pitch, self._current_roll]
        js.velocity = [self._vel_pitch, self._vel_roll]
        js.effort = [
            axis_torque_nm(self._current_pitch),
            axis_torque_nm(self._current_roll),
        ]
        self._pub.publish(js)

    def destroy_node(self) -> bool:
        if self._serial_conn is not None and self._serial_conn.is_open:
            try:
                self._send_serial(0.0, 0.0)
                self._serial_conn.close()
            except Exception:  # noqa: BLE001
                pass
        return super().destroy_node()


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = ActuatorDriverNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
