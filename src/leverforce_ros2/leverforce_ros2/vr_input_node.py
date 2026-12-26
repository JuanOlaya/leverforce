"""ROS 2 node publishing VR controller pose (/vr/controller_pose).

In simulation (`mock_mode=True`), generates a smooth synthetic steering and pitch
trajectory so the full LeverForce pipeline can be demonstrated without VR hardware.
"""

from __future__ import annotations

import math

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node


def euler_to_quaternion(roll: float, pitch: float, yaw: float) -> tuple[float, float, float, float]:
    """Convert intrinsic XYZ (roll, pitch, yaw) radians to quaternion (x, y, z, w)."""
    cr = math.cos(roll * 0.5)
    sr = math.sin(roll * 0.5)
    cp = math.cos(pitch * 0.5)
    sp = math.sin(pitch * 0.5)
    cy = math.cos(yaw * 0.5)
    sy = math.sin(yaw * 0.5)

    w = cr * cp * cy + sr * sp * sy
    x = sr * cp * cy - cr * sp * sy
    y = cr * sp * cy + sr * cp * sy
    z = cr * cp * sy - sr * sp * cy
    return x, y, z, w


class VRInputNode(Node):
    """Publishes VR controller orientation and position to `/vr/controller_pose`."""

    def __init__(self) -> None:
        super().__init__('vr_input_node')

        self.declare_parameter('mock_mode', True)
        self.declare_parameter('publish_rate_hz', 50.0)
        self.declare_parameter('frame_id', 'base_link')
        self.declare_parameter('steering_amp_deg', 55.0)
        self.declare_parameter('steering_freq_hz', 0.25)

        self._mock_mode: bool = bool(self.get_parameter('mock_mode').value)
        rate_hz: float = float(self.get_parameter('publish_rate_hz').value)
        self._frame_id: str = str(self.get_parameter('frame_id').value)
        self._steering_amp_rad: float = math.radians(
            float(self.get_parameter('steering_amp_deg').value)
        )
        self._steering_freq_hz: float = float(self.get_parameter('steering_freq_hz').value)

        self._pub = self.create_publisher(PoseStamped, '/vr/controller_pose', 10)
        self._start_time = self.get_clock().now()
        self._timer = self.create_timer(1.0 / max(1.0, rate_hz), self._on_timer)

        mode_label = 'SIMULATION (synthetic trajectory)' if self._mock_mode else 'EXTERNAL VR BRIDGE'
        self.get_logger().info(f'vr_input_node started in {mode_label} mode at {rate_hz:.1f} Hz.')

    def _on_timer(self) -> None:
        if not self._mock_mode:
            return

        now = self.get_clock().now()
        t = (now - self._start_time).nanoseconds * 1e-9

        # Synthetic steering roll (+/-55 deg) + subtle pitch + lateral sway
        roll = self._steering_amp_rad * math.sin(2.0 * math.pi * self._steering_freq_hz * t)
        pitch = math.radians(15.0) * math.sin(2.0 * math.pi * (self._steering_freq_hz * 0.5) * t)
        yaw = 0.0

        qx, qy, qz, qw = euler_to_quaternion(roll, pitch, yaw)

        msg = PoseStamped()
        msg.header.stamp = now.to_msg()
        msg.header.frame_id = self._frame_id
        msg.pose.position.x = 0.0
        msg.pose.position.y = 0.15 * math.sin(2.0 * math.pi * 0.2 * t)
        msg.pose.position.z = 0.0
        msg.pose.orientation.x = qx
        msg.pose.orientation.y = qy
        msg.pose.orientation.z = qz
        msg.pose.orientation.w = qw

        self._pub.publish(msg)


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = VRInputNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
