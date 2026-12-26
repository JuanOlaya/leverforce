"""ROS 2 haptic rendering node for LeverForce.

Subscribes to:
  - /vr/controller_pose (geometry_msgs/PoseStamped)

Publishes:
  - /leverforce/target_weight_pos (leverforce_interfaces/WeightTarget)

Services:
  - /leverforce/set_haptic_profile (leverforce_interfaces/SetHapticProfile)
"""

from __future__ import annotations

import rclpy
from geometry_msgs.msg import PoseStamped
from leverforce_interfaces.msg import WeightTarget
from leverforce_interfaces.srv import SetHapticProfile
from rclpy.node import Node

from leverforce_ros2.haptic_profiles import ControllerInput, HapticRenderer
from leverforce_ros2.kinematics import (
    quaternion_to_euler_xyz,
    rad_to_normalized,
    static_gravitational_torque_nm,
)


class HapticRendererNode(Node):
    """Computes target 2-DoF weight-shifting angles from VR input and active haptic profile."""

    def __init__(self) -> None:
        super().__init__('haptic_renderer_node')

        self.declare_parameter('initial_profile', 'resistance')
        self.declare_parameter('initial_intensity', 1.0)
        self.declare_parameter('render_rate_hz', 50.0)

        initial_profile = str(self.get_parameter('initial_profile').value)
        initial_intensity = float(self.get_parameter('initial_intensity').value)
        render_rate_hz = float(self.get_parameter('render_rate_hz').value)

        self._renderer = HapticRenderer(
            initial_profile=initial_profile,
            intensity=initial_intensity,
        )
        self._latest_input = ControllerInput()
        self._start_time = self.get_clock().now()

        self._sub = self.create_subscription(
            PoseStamped,
            '/vr/controller_pose',
            self._on_vr_pose,
            10,
        )
        self._pub = self.create_publisher(WeightTarget, '/leverforce/target_weight_pos', 10)
        self._srv = self.create_service(
            SetHapticProfile,
            '/leverforce/set_haptic_profile',
            self._on_set_profile,
        )
        self._timer = self.create_timer(1.0 / max(1.0, render_rate_hz), self._on_timer)

        self.get_logger().info(
            f"haptic_renderer_node started (profile='{self._renderer.profile}', "
            f"intensity={self._renderer.intensity:.2f}, rate={render_rate_hz:.1f} Hz)."
        )

    def _elapsed_s(self) -> float:
        return (self.get_clock().now() - self._start_time).nanoseconds * 1e-9

    def _on_vr_pose(self, msg: PoseStamped) -> None:
        q = msg.pose.orientation
        roll, pitch, yaw = quaternion_to_euler_xyz(q.x, q.y, q.z, q.w)
        self._latest_input = ControllerInput(
            roll_rad=roll,
            pitch_rad=pitch,
            yaw_rad=yaw,
            lateral_pos_m=msg.pose.position.y,
        )

    def _on_set_profile(
        self,
        request: SetHapticProfile.Request,
        response: SetHapticProfile.Response,
    ) -> SetHapticProfile.Response:
        intensity = request.intensity if request.intensity > 0.0 else 1.0
        ok, message = self._renderer.set_profile(
            profile=request.profile,
            intensity=intensity,
            now_s=self._elapsed_s(),
        )
        response.success = ok
        response.message = message
        if ok:
            self.get_logger().info(message)
        else:
            self.get_logger().warn(message)
        return response

    def _on_timer(self) -> None:
        now = self.get_clock().now()
        target = self._renderer.compute_target(self._latest_input, now_s=self._elapsed_s())

        msg = WeightTarget()
        msg.header.stamp = now.to_msg()
        msg.header.frame_id = 'base_link'
        msg.pitch_rad = target.pitch_rad
        msg.roll_rad = target.roll_rad
        msg.pitch_norm = rad_to_normalized(target.pitch_rad)
        msg.roll_norm = rad_to_normalized(target.roll_rad)
        msg.estimated_torque_nm = static_gravitational_torque_nm(target.pitch_rad, target.roll_rad)
        msg.profile = self._renderer.profile

        self._pub.publish(msg)


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = HapticRendererNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
