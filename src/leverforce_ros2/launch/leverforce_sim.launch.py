"""Launch LeverForce ROS 2 simulation pipeline (mock VR + renderer + mock actuator + URDF/RViz)."""

from __future__ import annotations

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    pkg_share = get_package_share_directory('leverforce_ros2')
    urdf_path = os.path.join(pkg_share, 'urdf', 'leverforce.urdf')
    rviz_path = os.path.join(pkg_share, 'rviz', 'leverforce.rviz')

    with open(urdf_path, 'r', encoding='utf-8') as urdf_file:
        robot_description = urdf_file.read()

    use_rviz_arg = DeclareLaunchArgument(
        'use_rviz',
        default_value='true',
        description='Launch RViz2 for 3D visualization of the LeverForce mechanism.',
    )
    use_gui_arg = DeclareLaunchArgument(
        'use_gui',
        default_value='true',
        description='Launch the PyQt5 Haptic Control Panel GUI.',
    )
    profile_arg = DeclareLaunchArgument(
        'profile',
        default_value='resistance',
        description='Initial haptic profile (idle, vibration_unpaved, vibration_bumpy, impact, motion, resistance, weight_distribution).',
    )

    vr_input_node = Node(
        package='leverforce_ros2',
        executable='vr_input_node',
        name='vr_input_node',
        output='screen',
        parameters=[{'mock_mode': True}],
    )

    haptic_renderer_node = Node(
        package='leverforce_ros2',
        executable='haptic_renderer_node',
        name='haptic_renderer_node',
        output='screen',
        parameters=[{'initial_profile': LaunchConfiguration('profile')}],
    )

    actuator_driver_node = Node(
        package='leverforce_ros2',
        executable='actuator_driver_node',
        name='actuator_driver_node',
        output='screen',
        parameters=[{'mock_mode': True}],
    )

    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description}],
        remappings=[('joint_states', '/leverforce/actuator_state')],
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_path],
        condition=IfCondition(LaunchConfiguration('use_rviz')),
    )

    haptic_gui_node = Node(
        package='leverforce_ros2',
        executable='haptic_gui_node',
        name='haptic_gui_node',
        output='screen',
        condition=IfCondition(LaunchConfiguration('use_gui')),
    )

    return LaunchDescription([
        use_rviz_arg,
        use_gui_arg,
        profile_arg,
        vr_input_node,
        haptic_renderer_node,
        actuator_driver_node,
        robot_state_publisher_node,
        rviz_node,
        haptic_gui_node,
    ])
