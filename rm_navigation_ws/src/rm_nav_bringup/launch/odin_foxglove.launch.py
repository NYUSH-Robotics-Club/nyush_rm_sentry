"""Foxglove bridge and Odin mode supervisor; Odin itself starts from the UI."""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='',
                              description='Initial world name; leave empty to auto-select the newest saved map'),
        DeclareLaunchArgument('map_dir', default_value=str(Path.home() / '.ros' / 'odin_maps')),
        DeclareLaunchArgument('grid_resolution', default_value='0.05'),
        DeclareLaunchArgument('imu_to_base', default_value='-0.12 0 -0.40 0 0 3.141592653589793'),
        DeclareLaunchArgument('localization_mode', default_value='odin',
                              description='odin (native .bin) or icp (external .pcd + Odin odom)'),
        DeclareLaunchArgument('robot_profile', default_value='single_yaw',
                              description='single_yaw or sentry_swerve_dual_yaw'),
        DeclareLaunchArgument('bridge_address', default_value='0.0.0.0'),
        DeclareLaunchArgument('bridge_port', default_value='8765'),
        DeclareLaunchArgument('enable_chassis_output', default_value='true'),
        DeclareLaunchArgument('radar_pty', default_value='/tmp/nyush-rm-sentry-radar'),
        DeclareLaunchArgument('localization_scan_enabled', default_value='true'),
        DeclareLaunchArgument('localization_scan_rate_deg_s', default_value='60.0'),
        DeclareLaunchArgument('localization_scan_max_duration_sec', default_value='0.0'),
        DeclareLaunchArgument('send_rgb', default_value='true',
                              description='Publish Odin1 RGB/JPEG streams (set false to reduce SDK queue load)'),
        DeclareLaunchArgument('record_nav_bag', default_value='false'),
        DeclareLaunchArgument('nav_bag_dir', default_value=str(Path.home() / '.ros' / 'nav_bags')),
        Node(
            package='rm_nav_bringup', executable='odin_foxglove_control.py',
            name='odin_foxglove_control', output='screen', parameters=[{
                'world': LaunchConfiguration('world'),
                'map_dir': LaunchConfiguration('map_dir'),
                'grid_resolution': LaunchConfiguration('grid_resolution'),
                'imu_to_base': LaunchConfiguration('imu_to_base'),
                'localization_mode': LaunchConfiguration('localization_mode'),
                'robot_profile': LaunchConfiguration('robot_profile'),
                'enable_chassis_output': ParameterValue(
                    LaunchConfiguration('enable_chassis_output'), value_type=bool),
                'radar_pty': LaunchConfiguration('radar_pty'),
                'localization_scan_enabled': ParameterValue(
                    LaunchConfiguration('localization_scan_enabled'), value_type=bool),
                'localization_scan_rate_deg_s': ParameterValue(
                    LaunchConfiguration('localization_scan_rate_deg_s'), value_type=float),
                'localization_scan_max_duration_sec': ParameterValue(
                    LaunchConfiguration('localization_scan_max_duration_sec'), value_type=float),
                'send_rgb': ParameterValue(
                    LaunchConfiguration('send_rgb'), value_type=bool),
                'record_nav_bag': ParameterValue(
                    LaunchConfiguration('record_nav_bag'), value_type=bool),
                'nav_bag_dir': LaunchConfiguration('nav_bag_dir'),
            }],
        ),
        Node(
            package='rm_nav_bringup', executable='odin_camera_preview.py',
            name='odin_camera_preview', output='screen',
        ),
        Node(
            package='foxglove_bridge', executable='foxglove_bridge',
            name='foxglove_bridge', output='screen', parameters=[{
                'address': LaunchConfiguration('bridge_address'),
                'port': ParameterValue(LaunchConfiguration('bridge_port'), value_type=int),
                'capabilities': ['clientPublish', 'connectionGraph'],
                'client_topic_whitelist': ['^/odin_dashboard/command$', '^/goal_pose$', '^/initialpose$'],
                'topic_whitelist': [
                    '^/odin_dashboard/.*$', '^/map$', '^/tf(_static)?$',
                    '^/(local|global)_costmap/.*$', '^/odin1/(odometry|cloud_raw|cloud_slam|path)$',
                    '^/odin1/image/compressed$',
                    '^/(plan|local_plan)$',
                ],
            }],
        ),
    ])
