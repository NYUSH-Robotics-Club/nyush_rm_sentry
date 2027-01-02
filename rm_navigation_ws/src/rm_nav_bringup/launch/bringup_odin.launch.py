"""Odin1 mapping, relocalization, and Nav2 bringup for the real sentry."""

import datetime
import os
import re
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


NAV_BAG_TOPICS = [
    '/tf',
    '/tf_static',
    '/map',
    '/initialpose',
    '/odin1/odometry',
    '/odin1/nav2_odometry',
    '/odin1/path',
    '/plan',
    '/local_plan',
    '/optimal_trajectory',
    '/goal_pose',
    '/navigate_to_pose/_action/feedback',
    '/navigate_to_pose/_action/status',
    '/cmd_vel_nav',
    '/cmd_vel',
    '/cmd_vel_chassis',
    '/sentry/minor_yaw_rad',
    '/local_costmap/costmap',
    '/local_costmap/costmap_updates',
    '/local_costmap/published_footprint',
    '/global_costmap/costmap',
    '/global_costmap/costmap_updates',
    '/odin_dashboard/status',
    '/odin_dashboard/pose',
    '/odin_dashboard/chassis_link',
    '/rosout',
]


def _value(context, name):
    return LaunchConfiguration(name).perform(context).strip()


def _bringup(context, *unused_args, **unused_kwargs):
    mode = _value(context, 'mode')
    if mode not in ('mapping', 'relocalization', 'nav'):
        raise RuntimeError('mode must be mapping, relocalization, or nav')

    loc_mode = _value(context, 'localization_mode')
    if loc_mode not in ('odin', 'icp'):
        raise RuntimeError('localization_mode must be odin or icp')

    robot_profile = _value(context, 'robot_profile')
    if robot_profile not in ('single_yaw', 'sentry_swerve_dual_yaw'):
        raise RuntimeError('robot_profile must be single_yaw or sentry_swerve_dual_yaw')
    is_dual_yaw = (robot_profile == 'sentry_swerve_dual_yaw')

    world = _value(context, 'world')
    if not re.fullmatch(r'[A-Za-z0-9_-]+', world):
        raise RuntimeError('world must contain only letters, digits, _ or -')

    world_dir = Path(_value(context, 'map_dir')).expanduser().resolve() / world
    odin_map = Path(_value(context, 'odin_map')).expanduser().resolve() if _value(context, 'odin_map') else world_dir / f'{world}.bin'
    pcd_map = Path(_value(context, 'pcd_map')).expanduser().resolve() if _value(context, 'pcd_map') else world_dir / f'{world}.pcd'
    nav_map = Path(_value(context, 'nav_map')).expanduser().resolve() if _value(context, 'nav_map') else world_dir / f'{world}.yaml'

    if mode != 'mapping' and loc_mode == 'odin' and not odin_map.is_file():
        raise RuntimeError(f'Odin relocalization map is missing: {odin_map}')
    if mode != 'mapping' and loc_mode == 'icp' and not pcd_map.is_file():
        raise RuntimeError(f'ICP PCD map is missing: {pcd_map}')
    if mode == 'nav' and not nav_map.is_file():
        raise RuntimeError(f'Nav2 occupancy map is missing: {nav_map}')
    if mode == 'nav':
        grid = yaml.safe_load(nav_map.read_text(encoding='utf-8'))
        if not grid or not (nav_map.parent / grid.get('image', '')).is_file():
            raise RuntimeError(f'Nav2 map image is missing for {nav_map}')

    world_dir.mkdir(parents=True, exist_ok=True)
    driver_share = Path(get_package_share_directory('odin_ros_driver'))
    driver_config = yaml.safe_load((driver_share / 'config' / 'control_command.yaml').read_text(encoding='utf-8'))
    keys = driver_config['register_keys']
    # TF authority rule: only ONE module may publish map -> odom at a time.
    # - mapping / icp localization: Odin runs custom_map_mode=1 (odom -> imu only; NO map -> odom).
    # - odin relocalization: Odin runs custom_map_mode=2 (sole publisher of map -> odom).
    use_odin_reloc = (mode != 'mapping' and loc_mode == 'odin')
    keys['custom_map_mode'] = 2 if use_odin_reloc else 1
    keys['recorddata'] = 0
    keys['relocalization_map_abs_path'] = str(odin_map) if use_odin_reloc else ''
    keys['mapping_result_dest_dir'] = str(world_dir)
    keys['mapping_result_file_name'] = f'{world}.bin'
    keys['sendodom'] = 1
    keys['senddtof'] = 1
    # Per-map opt-in for the two Odin1 Dashboard previews in native navigation.
    # Removing the marker restores the supervisor's low-bandwidth defaults.
    dashboard_streams = (
        mode == 'nav' and loc_mode == 'odin'
        and (world_dir / 'odin_nav_dashboard_streams.enabled').is_file()
    )
    keys['sendcloudslam'] = int(mode == 'mapping' or dashboard_streams)
    # The dashboard uses the device's JPEG stream. The current driver gates
    # both raw and compressed image publication behind sendrgb.
    # An explicit dashboard opt-in takes precedence over send_rgb:=false.
    send_rgb = dashboard_streams or (_value(context, 'send_rgb').lower() == 'true')
    keys['sendrgb'] = 1 if send_rgb else 0
    keys['sendrgbcompressed'] = 1 if send_rgb else 0
    keys['sendcloudrender'] = 0
    # Nav2 and tf2 need timestamps on the host ROS clock axis.
    keys['use_host_ros_time'] = 2
    keys['tf_extra_publish_rate'] = 100
    config_path = world_dir / f'odin_{mode}_{loc_mode}_control.yaml'
    temporary_path = config_path.with_suffix('.yaml.tmp')
    temporary_path.write_text(yaml.safe_dump(driver_config, allow_unicode=True, sort_keys=False), encoding='utf-8')
    os.replace(temporary_path, config_path)

    mount = _value(context, 'imu_to_base').split()
    if len(mount) != 6:
        raise RuntimeError('imu_to_base must be "x y z roll pitch yaw" (measured in meters/radians)')
    try:
        [float(v) for v in mount]
    except ValueError as exc:
        raise RuntimeError('imu_to_base values must be numbers') from exc

    actions = [
        LogInfo(msg=f'[Odin1] mode={mode}; localization={loc_mode}; device_map={odin_map}; pcd_map={pcd_map}; nav_map={nav_map}'),
        Node(
            package='odin_ros_driver', executable='host_sdk_sample', name='host_sdk_sample',
            output='screen', parameters=[{'config_file': str(config_path)}],
        ),
        # Static imu -> base_link transform (published in all modes so TF chain odom -> imu -> base_link is complete).
        Node(
            package='tf2_ros', executable='static_transform_publisher',
            arguments=[
                '--x', mount[0], '--y', mount[1], '--z', mount[2],
                '--roll', mount[3], '--pitch', mount[4], '--yaw', mount[5],
                '--frame-id', 'imu', '--child-frame-id', 'base_link',
            ],
        ),
    ]

    if mode == 'mapping':
        actions.append(LogInfo(msg=(
            'Drive the whole robot through the area to collect the map. When finished, run: '
            'ros2 run rm_nav_bringup finish_odin_mapping.py --map-dir '
            f'{world_dir} --world {world} '
            f'--grid-resolution {_value(context, "grid_resolution")}'
        )))
        return actions

    if loc_mode == 'icp':
        icp_init = _value(context, 'icp_initial_pose').split()
        if len(icp_init) != 6:
            raise RuntimeError('icp_initial_pose must be 6 numbers: "x y z roll pitch yaw"')
        icp_init_floats = [float(v) for v in icp_init]
        icp_share = Path(get_package_share_directory('icp_registration'))
        actions.append(Node(
            package='icp_registration', executable='icp_registration_node',
            name='icp_registration', output='screen',
            parameters=[
                str(icp_share / 'config' / 'icp_odin.yaml'),
                {
                    'pcd_path': str(pcd_map),
                    'initial_pose': icp_init_floats,
                },
            ],
        ))

    localization_check = Node(
        package='rm_nav_bringup', executable='wait_odin_localization.py',
        name='wait_odin_localization', output='screen',
        parameters=[{
            'timeout_sec': float(_value(context, 'localization_timeout')),
            'scan_enabled': (_value(context, 'localization_scan_enabled').lower() == 'true') and (loc_mode == 'odin'),
            'scan_rate_deg_s': float(_value(context, 'localization_scan_rate_deg_s')),
            'scan_max_duration_sec': float(_value(context, 'localization_scan_max_duration_sec')),
            'radar_pty': _value(context, 'radar_pty'),
        }],
    )
    actions.append(localization_check)

    if mode == 'relocalization':
        msg = ('Move the whole robot through the mapped scene; Odin reports success via map/odom TF.'
               if loc_mode == 'odin' else
               'ICP + Odin active; publish /initialpose if needed. ICP is the sole publisher of map/odom TF.')
        actions.append(LogInfo(msg=msg))
        return actions

    navigation_dir = Path(get_package_share_directory('rm_navigation')) / 'launch'
    bringup_share = Path(get_package_share_directory('rm_nav_bringup'))
    nav_params_file = 'nav2_params_odin_dual_yaw.yaml' if is_dual_yaw else 'nav2_params_odin.yaml'
    nav_params = str(bringup_share / 'config' / 'reality' / nav_params_file)
    map_ready_check = Node(
        package='rm_nav_bringup', executable='wait_odin_map.py',
        name='wait_odin_map', output='screen',
        parameters=[{'timeout_sec': float(_value(context, 'map_timeout'))}],
    )
    start_map = [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(navigation_dir / 'map_server_launch.py')),
            launch_arguments={
                'map': str(nav_map), 'params_file': nav_params,
                'use_sim_time': 'false', 'use_composition': 'False',
            }.items(),
        ),
        map_ready_check,
    ]
    start_nav = [
        Node(
            package='rm_nav_bringup', executable='odin_nav_odometry.py',
            name='odin_nav_odometry', output='screen',
            parameters=[{'imu_to_base': [float(value) for value in mount]}],
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(navigation_dir / 'bringup_rm_navigation.py')),
            launch_arguments={
                'map': str(nav_map), 'params_file': nav_params,
                'use_sim_time': 'false', 'use_composition': 'False',
                'nav_rviz': _value(context, 'nav_rviz'),
            }.items(),
        ),
        Node(
            package='fake_vel_transform', executable='fake_vel_transform_node',
            output='screen', parameters=[{'forward_nav_wz': not is_dual_yaw}],
        ),
        Node(
            package='rm_nav_bringup', executable='odin_chassis_sender.py',
            name='odin_chassis_sender', output='screen',
            condition=IfCondition(LaunchConfiguration('enable_chassis_output')),
            parameters=[{
                'radar_pty': LaunchConfiguration('radar_pty'),
                'max_translation_mps': ParameterValue(
                    LaunchConfiguration('chassis_max_translation_mps'), value_type=float),
                'max_rotation_radps': ParameterValue(
                    LaunchConfiguration('chassis_max_rotation_radps'), value_type=float),
                'drive_frame': LaunchConfiguration('chassis_drive_frame'),
                'yaw_mode': LaunchConfiguration('chassis_yaw_mode'),
                'heading_control_mode': 'turret' if is_dual_yaw else 'nav2',
            }],
        ),
    ]

    record_nav_bag = (_value(context, 'record_nav_bag').lower() == 'true')
    if record_nav_bag:
        bag_root = Path(_value(context, 'nav_bag_dir')).expanduser().resolve()
        bag_root.mkdir(parents=True, exist_ok=True)
        stamp = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
        bag_path = bag_root / f'{world}_{stamp}'
        if bag_path.exists():
            bag_path = bag_root / f'{world}_{stamp}_{os.getpid()}'
        start_nav.extend([
            LogInfo(msg=(
                f'[Odin1] Auto-recording nav diagnostics bag to {bag_path} '
                f'(profile={robot_profile}, loc={loc_mode}, params={nav_params_file})'
            )),
            ExecuteProcess(
                cmd=[
                    'ros2', 'bag', 'record',
                    '--include-hidden-topics',
                    '--max-bag-size', '536870912',
                    '--compression-mode', 'message',
                    '--compression-format', 'zstd',
                    '-o', str(bag_path),
                    *NAV_BAG_TOPICS,
                ],
                output='screen',
            ),
        ])

    def _after_map(event, unused_context):
        if event.returncode == 0:
            return [LogInfo(msg='[Odin1] /map ready; starting Nav2 navigation nodes')] + start_nav
        return [LogInfo(msg='[Odin1] /map unavailable; navigation nodes were not started')]

    actions.append(RegisterEventHandler(OnProcessExit(
        target_action=map_ready_check, on_exit=_after_map,
    )))

    def _after_localization(event, unused_context):
        if event.returncode == 0:
            return [LogInfo(msg='[Odin1] localization ready; starting Nav2 map server')] + start_map
        return [LogInfo(msg='[Odin1] localization failed or timed out; Nav2 was not started')]

    actions.append(RegisterEventHandler(OnProcessExit(
        target_action=localization_check, on_exit=_after_localization,
    )))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode', description='mapping, relocalization, or nav'),
        DeclareLaunchArgument('localization_mode', default_value='odin',
                              description='odin (native .bin relocalization) or icp (external .pcd ICP + Odin odom)'),
        DeclareLaunchArgument('robot_profile', default_value='single_yaw',
                              description='single_yaw (Nav2 wz) or sentry_swerve_dual_yaw (decoupled minor-yaw turret heading)'),
        DeclareLaunchArgument('world', default_value='RMUL2026'),
        DeclareLaunchArgument('map_dir', default_value=str(Path.home() / '.ros' / 'odin_maps')),
        DeclareLaunchArgument('odin_map', default_value='', description='Optional Odin .bin map override'),
        DeclareLaunchArgument('pcd_map', default_value='', description='Optional external .pcd map override for ICP mode'),
        DeclareLaunchArgument('icp_initial_pose', default_value='0 0 0 0 0 0',
                              description='Initial pose for ICP localization: "x y z roll pitch yaw"'),
        DeclareLaunchArgument('nav_map', default_value='', description='Optional Nav2 .yaml map override'),
        # Odin1 mounted 0.12 m behind base_link center, 0.40 m high, facing straight backward (yaw=pi).
        DeclareLaunchArgument('imu_to_base', default_value='-0.12 0 -0.40 0 0 3.141592653589793',
                              description='imu -> base_link transform (x y z roll pitch yaw)'),
        DeclareLaunchArgument('grid_resolution', default_value='0.05'),
        DeclareLaunchArgument('sensor_height', default_value='0.40',
                              description='Legacy argument; PCD grid estimates floor height after saving'),
        DeclareLaunchArgument('localization_timeout', default_value='0.0', description='0 waits indefinitely'),
        DeclareLaunchArgument('localization_scan_enabled', default_value='true'),
        DeclareLaunchArgument('localization_scan_rate_deg_s', default_value='60.0'),
        DeclareLaunchArgument('localization_scan_max_duration_sec', default_value='0.0',
                              description='0 rotates until localization succeeds'),
        DeclareLaunchArgument('map_timeout', default_value='45.0',
                              description='Seconds to wait for the active Nav2 map server'),
        DeclareLaunchArgument('nav_rviz', default_value='false'),
        DeclareLaunchArgument('enable_chassis_output', default_value='true',
                              description='Connect Nav2 commands to the C-board bridge in nav mode'),
        DeclareLaunchArgument('radar_pty', default_value='/tmp/nyush-rm-sentry-radar'),
        # Conservative velocity normalization ceiling for sentry_swerve (verify final drive gear ratio on robot).
        DeclareLaunchArgument('chassis_max_translation_mps', default_value='1.50'),
        DeclareLaunchArgument('chassis_max_rotation_radps', default_value='2.0943951024'),
        DeclareLaunchArgument('chassis_drive_frame', default_value='gimbal',
                              description='gimbal (C-board rotates gimbal-forward to chassis) or chassis (direct FLU)'),
        DeclareLaunchArgument('chassis_yaw_mode', default_value='gimbal',
                              description='gimbal (route Nav2 wz to gimbal yaw) or chassis (route Nav2 wz to swerve chassis wz)'),
        DeclareLaunchArgument('send_rgb', default_value='true',
                              description='Publish Odin1 RGB/JPEG streams (set false to reduce SDK queue load)'),
        DeclareLaunchArgument('record_nav_bag', default_value='false',
                              description='Automatically record Nav2 diagnostic topics in nav mode (opt-in to save CPU/disk)'),
        DeclareLaunchArgument('nav_bag_dir', default_value=str(Path.home() / '.ros' / 'nav_bags'),
                              description='Directory where automatic navigation diagnostic bags are saved'),
        OpaqueFunction(function=_bringup),
    ])
