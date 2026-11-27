"""Hardware launcher reusing OpenFlex drivers without changing their packages."""

import os
import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, OpaqueFunction, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from nav2_common.launch import RewrittenYaml
from openflex_rtabmap.sensor_inventory import (
    resolve_hardware_inventory, realsense_serial_param, require_camera_connected,
    sensor_launch_arguments, write_livox_driver_config,
)


def _truthy(context, name):
    return LaunchConfiguration(name).perform(context).strip().lower() in {'1', 'true', 'yes', 'on'}


def sensor_actions(context, rtabmap_share):
    start_camera = _truthy(context, 'start_camera')
    start_livox = _truthy(context, 'start_livox')
    if not start_camera and not start_livox:
        return []

    if context.launch_configurations.get('sensor_inventory'):
        raise RuntimeError('sensor_inventory is no longer supported; configure ~/.openflex instead')
    inventory = resolve_hardware_inventory(
        LaunchConfiguration('camera_config').perform(context),
        LaunchConfiguration('lidar_config').perform(context),
        start_camera=start_camera, start_livox=start_livox)
    actions = []
    if start_livox:
        lidar = inventory['mid360']
        driver_config = write_livox_driver_config(inventory)
        print('[openflex_rtabmap] MID-360 SN %s mapped to IP %s' % (
            lidar['serial_no'] or '(not provided; selected by IP)', lidar['ip']))
        actions.append(Node(
            package='livox_ros_driver2', executable='livox_ros_driver2_node',
            name='livox_lidar_publisher', output='screen',
            parameters=[{
                'xfer_format': 1, 'multi_topic': 0, 'data_src': 0,
                'publish_freq': ParameterValue(
                    LaunchConfiguration('livox_publish_freq'), value_type=float),
                'output_data_type': 0, 'frame_id': 'mid360_link',
                'user_config_path': driver_config,
                'no_return_ray_length': 8.2,
            }]))

    if start_camera:
        camera_serial = inventory['chassis_camera']['serial_no']
        if _truthy(context, 'check_camera_connected'):
            require_camera_connected(camera_serial)
        actions.append(Node(
            package='realsense2_camera', executable='realsense2_camera_node',
            name='d435', namespace='camera', output='screen',
            respawn=True, respawn_delay=3.0,
            parameters=[{
                'serial_no': realsense_serial_param(camera_serial),
                'camera_name': 'd435', 'base_frame_id': 'd435_link', 'publish_tf': False,
                'rgb_camera.color_profile': '640x480x15',
                'depth_module.depth_profile': '640x480x15',
                'rgb_camera.frames_queue_size': 2,
                'depth_module.frames_queue_size': 2,
                'align_depth.frames_queue_size': 2,
                'pointcloud.enable': False,
                'enable_infra1': False, 'enable_infra2': False,
                'enable_sync': True, 'align_depth.enable': True,
                'global_time_enabled': True, 'initial_reset': False,
            }]))
    return actions


def generate_launch_description():
    description_share = get_package_share_directory('swerve_description')
    bringup_share = get_package_share_directory('swerve_bringup')
    rtabmap_share = get_package_share_directory('openflex_rtabmap')
    with open(os.path.join(description_share, 'config', 'chassis_version_6.0.yaml')) as stream:
        chassis = yaml.safe_load(stream)['chassis']
    half_wheelbase = str(chassis['wheelbase'] / 2.0)
    half_track = str(chassis['track_width'] / 2.0)
    chassis_robot_description = ParameterValue(Command([
        'xacro ', os.path.join(description_share, 'urdf', 'swerve.urdf.xacro'),
        ' steering_can_interface:=', LaunchConfiguration('steering_can_interface'),
        ' driving_can_interface:=', LaunchConfiguration('driving_can_interface'),
    ]), value_type=str)
    robot_description = ParameterValue(Command([
        'xacro ', os.path.join(description_share, 'urdf', 'swerve.urdf.xacro'),
        ' steering_can_interface:=', LaunchConfiguration('steering_can_interface'),
        ' driving_can_interface:=', LaunchConfiguration('driving_can_interface'),
    ]), value_type=str)
    controller_params = RewrittenYaml(
        source_file=os.path.join(bringup_share, 'config', 'controllers_navigation.yaml'),
        param_rewrites={
            'cmd_vel_topic': '/rtabmap/cmd_vel_final', 'wheel_radius': str(chassis['wheel_radius']),
            'fl_pos_x': half_wheelbase, 'fl_pos_y': half_track,
            'fr_pos_x': half_wheelbase, 'fr_pos_y': '-' + half_track,
            'bl_pos_x': '-' + half_wheelbase, 'bl_pos_y': half_track,
            'br_pos_x': '-' + half_wheelbase, 'br_pos_y': '-' + half_track,
            'enable_odom_tf': 'false',
        }, convert_types=True)
    controller_manager = Node(
        package='controller_manager', executable='ros2_control_node', output='screen',
        parameters=[{'robot_description': chassis_robot_description}, controller_params])
    joint_spawner = Node(
        package='controller_manager', executable='spawner', output='screen',
        arguments=['joint_state_broadcaster', '--controller-manager', '/controller_manager',
                   '--controller-manager-timeout', '30', '--service-call-timeout', '60.0'])
    drive_spawner = Node(
        package='controller_manager', executable='spawner', output='screen',
        arguments=['swerve_drive_controller', '--controller-manager', '/controller_manager',
                   '--controller-manager-timeout', '30', '--service-call-timeout', '60.0'])
    robot_state_publisher = Node(
        package='robot_state_publisher', executable='robot_state_publisher', output='screen',
        parameters=[{'robot_description': robot_description}])
    base_group = GroupAction(condition=IfCondition(LaunchConfiguration('start_base')), actions=[
        controller_manager, joint_spawner,
        RegisterEventHandler(OnProcessExit(target_action=joint_spawner, on_exit=[drive_spawner])),
    ])
    imu_time_relay = Node(
        package='openflex_rtabmap', executable='imu_time_relay', name='livox_imu_time_relay', output='screen',
        condition=IfCondition(LaunchConfiguration('start_livox')),
        parameters=[{'input_topic': '/livox/imu', 'output_topic': '/rtabmap/imu_raw_aligned', 'stamp_at_reception': True}])
    imu_filter = Node(
        package='imu_filter_madgwick', executable='imu_filter_madgwick_node', name='livox_imu_filter', output='screen',
        condition=IfCondition(LaunchConfiguration('start_livox')),
        parameters=[{'use_mag': False, 'publish_tf': False, 'world_frame': 'enu', 'gain': 0.05}],
        remappings=[('imu/data_raw', '/rtabmap/imu_raw_aligned'), ('imu/data', '/rtabmap/imu_filtered')])
    return LaunchDescription([
        DeclareLaunchArgument('start_base', default_value='true'),
        DeclareLaunchArgument('start_livox', default_value='true'),
        DeclareLaunchArgument('start_camera', default_value='true'),
        *sensor_launch_arguments(),
        DeclareLaunchArgument('livox_publish_freq', default_value='8.0'),
        DeclareLaunchArgument('steering_can_interface', default_value='can5'),
        DeclareLaunchArgument('driving_can_interface', default_value='can4'),
        robot_state_publisher, base_group, imu_time_relay, imu_filter,
        OpaqueFunction(function=sensor_actions, args=[rtabmap_share]),
    ])
