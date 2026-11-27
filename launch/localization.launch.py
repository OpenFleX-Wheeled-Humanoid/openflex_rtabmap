"""RTAB-Map read-only relocalization against an existing database."""

import os

from ament_index_python.packages import get_package_share_directory
from openflex_rtabmap.sensor_inventory import sensor_launch_arguments
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch_ros.actions import Node

from openflex_rtabmap.policy import default_maps_root
from openflex_rtabmap.stack import hardware_actions, rtabmap_actions, safety_actions


def setup(context):
    local_odometry = [
        Node(
            package='openflex_rtabmap', executable='navigation_sensor_covariance',
            name='navigation_sensor_covariance', output='screen',
            condition=IfCondition(context.launch_configurations['start_local_odometry'])),
        Node(
            package='robot_localization', executable='ekf_node',
            name='wheel_imu_ekf', output='screen',
            parameters=[os.path.join(
                get_package_share_directory('openflex_rtabmap'),
                'config', 'localization', 'ekf_navigation.yaml')],
            remappings=[('odometry/filtered', '/odom_fused')],
            condition=IfCondition(context.launch_configurations['start_local_odometry'])),
    ]
    actions = (hardware_actions() + local_odometry +
               rtabmap_actions(context, 'localization') + safety_actions())
    actions.append(Node(
        package='rviz2', executable='rviz2', name='rtabmap_rviz', output='screen',
        arguments=['-d', os.path.join(get_package_share_directory('openflex_rtabmap'), 'rviz', 'mapping.rviz')],
        condition=IfCondition(context.launch_configurations['use_rviz'])))
    return actions


def generate_launch_description():
    return LaunchDescription([
        SetEnvironmentVariable('FASTDDS_BUILTIN_TRANSPORTS', 'UDPv4'),
        *sensor_launch_arguments(),
        DeclareLaunchArgument('maps_root', default_value=default_maps_root()),
        DeclareLaunchArgument('map_id', default_value='customer_map'),
        DeclareLaunchArgument('database_path', default_value=''),
        DeclareLaunchArgument(
            'initial_pose', default_value='',
            description='RTAB-Map initial pose: x y z roll pitch yaw. Empty uses RGBD/StartAtOrigin.'),
        DeclareLaunchArgument('start_base', default_value='true'),
        DeclareLaunchArgument('start_livox', default_value='true'),
        DeclareLaunchArgument('start_camera', default_value='false'),
        DeclareLaunchArgument(
            'reflection_noise_filter_enabled', default_value='false',
            description='Enable single-scan Livox reflection-noise filtering for localization and safety clouds.'),
        DeclareLaunchArgument(
            'livox_tag_filter_enabled', default_value='true',
            description='Reject low-confidence/reserved Livox tags before publishing mapping and safety clouds.'),
        DeclareLaunchArgument(
            'start_local_odometry', default_value='true',
            description='Start wheel/IMU EKF; set false when /odom_fused is supplied externally.'),
        DeclareLaunchArgument(
            'use_rgbd_localization', default_value='false',
            description='Use RGB-D visual place recognition together with LiDAR. Requires a healthy D435 stream.'),
        DeclareLaunchArgument('use_rtabmap_viz', default_value='true'),
        DeclareLaunchArgument('use_rviz', default_value='true'),
        DeclareLaunchArgument('enable_collision_monitor', default_value='false'),
        OpaqueFunction(function=setup),
    ])
