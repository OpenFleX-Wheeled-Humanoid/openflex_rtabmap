"""RTAB-Map read-only relocalization against an existing database."""

import os

from ament_index_python.packages import get_package_share_directory
from openflex_rtabmap.sensor_inventory import sensor_launch_arguments
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch_ros.actions import Node

from openflex_rtabmap.policy import default_maps_root, read_map_sensor_mode
from openflex_rtabmap.stack import (
    dds_transport_actions,
    hardware_actions, local_odometry_actions, resolve_map, rtabmap_actions, safety_actions,
    sensor_mode_overrides,
)


def setup(context):
    # A lidar map has no camera data: start no camera and localize with LiDAR
    # only (rtabmap_actions also ignores use_rgbd_localization for it).
    if read_map_sensor_mode(resolve_map(context)) == 'lidar':
        context.launch_configurations.update(sensor_mode_overrides('lidar'))
        print('[localization] map was built with sensor_mode=lidar; camera and RGB-D localization disabled')
    local_odometry = local_odometry_actions(
        context, context.launch_configurations['start_local_odometry'])
    actions = (hardware_actions() + local_odometry +
               rtabmap_actions(context, 'localization') + safety_actions())
    actions.append(Node(
        package='rviz2', executable='rviz2', name='rtabmap_rviz', output='screen',
        arguments=['-d', os.path.join(get_package_share_directory('openflex_rtabmap'), 'rviz', 'mapping.rviz')],
        condition=IfCondition(context.launch_configurations['use_rviz'])))
    return actions


def generate_launch_description():
    return LaunchDescription([
        *dds_transport_actions(),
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
            description='Start wheel/IMU/LiDAR EKF; set false when /odom_fused is supplied externally.'),
        DeclareLaunchArgument(
            'use_lidar_odometry', default_value='true',
            description='Fuse LiDAR ICP odometry into /odom_fused; false = wheel + IMU only.'),
        DeclareLaunchArgument(
            'use_rgbd_localization', default_value='false',
            description='Use RGB-D visual place recognition together with LiDAR. Requires a healthy D435 stream.'),
        DeclareLaunchArgument('use_rtabmap_viz', default_value='true'),
        DeclareLaunchArgument('use_rviz', default_value='true'),
        DeclareLaunchArgument('enable_collision_monitor', default_value='false'),
        OpaqueFunction(function=setup),
    ])
