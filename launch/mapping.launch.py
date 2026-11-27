"""Live RTAB-Map mapping with the official database and visualization tools."""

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
    actions = hardware_actions() + rtabmap_actions(context, 'mapping') + safety_actions()
    actions.append(Node(
        package='rviz2', executable='rviz2', name='rtabmap_rviz', output='screen',
        arguments=['-d', os.path.join(get_package_share_directory('openflex_rtabmap'), 'rviz', 'mapping.rviz')],
        condition=IfCondition(context.launch_configurations['use_rviz'])))
    return actions


def generate_launch_description():
    return LaunchDescription([
        # Avoid stale Fast DDS shared-memory port locks preventing lifecycle
        # service responses during startup on the target computer.
        SetEnvironmentVariable('FASTDDS_BUILTIN_TRANSPORTS', 'UDPv4'),
        *sensor_launch_arguments(),
        DeclareLaunchArgument('maps_root', default_value=default_maps_root()),
        DeclareLaunchArgument('map_id', default_value='customer_map'),
        DeclareLaunchArgument('database_path', default_value=''),
        DeclareLaunchArgument('start_base', default_value='true'),
        DeclareLaunchArgument('start_livox', default_value='true'),
        DeclareLaunchArgument('start_camera', default_value='true'),
        DeclareLaunchArgument(
            'reflection_noise_filter_enabled', default_value='false',
            description='Enable single-scan Livox reflection-noise filtering for mapping and safety clouds.'),
        DeclareLaunchArgument(
            'livox_tag_filter_enabled', default_value='true',
            description='Reject low-confidence/reserved Livox tags before publishing mapping and safety clouds.'),
        DeclareLaunchArgument('use_amcl_localization', default_value='false'),
        DeclareLaunchArgument('use_rtabmap_viz', default_value='true'),
        DeclareLaunchArgument('use_rviz', default_value='true'),
        # 碰撞监测器参数：建图时默认禁用（false），导航时应设为 true
        DeclareLaunchArgument(
            'enable_collision_monitor',
            default_value='false',
            description='启用碰撞监测器（建图建议false，导航必须true）'
        ),
        OpaqueFunction(function=setup),
    ])
