import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    rviz_config = os.path.join(
        get_package_share_directory('openflex_rtabmap'),
        'rviz',
        'livox_filtered_viewer.rviz',
    )

    return LaunchDescription([
        Node(
            package='openflex_rtabmap',
            executable='pointcloud2_livox_filter',
            name='pointcloud2_livox_filter',
            output='screen',
            parameters=[{
                'reflection_noise_filter_enabled': True,
                'livox_tag_filter_enabled': True,
                'radius_filter_enabled': True,
                'radius_filter_radius': 0.05,
                'radius_filter_min_neighbors': 2,
            }],
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='livox_filtered_viewer',
            arguments=['-d', rviz_config],
            output='screen',
        ),
    ])
