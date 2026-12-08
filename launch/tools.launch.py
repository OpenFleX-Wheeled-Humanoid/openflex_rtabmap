"""Official RTAB-Map database inspection and export entrypoint."""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration

from openflex_rtabmap.policy import default_maps_root, export_commands, map_paths, read_map_sensor_mode


def setup(context):
    paths = map_paths(LaunchConfiguration('maps_root').perform(context), LaunchConfiguration('map_id').perform(context))
    database = LaunchConfiguration('database_path').perform(context) or paths['database']
    paths['database'] = database
    tool = LaunchConfiguration('tool').perform(context)
    if not os.path.isfile(database):
        raise RuntimeError('RTAB-Map database does not exist: %s' % database)
    if tool == 'viewer':
        return [ExecuteProcess(cmd=['rtabmap-databaseViewer', database], output='screen')]
    if tool == 'export':
        os.makedirs(paths['export'], exist_ok=True)
        return [LogInfo(msg='Database must not be open by a mapping session during export.')] + [
            ExecuteProcess(cmd=command, output='screen')
            for command in export_commands(paths, read_map_sensor_mode(paths))
        ]
    if tool == 'reprocess':
        return [ExecuteProcess(cmd=['rtabmap-detectMoreLoopClosures', database], output='screen')]
    raise RuntimeError('tool must be viewer, export, or reprocess')


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('maps_root', default_value=default_maps_root()),
        DeclareLaunchArgument('map_id', default_value='customer_map'),
        DeclareLaunchArgument('database_path', default_value=''),
        DeclareLaunchArgument('tool', default_value='viewer'),
        OpaqueFunction(function=setup),
    ])
