"""RTAB-Map localization plus gated Nav2 A*/MPPI Omni navigation."""

import os

from ament_index_python.packages import get_package_share_directory
from openflex_rtabmap.sensor_inventory import sensor_launch_arguments
from launch import LaunchDescription
from launch.conditions import IfCondition
from launch.actions import (
    DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler,
    Shutdown,
)
from launch.event_handlers import OnProcessExit
from launch_ros.actions import Node

from openflex_rtabmap.map_annotations import driving_map_yaml
from openflex_rtabmap.map_holes import navigation_map_yaml
from openflex_rtabmap.policy import default_maps_root, navigation_sensor_mode, read_map_sensor_mode
from openflex_rtabmap.stack import (
    dds_transport_actions,
    hardware_actions, local_odometry_actions, resolve_map, rtabmap_actions, safety_actions,
    initial_alignment_parameters, motion_mode_parameter_files, omni_fallback_parameters,
    sensor_mode_overrides,
    swerve_critic_parameters,
)


def setup(context):
    paths = resolve_map(context)
    arguments = context.launch_configurations
    # sensor_mode:=lidar runs without the camera; applied before any action
    # reads start_camera / use_rgbd_localization.
    sensor_mode = arguments['sensor_mode'].strip().lower()
    try:
        sensor_mode, note = navigation_sensor_mode(sensor_mode, read_map_sensor_mode(paths))
    except ValueError as exc:
        raise RuntimeError(str(exc)) from None
    if note:
        print('[navigation] WARNING: %s' % note)
    arguments['sensor_mode'] = sensor_mode
    arguments.update(sensor_mode_overrides(sensor_mode))
    print('[navigation] sensor_mode=%s start_camera=%s use_rgbd_localization=%s' % (
        sensor_mode, arguments['start_camera'], arguments['use_rgbd_localization']))
    map_yaml = arguments['map_yaml'] or paths['yaml']
    driving_map = arguments['map_yaml'] or driving_map_yaml(
        arguments['maps_root'], arguments['map_id'])
    if not os.path.isfile(map_yaml):
        raise RuntimeError('Nav2 map YAML does not exist: %s. Run tools.launch.py tool:=export after mapping.' % map_yaml)
    motion_mode = context.launch_configurations['motion_mode'].strip().lower()
    package_share = get_package_share_directory('openflex_rtabmap')
    nav2_params = os.path.join(package_share, 'config', 'navigation', 'nav2_mppi.yaml')
    motion_files = motion_mode_parameter_files(motion_mode, package_share)
    # Refresh candidates at 3 Hz. Keep a valid accepted route; commit only for
    # a changed goal, missing route, or confirmed invalidity.
    nav_to_pose_tree = os.path.join(
        package_share, 'config', 'navigation', 'navigate_to_pose_replan_on_invalid.xml')
    nav_through_poses_tree = os.path.join(
        package_share, 'config', 'navigation', 'navigate_through_poses.xml')
    use_amcl = IfCondition(context.launch_configurations['use_amcl_localization'])
    no_amcl = IfCondition('false' if context.launch_configurations['use_amcl_localization'].lower() == 'true' else 'true')
    # Navigation rejects unknown cells; isolated unobserved cells on open floor
    # are filled in a copy for map_server. The saved map is not modified.
    served_map_yaml, filled_cells = navigation_map_yaml(driving_map)
    if filled_cells:
        print('[navigation] filled %d isolated unknown map cells: %s' % (
            filled_cells, served_map_yaml))
    # 启动 map_server 节点
    map_server_node = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        output='screen',
        parameters=[{
            'use_sim_time': False,
            'yaml_filename': served_map_yaml
        }]
    )

    # 启动 map_server 的 lifecycle_manager
    map_lifecycle_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_localization',
        output='screen',
        condition=no_amcl,
        parameters=[{
            'use_sim_time': False,
            'autostart': True,
            'node_names': ['map_server']
        }]
    )

    amcl_node = Node(
        package='nav2_amcl', executable='amcl', name='amcl', output='screen',
        condition=use_amcl,
        parameters=[{
            'use_sim_time': False,
            'min_particles': 500, 'max_particles': 3000,
            # The global scan initializer supplies the first pose.  Once
            # initialized, require a small real motion before AMCL updates and
            # resamples; processing every stationary scan turns laser noise
            # into visible map->odom jitter.
            'update_min_d': 0.02, 'update_min_a': 0.02,
            'resample_interval': 2, 'transform_tolerance': 0.5,
            'tf_broadcast': True,
            'base_frame_id': 'base_link', 'odom_frame_id': 'odom',
            'global_frame_id': 'map', 'scan_topic': '/rtabmap/scan',
            # The chassis can translate laterally.  The differential-drive
            # default would make AMCL's particle prediction disagree with
            # the odometry whenever Nav2 uses vy.
            'robot_model_type': 'nav2_amcl::OmniMotionModel',
            'laser_model_type': 'likelihood_field',
            'laser_min_range': 0.20, 'laser_max_range': 12.0,
            'laser_likelihood_max_dist': 2.0,
            'set_initial_pose': False,
            'first_map_only': True,
        }],
    )
    amcl_lifecycle_manager = Node(
        package='nav2_lifecycle_manager', executable='lifecycle_manager',
        name='amcl_lifecycle_manager', output='screen', condition=use_amcl,
        parameters=[{
            'use_sim_time': False, 'autostart': True,
            'node_names': ['map_server', 'amcl'],
        }],
    )
    # Do not include nav2_bringup/navigation_launch.py here: it starts its own
    # velocity_smoother. OpenFlex has one safety smoother after command
    # arbitration, so the Nav2 servers are launched explicitly and publish
    # navigation commands directly to the arbiter.
    nav2_nodes = [
        Node(
            package='nav2_controller', executable='controller_server',
            name='controller_server', output='screen',
            parameters=[nav2_params, *motion_files,
                        initial_alignment_parameters(
                            context.launch_configurations['strict_path_heading'].lower() == 'true'),
                        omni_fallback_parameters(nav2_params), swerve_critic_parameters()],
            remappings=[('cmd_vel', '/rtabmap/cmd_vel_nav_mppi')],
        ),
        Node(
            package='nav2_smoother', executable='smoother_server',
            name='smoother_server', output='screen', parameters=[nav2_params],
        ),
        Node(
            package='nav2_planner', executable='planner_server',
            name='planner_server', output='screen',
            parameters=[nav2_params, *motion_files],
        ),
        Node(
            package='nav2_behaviors', executable='behavior_server',
            name='behavior_server', output='screen', parameters=[nav2_params],
            remappings=[('cmd_vel', '/rtabmap/cmd_vel_nav_mppi')],
        ),
        Node(
            package='nav2_bt_navigator', executable='bt_navigator',
            name='bt_navigator', output='screen', parameters=[nav2_params, {
                'default_nav_to_pose_bt_xml': nav_to_pose_tree,
                'default_nav_through_poses_bt_xml': nav_through_poses_tree,
            }],
        ),
        Node(
            package='nav2_waypoint_follower', executable='waypoint_follower',
            name='waypoint_follower', output='screen', parameters=[nav2_params],
        ),
        Node(
            package='nav2_lifecycle_manager', executable='lifecycle_manager',
            name='lifecycle_manager_navigation', output='screen',
            parameters=[{
                'use_sim_time': False,
                # Keep Nav2 action servers available across transient
                # localization gaps. The command arbiter gates cmd_vel, so
                # pausing this manager is neither needed for safety nor safe
                # for replacing an active RViz goal.
                'autostart': True,
                'node_names': [
                    'controller_server', 'smoother_server', 'planner_server',
                    'behavior_server', 'bt_navigator', 'waypoint_follower',
                ],
            }],
        ),
    ]
    rviz = Node(
        package='rviz2', executable='rviz2', name='rtabmap_rviz', output='screen',
        arguments=['-d', os.path.join(package_share, 'rviz', 'navigation.rviz')],
        condition=IfCondition(arguments['use_rviz']))
    rviz_shutdown = RegisterEventHandler(
        OnProcessExit(target_action=rviz, on_exit=[Shutdown(reason='RViz closed')]),
        condition=IfCondition(arguments.get('exit_with_rviz', 'false')))
    return (hardware_actions(
                livox_publish_freq=context.launch_configurations['livox_publish_freq']) +
            local_odometry_actions(context) +
            rtabmap_actions(context, 'localization') +
            safety_actions(
                enable_static_costmap_guard=True,
                enable_navigation_obstacle_pipeline=True) + [
        map_server_node,
        map_lifecycle_manager,
        amcl_node,
        amcl_lifecycle_manager,
        Node(
            package='openflex_rtabmap', executable='nav_lifecycle_gate', output='screen'),
        Node(
            package='openflex_rtabmap', executable='global_scan_localizer',
            # This is an AMCL initializer only. Its 2-D scan-to-grid score is
            # not RTAB-Map's visual+ICP registration confidence, so publishing
            # its pose into the default RTAB-Map path can bias RTAB-Map toward
            # a geometrically plausible but wrong region of a repetitive map.
            # In the default mode RTAB-Map owns the complete localization
            # process and receives no external /initialpose at startup.
            name='global_scan_localizer', output='screen',
            condition=use_amcl,
            parameters=[{'map_yaml': map_yaml, 'scan_topic': '/rtabmap/scan'}],
        ),
        *nav2_nodes,
        rviz_shutdown,
        rviz,
    ])


def generate_launch_description():
    return LaunchDescription([
        *dds_transport_actions(),
        *sensor_launch_arguments(),
        DeclareLaunchArgument('maps_root', default_value=default_maps_root()),
        DeclareLaunchArgument('map_id', default_value='customer_map'),
        DeclareLaunchArgument('database_path', default_value=''),
        DeclareLaunchArgument(
            'map_yaml', default_value='',
            description='Explicit occupancy map. By default a checked copy is used when available.'),
        DeclareLaunchArgument('exit_with_rviz', default_value='false'),
        DeclareLaunchArgument(
            'initial_pose', default_value='',
            description='RTAB-Map initial pose: x y z roll pitch yaw. Empty uses RGBD/StartAtOrigin.'),
        DeclareLaunchArgument('start_base', default_value='true'),
        DeclareLaunchArgument('start_livox', default_value='true'),
        DeclareLaunchArgument('start_camera', default_value='true'),
        DeclareLaunchArgument(
            'livox_publish_freq', default_value='10.0',
            description='Livox point-cloud publish rate for navigation, in Hz.'),
        DeclareLaunchArgument(
            'reflection_noise_filter_enabled', default_value='false',
            description='Enable single-scan Livox reflection-noise filtering for localization and safety clouds.'),
        DeclareLaunchArgument(
            'livox_tag_filter_enabled', default_value='true',
            description='Reject low-confidence/reserved Livox tags before publishing mapping and safety clouds.'),
        DeclareLaunchArgument(
            'use_lidar_odometry', default_value='true',
            description='Fuse LiDAR ICP odometry into /odom_fused; false = wheel + IMU only.'),
        DeclareLaunchArgument(
            'use_amcl_localization', default_value='false',
            description='Optional Nav2 AMCL fallback. Disabled by default so RTAB-Map owns map->odom.'),
        DeclareLaunchArgument(
            'use_rgbd_localization', default_value='true',
            description='Use the saved RGB-D features for global candidates and Livox ICP for geometric verification.'),
        # Nav2 RViz presents the saved map. rtabmap_viz is useful for SLAM
        # diagnostics, but its grid can be mistaken for a second live map.
        DeclareLaunchArgument('use_rtabmap_viz', default_value='false'),
        DeclareLaunchArgument('use_rviz', default_value='true'),
        DeclareLaunchArgument(
            'strict_path_heading', default_value='true',
            description='Use Nav2 Rotation Shim for initial path alignment (turn first when the route starts more than 45 deg off the heading, 20 deg in heading_forward). Whether the chassis keeps facing the route is motion_mode.'),
        DeclareLaunchArgument(
            'sensor_mode', default_value='camera',
            description='camera: 相机模式, current behavior (D435i RGB-D features + Livox ICP '
                        'for relocalization). lidar: 雷达模式, Livox only; the camera is not '
                        'started and RTAB-Map uses rtabmap_localization_lidar.yaml. Overrides '
                        'start_camera and use_rgbd_localization when lidar. A map built with '
                        'sensor_mode:=lidar always runs in lidar mode.'),
        DeclareLaunchArgument(
            'motion_mode', default_value='omni',
            description='omni: 全向模式, heading is free and the route may slide sideways inside the '
                        'perception sector. heading_forward: 头朝前模式, the chassis faces along the route, '
                        'turns on the spot at corners and backs up only to escape; the last 0.10 m '
                        'onto the goal and routes under 0.30 m may still slide. See '
                        'config/navigation/nav2_heading_forward.yaml.'),
        # 导航必须启用碰撞监测器
        DeclareLaunchArgument(
            'enable_collision_monitor',
            default_value='true',
            description='启用碰撞监测器（导航时必须启用）'
        ),
        OpaqueFunction(function=setup),
    ])
