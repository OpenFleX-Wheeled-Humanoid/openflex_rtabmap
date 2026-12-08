"""Launch construction shared by mapping and localization modes."""

import copy
import ast
import math
import os

import yaml

from ament_index_python.packages import get_package_share_directory
from launch.actions import IncludeLaunchDescription, SetEnvironmentVariable, TimerAction
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import Node

from .policy import (
    check_mapping_sensor_mode, map_paths, normalize_sensor_mode, read_map_sensor_mode,
    write_map_sensor_mode,
)

# Official lidar3d icp_odometry values for a 0.1 m indoor voxel. Mapping and
# the navigation local odometry share them so both register scans alike.
LIDAR_ICP_ODOMETRY_PARAMETERS = {
    'Icp/PointToPlane': 'true', 'Icp/Iterations': '10',
    'Icp/VoxelSize': '0.1', 'Icp/Epsilon': '0.001',
    'Icp/PointToPlaneK': '20', 'Icp/PointToPlaneRadius': '0',
    'Icp/MaxTranslation': '3', 'Icp/MaxCorrespondenceDistance': '1.0',
    'Icp/Strategy': '1', 'Icp/OutlierRatio': '0.7',
    'Icp/CorrespondenceRatio': '0.01', 'Odom/ScanKeyFrameThr': '0.4',
    'OdomF2M/ScanSubtractRadius': '0.1', 'OdomF2M/ScanMaxSize': '15000',
    'OdomF2M/BundleAdjustment': 'false',
}


def dds_transport_actions():
    profile = os.path.join(get_package_share_directory('openflex_rtabmap'),
                           'config', 'transport', 'fastdds_udp.xml')
    return [
        SetEnvironmentVariable('FASTDDS_BUILTIN_TRANSPORTS', 'UDPv4'),
        SetEnvironmentVariable('FASTRTPS_DEFAULT_PROFILES_FILE', EnvironmentVariable(
            'FASTRTPS_DEFAULT_PROFILES_FILE', default_value=profile)),
    ]


def swerve_geometry():
    """Use the same chassis dimensions as ros2_control and the robot model."""
    description_share = get_package_share_directory('swerve_description')
    with open(os.path.join(description_share, 'config', 'chassis_version_6.0.yaml')) as stream:
        chassis = yaml.safe_load(stream)['chassis']
    return {
        'half_wheelbase': float(chassis['wheelbase']) * 0.5,
        'half_track': float(chassis['track_width']) * 0.5,
        'wheel_radius': float(chassis['wheel_radius']),
    }


def swerve_actuation_parameters():
    """Return one physical actuation contract for sim, critic, and hardware."""
    bringup_share = get_package_share_directory('swerve_bringup')
    controller_file = os.path.join(bringup_share, 'config', 'controllers_navigation.yaml')
    with open(controller_file) as stream:
        controller = yaml.safe_load(stream)['swerve_drive_controller']['ros__parameters']
    keys = (
        'steering_align_threshold', 'steering_stop_threshold',
        'steering_global_stop_threshold', 'steering_slowdown_exponent',
        'steering_global_slowdown_exponent', 'module_speed_deadband',
        'steering_setpoint_rate_min', 'steering_setpoint_rate_per_speed',
        'steering_setpoint_rate_max', 'steering_command_deadband',
        'low_speed_steering_command_deadband', 'low_speed_steering_deadband_speed',
        'steering_solution_switch_margin', 'max_wheel_speed', 'wheel_accel_limit',
    )
    values = swerve_geometry()
    values.update({key: controller[key] for key in keys if key in controller})
    return values


def initial_alignment_parameters(enabled):
    """Select the official shim without moving MPPI's FollowPath namespace."""
    return {'FollowPath.plugin': (
        'openflex_rotation_shim_controller::RotationShimController' if enabled else
        'openflex_mppi_controller::MPPIController')}


MOTION_MODES = ('omni', 'heading_forward')
# Navigation sensor modes. camera keeps the D435i RGB-D features for global
# relocalization (the existing default); lidar starts no camera and localizes
# with the Livox ICP profile (config/localization/rtabmap_localization_lidar.yaml).
SENSOR_MODES = ('camera', 'lidar')


def sensor_mode_overrides(mode):
    """Launch configurations that a navigation sensor_mode forces."""
    mode = mode.strip().lower()
    if mode not in SENSOR_MODES:
        raise RuntimeError('sensor_mode must be one of %s, not %r' % (', '.join(SENSOR_MODES), mode))
    if mode == 'camera':
        return {}
    return {'start_camera': 'false', 'use_rgbd_localization': 'false'}


def mapping_sensor_mode_overrides(mode):
    """Launch configurations that a mapping sensor_mode forces.

    lidar mapping starts no camera; RTAB-Map then subscribes to Livox only and
    uses config/mapping/rtabmap_mapping_lidar.yaml (see rtabmap_actions).
    """
    try:
        mode = normalize_sensor_mode(mode)
    except ValueError as exc:
        raise RuntimeError(str(exc)) from None
    return {} if mode == 'camera' else {'start_camera': 'false'}


def _config_file(package_share, group, filename):
    return os.path.join(package_share, 'config', group, filename)


def motion_mode_parameter_files(mode, package_share):
    """Parameter files that follow nav2_mppi.yaml for the planner and controller servers.

    omni is nav2_mppi.yaml itself. heading_forward loads nav2_heading_forward.yaml on
    top; it is a file, not a dict, because node-scoped values outrank a launch dict.
    OmniFallback is cloned from nav2_mppi.yaml alone and keeps omni for escapes.
    """
    mode = mode.strip().lower()
    if mode not in MOTION_MODES:
        raise RuntimeError('motion_mode must be one of %s, not %r' % (', '.join(MOTION_MODES), mode))
    if mode == 'omni':
        return []
    return [_config_file(package_share, 'navigation', 'nav2_heading_forward.yaml')]


def robot_footprint(package_share):
    """The chassis outlines from config/robot/robot_footprint.yaml as Nav2 polygon strings.

    body is the real outline (RViz green), collision the body grown by the collision
    margin (RViz yellow, used by every collision check) and slowdown Collision
    Monitor's zone around it.
    """
    with open(_config_file(package_share, 'robot', 'robot_footprint.yaml')) as stream:
        footprint = yaml.safe_load(stream)['robot_footprint']
    outlines = {}
    for key in ('body', 'collision', 'slowdown'):
        points = ast.literal_eval(footprint[key])
        if len(points) < 3 or not all(len(point) == 2 for point in points):
            raise RuntimeError('robot_footprint.yaml %s is not a polygon' % key)
        outlines[key] = [(float(x), float(y)) for x, y in points]
    margin = float(footprint['collision_margin'])
    if not _outline_encloses(outlines['collision'], outlines['body'], margin - 0.002):
        raise RuntimeError('robot_footprint.yaml collision must enclose body by its margin')
    if not _outline_encloses(outlines['slowdown'], outlines['collision'], 0.0):
        raise RuntimeError('robot_footprint.yaml slowdown must enclose collision')
    return {key: str(footprint[key]) for key in ('body', 'collision', 'slowdown')}


def _outline_encloses(outer, inner, clearance):
    """Every point along inner lies inside outer, at least clearance from its edge."""
    def inside(x, y):
        crossings = 0
        for (ax, ay), (bx, by) in zip(outer, outer[1:] + outer[:1]):
            if (ay > y) != (by > y) and x < ax + (y - ay) * (bx - ax) / (by - ay):
                crossings += 1
        return crossings % 2 == 1

    def edge_distance(x, y):
        best = math.inf
        for (ax, ay), (bx, by) in zip(outer, outer[1:] + outer[:1]):
            ex, ey = bx - ax, by - ay
            t = max(0.0, min(1.0, ((x - ax) * ex + (y - ay) * ey) / max(ex * ex + ey * ey, 1e-18)))
            best = min(best, math.hypot(x - ax - t * ex, y - ay - t * ey))
        return best

    for (ax, ay), (bx, by) in zip(inner, inner[1:] + inner[:1]):
        steps = max(1, int(math.ceil(math.hypot(bx - ax, by - ay) / 0.002)))
        for step in range(steps):
            x = ax + (bx - ax) * step / steps
            y = ay + (by - ay) * step / steps
            if not inside(x, y) or edge_distance(x, y) < clearance:
                return False
    return True


def navigation_safety_contract(package_share):
    """Derive safety geometry/motion from Nav2 and fail on conflicting settings."""
    with open(_config_file(package_share, 'navigation', 'nav2_mppi.yaml')) as stream:
        config = yaml.safe_load(stream)
    with open(_config_file(package_share, 'navigation', 'velocity_smoother.yaml')) as stream:
        smoother = yaml.safe_load(stream)['rtabmap_navigation_velocity_smoother']['ros__parameters']
    local = config['local_costmap']['local_costmap']['ros__parameters']
    glob = config['global_costmap']['global_costmap']['ros__parameters']
    controller = config['controller_server']['ros__parameters']['FollowPath']
    for key in ('footprint', 'footprint_padding', 'resolution', 'track_unknown_space'):
        if local[key] != glob[key]:
            raise RuntimeError('Navigation collision contract differs: ' + key)
    for key in ('inflation_layer',):
        if local[key] != glob[key]:
            raise RuntimeError('Navigation inflation contract differs: ' + key)
    if not local['track_unknown_space'] or config['planner_server']['ros__parameters']['GridBased']['allow_unknown']:
        raise RuntimeError('Navigation must consistently reject unknown cells')
    points = ast.literal_eval(local['footprint'])
    outlines = robot_footprint(package_share)
    if points != ast.literal_eval(outlines['collision']):
        raise RuntimeError('Costmap footprint must be robot_footprint.yaml collision')
    if float(local['footprint_padding']) != 0.0:
        raise RuntimeError('The collision outline carries its margin; footprint_padding must be 0')
    hx, hy = max(abs(float(p[0])) for p in points), max(abs(float(p[1])) for p in points)
    reach = max(math.hypot(float(p[0]), float(p[1])) for p in points)
    acceleration = [controller['ax_max'], controller['ay_max'], controller['az_max']]
    deceleration = [-controller['ax_min'], -controller['ay_min'], controller['az_max']]
    if acceleration != smoother['max_accel'] or deceleration != [-v for v in smoother['max_decel']]:
        raise RuntimeError('MPPI and velocity smoother motion limits differ')
    if (smoother['max_velocity'] != [controller['vx_max'], controller['vy_max'], controller['wz_max']] or
            smoother['min_velocity'] != [controller['vx_min'], -controller['vy_max'], -controller['wz_max']]):
        raise RuntimeError('MPPI and velocity smoother velocity limits differ')
    if acceleration[0] != acceleration[1] or deceleration[0] != deceleration[1] or smoother['scale_velocities']:
        raise RuntimeError('Safety rollout requires independent matching X/Y limits')
    padding = float(local['footprint_padding'])
    # Check the startup ceiling, not a claim that the complete UI range is
    # drivable inside the window. Live rollouts reject out-of-map footprints;
    # the runtime guard checks the actual command and its full braking path.
    # A higher requested ceiling cannot turn unobserved cells into free space.
    speed = 0.15
    horizon = float(smoother['velocity_timeout'])
    required_radius = max(speed * controller['time_steps'] * controller['model_dt'],
                          speed * (horizon + 0.10) + speed * speed / (2 * deceleration[0]))
    required_radius += reach
    if min(local['width'], local['height']) * 0.5 < required_radius:
        raise RuntimeError('Local costmap cannot cover the startup prediction and stopping path')
    with open(_config_file(package_share, 'perception', 'global_obstacle_confirmation.yaml')) as stream:
        confirmation = yaml.safe_load(stream)['rtabmap_global_obstacle_confirmation']['ros__parameters']
    if confirmation['height_frame'] != 'base_link' or confirmation['use_latest_transform']:
        raise RuntimeError('Shared obstacles require base_link height and acquisition-time TF')
    for costmap in (local, glob):
        layer = costmap['transient_obstacle_layer']
        if not layer['input_height_filtered'] or layer['topic'] != '/rtabmap/navigation_obstacle_cloud':
            raise RuntimeError('Costmaps must consume the shared height-filtered obstacle cloud')
    return {
        # Bounding box of the outline; checks use `footprint` itself.
        'footprint_length': 2 * hx, 'footprint_width': 2 * hy,
        'footprint_padding': padding,
        'footprint': outlines['collision'],
        'max_linear_acceleration': float(acceleration[0]),
        'max_angular_acceleration': float(acceleration[2]),
        'max_linear_deceleration': float(deceleration[0]),
        'max_angular_deceleration': float(deceleration[2]),
        'horizon': horizon,
        'safety_cloud_min_height': float(confirmation['min_height']),
        'safety_cloud_max_height': float(confirmation['max_height']),
    }


def swerve_critic_parameters():
    """Both MPPI instances simulate the same physical modules as ros2_control."""
    actuation = swerve_actuation_parameters()
    return {f'{controller}.SwerveFeasibilityCritic.{key}': value
            for controller in ('FollowPath', 'OmniFallback')
            for key, value in actuation.items()}


def omni_fallback_parameters(*parameter_files):
    """Clone the active FollowPath MPPI settings for BT collision fallback."""
    controller_parameters = {}
    for path in parameter_files:
        with open(path) as stream:
            document = yaml.safe_load(stream) or {}
        source = document.get('controller_server', {}).get('ros__parameters', {})
        _merge_parameters(controller_parameters, source)

    follow_path = controller_parameters.get('FollowPath')
    if not isinstance(follow_path, dict):
        raise RuntimeError('FollowPath controller parameters are missing')

    fallback = copy.deepcopy(follow_path)
    fallback['plugin'] = 'openflex_mppi_controller::MPPIController'
    fallback.setdefault('GoalAngleCritic', {})['enabled'] = True
    flattened = {
        'controller_plugins': controller_parameters.get(
            'controller_plugins', ['FollowPath', 'OmniFallback']),
    }

    def flatten(prefix, values):
        for key, value in values.items():
            name = '%s.%s' % (prefix, key)
            if isinstance(value, dict):
                flatten(name, value)
            else:
                flattened[name] = value

    flatten('OmniFallback', fallback)
    return flattened


def _merge_parameters(destination, source):
    for key, value in source.items():
        if isinstance(value, dict) and isinstance(destination.get(key), dict):
            _merge_parameters(destination[key], value)
        else:
            destination[key] = copy.deepcopy(value)


def resolve_map(context):
    root = LaunchConfiguration('maps_root').perform(context)
    map_id = LaunchConfiguration('map_id').perform(context)
    requested_database = LaunchConfiguration('database_path').perform(context)
    paths = map_paths(root, map_id)
    paths['database'] = requested_database or paths['database']
    return paths


def hardware_actions(livox_publish_freq='8.0'):
    package_share = get_package_share_directory('openflex_rtabmap')
    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(package_share, 'launch', 'hardware.launch.py')),
            launch_arguments={
                'start_base': LaunchConfiguration('start_base'),
                'start_livox': LaunchConfiguration('start_livox'),
                'start_camera': LaunchConfiguration('start_camera'),
                'livox_publish_freq': livox_publish_freq,
                'camera_config': LaunchConfiguration('camera_config'),
                'lidar_config': LaunchConfiguration('lidar_config'),
                'check_camera_connected': LaunchConfiguration('check_camera_connected'),
            }.items(),
        )
    ]


def native_livox_parameters(
        package_share, deskew_fixed_frame, pipeline, mapping_output_topic=None,
        reflection_noise_filter_enabled=False, tag_filter_enabled=True,
        publish_mapping=None, publish_safety=None):
    """Build one native Livox pipeline with optional mapping/safety outputs."""
    with open(_config_file(package_share, 'perception', 'self_cloud_filter.yaml')) as stream:
        mapping_filter = yaml.safe_load(stream)['rtabmap_mapping_self_filter']['ros__parameters']
    with open(_config_file(package_share, 'perception', 'cloud_quality_filter.yaml')) as stream:
        mapping_quality = yaml.safe_load(stream)['rtabmap_mapping_cloud_quality']['ros__parameters']
    with open(_config_file(package_share, 'perception', 'safety_cloud_filter.yaml')) as stream:
        safety_filter = yaml.safe_load(stream)['rtabmap_safety_cloud_filter']['ros__parameters']
    with open(_config_file(package_share, 'perception', 'radius_cloud_filter.yaml')) as stream:
        radius_filter = yaml.safe_load(stream)['rtabmap_common_radius_filter']['ros__parameters']
    wedge = mapping_filter['wedge']
    if pipeline not in ('mapping', 'safety'):
        raise ValueError('pipeline must be mapping or safety')
    mapping_pipeline = pipeline == 'mapping'
    return {
        'input_topic': '/livox/lidar',
        'mapping_output_topic': mapping_output_topic or '/rtabmap/scan_cloud',
        'safety_output_topic': '/rtabmap/livox_safety',
        'publish_mapping': mapping_pipeline if publish_mapping is None else publish_mapping,
        'publish_safety': (not mapping_pipeline) if publish_safety is None else publish_safety,
        'output_frame': mapping_filter['target_frame'],
        'deskew_fixed_frame': deskew_fixed_frame,
        'stamp_at_reception': True,
        'transform_timeout': 0.05,
        # Both native outputs are current scans. A queued Livox frame is less
        # useful than the newest frame when localization or safety falls behind.
        'input_queue_size': 2,
        'mapping_min_range': 0.0,
        'mapping_min_height': mapping_quality['min_height'],
        'mapping_max_height': mapping_quality['max_height'],
        'mapping_max_range': mapping_quality['max_range'],
        'mapping_voxel_size': mapping_quality['voxel_size'],
        'mapping_min_neighbor_voxels': mapping_quality['min_neighbor_voxels'],
        'radius_filter_enabled': radius_filter['radius_filter_enabled'],
        'radius_filter_radius': radius_filter['radius_filter_radius'],
        'radius_filter_min_neighbors': radius_filter['radius_filter_min_neighbors'],
        'radius_filter_range_ratio': radius_filter.get('radius_filter_range_ratio', 0.0),
        'radius_filter_near_range': radius_filter.get('radius_filter_near_range', 0.0),
        'radius_filter_near_min_neighbors': radius_filter.get(
            'radius_filter_near_min_neighbors', 0),
        'filter_max_range': radius_filter.get('filter_max_range', 0.0),
        'reflection_noise_filter_max_range': radius_filter.get(
            'reflection_noise_filter_max_range', 2.0),
        'tag_filter_enabled': tag_filter_enabled,
        'reflection_noise_filter_enabled': reflection_noise_filter_enabled,
        'mapping_wedge_enabled': wedge['enabled'],
        'mapping_wedge_front_x': wedge['front_x'],
        'mapping_wedge_center_y': wedge['center_y'],
        'mapping_wedge_front_y_min': wedge['front_y_min'],
        'mapping_wedge_front_y_max': wedge['front_y_max'],
        'mapping_wedge_min_z': wedge['z_min'],
        'mapping_wedge_max_z': wedge['z_max'],
        'mapping_wedge_opening_deg': wedge['opening_angle_deg'],
        'mapping_wedge_top_opening_deg': wedge['top_opening_angle_deg'],
        'safety_min_range': safety_filter['min_range'],
    }


def rtabmap_actions(context, mode):
    paths = resolve_map(context)
    mapping_sensor_mode = 'camera'
    if mode == 'mapping':
        try:
            mapping_sensor_mode = check_mapping_sensor_mode(
                paths, LaunchConfiguration('sensor_mode', default='camera').perform(context))
        except ValueError as exc:
            raise RuntimeError(str(exc)) from None
        os.makedirs(paths['export'], exist_ok=True)
        os.makedirs(paths['navigation'], exist_ok=True)
        # Recorded so localization/navigation/export know whether this map
        # holds camera data.
        write_map_sensor_mode(paths, mapping_sensor_mode)
    if mode == 'localization' and not os.path.isfile(paths['database']):
        raise RuntimeError(
            'RTAB-Map database does not exist: %s. Select a valid map_id or database_path.' %
            paths['database'])
    package_share = get_package_share_directory('openflex_rtabmap')
    localization = mode == 'localization'
    config_group = 'localization' if localization else 'mapping'
    config = _config_file(package_share, config_group, 'rtabmap_%s.yaml' % mode)
    os.makedirs(os.path.join(os.path.expanduser('~'), '.openflex_rtabmap_gui', '.ros'), exist_ok=True)
    # Navigation uses a low-latency fused local odometry. RTAB-Map remains the
    # owner of the global map->odom correction; mapping keeps the ICP path.
    navigation_odom_topic = '/odom_fused' if localization else '/rtabmap/odom'
    # /odom_fused is published reliably by wheel_imu_ekf. RTAB-Map's numeric
    # QoS setting is 1=Reliable, 2=Best Effort. A best-effort subscriber does
    # not match this reliable publisher, which prevents the RGB-D/scan/odom
    # synchronizer from ever emitting a localization update.
    odom_qos = 1 if localization else 2
    # During navigation, /odom_fused is available independently of the
    # Livox cloud.  Use it as the scan fixed frame so every point is first
    # deskewed in a moving-independent frame, then projected to base_link at
    # the scan end.  Using base_link itself as the fixed frame mixes several
    # robot poses into one cloud and stretches close objects into radial tails.
    deskew_fixed_frame = 'odom' if localization else 'base_link_stabilized'
    # Navigation presents RTAB-Map's global correction through a dedicated
    # smoother. RTAB-Map exposes each computed correction in Info.odom_cache,
    # so it can retain its normal TF listener while the smoother is the sole
    # public map->odom publisher. When AMCL is requested it remains the sole
    # map->odom publisher.
    use_amcl = LaunchConfiguration('use_amcl_localization', default='false')
    use_amcl_enabled = localization and use_amcl.perform(context).lower() == 'true'
    rtabmap_publish_tf = not localization
    # A missing RGB-D frame must not block LiDAR localization.  RGB-D remains
    # available as an explicit localization mode for visual place recognition.
    # A lidar map has no visual words, so it localizes with LiDAR only whatever
    # was requested; lidar mapping likewise records Livox scans only.
    if localization:
        use_rgbd = (read_map_sensor_mode(paths) == 'camera' and
                    LaunchConfiguration('use_rgbd_localization').perform(context).lower() == 'true')
    else:
        use_rgbd = mapping_sensor_mode == 'camera'
    # Keep the working Visual+ICP profile intact. Disabling camera input must
    # also select ICP registration instead of the visual registration stage.
    if localization and not use_rgbd:
        config = _config_file(package_share, 'localization', 'rtabmap_localization_lidar.yaml')
    if not localization and not use_rgbd:
        config = _config_file(package_share, 'mapping', 'rtabmap_mapping_lidar.yaml')
    reflection_noise_filter_enabled = (
        LaunchConfiguration(
            'reflection_noise_filter_enabled', default='false').perform(context).lower() == 'true')
    tag_filter_enabled = (
        LaunchConfiguration(
            'livox_tag_filter_enabled', default='true').perform(context).lower() == 'true')
    # Mapping gets a separate pre-validation topic so ICP remains on every
    # filtered scan while RTAB-Map receives only temporally confirmed points.
    # Localization/navigation keep the original direct scan topic.
    mapping_input_topic = (
        '/rtabmap/scan_cloud' if localization else '/rtabmap/scan_cloud_filtered')
    collision_enabled = LaunchConfiguration('enable_collision_monitor').perform(context).lower() == 'true'
    # One process subscribes to Livox once, performs deskew/filtering once, and
    # publishes the mapping and safety views from the same candidate snapshot.
    # This removes the old duplicate subscription and keeps both consumers on
    # the same timestamped transform.
    livox_parameters = native_livox_parameters(
        package_share, deskew_fixed_frame, 'mapping', mapping_input_topic,
        reflection_noise_filter_enabled,
        tag_filter_enabled,
        publish_mapping=True, publish_safety=collision_enabled)
    return [
        Node(
            package='openflex_rtabmap', executable='livox_preprocessor',
            name='rtabmap_livox_preprocessor', output='screen',
            parameters=[{**livox_parameters,
                         'publish_no_return_clearing': localization}],
        ),
        *([] if localization else [Node(
            package='openflex_rtabmap', executable='mapping_cloud_validator',
            name='rtabmap_mapping_cloud_validator', output='screen',
            parameters=[_config_file(package_share, 'mapping', 'mapping_cloud_validator.yaml')],
        )]),
        Node(
            package='rtabmap_util', executable='imu_to_tf', name='imu_to_tf', output='screen',
            condition=IfCondition('false' if localization else 'true'),
            parameters=[{'fixed_frame_id': 'base_link_stabilized', 'base_frame_id': 'base_link', 'wait_for_transform_duration': 0.01, 'qos': 2}],
            remappings=[('imu/data', '/rtabmap/imu_filtered')],
        ),
        Node(
            package='rtabmap_odom', executable='icp_odometry', name='icp_odometry', output='screen',
            condition=IfCondition('false' if localization else 'true'),
            # LiDAR+IMU odometry as in RTAB-Map's official lidar3d example: the
            # IMU-stabilized frame from imu_to_tf is the motion guess, so ICP only
            # refines the IMU rotation and is not lost on open floor with few
            # distant returns. With a guess frame the node publishes
            # odom -> base_link_stabilized, keeping odom -> stabilized -> base_link.
            parameters=[{
                'frame_id': 'base_link', 'odom_frame_id': 'odom', 'publish_tf': True,
                'guess_frame_id': 'base_link_stabilized', 'wait_imu_to_init': True,
                'subscribe_scan_cloud': True, 'expected_update_rate': 10.0,
                'Odom/Deskewing': 'false',
                # When a scan is delayed, discard its older siblings instead
                # of feeding stale observations into the odometry estimator.
                'always_process_most_recent_frame': True,
                # Livox/odom timestamps can trail the latest TF by a few
                # hundred milliseconds on the live machine.
                'wait_for_transform': 0.50, 'qos': 2, 'qos_imu': 2,
                **LIDAR_ICP_ODOMETRY_PARAMETERS,
            }],
            remappings=[
                ('scan', '/rtabmap/unused_scan'), ('scan_cloud', mapping_input_topic),
                ('imu', '/rtabmap/imu_filtered'), ('odom', '/rtabmap/odom'),
            ],
        ),
        Node(
            package='pointcloud_to_laserscan', executable='pointcloud_to_laserscan_node', name='rtabmap_scan_projection',
            output='screen',
            parameters=[{
                'target_frame': 'base_link', 'transform_tolerance': 0.1,
                'queue_size': 2,
                'min_height': -0.10, 'max_height': 1.50,
                'angle_min': -3.1415926, 'angle_max': 3.1415926, 'angle_increment': 0.0087266,
                'scan_time': 0.1, 'range_min': 0.20, 'range_max': 12.0,
                'use_inf': True, 'inf_epsilon': 1.0,
            }],
            remappings=[('cloud_in', '/rtabmap/scan_cloud'), ('scan', '/rtabmap/scan')],
        ),
        Node(
            package='rtabmap_slam', executable='rtabmap', name='rtabmap', output='screen',
            parameters=[config, {
                'frame_id': 'base_link', 'map_frame_id': 'map', 'odom_frame_id': 'odom',
                'publish_tf': rtabmap_publish_tf, 'database_path': paths['database'], 'localization': localization,
                # localization_monitor consumes the Info message to mirror
                # RTAB-Map's accepted reference-node/map->odom result.
                'publish_stats': True,
                # The default 1 Hz detector makes initial relocalization feel
                # Global registration takes roughly 0.5-1.2 s on the target
                # hardware.  Keep its input below that measured throughput so
                # a turning robot is not matched against stale observations.
                'Rtabmap/DetectionRate': '1.5',
                'initial_pose': LaunchConfiguration('initial_pose') if localization else '',
                # RTAB-Map synchronizes the driver's raw streams internally.
                # There is no separate RGB-D relay or duplicate full-image
                # watchdog subscription in this path.
                'subscribe_depth': use_rgbd, 'subscribe_rgb': use_rgbd, 'subscribe_stereo': False,
                'subscribe_rgbd': False, 'subscribe_scan_cloud': True, 'subscribe_odom': True,
                'subscribe_odom_info': False,
                # Keep only the newest two samples per stream so registration
                # cannot build a long backlog while preserving a small pairing
                # window for the raw RGB-D and LiDAR streams.
                'approx_sync': use_rgbd, 'approx_sync_max_interval': 0.20,
                'topic_queue_size': 2, 'sync_queue_size': 2,
                'qos_image': 1, 'qos_scan': 2, 'qos_odom': odom_qos, 'qos_camera_info': 1,
                # Live TF can lag the sensor stamp by roughly 50-100 ms.
                'wait_for_transform': 1.0,
            }],
            remappings=[
                ('rgb/image', '/camera/d435/color/image_raw'),
                ('depth/image', '/camera/d435/aligned_depth_to_color/image_raw'),
                ('rgb/camera_info', '/camera/d435/color/camera_info'),
                ('scan_cloud', '/rtabmap/scan_cloud'),
                ('odom', navigation_odom_topic), ('imu', '/livox/imu'), ('map', '/rtabmap/map'),
                ('info', '/rtabmap/info'),
            ],
        ),
        Node(
            package='openflex_rtabmap', executable='map_odom_smoother',
            name='rtabmap_map_odom_smoother', output='screen',
            parameters=[{
                'input_topic': '/rtabmap/info',
                'publish_frequency': 30.0,
                'response_frequency': 3.0,
                'max_linear_correction_speed': 0.35,
                'max_angular_correction_speed': 0.4363323130,
                'max_linear_correction_acceleration': 0.70,
                'max_angular_correction_acceleration': 1.0471975512,
                # Once RTAB-Map has confirmed a correction, converge in less
                # than a second during navigation. The idle profile above is
                # intentionally gentler for RViz inspection while stationary.
                'navigation_linear_correction_speed': 0.35,
                'navigation_angular_correction_speed': 0.4363323130,
                'navigation_linear_correction_acceleration': 0.70,
                'navigation_angular_correction_acceleration': 1.0471975512,
                # Settled within 5 cm / 2 deg: the median-filtered estimate still
                # moves a few cm per match, so 2 cm never settled in open spaces.
                'correction_position_tolerance': 0.05,
                'correction_yaw_tolerance': 0.0349065850,
                'full_barrier_translation_threshold': 0.25,
                'full_barrier_yaw_threshold': 0.1396263402,
                'bootstrap_linear_correction_speed': 2.0,
                'bootstrap_angular_correction_speed': 0.5235987756,
                'bootstrap_linear_correction_acceleration': 1.0,
                'bootstrap_angular_correction_acceleration': 1.0471975512,
                'bootstrap_position_tolerance': 0.01,
                'bootstrap_yaw_tolerance': 0.0174532925,
                # RTAB-Map has already accepted this geometric constraint.
                # Apply it on that frame; waiting for another 1 Hz Info frame
                # makes the rendered localization visibly trail the scan.
                'candidate_confirmation_count': 1,
                'candidate_confirmation_linear_tolerance': 0.12,
                'candidate_confirmation_angular_tolerance': 0.0872664626,
                'candidate_confirmation_timeout': 3.0,
                # Median of the last 5 accepted estimates (within 8 s). Replaying
                # navigation_session_20261109_184822: 30 large-correction stops
                # with single estimates, 1 with the median of 5.
                'estimate_median_window': 5,
                'estimate_median_horizon': 8.0,
                # Odometry vets every estimate; disagreeing ones are held while the EKF
                # carries the robot. Replay of navigation_session_20261112_165832 (among
                # obstacles): 10 large-correction stops -> 1, applied pose error 1.73 m
                # -> 0.22 m; 161243: 7 -> 1. Gate settings are the code defaults.
                'odometry_gate_enabled': True,
                'odometry_topic': navigation_odom_topic,
            }],
            condition=IfCondition('true' if localization and not use_amcl_enabled else 'false'),
        ),
        Node(
            package='openflex_rtabmap', executable='odom_relay',
            name='rtabmap_nav_odom_relay', output='screen',
            condition=IfCondition('false' if localization else 'true'),
        ),
        Node(
            package='openflex_rtabmap', executable='localization_monitor', name='localization_monitor', output='screen',
            parameters=[{
                'map_frame': 'map', 'odom_frame': 'odom',
                'odom_topic': navigation_odom_topic,
                'odom_reliability': 'reliable' if localization else 'best_effort',
                # The deskewed scan_cloud is produced at roughly 1.5 Hz on
                # this sensor pipeline.  A 0.75 s gate falsely revoked a
                # valid AMCL/RTAB-Map pose between two normal cloud frames.
                'sensor_timeout': 2.5,
                # A loop/proximity event is intentionally sparse in RTAB-Map;
                # live odom/cloud/info/TF freshness is the tracking watchdog.
                'info_timeout': 3.0, 'match_timeout': 5.0, 'tracking_timeout': 0.0,
                # A short RTAB-Map registration gap follows the EKF local
                # odometry rather than interrupting the active navigation.
                'odom_fallback_timeout': 3.0,
                # Held matches keep tracking; after 8 m of odometry without a trusted
                # match the pose is lost (longest held run in the replays: 4.1 m).
                'odom_only_max_distance': 8.0,
                'navigation_command_timeout': 0.5,
                # RTAB-Map publishes map->odom at roughly 1 Hz while its
                # registration thread processes a frame. Allow that normal
                # publication interval before declaring the pose stale.
                'tf_timeout': 0.2, 'tf_max_age': 2.5,
            }],
        ),
        Node(
            package='rtabmap_viz', executable='rtabmap_viz', name='rtabmap_viz', output='screen',
            condition=IfCondition(LaunchConfiguration('use_rtabmap_viz')),
            additional_env={'HOME': os.path.join(os.path.expanduser('~'), '.openflex_rtabmap_gui')},
            parameters=[{
                'frame_id': 'base_link',
                'subscribe_depth': False, 'subscribe_rgb': False, 'subscribe_stereo': False,
                'subscribe_rgbd': False, 'subscribe_scan_cloud': True,
                'subscribe_odom': True, 'subscribe_odom_info': False, 'approx_sync': False,
                'topic_queue_size': 2, 'sync_queue_size': 2, 'qos_image': 1, 'qos_scan': 2,
                'qos_odom': odom_qos, 'qos_camera_info': 2,
                'odometry_node_name': 'icp_odometry' if not localization else 'wheel_ekf',
            }],
            remappings=[
                ('scan_cloud', '/rtabmap/scan_cloud'),
                ('odom', navigation_odom_topic),
            ],
        ),
    ]


def local_odometry_actions(context, enabled='true'):
    """Local odometry for localization/navigation: wheel + IMU + LiDAR ICP.

    The robot_localization pattern for a visual/LiDAR odometry next to wheels:
    icp_odometry publishes no TF, wheel_imu_ekf stays the only odom->base_link
    owner and fuses the ICP pose as a third input. ICP takes the EKF odom frame
    as its motion guess (rtabmap's odom_guess_frame_id), so it refines the
    wheel/IMU motion. navigation_sensor_covariance anchors the ICP pose to the
    EKF odom frame and re-anchors after an ICP reset, so a reset never makes
    /odom_fused jump. RTAB-Map still owns the global map->odom correction.
    """
    package_share = get_package_share_directory('openflex_rtabmap')
    if str(enabled).lower() != 'true':
        return []
    use_lidar = LaunchConfiguration(
        'use_lidar_odometry', default='true').perform(context).lower() == 'true'
    # Same fallback as hardware_actions when a launch file does not set it.
    livox_rate = float(LaunchConfiguration(
        'livox_publish_freq', default='8.0').perform(context))
    actions = [
        Node(
            package='openflex_rtabmap', executable='navigation_sensor_covariance',
            name='navigation_sensor_covariance', output='screen',
        ),
        Node(
            package='robot_localization', executable='ekf_node',
            name='wheel_imu_ekf', output='screen',
            parameters=[_config_file(package_share, 'localization', 'ekf_navigation.yaml')],
            remappings=[('odometry/filtered', '/odom_fused')],
        ),
    ]
    if use_lidar:
        actions.append(Node(
            package='rtabmap_odom', executable='icp_odometry', name='icp_odometry',
            output='screen',
            parameters=[{
                'frame_id': 'base_link', 'odom_frame_id': 'odom_icp',
                # The EKF owns odom->base_link; ICP only reports to it.
                'publish_tf': False, 'guess_frame_id': 'odom',
                # icp_odometry drops any frame that arrives faster than this,
                # so it needs headroom over the scan rate: at exactly 10 Hz
                # reception jitter discarded about half the scans in replay.
                'subscribe_scan_cloud': True, 'expected_update_rate': livox_rate * 1.5,
                'wait_imu_to_init': False,
                # The navigation cloud is already deskewed in the odom frame.
                'Odom/Deskewing': 'false',
                # A lost ICP restarts on the next scan instead of staying lost;
                # nothing is published while lost, so the EKF just runs on
                # wheel + IMU until ICP is back.
                'publish_null_when_lost': False, 'Odom/ResetCountdown': '1',
                'Reg/Force3DoF': 'true',
                'always_process_most_recent_frame': True,
                'wait_for_transform': 0.50, 'qos': 2,
                **LIDAR_ICP_ODOMETRY_PARAMETERS,
            }],
            remappings=[
                ('scan', '/rtabmap/unused_scan'), ('scan_cloud', '/rtabmap/scan_cloud'),
                ('imu', '/rtabmap/unused_imu'), ('odom', '/rtabmap/odom_icp'),
                ('odom_info', '/rtabmap/odom_icp_info'),
                ('odom_info_lite', '/rtabmap/odom_icp_info_lite'),
                ('odom_last_frame', '/rtabmap/odom_icp_last_frame'),
                ('odom_local_map', '/rtabmap/odom_icp_local_map'),
                ('odom_local_scan_map', '/rtabmap/odom_icp_local_scan_map'),
            ],
        ))
    return actions


def safety_actions(enable_static_costmap_guard=False,
                   enable_navigation_obstacle_pipeline=False):
    package_share = get_package_share_directory('openflex_rtabmap')
    # 根据 enable_collision_monitor 参数决定是否启动碰撞监测器
    enable_collision = LaunchConfiguration('enable_collision_monitor')
    safety_cloud_topic = '/rtabmap/navigation_obstacle_cloud'
    confirmation_condition = IfCondition(
        'true' if enable_navigation_obstacle_pipeline else enable_collision)
    checked_topic = ('/rtabmap/cmd_vel_collision_checked'
                     if enable_static_costmap_guard else '/rtabmap/cmd_vel_final')
    actuation = swerve_actuation_parameters()
    contract = navigation_safety_contract(package_share)
    outlines = robot_footprint(package_share)
    footprint = {'body_footprint': outlines['body'],
                 'collision_footprint': outlines['collision']}
    slowdown = [value for point in ast.literal_eval(outlines['slowdown']) for value in point]

    actions = [
        Node(package='openflex_rtabmap', executable='footprint_publisher', output='screen',
             parameters=[footprint]),
        # Navigation's two costmaps and Collision Monitor share one published
        # obstacle snapshot. Keep its LiDAR confirmation stage independent of
        # the Collision Monitor switch so disabling that consumer cannot starve
        # the planner costmaps.
        Node(
            package='openflex_rtabmap', executable='global_obstacle_confirmation',
            name='rtabmap_global_obstacle_confirmation', output='screen',
            parameters=[_config_file(
                package_share, 'perception', 'global_obstacle_confirmation.yaml'),
                {'input_topic': '/rtabmap/livox_safety',
                 'output_topic': '/rtabmap/navigation_obstacle_cloud'}],
            condition=confirmation_condition,
        ),
        # Keep manual and navigation speed envelopes independent. Arbitration
        # happens only after each source has been smoothed, then all selected
        # motion still enters the same collision monitor.
        Node(
            package='openflex_rtabmap', executable='command_arbiter', output='screen',
            parameters=[{
                'manual_topic': '/rtabmap/cmd_vel_manual_smoothed',
                'navigation_topic': '/rtabmap/cmd_vel_nav_speed_limited',
                'output_topic': '/rtabmap/cmd_vel_selected',
            }],
            condition=IfCondition(enable_collision),
        ),
        Node(
            package='openflex_rtabmap', executable='command_arbiter', output='screen',
            parameters=[{
                'manual_topic': '/rtabmap/cmd_vel_manual_smoothed',
                'navigation_topic': '/rtabmap/cmd_vel_nav_speed_limited',
                'output_topic': checked_topic,
            }],
            condition=UnlessCondition(enable_collision),
        ),
    ]

    # Low-speed travel-direction filter, then smooth Nav2 and manual input
    # separately; apply operator ceilings to the final navigation command
    # after smoothing, immediately before arbitration.
    actions.append(
        Node(
            package='openflex_rtabmap', executable='navigation_heading_filter',
            name='navigation_heading_filter', output='screen', parameters=[{
                'input_topic': '/rtabmap/cmd_vel_nav_mppi',
                'output_topic': '/rtabmap/cmd_vel_nav_heading_filtered',
            }],
        )
    )
    actions.append(
        Node(
            package='nav2_velocity_smoother', executable='velocity_smoother',
            name='rtabmap_navigation_velocity_smoother', output='screen',
            parameters=[_config_file(package_share, 'navigation', 'velocity_smoother.yaml')],
            remappings=[
                ('cmd_vel', '/rtabmap/cmd_vel_nav_heading_filtered'),
                ('cmd_vel_smoothed', '/rtabmap/cmd_vel_nav_smoothed'),
            ],
        )
    )

    actions.append(
        Node(
            package='openflex_rtabmap', executable='navigation_speed_limiter',
            name='navigation_speed_limiter', output='screen', parameters=[{
                'input_topic': '/rtabmap/cmd_vel_nav_smoothed',
                'output_topic': '/rtabmap/cmd_vel_nav_speed_limited',
                'speed_topic': '/rtabmap/navigation_speed_limit_active',
                'yaw_speed_topic': '/rtabmap/navigation_yaw_limit',
                'default_speed': 0.15,
                'minimum_speed': 0.10,
                'maximum_speed': 1.00,
                'default_yaw_speed': 0.50,
                'minimum_yaw_speed': 0.20,
                'maximum_yaw_speed': 1.00,
                # Preserve MPPI micro-corrections; the guard never raises
                # these velocities unless its separate legacy option is enabled.
                'module_speed_deadband': 0.0,
            }],
        )
    )

    # Publish runtime navigation limits. The command limiter consumes these
    # topics directly; no controller or smoother parameter is rewritten.
    actions.append(
        Node(
            package='openflex_rtabmap', executable='navigation_speed_manager',
            name='navigation_speed_manager', output='screen',
            parameters=[{
                'input_topic': '/rtabmap/navigation_speed_limit',
                'output_topic': '/speed_limit',
                'default_speed': 0.15,
                'minimum_speed': 0.10,
                'maximum_speed': 1.00,
                'default_yaw_speed': 0.50,
                'minimum_yaw_speed': 0.20,
                'maximum_yaw_speed': 1.00,
            }],
        )
    )

    actions.append(
        Node(
            package='nav2_velocity_smoother', executable='velocity_smoother',
            name='rtabmap_manual_velocity_smoother', output='screen',
            parameters=[_config_file(package_share, 'navigation', 'manual_velocity_smoother.yaml')],
            remappings=[
                ('cmd_vel', '/cmd_vel'),
                ('cmd_vel_smoothed', '/rtabmap/cmd_vel_manual_smoothed'),
            ],
        )
    )

    # 条件启动碰撞监测器（仅导航时需要）
    actions.append(
        Node(
            package='nav2_collision_monitor', executable='collision_monitor', name='collision_monitor', output='screen',
            parameters=[_config_file(package_share, 'navigation', 'collision_monitor.yaml'),
                        {'cmd_vel_out_topic': checked_topic,
                         'lidar.topic': safety_cloud_topic,
                         'PolygonSlow.points': slowdown}],
            condition=IfCondition(enable_collision),
        )
    )
    if enable_static_costmap_guard:
        actions.append(Node(
            package='openflex_rtabmap', executable='navigation_costmap_guard',
            name='navigation_costmap_guard', output='screen', parameters=[{
                **contract,
                # The shared swept-footprint check uses odometry, response
                # latency, acceleration limits and braking distance.
                'safety_cloud_topic': safety_cloud_topic,
                'navigation_safety_cloud_topic': '/rtabmap/navigation_safety_cloud_odom',
                'safety_cloud_max_age': 0.5,
                'safety_cloud_height_filtered': True,
                'predictive_costmap_guard': True,
                'module_speed_deadband': actuation['module_speed_deadband'],
                'half_wheelbase': actuation['half_wheelbase'],
                'half_track': actuation['half_track'],
                'blocked_replan_confirmation_seconds': 0.75,
                'blocked_replan_retry_seconds': 3.0,
                'slow_command_maximum_speed': 0.012,
                'collision_compression_ratio': 0.65,
                'collision_minimum_requested_speed': 0.06,
                'collision_local_avoidance_seconds': 1.00,
                'collision_replan_retry_seconds': 3.0,
            }]))

    # Lifecycle management includes both source-specific smoothers.
    actions.append(
        TimerAction(period=2.0, actions=[Node(
            package='nav2_lifecycle_manager', executable='lifecycle_manager',
            name='rtabmap_safety_lifecycle_manager', output='screen',
            parameters=[{
                'autostart': True,
                'node_names': [
                    'rtabmap_navigation_velocity_smoother',
                    'rtabmap_manual_velocity_smoother',
                    'collision_monitor',
                ],
                'bond_timeout': 4.0,
                'attempt_respawn_reconnection': True,
            }],
            # Let the footprint publisher and both lifecycle nodes finish
            # discovery before the manager issues its configure transition.
            condition=IfCondition(enable_collision),
        )])
    )

    # Without Collision Monitor, arbitration publishes directly to final but
    # both source-specific smoothers remain active.
    actions.append(
        TimerAction(period=2.0, actions=[Node(
            package='nav2_lifecycle_manager', executable='lifecycle_manager',
            name='rtabmap_safety_lifecycle_manager', output='screen',
            parameters=[{
                'autostart': True,
                'node_names': [
                    'rtabmap_navigation_velocity_smoother',
                    'rtabmap_manual_velocity_smoother',
                ],
                'bond_timeout': 4.0,
                'attempt_respawn_reconnection': True,
            }],
            condition=UnlessCondition(enable_collision),
        )])
    )

    return actions
