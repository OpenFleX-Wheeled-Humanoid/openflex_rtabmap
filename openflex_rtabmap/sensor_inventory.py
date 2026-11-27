"""Read deployment sensor settings without writing into ~/.openflex."""

import ipaddress
import json
import os
import re
import shutil
import subprocess
from pathlib import Path

import yaml


_SERIAL_PATTERN = re.compile(r'[A-Za-z0-9]+')


def _serial(value, label):
    serial = '' if value is None else str(value).strip().strip('"\'')
    if not serial:
        raise RuntimeError(f'{label} serial_no is empty')
    if not _SERIAL_PATTERN.fullmatch(serial):
        raise RuntimeError(f'Invalid {label} serial_no: {serial!r}')
    return serial


def _read_yaml(path):
    path = Path(path).expanduser()
    try:
        with path.open('r', encoding='utf-8') as stream:
            document = yaml.safe_load(stream)
    except (OSError, yaml.YAMLError) as error:
        raise RuntimeError(
            f'Cannot read sensor config {path}: {error}. '
            'Configure cameras/lidar in the OpenFlex deployment center first.') from error
    if not isinstance(document, dict):
        raise RuntimeError(f'{path} must contain a YAML mapping')
    return document


def _ipv4(value, label):
    try:
        address = ipaddress.IPv4Address(str(value).strip())
    except ipaddress.AddressValueError as error:
        raise RuntimeError(f'Invalid {label} IP address: {value!r}') from error
    if address.is_unspecified or address.is_multicast or str(address) == '255.255.255.255':
        raise RuntimeError(f'Invalid {label} unicast IP address: {value!r}')
    return str(address)


def load_openflex_sensor_configs(camera_path, lidar_path, *, start_camera=True, start_livox=True):
    """Use the deployment center's two YAML files; read only enabled devices.

    Livox selects by device IP. The optional full serial_no is an identity
    record; it is never inferred from the IP or the last two serial digits.
    """
    inventory = {}
    if start_camera:
        document = _read_yaml(camera_path)
        cameras = document.get('cameras')
        base = cameras.get('base') if isinstance(cameras, dict) else None
        if not isinstance(base, dict):
            raise RuntimeError(f'{camera_path} must define cameras.base.serial_no')
        serial = _serial(base.get('serial_no'), 'cameras.base')
        for role, camera in cameras.items():
            if role != 'base' and isinstance(camera, dict) and camera.get('serial_no'):
                if _serial(camera['serial_no'], f'cameras.{role}') == serial:
                    raise RuntimeError(f'cameras.base serial_no is also assigned to cameras.{role}')
        inventory['chassis_camera'] = {'serial_no': serial}
    if start_livox:
        document = _read_yaml(lidar_path)
        host = document.get('host_network')
        lidars = document.get('lidars')
        lidar = lidars.get('mid360') if isinstance(lidars, dict) else None
        if not isinstance(host, dict) or not isinstance(lidar, dict):
            raise RuntimeError(f'{lidar_path} must define host_network.ip and lidars.mid360.device_ip')
        host_ip = _ipv4(host.get('ip'), 'host_network')
        device_ip = _ipv4(lidar.get('device_ip'), 'mid360')
        if host_ip == device_ip:
            raise RuntimeError('host_network.ip and mid360.device_ip must be different')
        serial = _serial(lidar['serial_no'], 'mid360') if lidar.get('serial_no') else ''
        inventory['mid360'] = {'serial_no': serial, 'ip': device_ip, 'host_ip': host_ip}
    return inventory


def resolve_hardware_inventory(camera_path, lidar_path, *, start_camera=True, start_livox=True):
    if not start_camera and not start_livox:
        return {}
    return load_openflex_sensor_configs(
        camera_path, lidar_path, start_camera=start_camera, start_livox=start_livox)


def sensor_launch_arguments():
    """Evaluate the current user's home at launch time, independent of install path."""
    from launch.actions import DeclareLaunchArgument

    config_dir = Path.home() / '.openflex'
    return [
        DeclareLaunchArgument('camera_config', default_value=str(config_dir / 'cameras_config.yaml'),
                              description='Deployment camera YAML; binds cameras.base.serial_no.'),
        DeclareLaunchArgument('lidar_config', default_value=str(config_dir / 'lidar_config.yaml'),
                              description='Deployment lidar YAML; host IP and MID-360 device IP.'),
        DeclareLaunchArgument('check_camera_connected', default_value='true'),
    ]


def realsense_serial_param(serial):
    """Keep the RealSense ROS serial_no parameter typed as a string."""
    return '_' + _serial(serial, 'chassis_camera')


def parse_enumerated_serials(output):
    serials = []
    header_seen = False
    for line in output.splitlines():
        if 'Serial Number' in line:
            header_seen = True
            continue
        tokens = line.split()
        if header_seen and len(tokens) >= 3:
            serials.append(tokens[-2].strip())
    return serials


def require_camera_connected(serial, connected=None):
    """Fail unless rs-enumerate-devices reports the requested camera once."""
    if connected is None:
        tool = shutil.which('rs-enumerate-devices')
        if tool is None:
            raise RuntimeError('rs-enumerate-devices not found; cannot verify chassis camera SN')
        result = subprocess.run(
            [tool, '-s'], capture_output=True, text=True, timeout=15.0, check=False)
        if result.returncode:
            raise RuntimeError('rs-enumerate-devices failed: ' + result.stderr.strip())
        connected = parse_enumerated_serials(result.stdout)
    count = list(connected).count(serial)
    if count == 1:
        return
    if count == 0:
        found = ', '.join(sorted(set(connected))) or 'none'
        raise RuntimeError(
            f'chassis_camera serial {serial} is not connected (found: {found})')
    raise RuntimeError(f'chassis_camera serial {serial} is enumerated {count} times')


def write_livox_driver_config(inventory, output_dir=None):
    """Generate the driver's JSON from user IPs and device-independent protocol defaults."""
    host_ip = _ipv4(inventory['mid360']['host_ip'], 'host_network')
    device_ip = _ipv4(inventory['mid360']['ip'], 'mid360')
    if host_ip == device_ip:
        raise RuntimeError('host_network.ip and mid360.device_ip must be different')
    ports = {'cmd_data': 56100, 'push_msg': 56200, 'point_data': 56300,
             'imu_data': 56400, 'log_data': 56500}
    host_info = {f'{name}_port': port + 1 for name, port in ports.items()}
    host_info.update({f'{name}_ip': host_ip if name != 'log_data' else '' for name in ports})
    config = {
        'lidar_summary_info': {'lidar_type': 8},
        'Mid360s': {
            'lidar_net_info': {f'{name}_port': port for name, port in ports.items()},
            'host_net_info': host_info,
        },
        'lidar_configs': [{
            'ip': device_ip, 'pcl_data_type': 3, 'pattern_mode': 0,
            'extrinsic_parameter': {'roll': 0.0, 'pitch': 0.0, 'yaw': 0.0,
                                    'x': 0, 'y': 0, 'z': 0},
        }],
    }

    if output_dir is None:
        ros_home = Path(os.environ.get('ROS_HOME', Path.home() / '.ros')).expanduser()
        output_dir = ros_home / 'openflex_rtabmap'
    output_dir = Path(output_dir)
    output_dir.mkdir(parents=True, exist_ok=True)
    ip_suffix = device_ip.replace('.', '_') + '_host_' + host_ip.replace('.', '_')
    output_path = output_dir / f'MID360_config_{ip_suffix}.json'
    temporary_path = output_path.with_name(f'{output_path.name}.{os.getpid()}.tmp')
    try:
        with temporary_path.open('w', encoding='utf-8') as stream:
            json.dump(config, stream, indent=2)
            stream.write('\n')
        os.replace(temporary_path, output_path)
    finally:
        if temporary_path.exists():
            temporary_path.unlink()
    return str(output_path)
