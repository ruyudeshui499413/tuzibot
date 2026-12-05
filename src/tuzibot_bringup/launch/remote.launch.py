"""启动远程调试。控制入口使用独立话题，避免与巡线命令并用。"""
import json
from pathlib import Path
import subprocess

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

from tuzibot_remote.gateway import COMMAND_TOPIC
from tuzibot_remote.ble_control import GEARS, WHEEL_RPM


def nodes(context):
    options = context.launch_configurations
    mode = options['mode']
    transport = options['transport']
    arm_on_ble = options['arm_on_ble'] == 'true'
    if arm_on_ble and (mode not in ('hardware', 'vcan') or transport != 'ble' or options['enable_drive'] != 'true'):
        raise ValueError('蓝牙自动使能需要硬件模式和已开启的蓝牙遥控')
    speed = float(options['ble_max_speed'])
    wheel_limit = WHEEL_RPM[GEARS.index(speed)] if transport == 'ble' else 10
    slow_hardware_ble = mode == 'hardware' and transport == 'ble' and speed == 0.2
    deceleration = options['driver_deceleration_ms']
    if deceleration == 'auto':
        deceleration = '35' if slow_hardware_ble else '0'
    actions = []
    if mode != 'gazebo':
        can_interface = options['can_interface']
        if can_interface == 'auto':
            can_interface = 'vcan0' if mode == 'vcan' else 'can0'
        if mode == 'vcan':
            link = subprocess.run(
                ['ip', '-details', '-json', 'link', 'show', 'dev', can_interface],
                check=False, capture_output=True, text=True,
            )
            if link.returncode or json.loads(link.stdout)[0].get('linkinfo', {}).get('info_kind') != 'vcan':
                raise ValueError(f'虚拟 CAN 模式需要 Linux vcan 接口：{can_interface}')
        base = Path(get_package_share_directory('tuzibot_base_hardware')) / 'launch/base_control.launch.py'
        actions.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(str(base)), launch_arguments={
            'use_mock_hardware': 'true' if mode == 'mock' else 'false',
            'cmd_vel_topic': COMMAND_TOPIC,
            'can_interface': can_interface,
            'can_mode': options['can_mode'],
            'node_id': options['node_id'],
            'max_wheel_rpm': str(wheel_limit),
            'driver_acceleration_ms': options['driver_acceleration_ms'],
            'driver_deceleration_ms': deceleration,
            'driver_speed_kp': options['driver_speed_kp'],
            'driver_speed_ki': options['driver_speed_ki'],
            'driver_speed_smoothing': options['driver_speed_smoothing'],
            'enable_parking': 'true' if mode == 'hardware' and transport == 'ble' else 'false',
            'left_direction': options['left_direction'],
            'right_direction': options['right_direction'],
            'wheel_separation': options['wheel_separation'],
            'wheel_radius': options['wheel_radius'],
        }.items()))
    actions.extend([
        Node(package='tuzibot_barn_planner', executable='barn_planner', namespace='barn_planner', output='screen'),
        Node(
            package='tuzibot_remote', executable='gateway', output='screen',
            on_exit=Shutdown() if arm_on_ble else None,
            parameters=[{
                'mode': mode,
                'transport': transport,
                'ble_max_speed': speed,
                'ble_control_hz': 100 if options['can_mode'] == 'pdo' else 50,
                'ble_adapter': options['ble_adapter'],
                'arm_on_ble': arm_on_ble,
                'relay_enabled': options['relay_enabled'] == 'true',
                'enable_drive': mode == 'mock' or options['enable_drive'] == 'true',
                'odom_topic': '/tuzibot_sim/odom' if mode == 'gazebo' else '/diff_drive_controller/odom',
                **{name: options[name] for name in ('front_topic', 'rear_topic', 'guide_topic')},
            }],
        ),
    ])
    if arm_on_ble:
        actions.append(Node(
            package='tuzibot_bringup', executable='arm_on_ble.py', output='screen',
            parameters=[{'can_interface': can_interface, 'node_id': int(options['node_id']),
                         'can_device': options['can_device']}],
        ))
    if options['imu_port']:
        actions.append(Node(
            package='tuzibot_imu', executable='wit_imu', output='screen',
            parameters=[{'port': options['imu_port'], 'baud': int(options['imu_baud']),
                         'x_direction': options['imu_x_direction']}],
        ))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='mock', choices=['mock', 'vcan', 'hardware', 'gazebo']),
        DeclareLaunchArgument('enable_drive', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('arm_on_ble', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('transport', default_value='cloud', choices=['cloud', 'ble']),
        DeclareLaunchArgument('ble_max_speed', default_value='0.2', choices=['0.2', '0.5', '1.0']),
        DeclareLaunchArgument('ble_adapter', default_value='hci0'),
        DeclareLaunchArgument('relay_enabled', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('can_interface', default_value='auto'),
        DeclareLaunchArgument('can_mode', default_value='sdo', choices=['sdo', 'pdo']),
        DeclareLaunchArgument('can_device', default_value='',
                              description='自动使能时核验的 CANable 稳定设备路径。'),
        DeclareLaunchArgument('node_id', default_value='5'),
        DeclareLaunchArgument('left_direction', default_value='unset'),
        DeclareLaunchArgument('right_direction', default_value='unset'),
        DeclareLaunchArgument('driver_acceleration_ms', default_value='auto',
                              description='驱动器加速时间，毫秒。auto 使用底盘启动配置，0 沿用驱动器原值。'),
        DeclareLaunchArgument('driver_deceleration_ms', default_value='auto',
                              description='驱动器减速时间，毫秒。auto 对 0.2 m/s 实车蓝牙使用 35，其余沿用原值。'),
        DeclareLaunchArgument('driver_speed_kp', default_value='auto',
                              description='驱动器速度环 Kp。auto 使用底盘配置，keep 沿用驱动器原值。'),
        DeclareLaunchArgument('driver_speed_ki', default_value='auto',
                              description='驱动器速度环 Ki。auto 使用底盘配置，keep 沿用驱动器原值。'),
        DeclareLaunchArgument('driver_speed_smoothing', default_value='auto',
                              description='驱动器速度平滑系数。auto 使用底盘配置，keep 沿用驱动器原值。'),
        DeclareLaunchArgument('wheel_separation', default_value='auto', description='实测轮距，米。auto 使用模型值。'),
        DeclareLaunchArgument('wheel_radius', default_value='auto', description='实测有效轮半径，米。auto 使用模型值。'),
        DeclareLaunchArgument('front_topic', default_value='/tuzibot_sim/forward/image'),
        DeclareLaunchArgument('rear_topic', default_value='/tuzibot_sim/reverse/image'),
        DeclareLaunchArgument('guide_topic', default_value='/tuzibot_sim/debug_image'),
        DeclareLaunchArgument('imu_port', default_value=''),
        DeclareLaunchArgument('imu_baud', default_value='115200'),
        DeclareLaunchArgument('imu_x_direction', default_value='unknown',
                              choices=['unknown', 'front', 'left', 'rear', 'right']),
        OpaqueFunction(function=nodes),
    ])
