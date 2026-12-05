"""启动双轮底盘控制，实车硬件和差速控制器初始均不使能。"""

from math import isfinite
from pathlib import Path
from xml.etree import ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, SetLaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterFile
import xacro


ARGUMENTS = {
    'use_mock_hardware': 'true',
    'can_interface': 'can0',
    'can_mode': 'pdo',
    'node_id': '5',
    'left_direction': 'unset',
    'right_direction': 'unset',
    'left_counts_per_revolution': '16384',
    'right_counts_per_revolution': '16384',
    'max_wheel_rpm': '10',
    'driver_acceleration_ms': 'auto',
    'driver_deceleration_ms': 'auto',
    'driver_speed_kp': 'auto',
    'driver_speed_ki': 'auto',
    'driver_speed_smoothing': 'auto',
    'enable_parking': 'false',
    'cmd_vel_topic': '/cmd_vel',
    'wheel_separation': 'auto',
    'wheel_radius': 'auto',
}

# 本车驱动器的运行配置。
ZLAC8015D_DEFAULTS = {
    'driver_acceleration_ms': '100',
    'driver_deceleration_ms': '100',
    'driver_speed_kp': '280',
    'driver_speed_ki': '2000',
    'driver_speed_smoothing': 'keep',
}


def wheel_geometry(description, settings):
    robot = ET.fromstring(description)
    left, right = (
        robot.find(f"joint[@name='{side}_wheel_joint']/origin").get('xyz').split()
        for side in ('left', 'right')
    )
    tire = robot.find("link[@name='left_drive_wheel']/collision[@name='tire']/geometry/cylinder")
    nominal = {'wheel_separation': float(left[1]) - float(right[1]),
               'wheel_radius': float(tire.get('radius'))}
    geometry = []
    for name, value in nominal.items():
        if settings[name] != 'auto':
            value = float(settings[name])
        if not isfinite(value) or value <= 0.0:
            raise ValueError(f'{name} 须为 auto 或大于零的米制数值')
        geometry.append(SetLaunchConfiguration(name, str(value)))
    return geometry


def create_nodes(context):
    settings = {name: context.launch_configurations[name] for name in ARGUMENTS}
    for name, value in ZLAC8015D_DEFAULTS.items():
        if settings[name] == 'auto':
            settings[name] = value
    mock = settings['use_mock_hardware']
    mode = settings['can_mode']
    if mode not in ('sdo', 'pdo'):
        raise ValueError('can_mode 须为 sdo 或 pdo')
    if mock not in ('true', 'false'):
        raise ValueError('use_mock_hardware 须为 true 或 false')
    if mock == 'false' and any(settings[f'{side}_direction'] not in ('1', '-1')
                               for side in ('left', 'right')):
        raise ValueError('实车启动须根据轮向标定填写 left_direction 和 right_direction')

    share = Path(get_package_share_directory('tuzibot_base_hardware'))
    description = xacro.process_file(str(share / 'urdf/base_control.urdf.xacro'), mappings=settings).toxml()
    geometry = wheel_geometry(description, settings)
    controller_parameters = [
        ParameterFile(share / 'config/controllers.yaml', allow_substs=True),
        {'update_rate': 100 if mode == 'pdo' else 50},
    ]
    diff_drive_args = ['diff_drive_controller']
    if mock == 'false':
        controller_parameters.append({
            'hardware_components_initial_state.inactive': ['TuzibotBase'],
        })
        diff_drive_args.append('--inactive')
    return [
        *geometry,
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': description}], output='screen'),
        Node(package='controller_manager', executable='ros2_control_node',
             parameters=controller_parameters, output='screen',
             remappings=[('~/robot_description', '/robot_description'),
                         ('/diff_drive_controller/cmd_vel_unstamped', settings['cmd_vel_topic'])]),
        Node(package='controller_manager', executable='spawner',
             arguments=['joint_state_broadcaster'], output='screen'),
        Node(package='controller_manager', executable='spawner',
             arguments=diff_drive_args, output='screen'),
    ]


def generate_launch_description():
    return LaunchDescription([
        *(DeclareLaunchArgument(name, default_value=value) for name, value in ARGUMENTS.items()),
        OpaqueFunction(function=create_nodes),
    ])
