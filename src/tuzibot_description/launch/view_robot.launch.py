from pathlib import Path
from xml.etree import ElementTree

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro


def preview_nodes(context):
    share = Path(get_package_share_directory('tuzibot_description'))
    mounts = {}
    for tier in ('lower', 'upper'):
        name = f'{tier}_head_z'
        value = LaunchConfiguration(name).perform(context)
        if value:
            mounts[name] = value
    model = xacro.process_file(
        str(share / 'urdf' / 'feeding_robot.urdf.xacro'), mappings=mounts
    ).toxml()
    robot = ElementTree.fromstring(model)
    namespace = 'tuzibot_preview'
    tf_topics = [('/tf', 'tf'), ('/tf_static', 'tf_static')]
    joint_gui = LaunchConfiguration('joint_gui')
    joint_defaults = {}
    for tier in ('lower', 'upper'):
        for motion in ('yaw', 'extension'):
            name = f'{tier}_{motion}'
            joint_name = f'{tier}_chute_{motion}_joint'
            limit = robot.find(f"joint[@name='{joint_name}']/limit")
            lower, upper = float(limit.get('lower')), float(limit.get('upper'))
            position = float(LaunchConfiguration(name).perform(context))
            if not lower <= position <= upper:
                raise ValueError(f'{name}={position} 超出关节范围 [{lower}, {upper}]')
            joint_defaults[f'zeros.{joint_name}'] = position

    return [
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            namespace=namespace,
            parameters=[{'robot_description': model}],
            remappings=tf_topics,
        ),
        Node(
            package='joint_state_publisher_gui',
            executable='joint_state_publisher_gui',
            namespace=namespace,
            parameters=[joint_defaults],
            condition=IfCondition(joint_gui),
        ),
        Node(
            package='joint_state_publisher',
            executable='joint_state_publisher',
            namespace=namespace,
            parameters=[joint_defaults],
            condition=UnlessCondition(joint_gui),
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            namespace=namespace,
            arguments=['-d', str(share / 'rviz' / 'structure.rviz')],
            remappings=tf_topics,
            condition=IfCondition(LaunchConfiguration('rviz')),
            output='screen',
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true', description='打开 RViz 结构视图'),
        DeclareLaunchArgument('joint_gui', default_value='true', description='打开关节滑块'),
        DeclareLaunchArgument('lower_yaw', default_value='0.0', description='下层导槽初始转角（弧度）'),
        DeclareLaunchArgument('upper_yaw', default_value='0.0', description='上层导槽初始转角（弧度）'),
        DeclareLaunchArgument('lower_extension', default_value='0.0', description='下层导槽单级初始位移（米）'),
        DeclareLaunchArgument('upper_extension', default_value='0.0', description='上层导槽单级初始位移（米）'),
        DeclareLaunchArgument('lower_head_z', default_value='', description='下层投料头安装高度（米），留空使用 Xacro 默认值'),
        DeclareLaunchArgument('upper_head_z', default_value='', description='上层投料头安装高度（米），留空使用 Xacro 默认值'),
        OpaqueFunction(function=preview_nodes),
    ])
