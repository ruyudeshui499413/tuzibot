"""Gazebo 逐笼投喂与单端回仓的完整任务演示。"""

from pathlib import Path
from tempfile import TemporaryDirectory

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, RegisterEventHandler, Shutdown
from launch.event_handlers import OnShutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from tuzibot_simulation.mission_world import build_mission
from tuzibot_simulation.simulation import PREFIX


def launch_mission(context):
    width = LaunchConfiguration('aisle_width').perform(context)
    rows = LaunchConfiguration('rows').perform(context)
    paused = LaunchConfiguration('paused').perform(context) == 'true'
    gui = LaunchConfiguration('gui').perform(context) == 'true'
    share = Path(get_package_share_directory('tuzibot_description'))
    work = TemporaryDirectory(prefix='tuzibot-barn-mission-')
    world, route = build_mission(share, Path(work.name), width, rows, paused)
    command = ['ign', 'gazebo', '-v', '2']
    if not paused:
        command.append('-r')
    if not gui:
        command.append('-s')
    command.append(str(world))
    poses = '/world/rabbit_barn/dynamic_pose/info'
    return [
        RegisterEventHandler(OnShutdown(on_shutdown=lambda *_: work.cleanup())),
        ExecuteProcess(cmd=command, output='screen', on_exit=Shutdown()),
        Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen', arguments=[
            '/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock',
            f'{poses}@tf2_msgs/msg/TFMessage[ignition.msgs.Pose_V',
            f'{PREFIX}/cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist',
            f'{PREFIX}/debug_image@sensor_msgs/msg/Image]ignition.msgs.Image',
        ]),
        Node(package='tuzibot_simulation', executable='barn_mission', namespace=PREFIX.strip('/'),
             parameters=[{'route': route, 'use_sim_time': True}],
             remappings=[('world_pose', poses)], output='screen'),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('aisle_width', default_value='1.0', description='过道净宽（米）'),
        DeclareLaunchArgument('rows', default_value='2', choices=['2', '3', '4']),
        DeclareLaunchArgument('gui', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('paused', default_value='false', choices=['true', 'false']),
        OpaqueFunction(function=launch_mission),
    ])
