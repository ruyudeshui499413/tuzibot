"""在兔棚直道运行基于 Gazebo 相机的闭环巡线。"""

from pathlib import Path
from tempfile import TemporaryDirectory

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, RegisterEventHandler, Shutdown
from launch.event_handlers import OnShutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from tuzibot_simulation.simulation import CAMERA, PREFIX, build_world


def launch_demo(context):
    direction = LaunchConfiguration('direction').perform(context)
    color = LaunchConfiguration('color').perform(context)
    speed = float(LaunchConfiguration('speed').perform(context))
    width = LaunchConfiguration('aisle_width').perform(context)
    gui = LaunchConfiguration('gui').perform(context) == 'true'
    paused = LaunchConfiguration('paused').perform(context) == 'true'
    share = Path(get_package_share_directory('tuzibot_description'))
    work = TemporaryDirectory(prefix='tuzibot-line-follow-')
    path = build_world(share, Path(work.name), width, direction, paused, color)
    command = ['ign', 'gazebo', '-v', '2']
    if not paused:
        command.append('-r')
    if not gui:
        command.append('-s')
    command.append(str(path))
    image = f'{PREFIX}/{direction}/image'
    return [
        RegisterEventHandler(OnShutdown(on_shutdown=lambda *_: work.cleanup())),
        ExecuteProcess(cmd=command, output='screen', on_exit=Shutdown()),
        Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen', arguments=[
            '/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock',
            f'{image}@sensor_msgs/msg/Image[ignition.msgs.Image',
            f'{PREFIX}/cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist',
            f'{PREFIX}/odom@nav_msgs/msg/Odometry[ignition.msgs.Odometry',
            f'{PREFIX}/debug_image@sensor_msgs/msg/Image]ignition.msgs.Image',
        ]),
        Node(package='tuzibot_line_follow', executable='line_follow', namespace=PREFIX.strip('/'),
             parameters=[CAMERA, {'direction': direction, 'guide_color': color, 'speed': speed, 'use_sim_time': True}],
             remappings=[('image', image)], output='screen'),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('aisle_width', default_value='1.0', description='过道净宽（米）'),
        DeclareLaunchArgument('direction', default_value='forward', choices=['forward', 'reverse']),
        DeclareLaunchArgument('color', default_value='yellow', choices=['yellow', 'blue']),
        DeclareLaunchArgument('speed', default_value='0.50', description='直道速度（米每秒）'),
        DeclareLaunchArgument('gui', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('paused', default_value='false', choices=['true', 'false']),
        OpaqueFunction(function=launch_demo),
    ])
