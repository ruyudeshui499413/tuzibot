"""启动兔棚路线规划节点及可选测试界面。"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true', choices=['true', 'false']),
        Node(package='tuzibot_barn_planner', executable='barn_planner', namespace='barn_planner', output='screen'),
        Node(package='tuzibot_barn_planner', executable='barn_planner_gui', namespace='barn_planner',
             condition=IfCondition(LaunchConfiguration('gui')), output='screen'),
    ])
