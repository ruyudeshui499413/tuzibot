"""Open the standard-parts, one-layer feeder demonstration in RViz."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro


def preview_nodes(context):
    share = Path(get_package_share_directory('tuzibot_description'))
    description = xacro.process_file(str(share / 'urdf/stock_feeder_demo.urdf.xacro')).toxml()
    namespace = 'tuzibot_stock_feeder'
    tf_topics = [('/tf', 'tf'), ('/tf_static', 'tf_static')]
    extension = 0.355 if LaunchConfiguration('pose').perform(context) == 'feeding' else 0.0
    return [
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             namespace=namespace, remappings=tf_topics,
             parameters=[{'robot_description': description}]),
        Node(package='joint_state_publisher_gui', executable='joint_state_publisher_gui',
             namespace=namespace, parameters=[{'zeros.nozzle_extension_joint': extension}]),
        Node(package='tuzibot_description', executable='stock_feeder_hose.py',
             namespace=namespace, remappings=tf_topics),
        Node(package='rviz2', executable='rviz2', namespace=namespace, remappings=tf_topics,
             arguments=['-d', str(share / 'rviz/stock_feeder.rviz')]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('pose', default_value='feeding', choices=['feeding', 'stowed']),
        OpaqueFunction(function=preview_nodes),
    ])
