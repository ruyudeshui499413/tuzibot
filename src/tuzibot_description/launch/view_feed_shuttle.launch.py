"""Preview the interchangeable feed shuttle with manual RViz joints."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
import xacro


def generate_launch_description():
    share = Path(get_package_share_directory('tuzibot_description'))
    description = xacro.process_file(str(share / 'urdf' / 'feed_shuttle.urdf.xacro')).toxml()
    namespace = 'tuzibot_shuttle'
    tf_topics = [('/tf', 'tf'), ('/tf_static', 'tf_static')]

    return LaunchDescription([
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            namespace=namespace,
            parameters=[{'robot_description': description}],
            remappings=tf_topics,
        ),
        Node(
            package='joint_state_publisher_gui',
            executable='joint_state_publisher_gui',
            namespace=namespace,
            parameters=[{'zeros.feed_shuttle_extension_joint': 0.12}],
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            namespace=namespace,
            arguments=['-d', str(share / 'rviz' / 'feed_shuttle.rviz')],
            remappings=tf_topics,
        ),
    ])
