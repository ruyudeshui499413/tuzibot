"""Open a standalone reciprocating bucket with an automatic or manual RViz demo."""

from pathlib import Path
from tempfile import TemporaryDirectory
from xml.etree import ElementTree

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnShutdown
from launch_ros.actions import Node
import xacro
import yaml


CAMERAS = {
    'overview': (3.85, (-0.29, 0.09, 1.20), 0.20, 1.16),
    'top': (1.25, (-0.27, 0.11, 2.05), 0.26, 1.31),
    'bottom': (1.27, (-0.19, 0.03, 0.44), 0.32, 1.05),
}


def preview(context):
    options = context.launch_configurations
    manual = options['mode'] == 'manual'
    axis = options['axis']
    namespace = f"tuzibot_bucket_{options['mode']}"
    if axis != 'module50':
        namespace += f'_{axis}'
    share = Path(get_package_share_directory('tuzibot_description'))
    description = xacro.process_file(
        str(share / 'urdf/bucket_elevator_demo.urdf.xacro'), mappings={'axis': axis},
    ).toxml()
    robot = ElementTree.fromstring(description)
    lift = robot.find("joint[@name='bucket_lift_joint']")
    stroke = float(lift.find('limit').get('upper'))
    zero_z = float(lift.find('origin').get('xyz').split()[2])
    entry = robot.find("joint[@name='cam_engagement_height_mount']/origin")
    cam_start = float(entry.get('xyz').split()[2]) - zero_z
    max_angle = float(robot.find("joint[@name='bucket_tip_joint']/limit").get('lower'))
    initial = {'bottom': 0.0, 'middle': stroke / 2, 'cam': cam_start, 'top': stroke}[options['start']]
    tf_topics = [('/tf', 'tf'), ('/tf_static', 'tf_static')]

    actions = [
        Node(package='robot_state_publisher', executable='robot_state_publisher', namespace=namespace,
             parameters=[{'robot_description': description}], remappings=tf_topics, output='screen'),
        Node(package='tuzibot_description', executable='bucket_elevator_demo.py', namespace=namespace,
             parameters=[{'stroke': stroke, 'cam_start': cam_start, 'max_angle': max_angle,
                          'manual': manual, 'initial_lift': initial}], output='screen'),
    ]
    if manual:
        # Hide the independent tilt slider. The animation replaces its placeholder
        # value with the nonlinear angle imposed by the fixed cam.
        actions.append(Node(
            package='joint_state_publisher_gui', executable='joint_state_publisher_gui',
            namespace=namespace, remappings=[('joint_states', 'lift_input')],
            parameters=[{'zeros.bucket_lift_joint': initial,
                         'dependent_joints.bucket_tip_joint.parent': 'bucket_lift_joint',
                         'dependent_joints.bucket_tip_joint.factor': 0.0}], output='screen',
        ))

    if options['rviz'] == 'true':
        config = yaml.safe_load((share / 'rviz/bucket_elevator_demo.rviz').read_text(encoding='utf-8'))
        manager = config['Visualization Manager']
        manager['Displays'][1]['Description Topic']['Value'] = f'/{namespace}/robot_description'
        manager['Displays'][2]['Topic']['Value'] = f'/{namespace}/bucket_markers'
        distance, focus, pitch, yaw = CAMERAS[options['camera']]
        manager['Views']['Current'].update({
            'Distance': distance, 'Focal Point': dict(zip('XYZ', focus)), 'Pitch': pitch, 'Yaw': yaw,
        })
        work = TemporaryDirectory(prefix='tuzibot-bucket-rviz-')
        rviz_path = Path(work.name) / f'bucket_elevator_{axis}.rviz'
        rviz_path.write_text(yaml.safe_dump(config, sort_keys=False), encoding='utf-8')
        actions.append(RegisterEventHandler(OnShutdown(on_shutdown=lambda *_: work.cleanup())))
        actions.append(Node(package='rviz2', executable='rviz2', namespace=namespace, remappings=tf_topics,
                            arguments=['-d', str(rviz_path)], output='screen'))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('axis', default_value='module50', choices=['module50', 'module45', 'custom'],
                              description='50 mm 或 45 mm 同步带模组外形，或原双导轨自组方案'),
        DeclareLaunchArgument('mode', default_value='cycle', choices=['cycle', 'manual'],
                              description='循环演示或用一个滑块控制往复升降'),
        DeclareLaunchArgument('start', default_value='bottom', choices=['bottom', 'middle', 'cam', 'top'],
                              description='手动模式初始位置'),
        DeclareLaunchArgument('camera', default_value='overview', choices=list(CAMERAS),
                              description='全景、上端翻斗特写、下端接料特写'),
        DeclareLaunchArgument('rviz', default_value='true', choices=['true', 'false'],
                              description='是否开启 RViz 窗口'),
        OpaqueFunction(function=preview),
    ])
