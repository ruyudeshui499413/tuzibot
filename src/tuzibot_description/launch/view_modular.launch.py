"""Inspect the modular feeder and its major assemblies in ROS 2 RViz."""

from math import isfinite, pi
from pathlib import Path
from tempfile import TemporaryDirectory
from xml.etree import ElementTree

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnShutdown
from launch_ros.actions import Node
import xacro
import yaml


VIEWS = {
    # Orbit distance and focal point (metres).
    'robot': (3.55, (0.01, 0, 1.16)),
    'frame': (3.45, (0.02, 0.03, 1.19)),
    'feed_test': (3.78, (0.02, 0.31, 1.27)),
    'dock': (4.35, (-0.53, 0, 1.15)),
    'station': (4.00, (0, 0, 1.13)),
    'chassis': (1.87, (0, 0, 0.16)),
    'main_hopper': (1.93, (0, 0, 0.35)),
    'elevator': (3.49, (0, 0, 1.03)),
    'buffer': (1.24, (0.10, 0, 2.02)),
    'metering': (1.96, (0, 0, 1.63)),
    'feeder': (1.25, (0.025, 0.36, 0.28)),
    'cassette': (0.78, (0, 0, 0.06)),
    'sensors': (3.30, (0, 0, 1.0)),
    'cage': (4.40, (0, 0, 0.78)),
}
POSES = ['stowed', 'feeding', 'lower', 'upper', 'loading', 'lifted', 'tipping']


def start_positions(robot, pose):
    joints = {joint.get('name'): joint for joint in robot.findall('joint')}
    mounting = {joint.find('child').get('link'): joint for joint in joints.values()}
    defaults = {}
    notices = []

    def y_at_zero(link):
        y = 0.0
        while link in mounting:
            joint = mounting[link]
            # 工装、模组和零位滑台之间只有平移。
            y += float(joint.find('origin').get('xyz').split()[1])
            link = joint.find('parent').get('link')
        return y

    def set_position(name, position):
        joint = joints.get(name)
        if joint is not None:
            limit = joint.find('limit')
            if not float(limit.get('lower')) <= position <= float(limit.get('upper')):
                raise ValueError(f'{name} 初值 {position} 超出模型行程')
            defaults[f'zeros.{name}'] = position

    if pose in ('feeding', 'lower', 'upper'):
        for level, extension in (('lower', 0.487), ('upper', 0.375)):
            if pose in ('feeding', level):
                if f'{level}_nozzle_mount' in mounting:
                    extension = 0.410
                    if f'{level}_nozzle_target' in mounting:
                        requested = abs(y_at_zero(f'{level}_nozzle_target')-y_at_zero(f'{level}_drop'))
                        limit = float(joints[f'{level}_reach_joint'].find('limit').get('upper'))*3
                        extension = min(requested, limit)
                        label = '下层' if level == 'lower' else '上层'
                        if requested > limit:
                            notices.append(LogInfo(msg=f'{label}目标需伸出 {requested*1000:.0f} mm。'
                                                       f'演示止于 {limit*1000:.0f} mm，离目标差 {(requested-limit)*1000:.0f} mm。'))
                        else:
                            notices.append(LogInfo(msg=f'{label}竖直落料口预览伸出 {extension*1000:.0f} mm。'))
                set_position(f'{level}_reach_joint', extension / 3)
                gate = joints.get(f'{level}_gate_joint')
                if gate is not None:
                    set_position(f'{level}_gate_joint', float(gate.find('limit').get('upper')))
    if pose == 'loading' and 'bucket_load_spout_joint' in joints:
        spout_limit = joints['bucket_load_spout_joint'].find('limit')
        set_position('bucket_load_spout_joint', float(spout_limit.get('upper')))
    if pose in ('lifted', 'tipping') and 'bucket_lift_joint' in joints:
        lift_limit = joints['bucket_lift_joint'].find('limit')
        set_position('bucket_lift_joint', float(lift_limit.get('upper')))
        if pose == 'tipping':
            set_position('bucket_tip_joint', -1.42)
            set_position('bucket_gate_joint', 0.82)
    return defaults, notices


def create_preview(context):
    mappings = {
        name: context.launch_configurations[name]
        for name in ('view', 'layout', 'feed_side', 'lower_cassette', 'buffer_outlets',
                     'lower_rim_z', 'upper_rim_z', 'upper_feeder', 'aisle_width', 'lower_compartment')
    }
    view = mappings['view']
    prototype = mappings['layout'] == 'prototype' or view == 'frame'
    if prototype and mappings['upper_rim_z'] == 'auto':
        upper_z = 1.36 if mappings['upper_feeder'] == 'white' else 1.34
    else:
        upper_z = 1.6 if mappings['upper_rim_z'] == 'auto' else float(mappings['upper_rim_z'])
    lower_z = (0.8 if prototype else 1.0) if mappings['lower_rim_z'] == 'auto' else float(mappings['lower_rim_z'])
    aisle = float(mappings['aisle_width'])
    if not (isfinite(lower_z) and isfinite(upper_z) and 0.30 < lower_z < upper_z < 3.0):
        raise ValueError('食盒标高须满足 0.30 < lower_rim_z < upper_rim_z < 3.0 m')
    if not isfinite(aisle) or aisle <= 0:
        raise ValueError('过道净宽必须为正数')

    pose = context.launch_configurations['pose']
    if view == 'feed_test' and mappings['layout'] == 'prototype':
        # 上层单盒与下层共用筒错开半个笼位，需分别停车展示。
        if pose == 'feeding':
            pose = 'lower'
        mappings['fixture_target'] = 'upper' if pose == 'upper' else 'lower'
    namespace = f'tuzibot_v2_{view}'
    share = Path(get_package_share_directory('tuzibot_description'))
    source = share / 'urdf/modular_feeder.urdf.xacro'
    model = xacro.process_file(str(source), mappings=mappings).toxml()
    robot = ElementTree.fromstring(model)
    defaults, notices = start_positions(robot, pose)
    tf_topics = [('/tf', 'tf'), ('/tf_static', 'tf_static')]
    nodes = [
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             namespace=namespace, parameters=[{'robot_description': model}], remappings=tf_topics, output='screen'),
    ]
    movable = any(joint.get('type') != 'fixed' for joint in robot.findall('joint'))
    if movable:
        gui = context.launch_configurations['joint_gui'] == 'true'
        publisher = 'joint_state_publisher_gui' if gui else 'joint_state_publisher'
        nodes.append(Node(package=publisher, executable=publisher, namespace=namespace, parameters=[defaults], output='screen'))

    if context.launch_configurations['rviz'] == 'true':
        work = TemporaryDirectory(prefix='tuzibot-v2-rviz-')
        config = yaml.safe_load((share / 'rviz/modular.rviz').read_text(encoding='utf-8'))
        manager = config['Visualization Manager']
        manager['Displays'][1]['Description Topic']['Value'] = f'/{namespace}/robot_description'
        links = {link.get('name') for link in robot.findall('link')}
        hose_tiers = [tier for tier in ('lower', 'upper') if f'{tier}_hose_nozzle' in links]
        if hose_tiers:
            nodes.append(Node(
                package='tuzibot_description', executable='stock_feeder_hose.py', namespace=namespace,
                remappings=tf_topics, parameters=[{
                    'reference_frame': 'base_link', 'outer_diameter': 0.042, 'compact_curve': True,
                    'inlet_frames': [f'{tier}_hose_inlet' for tier in hose_tiers],
                    'nozzle_frames': [f'{tier}_hose_nozzle' for tier in hose_tiers],
                }], output='screen',
            ))
            manager['Displays'].append({
                'Class': 'rviz_default_plugins/MarkerArray', 'Name': 'Flexible feed hoses',
                'Topic': {'Value': f'/{namespace}/hose', 'Depth': 5,
                          'Durability Policy': 'Volatile', 'History Policy': 'Keep Last',
                          'Reliability Policy': 'Reliable'}, 'Enabled': True, 'Value': True,
            })
        orbit = manager['Views']['Current']
        distance, focus = VIEWS[view]
        if prototype and view in ('feed_test', 'cage'):
            orbit.update({'Pitch': 0.42, 'Yaw': 4.05})
        if prototype and view in ('robot', 'feeder'):
            orbit.update({'Pitch': 0.29, 'Yaw': 0.96})
        if view == 'frame':
            manager['Displays'][1]['Name'] = 'L gantry and lift'
            orbit.update({'Pitch': 0.32, 'Yaw': 3.85})
        if mappings['feed_side'] == 'right':
            focus = (focus[0], -focus[1], focus[2])
            orbit['Yaw'] = 2 * pi - orbit['Yaw']
        orbit.update({'Distance': distance, 'Focal Point': dict(zip('XYZ', focus))})
        if view in ('feeder', 'cassette', 'chassis', 'main_hopper', 'buffer', 'metering'):
            orbit['Pitch'] = 0.46
        rviz_config = Path(work.name) / f'v2_{view}.rviz'
        rviz_config.write_text(yaml.safe_dump(config, sort_keys=False), encoding='utf-8')
        nodes.append(RegisterEventHandler(OnShutdown(on_shutdown=lambda *_: work.cleanup())))
        nodes.append(Node(package='rviz2', executable='rviz2', namespace=namespace, remappings=tf_topics,
                          arguments=['-d', str(rviz_config)], output='screen'))
    return notices + nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('view', default_value='robot', choices=list(VIEWS),
                              description='整车、L 形框架、补料对接、笼位工装或独立部件'),
        DeclareLaunchArgument('layout', default_value='prototype', choices=['prototype', 'legacy'],
                              description='简化底盘与软管整机，或旧版料匣整机'),
        DeclareLaunchArgument('pose', default_value='stowed', choices=POSES,
                              description='零位、投料或单斗提升的初始姿态'),
        DeclareLaunchArgument('feed_side', default_value='left', choices=['left', 'right'],
                              description='镜像安装两层投料机构'),
        DeclareLaunchArgument('lower_cassette', default_value='thin', choices=['thin', 'full'],
                              description='下层料匣的低矮或单次 1.5 kg 版本'),
        DeclareLaunchArgument('buffer_outlets', default_value='2', choices=['2', '3'],
                              description='缓存仓底部接口数量，三口版预留口封闭'),
        DeclareLaunchArgument('lower_rim_z', default_value='auto', description='下层盒口标高，米。当前样机默认 0.8，历史模型默认 1.0。'),
        DeclareLaunchArgument('upper_rim_z', default_value='auto', description='上层盒口标高，米。康发工装默认绿盒 1.34、白盒 1.36。'),
        DeclareLaunchArgument('aisle_width', default_value='0.8', description='对位工装的净过道宽，米。'),
        DeclareLaunchArgument('upper_feeder', default_value='green', choices=['green', 'white'],
                              description='上层方口食盒款式。'),
        DeclareLaunchArgument('lower_compartment', default_value='b', choices=['a', 'b'],
                              description='下层圆筒对位目标。沿笼组 X 轴，A 在隔板负向，B 在正向。'),
        DeclareLaunchArgument('rviz', default_value='true', choices=['true', 'false'],
                              description='是否启动 RViz 窗口'),
        DeclareLaunchArgument('joint_gui', default_value='true', choices=['true', 'false'],
                              description='是否显示关节滑块窗口'),
        OpaqueFunction(function=create_preview),
    ])
