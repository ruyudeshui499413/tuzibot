"""Open the parameterized barn and optionally place a static robot preview."""

from math import atan2, hypot, isfinite, pi
from pathlib import Path
from shlex import join
from tempfile import TemporaryDirectory
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.actions import RegisterEventHandler, Shutdown
from launch.event_handlers import OnShutdown
from launch.substitutions import Command, LaunchConfiguration
import xacro

from tuzibot_simulation.simulation import barn_world


def append_robot_preview(context, world, robot_source, work_dir):
    pose_arguments = (
        ('lower_yaw', 'lower_chute_yaw_joint', 'preview_lower_yaw'),
        ('lower_extension', 'lower_chute_extension_joint', 'preview_lower_extension'),
        ('upper_yaw', 'upper_chute_yaw_joint', 'preview_upper_yaw'),
        ('upper_extension', 'upper_chute_extension_joint', 'preview_upper_extension'),
    )
    mappings = {'preview_static': 'true'}
    for name in ('lower_head_z', 'upper_head_z'):
        value = LaunchConfiguration(name).perform(context)
        if value:
            mappings[name] = value
    for argument, _, mapping in pose_arguments:
        mappings[mapping] = LaunchConfiguration(argument).perform(context)
    robot_description = xacro.process_file(str(robot_source), mappings=mappings).toxml()
    robot_urdf = ET.fromstring(robot_description)
    for argument, joint, mapping in pose_arguments:
        limit = robot_urdf.find(f"joint[@name='{joint}']/limit")
        lower, upper = float(limit.get('lower')), float(limit.get('upper'))
        position = float(mappings[mapping])
        if not lower <= position <= upper:
            raise ValueError(f'{argument}={position} 超出关节范围 [{lower}, {upper}]')

    urdf_path = work_dir / 'feeding_robot.urdf'
    urdf_path.write_text(robot_description, encoding='utf-8')

    # Loading the model with the world avoids a race with the create service.
    conversion = Command(join(['ign', 'sdf', '-p', str(urdf_path)]), on_stderr='warn')
    robot = ET.fromstring(conversion.perform(context)).find('model')
    if robot is None or not robot.findall('link'):
        raise RuntimeError('The converted robot preview has no links.')

    robot.set('name', 'tuzibot')
    pose = robot.find('pose')
    if pose is None:
        pose = ET.SubElement(robot, 'pose')
    # The chute pivot is 0.10 m ahead of the footprint and aligns with bay x=0.
    pose.text = '-0.10 0 0.002 0 0 0'
    world.append(robot)


def launch_barn(context):
    share_dir = Path(get_package_share_directory('tuzibot_description'))
    world_arguments = {
        name: LaunchConfiguration(name).perform(context)
        for name in ('aisle_width', 'row_count', 'bay_count', 'feeder_layout', 'upper_feeder',
                     'lower_rim_z', 'upper_rim_z')
    }
    try:
        width = float(world_arguments['aisle_width'])
        bays = 6 if world_arguments['feeder_layout'] == 'current' else 9
        if world_arguments['bay_count'] != 'auto':
            bays = int(world_arguments['bay_count'])
    except ValueError as error:
        raise ValueError('aisle_width must be a number and bay_count must be an integer.') from error
    if not isfinite(width) or width <= 0.0:
        raise ValueError('aisle_width must be finite and positive.')
    if bays < 3:
        raise ValueError('bay_count must be at least 3 to include the reference feeding bay.')

    world_tree = barn_world(world_arguments)
    world = world_tree.find('world')
    if world is None:
        raise RuntimeError('The expanded barn model has no SDF world.')
    current_feeders = world_arguments['feeder_layout'] == 'current'
    view = LaunchConfiguration('view').perform(context)
    if view == 'cross_section':
        row = world.find("model[@name='cage_row_1']")
        camera_y = float(row.findtext('pose').split()[1])
        if current_feeders:
            # 从棚头横过道看笼组，避免端墙挡住产仔箱和笼脚。
            front = row.findtext("link[@name='rack']/visual[@name='frame_front_portal']/pose")
            camera_x = float(front.split()[0]) - 1.40
            camera_z, yaw = 0.85, 0.0
        else:
            wall = world.findtext("model[@name='barn_shell']/link/visual[@name='far_wall']/pose")
            camera_x = float(wall.split()[0]) + 2.5
            lower_rim = world_arguments['lower_rim_z']
            camera_z = (1.0 if lower_rim == 'auto' else float(lower_rim)) + 0.08
            yaw = pi
        camera = world.find("gui/plugin[@filename='MinimalScene']/camera_pose")
        camera.text = f'{camera_x} {camera_y} {camera_z} 0 0.02 {yaw}'
    elif view in ('feeder', 'upper'):
        tier = 'upper' if view == 'upper' else 'lower'
        side = -1 if float(LaunchConfiguration(f'{tier}_yaw').perform(context)) < 0 else 1
        camera = world.find("gui/plugin[@filename='MinimalScene']/camera_pose")
        if current_feeders:
            row_index, face = (1, 'neg') if side == 1 else (2, 'pos')
            row = world.find(f"model[@name='cage_row_{row_index}']")
            target_id = (f'bay_2_{face}_l1_shared_divider_top' if tier == 'lower'
                         else f'bay_2_{face}_l2_square_near')
            target = row.find(f"link[@name='bay_2']/visual[@name='{target_id}']")
            target_x, target_y, rim = map(float, target.findtext('pose').split()[:3])
            target_y += float(row.findtext('pose').split()[1])
            rim += float(target.findtext('geometry/box/size').split()[2])/2
            camera_y = -0.09 * side
            yaw = atan2(target_y-camera_y, -0.91)
            pitch = atan2(0.52, hypot(0.91, target_y-camera_y))
            camera.text = f'{target_x+0.91} {camera_y} {rim+0.47} 0 {pitch} {yaw}'
        else:
            rim_arg = world_arguments[f'{tier}_rim_z']
            rim = (1.6 if tier == 'upper' else 1.0) if rim_arg == 'auto' else float(rim_arg)
            camera.text = f'1.72 {-0.22 * side} {rim+0.29} 0 0.10 {2.72 * side}'

    work = TemporaryDirectory(prefix='tuzibot-barn-')
    work_dir = Path(work.name)
    world_path = work_dir / 'rabbit_barn.sdf'
    try:
        spawn = LaunchConfiguration('spawn_robot').perform(context)
        if spawn == 'true' or (spawn == 'auto' and world_arguments['feeder_layout'] == 'legacy'):
            append_robot_preview(
                context, world, share_dir / 'urdf' / 'feeding_robot.urdf.xacro', work_dir
            )
        world_tree.write(world_path, encoding='utf-8', xml_declaration=True)
    except Exception:
        work.cleanup()
        raise

    def cleanup(_event, _context):
        work.cleanup()

    command = ['ign', 'gazebo', '-r', '-v', '3']
    if LaunchConfiguration('gui').perform(context) == 'false':
        command.append('-s')
    command.append(str(world_path))
    return [
        RegisterEventHandler(OnShutdown(on_shutdown=cleanup)),
        ExecuteProcess(cmd=command, output='screen', on_exit=Shutdown()),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('aisle_width', default_value='1.0', description='Clear aisle width in m.'),
        DeclareLaunchArgument(
            'row_count', default_value='3', choices=['2', '3', '4'],
            description='Number of double-sided cage rows.',
        ),
        DeclareLaunchArgument('bay_count', default_value='auto', description='每面每层笼位数，康发默认 6，早期工装默认 9。'),
        DeclareLaunchArgument('feeder_layout', default_value='current', choices=['current', 'legacy'],
                              description='实物参考食盒或早期矩形验证工装。'),
        DeclareLaunchArgument('upper_feeder', default_value='green', choices=['green', 'white'],
                              description='上层方口食盒款式。'),
        DeclareLaunchArgument('lower_rim_z', default_value='auto', description='下层盒口高度，米。康发默认 0.8，早期工装默认 1.0。'),
        DeclareLaunchArgument('upper_rim_z', default_value='auto', description='上层盒口高度，米。康发默认绿盒 1.34、白盒 1.36。'),
        DeclareLaunchArgument(
            'gui', default_value='true', choices=['true', 'false'],
            description='Open the Gazebo window; false starts the server only.',
        ),
        DeclareLaunchArgument(
            'spawn_robot', default_value='auto', choices=['auto', 'true', 'false'],
            description='旧导槽机器人静态预览。自动模式仅在早期工装中显示。',
        ),
        DeclareLaunchArgument(
            'view', default_value='overview', choices=['overview', 'cross_section', 'feeder', 'upper'],
            description='选择兔棚总览、笼组端视、下层食盒近景或上层食盒近景。',
        ),
        DeclareLaunchArgument('lower_yaw', default_value='0.0', description='下层导槽转角（弧度）'),
        DeclareLaunchArgument('upper_yaw', default_value='0.0', description='上层导槽转角（弧度）'),
        DeclareLaunchArgument('lower_extension', default_value='0.0', description='下层导槽单级位移（米）'),
        DeclareLaunchArgument('upper_extension', default_value='0.0', description='上层导槽单级位移（米）'),
        DeclareLaunchArgument('lower_head_z', default_value='', description='下层投料头安装高度（米），留空使用 Xacro 默认值'),
        DeclareLaunchArgument('upper_head_z', default_value='', description='上层投料头安装高度（米），留空使用 Xacro 默认值'),
        OpaqueFunction(function=launch_barn),
    ])
