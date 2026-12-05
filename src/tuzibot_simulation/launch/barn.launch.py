"""启动当前兔棚场景并设置观察视角。"""

from math import atan2, hypot, isfinite
from pathlib import Path
from tempfile import TemporaryDirectory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.actions import RegisterEventHandler, Shutdown
from launch.event_handlers import OnShutdown
from launch.substitutions import LaunchConfiguration

from tuzibot_simulation.simulation import barn_world


def camera_pose(world, view, side):
    if view == 'cross_section':
        row = world.find("model[@name='cage_row_1']")
        camera_y = float(row.findtext('pose').split()[1])
        # 从棚头横过道看笼组，避开端墙。
        front = row.findtext("link[@name='rack']/visual[@name='frame_front_portal']/pose")
        camera_x = float(front.split()[0]) - 1.40
        return f'{camera_x} {camera_y} 0.85 0 0.02 0.0'

    row_index, face = (1, 'neg') if side == 1 else (2, 'pos')
    row = world.find(f"model[@name='cage_row_{row_index}']")
    target_id = (f'bay_2_{face}_l2_square_near' if view == 'upper'
                 else f'bay_2_{face}_l1_shared_divider_top')
    target = row.find(f"link[@name='bay_2']/visual[@name='{target_id}']")
    target_x, target_y, rim = map(float, target.findtext('pose').split()[:3])
    target_y += float(row.findtext('pose').split()[1])
    rim += float(target.findtext('geometry/box/size').split()[2]) / 2
    camera_y = -0.09 * side
    yaw = atan2(target_y - camera_y, -0.91)
    pitch = atan2(0.52, hypot(0.91, target_y - camera_y))
    return f'{target_x+0.91} {camera_y} {rim+0.47} 0 {pitch} {yaw}'


def launch_barn(context):
    world_arguments = {
        name: LaunchConfiguration(name).perform(context)
        for name in ('aisle_width', 'row_count', 'bay_count', 'upper_feeder', 'lower_rim_z', 'upper_rim_z')
    }
    try:
        width = float(world_arguments['aisle_width'])
        bays = 6 if world_arguments['bay_count'] == 'auto' else int(world_arguments['bay_count'])
    except ValueError as error:
        raise ValueError('过道净宽须为数值，每面每层的笼位数须为整数。') from error
    if not isfinite(width) or width <= 0.0:
        raise ValueError('过道净宽须为正数。')
    if bays < 3:
        raise ValueError('每面每层的笼位数至少为 3，以包含观察用笼位。')

    world_tree = barn_world(world_arguments)
    world = world_tree.find('world')
    if world is None:
        raise RuntimeError('展开的场景缺少 SDF world。')
    view = LaunchConfiguration('view').perform(context)
    if view != 'overview':
        side = -1 if LaunchConfiguration('feed_side').perform(context) == 'right' else 1
        camera = world.find("gui/plugin[@filename='MinimalScene']/camera_pose")
        camera.text = camera_pose(world, view, side)

    work = TemporaryDirectory(prefix='tuzibot-barn-')
    world_path = Path(work.name) / 'rabbit_barn.sdf'
    try:
        world_tree.write(world_path, encoding='utf-8', xml_declaration=True)
    except Exception:
        work.cleanup()
        raise

    command = ['ign', 'gazebo', '-r', '-v', '3']
    if LaunchConfiguration('gui').perform(context) == 'false':
        command.append('-s')
    command.append(str(world_path))
    return [
        RegisterEventHandler(OnShutdown(on_shutdown=lambda *_: work.cleanup())),
        ExecuteProcess(cmd=command, output='screen', on_exit=Shutdown()),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('aisle_width', default_value='1.0', description='过道净宽，米。'),
        DeclareLaunchArgument('row_count', default_value='3', choices=['2', '3', '4'],
                              description='双面笼列数。'),
        DeclareLaunchArgument('bay_count', default_value='auto', description='每面每层的笼位数，默认 6。'),
        DeclareLaunchArgument('upper_feeder', default_value='green', choices=['green', 'white'],
                              description='上层方口食盒款式。'),
        DeclareLaunchArgument('lower_rim_z', default_value='auto', description='下层盒口高度，米，默认 0.8。'),
        DeclareLaunchArgument('upper_rim_z', default_value='auto', description='上层盒口高度，米，绿盒默认 1.34，白盒默认 1.36。'),
        DeclareLaunchArgument('gui', default_value='true', choices=['true', 'false'],
                              description='是否打开 Gazebo 窗口。'),
        DeclareLaunchArgument('view', default_value='overview', choices=['overview', 'cross_section', 'feeder', 'upper'],
                              description='棚舍总览、笼组端视、下层或上层食盒近景。'),
        DeclareLaunchArgument('feed_side', default_value='left', choices=['left', 'right'],
                              description='食盒近景的作业侧。'),
        OpaqueFunction(function=launch_barn),
    ])
