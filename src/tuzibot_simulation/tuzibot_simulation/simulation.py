"""将简化底盘装入现有兔棚，添加 Gazebo 物理和相机。"""

from math import radians
from pathlib import Path
import subprocess
from xml.etree import ElementTree as ET

import xacro
from ament_index_python.packages import get_package_share_directory


PREFIX = '/tuzibot_sim'
CAMERA = {
    'camera_x': 0.420, 'camera_y': 0.0, 'camera_height': 0.065,
    'camera_down_deg': 52.0, 'camera_hfov_deg': 100.0,
}


def element(parent, tag, value, **attributes):
    result = ET.SubElement(parent, tag, attributes)
    result.text = str(value)
    return result


def plugin(parent, system, filename):
    return ET.SubElement(parent, 'plugin', {
        'filename': f'ignition-gazebo-{filename}-system',
        'name': f'ignition::gazebo::systems::{system}',
    })


def set_inertia(link, mass, diagonal, z=0):
    inertia = ET.SubElement(link, 'inertial')
    ET.SubElement(inertia, 'origin', xyz=f'0 0 {z}')
    ET.SubElement(inertia, 'mass', value=str(mass))
    ET.SubElement(inertia, 'inertia', dict(zip(('ixx', 'iyy', 'izz'), map(str, diagonal))),
                  ixy='0', ixz='0', iyz='0')


def chassis_model(source, directory):
    expanded = xacro.process_file(str(source), mappings={'view': 'chassis'})
    robot = ET.fromstring(expanded.toxml())
    robot.set('name', 'tuzibot_line_demo')
    set_inertia(robot.find("link[@name='welded_chassis']"), 20, (0.55, 1.50, 2.02), 0.115)
    for link in robot.findall('link'):
        name = link.get('name')
        if not name.endswith('_wheel'):
            continue
        caster = 'caster' in name
        set_inertia(link, 0.20 if caster else 1.0, (0.001, 0.001, 0.001))
    path = directory / 'chassis.urdf'
    ET.ElementTree(robot).write(path, encoding='utf-8')
    result = subprocess.run(['ign', 'sdf', '-p', str(path)], capture_output=True, text=True, check=True)
    model = ET.fromstring(result.stdout).find('model')
    if model is None or not model.findall('link'):
        raise RuntimeError('底盘转换为空，无法启动 Gazebo')
    for link in model.findall("link"):
        name = link.get('name')
        if not name.endswith('_wheel'):
            continue
        for collision in link.findall('collision'):
            surface = ET.SubElement(collision, 'surface')
            friction = ET.SubElement(surface, 'friction')
            ode = ET.SubElement(friction, 'ode')
            # 低摩擦球形接触近似脚轮随动，外观沿用 URDF 轮胎。
            caster = 'caster' in name
            for key in ('mu', 'mu2'):
                element(ode, key, 0.001 if caster else 1.0)
            if caster:
                geometry = collision.find('geometry')
                cylinder = geometry.find('cylinder')
                radius = cylinder.findtext('radius')
                geometry.remove(cylinder)
                element(ET.SubElement(geometry, 'sphere'), 'radius', radius)
    left = robot.find("joint[@name='left_wheel_joint']/origin").get('xyz').split()
    right = robot.find("joint[@name='right_wheel_joint']/origin").get('xyz').split()
    tire = robot.find("link[@name='left_drive_wheel']/collision[@name='tire']/geometry/cylinder")
    drive = plugin(model, 'DiffDrive', 'diff-drive')
    for name, value in (
        ('left_joint', 'left_wheel_joint'), ('right_joint', 'right_wheel_joint'),
        ('wheel_separation', float(left[1]) - float(right[1])), ('wheel_radius', tire.get('radius')),
        ('topic', f'{PREFIX}/cmd_vel'), ('odom_topic', f'{PREFIX}/odom'),
        ('odom_publish_frequency', 20),
    ):
        element(drive, name, value)
    return model


def add_cameras(model, active_direction):
    # URDF 固定关节在转换时合并到 base_link，原点仍位于地面。
    base = model.find("link[@name='base_link']")
    if base is None:
        base = model.find("link[@name='welded_chassis']")
    if base is None:
        raise RuntimeError('仿真底盘缺少相机父链接')
    x, y, height = (CAMERA[name] for name in ('camera_x', 'camera_y', 'camera_height'))
    pitch = radians(CAMERA['camera_down_deg'])
    for direction, sign, yaw in (('forward', 1, 0.0), ('reverse', -1, radians(180))):
        sensor = ET.SubElement(base, 'sensor', name=f'{direction}_line_camera', type='camera')
        for tag, value in (
            ('pose', f'{sign*x} {y} {height} 0 {pitch} {yaw}'),
            ('topic', f'{PREFIX}/{direction}/image'), ('always_on', str(direction == active_direction).lower()), ('update_rate', 30),
        ):
            element(sensor, tag, value)
        camera = ET.SubElement(sensor, 'camera')
        element(camera, 'horizontal_fov', radians(CAMERA['camera_hfov_deg']))
        image = ET.SubElement(camera, 'image')
        element(image, 'width', 640)
        element(image, 'height', 480)
        element(image, 'format', 'R8G8B8')
        clip = ET.SubElement(camera, 'clip')
        element(clip, 'near', 0.008)
        element(clip, 'far', 2.0)


def configure_gui(world, paused):
    view = world.find("gui/plugin[@filename='MinimalScene']/camera_pose")
    view.text = '-2.38 -0.38 2.40 0 1.08 0.13'
    gui = world.find('gui')
    element(gui.find("plugin[@filename='MinimalScene']/ignition-gui"), 'title', '3D View')
    control = ET.SubElement(gui, 'plugin', filename='WorldControl', name='World control')
    settings = ET.SubElement(control, 'ignition-gui')
    for key, value, kind in (
        ('state', 'floating', 'string'), ('showTitleBar', 'false', 'bool'),
        ('height', 72, 'double'), ('width', 121, 'double'), ('z', 1, 'double'),
    ):
        element(settings, 'property', value, key=key, type=kind)
    anchors = ET.SubElement(settings, 'anchors', target='3D View')
    for edge in ('left', 'bottom'):
        ET.SubElement(anchors, 'line', own=edge, target=edge)
    for key, value in (('play_pause', 'true'), ('start_paused', str(paused).lower()), ('use_event', 'true')):
        element(control, key, value)

    preview = world.find("gui/plugin[@filename='EntityTree']")
    gui.remove(preview)
    preview = ET.SubElement(gui, 'plugin', filename='ImageDisplay', name='Line camera')
    settings = ET.SubElement(preview, 'ignition-gui')
    element(settings, 'property', 'docked', key='state', type='string')
    element(preview, 'topic', f'{PREFIX}/debug_image')
    element(preview, 'topic_picker', 'false')


def barn_world(mappings):
    share = Path(get_package_share_directory('tuzibot_simulation'))
    expanded = xacro.process_file(str(share / 'worlds/rabbit_barn.sdf.xacro'), mappings=mappings)
    return ET.ElementTree(ET.fromstring(expanded.toxml()))


def build_world(share: Path, directory: Path, aisle_width, direction, paused, color):
    width = float(aisle_width)
    if not 1.0 <= width <= 1.2:
        raise ValueError('巡线仿真过道宽度应在 1.0 至 1.2 m')
    tree = barn_world({
        'aisle_width': aisle_width, 'row_count': '2',
    })
    world = tree.find('world')
    sensors = plugin(world, 'Sensors', 'sensors')
    element(sensors, 'render_engine', 'ogre2')
    model = chassis_model(share / 'urdf/modular_feeder.urdf.xacro', directory)
    add_cameras(model, direction)

    guide = "pos_yellow" if color == "yellow" else "neg_blue"
    line = world.find(f"model[@name='barn_shell']/link/visual[@name='aisle_1_{guide}']")
    line_x, line_y, *_ = map(float, line.findtext('pose').split())
    length = float(line.findtext('geometry/box/size').split()[0])
    sign = 1 if direction == 'forward' else -1
    x = line_x - sign * (length / 2 - 0.64)
    y = line_y - CAMERA['camera_y'] - 0.028
    # 刻意带入横向与航向误差，便于观察闭环纠偏。
    model.insert(0, ET.Element('pose'))
    model.find('pose').text = f'{x} {y} 0.001 0 0 {sign*0.035}'
    world.append(model)
    configure_gui(world, paused)
    path = directory / 'rabbit_barn_line_follow.sdf'
    tree.write(path, encoding='utf-8', xml_declaration=True)
    return path
