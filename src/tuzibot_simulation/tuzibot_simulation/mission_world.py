"""完整演示的 Gazebo 车体外观和场景入口。"""

from dataclasses import asdict
import json
from xml.etree import ElementTree as ET

from .mission_layout import REFILL_PORT_X, plan
from .simulation import CAMERA, barn_world, chassis_model, configure_gui, element


def box(link, name, pose, size, rgba):
    visual = ET.SubElement(link, 'visual', name=name)
    element(visual, 'pose', f'{pose} 0 0 0')
    geometry = ET.SubElement(ET.SubElement(visual, 'geometry'), 'box')
    element(geometry, 'size', size)
    material = ET.SubElement(visual, 'material')
    element(material, 'ambient', rgba)
    element(material, 'diffuse', rgba)
    return visual


def mark_guides(world, route):
    """按中置相机的地面投影布置纵向作业线、横道线和补料线。"""
    spans = {}
    look_ahead = CAMERA['camera_x'] + 0.17
    for start, stop in zip(route, route[1:]):
        if (start.x, start.y) == (stop.x, stop.y):
            continue
        if start.y == stop.y:
            axis, fixed = 'x', stop.y
            limits = sorted((start.x, stop.x))
        elif start.x == stop.x:
            axis, fixed = 'y', stop.x
            limits = sorted((start.y, stop.y))
        else:
            raise ValueError('巡线布置需要沿棚舍坐标轴的直线段')
        key = axis, round(fixed, 6)
        lo, hi = spans.get(key, limits)
        spans[key] = min(lo, limits[0]), max(hi, limits[1])

    floor = world.find("model[@name='barn_shell']/link")
    # 替换当前作业线和其短蓝色起点标记，保留无关的地面标线。
    active_guides = {fixed for axis, fixed in spans if axis == 'x'}
    guide_names = {}
    for visual in floor.findall('visual'):
        name = visual.get('name')
        if name.startswith('aisle_') and name.endswith(('_yellow', '_blue', '_entry')):
            y = float(visual.findtext('pose').split()[1])
            fixed = round(y, 6)
            if fixed in active_guides:
                if name.endswith(('_yellow', '_blue')):
                    guide_names[fixed] = name
                floor.remove(visual)

    width = 0.030
    for (axis, fixed), (lo, hi) in sorted(spans.items()):
        center, length = (lo + hi) / 2, hi - lo + 2 * look_ahead
        x, y = (center, fixed) if axis == 'x' else (fixed, center)
        sx, sy = (length, width) if axis == 'x' else (width, length)
        # 横道和补料站共用黄线。交叉处略错层防止绘制闪烁。
        z = 0.0006 if axis == 'x' else 0.0008
        name = guide_names.get(fixed) if axis == 'x' else None
        rgba = '0.08 0.40 0.90 1' if name and name.endswith('_blue') else '0.96 0.70 0.04 1'
        visual = box(floor, name or f'mission_guide_{axis}_{fixed:.4f}', f'{x} {y} {z}',
                     f'{sx} {sy} 0.0012', rgba)
        element(visual.find('material'), 'specular', '0 0 0 1')


def add_equipment(model):
    base = model.find("link[@name='base_link']")
    blue, orange, yellow, dark = '0.08 0.42 0.76 1', '1 0.38 0.04 1', '1 0.82 0.16 1', '0.12 0.17 0.20 1'
    box(base, 'onboard_hopper', '-0.085 0 0.285', '0.58 0.37 0.36', blue)
    box(base, 'hopper_lid', '-0.085 0 0.467', '0.60 0.39 0.025', dark)
    # 补料口仅在车头，沿固定方向驶入料站。
    box(base, 'front_refill_port', f'{REFILL_PORT_X} 0 0.48', '0.15 0.20 0.08', yellow)
    box(base, 'front_refill_riser', '0.23 0 0.285', '0.10 0.18 0.35', blue)
    # 左侧单爪在收拢位置，仅用于演示识别。
    box(base, 'work_side_mast', '0 0.214 0.45', '0.09 0.07 0.69', orange)
    box(base, 'work_side_wrist', '0 0.260 0.78', '0.16 0.08 0.065', orange)
    for sign in (-1, 1):
        box(base, f'jaw_{sign}', f'{sign*0.064} 0.305 0.78', '0.034 0.07 0.047', orange)


def build_mission(share, directory, aisle_width, rows, paused):
    if not 1.0 <= float(aisle_width) <= 1.2:
        raise ValueError('演示过道应为 1.0 至 1.2 m')
    tree = barn_world({
        'aisle_width': aisle_width, 'row_count': rows, 'far_end_clearance': '0.35',
    })
    world = tree.find('world')
    # 完整任务不渲染随车图像，以较低物理更新频率加快演示。
    world.find('physics/max_step_size').text = '0.012'
    start, stops = plan(world)
    mark_guides(world, [start, *stops])
    model = chassis_model(share / 'urdf/modular_feeder.urdf.xacro', directory)
    add_equipment(model)
    model.insert(0, ET.Element('pose'))
    model.find('pose').text = f'{start.x} {start.y} 0.001 0 0 {start.heading}'
    world.append(model)
    configure_gui(world, paused)
    view = world.find("gui/plugin[@filename='MinimalScene']/camera_pose")
    view.text = f'-1.55 {-1.45*(int(rows)-2)} {7.0+2.5*(int(rows)-2)} 0 1.5707 0'
    world.find("gui/plugin[@filename='ImageDisplay']").set('name', 'Feeding mission')
    path = directory / 'rabbit_barn_mission.sdf'
    tree.write(path, encoding='utf-8', xml_declaration=True)
    return path, json.dumps([asdict(stop) for stop in stops])
