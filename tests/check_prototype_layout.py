#!/usr/bin/env python3
"""复查低底盘和软管整机的标称几何。"""

from math import cos, pi, radians, sin, sqrt, tan

import numpy as np

from check_feeder_access import (
    DROP_RADIUS, Robot, Scene, Solid, barn_solids, description_directory, frame, load_barn, load_xacro,
)
from check_modular_fit import placed

CASTERS = ('front_left', 'front_right', 'rear_left', 'rear_right')


def check_floor_cameras(robot):
    poses = robot.poses({})
    for end, forward in (('front', 1), ('rear', -1)):
        name = f'{end}_line_camera'
        optical = poses[f'{name}_optical_frame']
        origin, axes = optical[:3, 3], optical[:3, :3]
        assert np.allclose(origin[1:], [0.0, 0.065]), (end, origin)
        assert np.allclose(axes[:, 2], [forward*sin(pi/12), 0, -cos(pi/12)])
        camera_parts = [s for s in robot.fixed if s.owner in (name, f'{name}_guard')]
        assert camera_parts and min(s.bounds[0][2] for s in camera_parts) >= 0.060

        # 70° × 55° 是选镜头时的视场起点，校核相机前方的底板和遮光罩。
        obstacles = [s.bounds for s in robot.fixed
                     if s.owner in ('welded_chassis', f'{name}_guard')]
        limits = np.array(obstacles)
        for horizontal in (-1, 0, 1):
            for vertical in (-1, 0, 1):
                ray = axes @ [horizontal*tan(radians(35)), vertical*tan(radians(27.5)), 1]
                floor_distance = -origin[2]/ray[2]
                points = origin + np.linspace(0, floor_distance, 81)[:, None]*ray
                inside = (points[:, None, :] > limits[:, 0]) & (points[:, None, :] < limits[:, 1])
                assert not np.any(inside.all(axis=2)), (end, horizontal, vertical)


def check_floor_guides(description):
    for aisle, row_count in ((1.0, 2), (1.2, 3)):
        world = load_barn(description, {'aisle_width': str(aisle), 'row_count': str(row_count)}).find('world')
        floor = world.find("model[@name='barn_shell']/link")
        guides = {v.get('name'): v for v in floor.findall('visual') if v.get('name').endswith(('_yellow', '_blue'))}
        assert len(guides) == 2*row_count, (aisle, sorted(guides))
        expected = []
        for row in range(1, row_count+1):
            rack_y = float(world.findtext(f"model[@name='cage_row_{row}']/pose").split()[1])
            expected.extend((rack_y-1.425, rack_y+1.425))
        actual = []
        for name, visual in guides.items():
            x, y, _ = map(float, visual.findtext('pose').split()[:3])
            length, width, _ = map(float, visual.findtext('geometry/box/size').split())
            assert np.isclose(width, 0.030)
            assert visual.findtext('material/specular') == '0 0 0 1'
            assert floor.find(f"collision[@name='{name}_collision']") is None
            entry_name = name.rsplit('_', 1)[0]+'_entry'
            entry = floor.find(f"visual[@name='{entry_name}']")
            entry_x, entry_y = map(float, entry.findtext('pose').split()[:2])
            entry_length = float(entry.findtext('geometry/box/size').split()[0])
            assert np.isclose(entry_y, y) and entry_x+entry_length/2 < x-length/2
            actual.append(y)
        actual.sort()
        assert np.allclose(actual, sorted(expected)), (aisle, actual, expected)
        assert np.count_nonzero(np.isclose(np.diff(actual), aisle-0.750)) == row_count-1


def check_running_gear(robot):
    chassis = Scene(s for s in robot.fixed if s.owner == 'welded_chassis')
    poses = robot.poses({})
    drive_centres = [poses[f'{side}_drive_wheel'][:3, 3] for side in ('left', 'right')]
    assert np.allclose(drive_centres, [[0, 0.245, 0.08255], [0, -0.245, 0.08255]])
    gaps = {}
    for group, names in (
        ('drive', [f'{side}_drive_wheel' for side in ('left', 'right')]),
        ('caster', [f'{corner}_caster_wheel' for corner in CASTERS]),
    ):
        wheels = [s for s in robot.geometry if s.owner in names and s.name == 'tire']
        assert len(wheels) == len(names)
        envelopes = [
            Solid(wheel.owner, wheel.name, frame(poses[wheel.owner][:3, 3]), wheel.half_size[[0, 2, 1]])
            for wheel in wheels
        ]
        assert all(np.isclose(wheel.bounds[0][2], 0) for wheel in envelopes)
        gaps[group] = min(chassis.closest(wheel)[0] for wheel in envelopes)
    assert min(gaps.values()) > 0, gaps
    return gaps['drive'], gaps['caster']


def check_lift(robot):
    components = {'buffer_hopper', 'main_hopper', 'bucket_load_spout', 'work_side_4040',
                  'front_return_4040', 'front_module_crossbars_4040', 'compact_electronics',
                  'compact_battery', 'front_linear_module_50'}
    intentional_mounts = {'module_profile', 'module_drive_end', 'module_idler_end',
                          'gate_stop_roller', 'gate_stop_mount'}
    surrounding = Scene(s for s in robot.fixed if s.owner in components and s.name not in intentional_mounts)
    bucket = [s for s in robot.geometry if s.owner in ('lift_bucket', 'bucket_side_gate', 'bucket_carriage')]
    stroke = robot.limits('bucket_lift_joint')[1]
    assert np.isclose(stroke, 2.038), stroke
    gap = min(surrounding.closest(s) for height in np.linspace(0, stroke, 200)
              for s in placed(robot, {'bucket_lift_joint': height}, bucket))
    assert gap[0] > 0, gap
    return gap[0]


def check_nozzle(urdf, barn, side, tier, compartment='b'):
    owner, face = ('cage_row_1', 'neg') if side == 'left' else ('cage_row_2', 'pos')
    sign = 1 if side == 'left' else -1
    parts = {part.name: part for part in barn if part.owner == owner}
    if tier == 'lower':
        stem = f'bay_2_{face}_l1_shared'
        divider = parts[f'{stem}_divider_top_collision']
        rim = divider.bounds[1][2]
        target_x, target_y = divider.centre[:2] + [-0.040 if compartment == 'a' else 0.040, 0]
    else:
        stem = f'bay_3_{face}_l2_square'
        near = parts[f'{stem}_near_collision']
        bottom = parts[f'{stem}_bottom_collision']
        rim = near.bounds[1][2]
        target_x, target_y = bottom.centre[:2]

    robot = Robot(urdf, 'base_link', (0, 0, 0))
    assert f'{tier}_height_joint' not in robot.joints
    stowed = robot.poses({})
    if tier == 'lower':
        target_a = stowed['lower_feed_target_a'][:3, 3]
        target_b = stowed['lower_feed_target_b'][:3, 3]
        selected = stowed['lower_feed_target'][:3, 3]
        assert np.allclose(target_b-target_a, [0.080, 0.0, 0.0])
        assert np.allclose(selected, stowed[f'lower_feed_target_{compartment}'][:3, 3])
        assert np.isclose(selected[0], stowed['lower_drop'][0, 3])
    assert np.allclose(stowed[f'{tier}_hose_nozzle'][:3, 2], [0, -sign/sqrt(2), 1/sqrt(2)])
    assert np.allclose(stowed[f'{tier}_drop'][:3, 2], [0, 0, 1])
    outlet_solid = next(s for s in robot.fixed
                        if s.owner == f'{tier}_nozzle_elbow' and s.name == 'vertical_outlet')
    assert np.allclose(outlet_solid.axes[:, 2], [0, 0, 1])
    outlet_centre = outlet_solid.centre - outlet_solid.axes[:, 2]*outlet_solid.half_size[2]
    assert np.allclose(outlet_centre, stowed[f'{tier}_drop'][:3, 3])
    assert np.allclose(stowed[f'{tier}_top_rgb_camera_optical_frame'][:3, 2], [0, 0, -1])
    fixed_axis = stowed[f'{tier}_fixed_rgb_camera_optical_frame'][:3, 2]
    assert sign*fixed_axis[1] > 0.9 and fixed_axis[2] < 0, fixed_axis

    scene = Scene(s for s in barn if s.owner in ('cage_row_1', 'cage_row_2')
                  and s.bounds[0][0] < target_x+0.8 and s.bounds[1][0] > target_x-0.8)
    head = [s for s in robot.geometry
            if s.owner.startswith(f'{tier}_nozzle_') or s.owner == f'{tier}_top_rgb_camera']
    joint = f'{tier}_reach_joint'
    gaps, strokes = [], []
    for roll in (-1.25, 0.0, 1.25):
        attitude = frame([target_x-0.025, 0, 0], [sign*radians(roll), 0, 0])
        stowed_y = (attitude @ stowed[f'{tier}_drop'])[1, 3]
        travel = (target_y-stowed_y)/(sign*3*attitude[1, 1])
        assert 0 <= travel <= robot.limits(joint)[1], (tier, roll, travel)
        outlet = (attitude @ robot.poses({joint: travel})[f'{tier}_drop'])[:3, 3]
        assert np.allclose(outlet[:2], [target_x, target_y])
        if roll == 0:
            assert np.isclose(outlet[2]-rim, 0.100) and np.isclose(travel*3, 0.410)
        gap, pair = min(scene.closest(Solid(s.owner, s.name, attitude @ s.pose, s.half_size))
                        for step in np.linspace(0, travel, 25) for s in placed(robot, {joint: step}, head))
        assert gap > 0, (side, tier, roll, gap, pair)
        gaps.append(gap)
        strokes.append(travel*3)

    # 仅检查标称落料目标位于开口内，实际散布由实物台架验证。
    rim_point = np.array([target_x, target_y, rim])
    if tier == 'lower':
        walls = [part for name, part in parts.items() if name.startswith(f'{stem}_mouth_')]
        assert len(walls) == 16, stem
        edge = min(np.dot(wall.axes[:, 0], wall.centre-rim_point)-wall.half_size[0] for wall in walls)
        edge = min(edge, abs(target_x-divider.centre[0])-divider.half_size[0])
    else:
        far = parts[f'{stem}_far_collision']
        y_walls = sorted([near, far], key=lambda wall: wall.centre[1])
        left, right = (parts[f'{stem}_{name}_collision'] for name in ('left', 'right'))
        lo = np.array([left.bounds[1][0], y_walls[0].bounds[1][1]])
        hi = np.array([right.bounds[0][0], y_walls[1].bounds[0][1]])
        edge = min(np.min(rim_point[:2]-lo), np.min(hi-rim_point[:2]))
    assert edge > DROP_RADIUS, (side, tier, edge)
    return min(gaps), max(strokes)


def check_tube_partition(layout, stem):
    pan = layout[f'{stem}_pan_bottom_collision']
    mouth = layout[f'{stem}_divider_top_collision']
    bottom, rim = pan.bounds[0][2], mouth.bounds[1][2]
    boards = [solid.bounds for name, solid in layout.items()
              if name.startswith(f'{stem}_divider_') or name == f'{stem}_pan_divider_collision']
    # 顺着竖直分隔面，检查板段一直接到料盘和所在高度的内壁。
    assert min(board[0][2] for board in boards) <= pan.bounds[1][2]
    for section, start, end in (('pan_rim', bottom+0.006, bottom+0.028),
                                ('tube', bottom+0.028, rim-0.072),
                                ('mouth', rim-0.072, rim)):
        walls = [layout[f'{stem}_{section}_{index}_collision'] for index in (4, 12)]
        for z in np.linspace(start, end, 101):
            segment = [board for board in boards if board[0][2]-1e-9 <= z <= board[1][2]+1e-9]
            assert segment, (stem, section, z)
            edges = [wall.centre[1] + (-wall.half_size[0]-(z-wall.centre[2])*wall.axes[2, 0])/wall.axes[1, 0]
                     for wall in walls]
            assert max(board[1][1] for board in segment) >= edges[0], (stem, section, z)
            assert min(board[0][1] for board in segment) <= edges[1], (stem, section, z)


def check_cage_envelope(barn, fixture):
    expected_size = np.array([2.43, 2.10, 1.55])
    for parts in ([s for s in barn if s.owner == 'cage_row_1'],
                  [s for s in fixture.fixed if s.owner == 'test_cage' or s.owner.startswith('cage_bay_')]):
        bounds = np.array([s.bounds for s in parts])
        size = bounds[:, 1, :].max(axis=0) - bounds[:, 0, :].min(axis=0)
        assert np.allclose(size, expected_size), size
    layout = {s.name: s for s in barn if s.owner == 'cage_row_1'}
    rviz = {f'{s.name}_collision': s for s in fixture.fixed
            if s.owner == 'test_cage' or s.owner.startswith('cage_bay_')}
    origin = np.array([0, 1.45, 0])
    assert layout.keys() == rviz.keys()
    for name, solid in layout.items():
        assert np.allclose(solid.centre-origin, rviz[name].centre), name
        assert np.allclose(solid.axes, rviz[name].axes), name
        assert np.allclose(solid.half_size, rviz[name].half_size), name

    for face, sign in (('pos', 1), ('neg', -1)):
        stem = f'bay_2_{face}'
        floor = layout[f'{stem}_l1_floor_collision']
        nest = layout[f'{stem}_nest_floor_collision']
        tube = layout[f'{stem}_l1_shared_divider_top_collision']
        upper_floor = layout[f'{stem}_l2_floor_collision']
        assert np.isclose(floor.bounds[1][2], 0.400)
        assert np.isclose(nest.bounds[1][2], 0.280)
        assert np.isclose(2*nest.half_size[1], 0.250)
        assert np.isclose(1.050-sign*(tube.centre[1]-origin[1]), 0.600)
        assert np.isclose(tube.bounds[1][2], 0.800)
        assert np.isclose(sign*(upper_floor.centre[1]-origin[1])-upper_floor.half_size[1], 0.0)
        assert np.isclose(upper_floor.bounds[1][2], 1.170)
        for name, start, end in (
            ('l1_profile_a_ramp', (0.800, 0.630), (0.700, 0.750)),
            ('l1_profile_a_notch_riser', (0.230, 0.750), (0.230, 0.630)),
            ('l1_profile_a_notch_flat', (0.230, 0.630), (0.130, 0.630)),
            ('shield', (0.130, 0.650), (0.560, 1.140)),
        ):
            part = layout[f'{stem}_{name}_collision']
            offset = part.axes[:, 1]*part.half_size[1]
            endpoints = ((part.centre-offset-origin)[1:]*[sign, 1],
                         (part.centre+offset-origin)[1:]*[sign, 1])
            assert np.allclose(endpoints, (start, end)) or np.allclose(endpoints, (end, start)), (name, endpoints)


def main():
    description = description_directory()
    check_floor_guides(description)
    barn = barn_solids(description, 0.8, feeder_layout='current')
    white_barn = barn_solids(description, 0.8, feeder_layout='current', upper_feeder='white')
    source = description / 'urdf/modular_feeder.urdf.xacro'
    fixture = Robot(load_xacro(source, {'view': 'cage'}), 'base_link', (0, 0, 0))
    check_cage_envelope(barn, fixture)
    for row in range(1, 4):
        parts = {s.name: s for s in barn if s.owner == f'cage_row_{row}'}
        for face in ('pos', 'neg'):
            expected_tubes = {f'bay_{bay}_{face}_l1_shared_pan_bottom_collision' for bay in range(0, 6, 2)}
            expected_squares = {f'bay_{bay}_{face}_l2_square_bottom_collision' for bay in range(6)}
            assert {name for name in parts if name.endswith(f'{face}_l1_shared_pan_bottom_collision')} == expected_tubes
            assert {name for name in parts if name.endswith(f'{face}_l2_square_bottom_collision')} == expected_squares
            for name in expected_tubes:
                check_tube_partition(parts, name.removesuffix('_pan_bottom_collision'))
    for side, sign in (('left', 1), ('right', -1)):
        urdf = load_xacro(source, {'feed_side': side})
        robot = Robot(urdf, 'base_link', (0, 0, 0))
        check_floor_cameras(robot)
        bounds = np.array([s.bounds for s in robot.fixed if s.owner == 'welded_chassis'])
        assert np.allclose(bounds[:, 0, :2].min(axis=0), [-0.475, -0.280])
        assert np.allclose(bounds[:, 1, :2].max(axis=0), [0.475, 0.280])
        battery = next(s for s in robot.fixed if s.owner == 'compact_battery' and s.name == 'pack_envelope')
        assert np.allclose(bounds[:, 1, 2], 0.102), bounds
        assert np.allclose(battery.centre, [0.300, -sign * 0.172, 0.230]), battery.centre
        drive, caster = check_running_gear(robot)
        lift = check_lift(robot)
        green_urdf = load_xacro(source, {'view': 'feed_test', 'feed_side': side})
        lower_a_urdf = load_xacro(source, {'view': 'feed_test', 'feed_side': side, 'lower_compartment': 'a'})
        white_urdf = load_xacro(source, {'view': 'feed_test', 'feed_side': side, 'upper_feeder': 'white'})
        lower_a, lower_a_stroke = check_nozzle(lower_a_urdf, barn, side, 'lower', 'a')
        lower_b, lower_b_stroke = check_nozzle(green_urdf, barn, side, 'lower', 'b')
        upper, upper_stroke = check_nozzle(green_urdf, barn, side, 'upper')
        white_upper, white_stroke = check_nozzle(white_urdf, white_barn, side, 'upper')
        print(f'{side}: 轮胎 {drive * 1000:.1f} mm，脚轮 {caster * 1000:.1f} mm，'
              f'提升 {lift * 1000:.1f} mm')
        for name, clearance, stroke in (('下层圆筒 A', lower_a, lower_a_stroke),
                                        ('下层圆筒 B', lower_b, lower_b_stroke),
                                        ('上层绿盒', upper, upper_stroke),
                                        ('上层白盒', white_upper, white_stroke)):
            print(f'{side} {name}: 横倾 0、±1.25° 的最小刚性净空 {clearance*1000:.1f} mm，'
                  f'最大需伸出 {stroke*1000:.1f} mm')


if __name__ == '__main__':
    main()
