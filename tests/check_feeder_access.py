#!/usr/bin/env python3
"""Check fixed feeding heads on both sides of the conceptual two-tier cages."""

import argparse
from dataclasses import dataclass
import json
from math import ceil, cos, isfinite, pi, sin
from pathlib import Path
import sys
from xml.etree import ElementTree as ET

import numpy as np
import xacro


ROBOT_ORIGIN = (-0.10, 0.0, 0.002)
LEVELS = ('lower', 'upper')
MOTIONS = ('yaw', 'extension')
JOINTS = tuple(f'{level}_chute_{motion}_joint' for level in LEVELS for motion in MOTIONS)
POSE_ARGS = tuple(f'{level}_{motion}' for level in LEVELS for motion in MOTIONS)
# Model review margins in metres. The bounding boxes themselves are conservative
# for cylinders and spheres. Sampling does not establish real-world tolerances.
MECHANICAL_MARGIN = 0.004
DROP_EDGE_MARGIN = 0.020
DROP_RADIUS = 0.008
FLOOR_CONTACT_LINKS = ('left_wheel_link', 'right_wheel_link', 'front_caster_link', 'rear_caster_link')


def vector(value):
    return np.fromstring(value, sep=' ')


def frame(xyz=None, rpy=None):
    matrix = np.eye(4)
    if xyz is not None:
        matrix[:3, 3] = xyz
    if rpy is not None:
        roll, pitch, yaw = rpy
        sr, sp, sy = sin(roll), sin(pitch), sin(yaw)
        cr, cp, cy = cos(roll), cos(pitch), cos(yaw)
        matrix[:3, :3] = [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ]
    return matrix


def revolute(axis, angle):
    x, y, z = axis
    cross = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    matrix = np.eye(4)
    matrix[:3, :3] = np.eye(3) + sin(angle) * cross + (1 - cos(angle)) * (cross @ cross)
    return matrix


def urdf_origin(element):
    origin = element.find('origin')
    if origin is None:
        return frame()
    return frame(vector(origin.get('xyz', '0 0 0')), vector(origin.get('rpy', '0 0 0')))


def sdf_pose(element):
    pose = element.find('pose')
    if pose is None:
        return frame()
    if pose.attrib:
        raise ValueError(f'Unsupported SDF pose attributes: {pose.attrib}')
    values = vector(pose.text)
    return frame(values[:3], values[3:])


def half_dimensions(element, urdf):
    shape = element.find('geometry')[0]
    if shape.tag == 'box':
        size = shape.get('size') if urdf else shape.findtext('size')
        return vector(size) / 2
    if shape.tag in ('sphere', 'cylinder'):
        radius = float(shape.get('radius') if urdf else shape.findtext('radius'))
        if shape.tag == 'sphere':
            return np.full(3, radius)
        length = float(shape.get('length') if urdf else shape.findtext('length'))
        return np.array([radius, radius, length / 2])
    raise ValueError(f'Unsupported geometry {shape.tag}')


@dataclass(frozen=True)
class Solid:
    owner: str
    name: str
    pose: np.ndarray
    half_size: np.ndarray

    @property
    def centre(self):
        return self.pose[:3, 3]

    @property
    def axes(self):
        return self.pose[:3, :3]

    @property
    def bounds(self):
        half = np.abs(self.axes) @ self.half_size
        return self.centre - half, self.centre + half


def separation(first, second):
    # Separating-axis test for oriented boxes. Positive projections are
    # conservative lower bounds for the shortest distance between the solids.
    a, b = first.axes.T, second.axes.T
    crossed = np.cross(a[:, None], b[None, :]).reshape(-1, 3)
    lengths = np.linalg.norm(crossed, axis=1)
    active = lengths > 1e-9
    axes = np.concatenate((a, b, crossed[active] / lengths[active, None]))
    extent_a = np.abs(axes @ first.axes) @ first.half_size
    extent_b = np.abs(axes @ second.axes) @ second.half_size
    return float(np.max(np.abs(axes @ (second.centre - first.centre)) - extent_a - extent_b))


class Scene:
    def __init__(self, elements):
        self.solids = tuple(elements)
        self.centres = np.array([solid.centre for solid in self.solids])
        self.halves = np.array([np.abs(solid.axes) @ solid.half_size for solid in self.solids])
        self.floor = np.array([solid.name == 'concrete_collision' for solid in self.solids])

    def closest(self, solid):
        if not self.solids:
            return float('inf'), ''
        half = np.abs(solid.axes) @ solid.half_size
        bounds = np.max(np.abs(self.centres - solid.centre) - self.halves - half, axis=1)
        if solid.owner in FLOOR_CONTACT_LINKS:
            bounds = np.where(self.floor, np.inf, bounds)
        nearest = np.argmin(bounds)
        if not np.isfinite(bounds[nearest]):
            return float('inf'), ''

        def compare(index):
            other = self.solids[index]
            gap = separation(solid, other)
            return gap, f'{solid.owner}/{solid.name} / {other.owner}/{other.name}'

        closest = compare(nearest)
        for index in np.flatnonzero(bounds <= closest[0]):
            if index == nearest:
                continue
            if bounds[index] > closest[0]:
                continue
            closest = min(closest, compare(index))
        return closest


class Robot:
    def __init__(self, urdf, root='base_footprint', origin=ROBOT_ORIGIN):
        self.root = root
        self.origin = origin
        self.joints = {joint.get('name'): joint for joint in urdf.findall('joint')}
        self.links = {joint.find('child').get('link'): name for name, joint in self.joints.items()}
        self.origins = {name: urdf_origin(joint) for name, joint in self.joints.items()}
        self.axes = {
            name: vector(joint.find('axis').get('xyz'))
            for name, joint in self.joints.items() if joint.find('axis') is not None
        }
        self.geometry = [
            Solid(link.get('name'), collision.get('name') or link.get('name'),
                  urdf_origin(collision), half_dimensions(collision, urdf=True))
            for link in urdf.findall('link') for collision in link.findall('collision')
        ]
        groups = {f'{level}_chute_yaw_joint': level for level in LEVELS}
        self.moving = {}
        for child in self.links:
            link = child
            while link in self.links:
                name = self.links[link]
                if name in groups:
                    self.moving[child] = groups[name]
                    break
                link = self.joints[name].find('parent').get('link')
        poses = self.poses({})
        self.fixed = [
            Solid(item.owner, item.name, poses[item.owner] @ item.pose, item.half_size)
            for item in self.geometry if item.owner not in self.moving
        ]
        self.fixed_scene = Scene(self.fixed)
        # Each head's nested parts intentionally overlap. Check between the
        # heads and against the chassis geometry for all sampled joint states.
        self.head_geometry = {
            level: tuple(item for item in self.geometry if self.moving.get(item.owner) == level)
            for level in LEVELS
        }
        self.fixed_margins = {}
        self.head_margins = {}

    def limits(self, name):
        limit = self.joints[name].find('limit')
        return float(limit.get('lower')), float(limit.get('upper'))

    def poses(self, joints):
        transforms = {self.root: frame(self.origin)}

        def value(name):
            mimic = self.joints[name].find('mimic')
            if mimic is None:
                return joints.get(name, 0.0)
            return (value(mimic.get('joint')) * float(mimic.get('multiplier', '1'))
                    + float(mimic.get('offset', '0')))

        def transform(link):
            if link not in transforms:
                name = self.links[link]
                joint = self.joints[name]
                parent = transform(joint.find('parent').get('link'))
                motion = np.eye(4)
                if joint.get('type') == 'prismatic':
                    motion = frame(self.axes[name] * value(name))
                elif joint.get('type') in ('revolute', 'continuous'):
                    motion = revolute(self.axes[name], value(name))
                transforms[link] = parent @ self.origins[name] @ motion
            return transforms[link]

        for link in self.links:
            transform(link)
        return transforms

    def placed_head(self, level, poses):
        return [
            Solid(item.owner, item.name, poses[item.owner] @ item.pose, item.half_size)
            for item in self.head_geometry[level]
        ]

    def clearance(self, joints, scene):
        poses = self.poses(joints)
        if scene not in self.fixed_margins:
            self.fixed_margins[scene] = min(scene.closest(solid) for solid in self.fixed)
        minimum = self.fixed_margins[scene]
        heads = {}
        for level in LEVELS:
            key = (scene, level, *(joints.get(f'{level}_chute_{motion}_joint', 0.0) for motion in MOTIONS))
            heads[level] = self.placed_head(level, poses)
            if key not in self.head_margins:
                internal = min(self.fixed_scene.closest(solid) for solid in heads[level])
                external = min(scene.closest(solid) for solid in heads[level])
                self.head_margins[key] = min(external, (internal[0], f'robot: {internal[1]}'))
            minimum = min(minimum, self.head_margins[key])
        upper = Scene(heads['upper'])
        cross = min(upper.closest(solid) for solid in heads['lower'])
        minimum = min(minimum, (cross[0], f'between heads: {cross[1]}'))
        return minimum


def load_xacro(path, mappings=None):
    return ET.fromstring(xacro.process_file(str(path), mappings=mappings).toxml())


def load_barn(description, mappings):
    world_file = Path('worlds/rabbit_barn.sdf.xacro')
    source = Path(__file__).resolve().parents[1] / 'src/tuzibot_simulation' / world_file
    if not source.is_file():
        from ament_index_python.packages import get_package_share_directory
        source = Path(get_package_share_directory('tuzibot_simulation')) / world_file
    return load_xacro(source, {'description_dir': str(description.resolve()), **mappings})


def barn_solids(directory, aisle_width, rim_heights=None, *, feeder_layout='legacy', upper_feeder='green'):
    sdf = load_barn(directory, {
        'aisle_width': str(aisle_width),
        'feeder_layout': feeder_layout,
        'upper_feeder': upper_feeder,
        **(rim_heights or {}),
    })
    solids = []
    for model in sdf.findall('./world/model'):
        for link in model.findall('link'):
            for collision in link.findall('collision'):
                solids.append(Solid(
                    model.get('name'), collision.get('name'),
                    sdf_pose(model) @ sdf_pose(link) @ sdf_pose(collision),
                    half_dimensions(collision, urdf=False),
                ))
    return solids


def expand(directory, aisle_width, rim_heights=None, head_heights=None):
    robot = Robot(load_xacro(directory / 'urdf' / 'feeding_robot.urdf.xacro', head_heights))
    return robot, barn_solids(directory, aisle_width, rim_heights)


def feeder_geometry(solids, side, level):
    owner, face = ('cage_row_1', 'neg') if side == 'left' else ('cage_row_2', 'pos')
    tier = 'l1_clear_rect' if level == 'lower' else 'l2_white_box'
    stem = f'bay_2_{face}_{tier}'
    parts = {item.name: item for item in solids if item.owner == owner}

    def part(suffix):
        return parts[f'{stem}_{suffix}_collision']

    wall_a, wall_b = sorted((part('wall_a'), part('wall_b')), key=lambda wall: wall.centre[1])
    end_a, end_b = sorted((part('end_a'), part('end_b')), key=lambda wall: wall.centre[0])
    lower = np.array([end_a.bounds[1][0], wall_a.bounds[1][1]])
    upper = np.array([end_b.bounds[0][0], wall_b.bounds[0][1]])
    return lower, upper, wall_a.bounds[1][2], part('bottom')


def drop_clearance(point, lower, upper, bottom, solids):
    margin = float(min(np.min(point[:2] - lower), np.min(upper - point[:2])))
    if margin < DROP_EDGE_MARGIN:
        return margin, 'feeder interior'
    start_z = bottom.bounds[1][2] + 0.002
    column = Solid(
        'outlet', 'drop column', frame([point[0], point[1], (point[2] + start_z) / 2]),
        np.array([DROP_RADIUS, DROP_RADIUS, (point[2] - start_z) / 2]),
    )
    clearance, pair = Scene(item for item in solids if item is not bottom).closest(column)
    return min((clearance, pair), (margin, 'feeder interior'))


def joint_values(pose):
    return {joint: pose.get(argument, 0.0) for joint, argument in zip(JOINTS, POSE_ARGS)}


def sequence(pose):
    stowed = (0.0,) * len(JOINTS)
    turned = tuple(pose.get(name, 0.0) if name.endswith('_yaw') else 0.0 for name in POSE_ARGS)
    extended = tuple(pose.get(name, 0.0) for name in POSE_ARGS)
    turn_steps = ceil(max(abs(value) for value in turned) / 0.012)
    extension_steps = ceil(max(b - a for a, b in zip(turned, extended)) / 0.0014)
    return [
        ('stowed', stowed, stowed, 1),
        ('turn', stowed, turned, turn_steps),
        ('extend', turned, extended, extension_steps),
        ('retract', extended, turned, extension_steps),
        ('return', turned, stowed, turn_steps),
    ]


def check_path(robot, scene, pose):
    minima = {}
    cache = {}
    for stage, start, stop, steps in sequence(pose):
        stage_minimum = (float('inf'), '')
        for sample in np.linspace(start, stop, max(1, steps) + 1):
            key = tuple(round(value, 12) for value in sample)
            if key not in cache:
                cache[key] = robot.clearance(dict(zip(JOINTS, key)), scene)
            stage_minimum = min(stage_minimum, cache[key])
            if stage_minimum[0] < MECHANICAL_MARGIN:
                gap, pair = stage_minimum
                return None, len(cache), f'{stage}: {gap * 1000:.1f} mm, {pair}'
        minima[stage] = {'clearance_m': stage_minimum[0], 'pair': stage_minimum[1]}
    return minima, len(cache), ''


def check_case(robot, solids, scene, side, level):
    sign = 1 if side == 'left' else -1
    yaw = sign * pi / 2
    lower, upper, rim, bottom = feeder_geometry(solids, side, level)
    nearest = lower[1] if sign == 1 else -upper[1]
    farthest = upper[1] if sign == 1 else -lower[1]
    extension_joint = f'{level}_chute_extension_joint'
    yaw_joint = f'{level}_chute_yaw_joint'
    outlet_link = f'{level}_chute_outlet'
    min_extension, max_extension = robot.limits(extension_joint)
    at_zero = robot.poses({yaw_joint: yaw})[outlet_link][:3, 3]
    at_max = robot.poses({yaw_joint: yaw, extension_joint: max_extension})[outlet_link][:3, 3]
    slope = (at_max - at_zero) / max_extension
    failures = []
    failed_travel = float('inf')
    # The best insertion depth may change with width since the horizontal
    # motion follows a sloping guide and the heads do not change elevation.
    candidate_offsets = [0.046, 0.030, 0.062, *np.arange(0.024, farthest - nearest, 0.008)]
    for inboard in candidate_offsets:
        radial = nearest + inboard
        if radial >= farthest - DROP_EDGE_MARGIN:
            continue
        extension = (sign * radial - at_zero[1]) / slope[1]
        if not min_extension <= extension <= max_extension:
            failures.append(f'reach {abs(at_max[1]):.3f} m < target {radial:.3f} m')
            continue
        if extension >= failed_travel:
            continue  # A longer straight stroke would revisit the failed pose.
        pose = {f'{level}_yaw': yaw, f'{level}_extension': float(extension)}
        poses = robot.poses(joint_values(pose))
        point = poses[outlet_link][:3, 3]
        if point[2] - rim < MECHANICAL_MARGIN:
            failures.append(f'outlet z={point[2]:.3f} m does not clear rim z={rim:.3f} m')
            continue
        other_level = 'lower' if level == 'upper' else 'upper'
        drop_obstacles = [*solids, *robot.fixed, *robot.placed_head(other_level, poses)]
        drop_margin, pair = drop_clearance(point, lower, upper, bottom, drop_obstacles)
        if drop_margin < MECHANICAL_MARGIN:
            failures.append(f'drop: {drop_margin * 1000:.1f} mm, {pair}')
            continue
        stages, samples, error = check_path(robot, scene, pose)
        if stages is None:
            failures.append(error)
            if error.startswith(('stowed:', 'turn:')):
                break  # Changing the extension cannot fix these stages.
            failed_travel = extension
            continue
        return {
            'side': side, 'level': level, 'passed': True, 'pose': pose,
            'outlet_xyz': point.tolist(), 'rim_height_m': float(rim),
            'rim_inboard_m': float(radial - nearest), 'drop_clearance_m': drop_margin,
            'clearance_m': min(stage['clearance_m'] for stage in stages.values()),
            'stages': stages, 'samples': samples,
        }
    return {'side': side, 'level': level, 'passed': False, 'failures': sorted(set(failures))}


def check_paired(robot, solids, scene, side, singles):
    result = {'side': side, 'level': 'both', 'passed': False}
    if not all(case['passed'] for case in singles):
        return {**result, 'failures': ['a single-layer feeding path did not pass']}
    pose = {name: value for case in singles for name, value in case['pose'].items()}
    stages, samples, error = check_path(robot, scene, pose)
    if stages is None:
        return {**result, 'failures': [error]}
    poses = robot.poses(joint_values(pose))
    drop_margins = []
    for level, other_level in (LEVELS, LEVELS[::-1]):
        lower, upper, _, bottom = feeder_geometry(solids, side, level)
        point = poses[f'{level}_chute_outlet'][:3, 3]
        drop_obstacles = [*solids, *robot.fixed, *robot.placed_head(other_level, poses)]
        margin, pair = drop_clearance(point, lower, upper, bottom, drop_obstacles)
        if margin < MECHANICAL_MARGIN:
            return {**result, 'failures': [f'{level} drop: {margin * 1000:.1f} mm, {pair}']}
        drop_margins.append(margin)
    return {
        **result, 'passed': True, 'pose': pose, 'samples': samples, 'stages': stages,
        'drop_clearance_m': min(drop_margins),
        'clearance_m': min(stage['clearance_m'] for stage in stages.values()),
    }


def description_directory(directory=None):
    source = Path(__file__).resolve().parents[1] / 'src/tuzibot_description'
    candidate = Path(directory) if directory is not None else source
    if (candidate / 'urdf').is_dir():
        return candidate
    from ament_index_python.packages import get_package_share_directory
    return Path(get_package_share_directory('tuzibot_description'))


def check_access(aisle_width, directory=None, rim_heights=None, head_heights=None):
    directory = description_directory(directory)
    robot, solids = expand(directory, aisle_width, rim_heights, head_heights)
    scene = Scene(solids)
    cases = [
        check_case(robot, solids, scene, side, level)
        for side in ('left', 'right') for level in LEVELS
    ]
    # Place a temporary obstacle in the verified path to prove that a collision
    # in the real articulated model is rejected by the checker.
    lower = next(case for case in cases if case['side'] == 'left' and case['level'] == 'lower')
    if lower['passed']:
        obstacle = Solid('negative_control', 'blocked_nozzle', frame(lower['outlet_xyz']),
                         np.full(3, 0.03))
        posed = joint_values(lower['pose'])
        forced_gap, pair = robot.clearance(posed, Scene([*solids, obstacle]))
        lower['blocked_path_rejected'] = forced_gap < 0 and 'negative_control' in pair
    paired = [check_paired(robot, solids, scene, side, [case for case in cases if case['side'] == side])
              for side in ('left', 'right')]
    return {'aisle_width_m': aisle_width, 'cases': cases + paired}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--aisle-width', type=float, action='append')
    for level in LEVELS:
        parser.add_argument(f'--{level}-rim-z', type=float)
        parser.add_argument(f'--{level}-head-z', type=float)
    parser.add_argument('--json', action='store_true', help='Emit reproducible poses and margins')
    args = parser.parse_args()
    widths = args.aisle_width or [0.8, 1.0, 1.2]
    if any(not 0.8 <= width <= 1.2 for width in widths):
        parser.error('aisle width must be in the 0.8–1.2 m study range')
    heights = {
        name: str(value) for name, value in vars(args).items()
        if name.endswith('_z') and value is not None
    }
    if any(not isfinite(float(value)) or float(value) <= 0 for value in heights.values()):
        parser.error('model heights must be finite and positive')
    rim_heights = {name: value for name, value in heights.items() if name.endswith('_rim_z')}
    head_heights = {name: value for name, value in heights.items() if name.endswith('_head_z')}
    results = [check_access(width, rim_heights=rim_heights, head_heights=head_heights) for width in widths]
    if args.json:
        print(json.dumps(results, indent=2, ensure_ascii=False))
    else:
        for result in results:
            for case in result['cases']:
                label = f"{result['aisle_width_m']:.2f} m {case['side']} {case['level']}"
                if case['passed']:
                    pose = ' '.join(f'{name}:={value:.6f}' for name, value in case['pose'].items())
                    print(f"{label}: PASS, margin {case['clearance_m'] * 1000:.1f} mm, "
                          f"drop {case['drop_clearance_m'] * 1000:.1f} mm, {pose}")
                else:
                    print(f"{label}: FAIL, {' | '.join(case['failures'])}")
                if case.get('blocked_path_rejected') is False:
                    print(f'{label}: FAIL, collision control did not detect the blocked path')
    return 0 if all(
        case['passed'] and case.get('blocked_path_rejected', True)
        for result in results for case in result['cases']
    ) else 1


if __name__ == '__main__':
    sys.exit(main())
