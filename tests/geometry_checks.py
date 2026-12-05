"""读取当前 URDF 和 SDF，并用定向包围盒检查刚性净空。"""

from dataclasses import dataclass
from math import cos, sin
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np
import xacro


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

    def closest(self, solid):
        if not self.solids:
            return float('inf'), ''
        half = np.abs(solid.axes) @ solid.half_size
        bounds = np.max(np.abs(self.centres - solid.centre) - self.halves - half, axis=1)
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
    def __init__(self, urdf, root='base_link'):
        self.root = root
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
        self.fixed = placed(self, {}, self.geometry)

    def limits(self, name):
        limit = self.joints[name].find('limit')
        return float(limit.get('lower')), float(limit.get('upper'))

    def poses(self, joints):
        transforms = {self.root: frame()}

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

def load_xacro(path, mappings=None):
    return ET.fromstring(xacro.process_file(str(path), mappings=mappings).toxml())


def load_barn(description, mappings):
    world_file = Path('worlds/rabbit_barn.sdf.xacro')
    source = Path(__file__).resolve().parents[1] / 'src/tuzibot_simulation' / world_file
    if not source.is_file():
        from ament_index_python.packages import get_package_share_directory
        source = Path(get_package_share_directory('tuzibot_simulation')) / world_file
    return load_xacro(source, {'description_dir': str(description.resolve()), **mappings})


def barn_solids(directory, aisle_width, *, upper_feeder='green'):
    sdf = load_barn(directory, {
        'aisle_width': str(aisle_width),
        'upper_feeder': upper_feeder,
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


def placed(robot, pose, geometry):
    transforms = robot.poses(pose)
    return tuple(Solid(s.owner, s.name, transforms[s.owner] @ s.pose, s.half_size) for s in geometry)


def description_directory():
    source = Path(__file__).resolve().parents[1] / 'src/tuzibot_description'
    if (source / 'urdf').is_dir():
        return source
    from ament_index_python.packages import get_package_share_directory
    return Path(get_package_share_directory('tuzibot_description'))
