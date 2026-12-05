#!/usr/bin/env python3
"""Draw moving feed hoses between their fixed inlet and sliding nozzle frames."""

from geometry_msgs.msg import Point
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray


def hose_points(start, end, nozzle_up=None):
    """Sample the centreline, with a descending curve on the compact prototype."""
    if nozzle_up is not None:
        dx, dy, dz = (b - a for a, b in zip(start, end))
        handle_in = (start[0] + 0.15 * dx, start[1] + 0.22 * dy, start[2] + 0.46 * dz)
        handle_length = min(0.120, max(0.0, -0.45 * dz))
        handle_out = tuple(axis + handle_length * up for axis, up in zip(end, nozzle_up))
    else:
        handle_in = (start[0], start[1], start[2] - 0.19)
        handle_out = (end[0], end[1], end[2] + 0.17)
    for index in range(33):
        t = index / 32
        u = 1 - t
        yield tuple(u**3*a + 3*u**2*t*b + 3*u*t**2*c + t**3*d
                    for a, b, c, d in zip(start, handle_in, handle_out, end))


class HosePreview(Node):
    def __init__(self):
        super().__init__('hose_preview')
        self.reference = self.declare_parameter('reference_frame', 'demo_origin').value
        inlet_frames = self.declare_parameter('inlet_frames', ['hose_inlet']).value
        nozzle_frames = self.declare_parameter('nozzle_frames', ['hose_nozzle']).value
        self.diameter = self.declare_parameter('outer_diameter', 0.031).value
        self.compact = self.declare_parameter('compact_curve', False).value
        if not inlet_frames or len(inlet_frames) != len(nozzle_frames):
            raise ValueError('供料管的入口和管嘴坐标系应当逐一对应')
        self.hoses = tuple(zip(inlet_frames, nozzle_frames))
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.publisher = self.create_publisher(MarkerArray, 'hose', 1)
        self.timer = self.create_timer(0.1, self.draw_hose)

    def endpoint(self, child):
        transform = self.buffer.lookup_transform(self.reference, child, Time()).transform
        position = transform.translation
        return (position.x, position.y, position.z), transform.rotation

    def draw_hose(self):
        markers = []
        for index, (inlet, nozzle) in enumerate(self.hoses):
            try:
                start, _ = self.endpoint(inlet)
                end, rotation = self.endpoint(nozzle)
            except TransformException:
                continue
            marker = Marker()
            marker.header.frame_id = self.reference
            marker.ns = 'feeder_hoses'
            marker.id = index
            marker.type = Marker.LINE_STRIP
            marker.pose.orientation.w = 1.0
            marker.scale.x = self.diameter
            marker.color.r, marker.color.g, marker.color.b, marker.color.a = 0.08, 0.67, 0.50, 1.0
            nozzle_up = None
            if self.compact:
                x, y, z, w = rotation.x, rotation.y, rotation.z, rotation.w
                nozzle_up = (2*(x*z+y*w), 2*(y*z-x*w), 1-2*(x*x+y*y))
            marker.points = [Point(x=x, y=y, z=z) for x, y, z in hose_points(start, end, nozzle_up)]
            markers.append(marker)
        if markers:
            self.publisher.publish(MarkerArray(markers=markers))


def main():
    rclpy.init()
    node = HosePreview()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
