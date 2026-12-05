#!/usr/bin/env python3
"""Drive the RViz preview of the single bucket and its passive cam."""

from math import isfinite

from geometry_msgs.msg import Point
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from visualization_msgs.msg import Marker, MarkerArray


LIFT = 'bucket_lift_joint'
TIP = 'bucket_tip_joint'


def cam_angle(height, cam_start, stroke, max_angle):
    fraction = min(1.0, max(0.0, (height - cam_start) / (stroke - cam_start)))
    return max_angle * fraction**2 * (3.0 - 2.0 * fraction)


def travel_fraction(time, duration, ramp):
    if time < ramp:
        distance = time**2 / (2.0 * ramp)
    elif time > duration - ramp:
        distance = duration - ramp - (duration - time)**2 / (2.0 * ramp)
    else:
        distance = time - ramp / 2.0
    return distance / (duration - ramp)


class BucketElevatorDemo(Node):
    def __init__(self):
        super().__init__('bucket_elevator_animation')
        self.stroke = self.declare_parameter('stroke', 1.915).value
        self.cam_start = self.declare_parameter('cam_start', 1.655).value
        self.max_angle = self.declare_parameter('max_angle', -1.42).value
        self.manual = self.declare_parameter('manual', False).value
        self.height = self.declare_parameter('initial_lift', 0.0).value
        if not 0.0 < self.cam_start < self.stroke:
            raise ValueError('The cam must engage within the lift stroke.')

        clear_travel = self.cam_start / 0.52 + 0.35
        self.phases = (
            ('Load at lower stop', 1.7, 0.0, 0.0, 0.0),
            ('Lift', clear_travel, 0.0, self.cam_start, 0.35),
            ('Cam turns bucket', 2.1, self.cam_start, self.stroke, 0.25),
            ('Unload into buffer', 1.25, self.stroke, self.stroke, 0.0),
            ('Cam resets bucket', 2.1, self.stroke, self.cam_start, 0.25),
            ('Empty bucket returns', clear_travel, self.cam_start, 0.0, 0.35),
        )
        self.period = sum(phase[1] for phase in self.phases)
        self.joints = self.create_publisher(JointState, 'joint_states', 10)
        self.markers = self.create_publisher(MarkerArray, 'bucket_markers', 10)
        if self.manual:
            self.create_subscription(JointState, 'lift_input', self.set_height, 10)
        self.start = self.get_clock().now()
        self.create_timer(1 / 30.0, self.update)

    def set_height(self, message):
        if LIFT in message.name:
            index = message.name.index(LIFT)
            if index < len(message.position):
                height = message.position[index]
                if isfinite(height):
                    self.height = max(0.0, min(self.stroke, height))

    def cycle(self, elapsed):
        time = elapsed % self.period
        for index, (label, duration, start, end, ramp) in enumerate(self.phases):
            if time < duration:
                fraction = travel_fraction(time, duration, ramp) if ramp else 0.0
                self.height = start + (end - start) * fraction
                return index, label, time / duration
            time -= duration
        return 0, self.phases[0][0], 0.0

    def update(self):
        now = self.get_clock().now()
        stamp = now.to_msg()
        if self.manual:
            phase, text, progress = -1, 'Inspect', 0.0
        else:
            phase, text, progress = self.cycle((now - self.start).nanoseconds / 1e9)
        tip = cam_angle(self.height, self.cam_start, self.stroke, self.max_angle)
        state = JointState(name=[LIFT, TIP], position=[self.height, tip])
        state.header.stamp = stamp
        self.joints.publish(state)
        self.show_markers(stamp, phase, text, progress)

    def show_markers(self, stamp, phase, text, progress):
        label = Marker(ns='bucket', id=0, type=Marker.TEXT_VIEW_FACING)
        label.header.frame_id = 'bucket_carriage'
        label.header.stamp = stamp
        label.frame_locked = True
        label.pose.orientation.w = 1.0
        label.pose.position.x = 0.28
        label.pose.position.z = 0.027
        label.text = f'{text}\n{self.height:.3f} m'
        label.scale.z = 0.042
        label.color.r, label.color.g, label.color.b, label.color.a = 0.09, 0.17, 0.22, 1.0

        pellets = Marker(ns='bucket', id=1, type=Marker.SPHERE_LIST)
        pellets.header.frame_id = 'base_link'
        pellets.header.stamp = stamp
        pellets.pose.orientation.w = 1.0
        pellets.scale.x = pellets.scale.y = pellets.scale.z = 0.012
        pellets.color.r, pellets.color.g, pellets.color.b, pellets.color.a = 0.51, 0.29, 0.10, 1.0
        if phase in (0, 3):
            # Schematics for the falling grain only. RViz does not simulate flow.
            for index in range(24):
                p = (progress * 3.5 - index / 24) % 1.0
                y = ((index % 5) - 2) * 0.014
                if phase == 0:
                    x, z = -0.22 + 0.167 * p, 0.53 - 0.16 * p - 0.05 * p**2
                else:
                    x, z = -0.144 - 0.235 * p, 0.308 + self.stroke - 0.14 * p - 0.13 * p**2
                pellets.points.append(Point(x=x, y=y, z=z))
        else:
            pellets.action = Marker.DELETE
        self.markers.publish(MarkerArray(markers=[label, pellets]))


def main():
    rclpy.init()
    node = BucketElevatorDemo()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
