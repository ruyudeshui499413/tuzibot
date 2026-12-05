"""Gazebo 演示任务控制。位姿来自仿真，用于逐笼调度与补料演示。"""

import json
from math import atan2, cos, hypot, sin
from time import monotonic

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from sensor_msgs.msg import Image
from tf2_msgs.msg import TFMessage

from .mission_layout import Stop


def angle(value):
    return atan2(sin(value), cos(value))


class BarnMission(Node):
    def __init__(self):
        super().__init__('barn_mission')
        route = self.declare_parameter('route', '').value
        self.stops = [Stop(**item) for item in json.loads(route)]
        self.feed_total = sum(stop.action == 'feed' for stop in self.stops)
        self.refill_total = sum(stop.action == 'refill' for stop in self.stops)
        self.index = self.fed = self.refilled = 0
        self.finished = False
        self.pose = None
        self.received = float('-inf')
        self.dwell_until = None
        self.aligned = False
        self.status = 'WAITING'
        self.speed = 0.0
        self.command = self.create_publisher(Twist, 'cmd_vel', 1)
        self.preview = self.create_publisher(Image, 'debug_image', 1)
        self.create_subscription(TFMessage, 'world_pose', self.on_pose, 1)
        self.create_timer(0.04, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.create_timer(0.25, self.draw, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def on_pose(self, message):
        for transform in message.transforms:
            if transform.child_frame_id != 'tuzibot_line_demo':
                continue
            position, rotation = transform.transform.translation, transform.transform.rotation
            yaw = atan2(2 * (rotation.w * rotation.z + rotation.x * rotation.y),
                        1 - 2 * (rotation.y ** 2 + rotation.z ** 2))
            self.pose = position.x, position.y, yaw
            self.received = monotonic()
            return

    def advance(self):
        self.index += 1
        self.aligned = False
        self.dwell_until = None

    def complete_action(self, stop):
        if stop.action == 'feed':
            self.fed += 1
            self.get_logger().info(f'FEED {self.fed}/{self.feed_total} {stop.label}')
        else:
            self.refilled += 1
            self.get_logger().info(f'REFILL {self.refilled}/{self.refill_total} {stop.label}')
        self.advance()

    def navigate(self, stop, now):
        command = Twist()
        x, y, yaw = self.pose
        if self.dwell_until is not None:
            if now >= self.dwell_until:
                self.complete_action(stop)
            return command

        heading_error = angle(stop.heading - yaw)
        if not self.aligned and abs(heading_error) > 0.045:
            self.status = 'TURNING'
            command.angular.z = float(np.clip(3.5 * heading_error, -1.40, 1.40))
            return command
        self.aligned = True

        sign = -1 if stop.reverse else 1
        dx, dy = stop.x - x, stop.y - y
        along = sign * (cos(stop.heading) * dx + sin(stop.heading) * dy)
        cross = -sin(stop.heading) * dx + cos(stop.heading) * dy
        distance = hypot(dx, dy)
        if along <= 0.015 and abs(cross) <= 0.045:
            if not stop.action:
                self.advance()
            else:
                self.status = 'FEEDING' if stop.action == 'feed' else 'REFILLING'
                self.dwell_until = now + (0.20 if stop.action == 'feed' else 1.4)
            return command

        # 横向误差以有符号的前视距离换算为航向修正，倒车仍保持工作侧朝笼。
        correction = atan2(sign * cross, max(0.26, min(0.60, abs(along))))
        error = angle(heading_error + correction)
        self.status = 'REVERSING' if stop.reverse else 'DRIVING'
        command.angular.z = float(np.clip(3.2 * error, -1.35, 1.35))
        direction = sign if along >= 0 else -sign
        command.linear.x = direction * min(stop.speed, max(0.055, 4.0 * distance)) * max(0.12, cos(error))
        return command

    def tick(self):
        command = Twist()
        now = self.get_clock().now().nanoseconds / 1e9
        if self.index >= len(self.stops):
            self.status = 'COMPLETE'
            if not self.finished:
                self.get_logger().info(f'MISSION COMPLETE: {self.fed} cages, {self.refilled} refills')
                self.finished = True
        elif now == 0.0:
            self.status = 'PRESS PLAY'
        elif self.pose is None or monotonic() - self.received > 0.45:
            self.status = 'WAITING FOR POSE'
        else:
            command = self.navigate(self.stops[self.index], now)
        self.speed = command.linear.x
        self.command.publish(command)

    def draw(self):
        if not self.preview.get_subscription_count():
            return
        board = np.full((285, 540, 3), (19, 33, 43), dtype=np.uint8)
        target = self.stops[self.index].label if self.index < len(self.stops) else ''
        target = 'PARKED AT REFILL STATION' if self.finished else target or 'TRANSIT / HEADLAND'
        lines = (
            ('TUZIBOT / BARN DEMO', (171, 209, 235)),
            (self.status, (113, 231, 186)),
            (target, (245, 208, 95)),
            (f'CAGES   {self.fed:02d} / {self.feed_total}', (242, 247, 250)),
            (f'REFILLS {self.refilled:02d} / {self.refill_total}', (242, 247, 250)),
            (f'SPEED CMD {abs(self.speed):.2f} m/s', (171, 209, 235)),
        )
        for row, (text, color) in enumerate(lines):
            cv2.putText(board, text, (19, 36 + 42 * row), cv2.FONT_HERSHEY_SIMPLEX, 0.72, color, 2)
        self.preview.publish(Image(height=285, width=540, encoding='rgb8',
                                   step=board.strides[0], data=board.tobytes()))


def main(args=None):
    rclpy.init(args=args)
    node = BarnMission()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.command.publish(Twist())
            rclpy.shutdown()
        node.destroy_node()
