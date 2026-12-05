"""图像巡线节点。速度指令及调试图像均通过 ROS 发布。"""

from math import degrees, isfinite, radians
from time import monotonic

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image

from .vision import COLOR_THRESHOLDS, GroundLineDetector


def bgr_image(message):
    if message.encoding not in ('rgb8', 'bgr8') or message.step < message.width * 3:
        raise ValueError(f'相机需输出 RGB8 或 BGR8：{message.encoding}')
    rows = np.frombuffer(message.data, dtype=np.uint8).reshape(message.height, message.step)
    pixels = rows[:, :message.width * 3].reshape(message.height, message.width, 3)
    return cv2.cvtColor(pixels, cv2.COLOR_RGB2BGR) if message.encoding == 'rgb8' else pixels


class LineFollower(Node):
    def __init__(self):
        super().__init__('line_follower')
        self.declare_parameters('', [
            ('direction', 'forward'), ('speed', 0.16),
            ('camera_x', 0.420), ('camera_y', 0.0), ('camera_height', 0.065),
            ('camera_down_deg', 52.0), ('camera_hfov_deg', 100.0),
            ('guide_color', 'yellow'), ('hsv_low', [-1, -1, -1]), ('hsv_high', [-1, -1, -1]),
            ('lateral_gain', 1.8), ('heading_gain', 1.6),
            ('frame_timeout', 0.35), ('stop_delay', 0.25),
        ])
        def get(name):
            return self.get_parameter(name).value

        direction = get('direction')
        if direction not in ('forward', 'reverse'):
            raise ValueError('direction 必须为 forward 或 reverse')
        self.sign = 1 if direction == 'forward' else -1
        self.speed, self.lateral_gain, self.heading_gain = map(get, ('speed', 'lateral_gain', 'heading_gain'))
        self.timeout, self.stop_delay = map(get, ('frame_timeout', 'stop_delay'))
        if any(not isfinite(value) or value <= 0 for value in (self.speed, self.timeout, self.stop_delay)):
            raise ValueError('speed、frame_timeout 和 stop_delay 必须为正数')
        self.color = get('guide_color')
        if self.color not in COLOR_THRESHOLDS:
            raise ValueError('guide_color 必须为 yellow 或 blue')
        default_low, default_high = COLOR_THRESHOLDS[self.color]
        low, high = get('hsv_low'), get('hsv_high')
        self.detector = GroundLineDetector(
            get('camera_x'), self.sign * get('camera_y'), get('camera_height'),
            radians(get('camera_down_deg')), radians(get('camera_hfov_deg')),
            default_low if low == [-1, -1, -1] else low,
            default_high if high == [-1, -1, -1] else high,
        )
        self.line = None
        self.received = None
        self.valid_at = None
        self.valid_count = 0
        self.yaw_rate = 0.0
        self.state = None
        self.command = self.create_publisher(Twist, 'cmd_vel', 1)
        latest_image = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.debug = self.create_publisher(Image, 'debug_image', 1)
        self.create_subscription(Image, 'image', self.on_image, latest_image)
        # 用墙钟检查断流，仿真暂停时也能清空速度指令。
        self.create_timer(0.05, self.control, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def on_image(self, message):
        now = monotonic()
        previous = self.received
        self.received = now
        stamp = rclpy.time.Time.from_msg(message.header.stamp, clock_type=self.get_clock().clock_type)
        age = (self.get_clock().now() - stamp).nanoseconds / 1e9
        self.line = None
        if stamp.nanoseconds == 0 or not -0.05 <= age <= self.timeout:
            self.valid_count = 0
            self.valid_at = None
            return
        try:
            bgr = bgr_image(message)
            self.line, ground, mask = self.detector.detect(bgr)
        except (cv2.error, ValueError) as error:
            self.valid_count = 0
            self.get_logger().warning(f'图像处理失败：{error}', throttle_duration_sec=2.0)
            return

        if self.line:
            self.valid_count = self.valid_count + 1 if previous and now - previous <= self.timeout else 1
            self.valid_at = now
        else:
            self.valid_count = 0
        if self.debug.get_subscription_count():
            self.publish_debug(message, cv2.resize(bgr, (320, 240)), ground, mask)

    def publish_debug(self, message, bgr, ground, mask):
        preview = cv2.flip(ground, 0)
        overlay = cv2.flip(mask, 0) > 0
        preview[overlay] = (60, 230, 60)
        preview = cv2.resize(preview, (bgr.shape[1], bgr.shape[0]), interpolation=cv2.INTER_NEAREST)
        split = np.hstack((bgr, preview))
        status = f"{self.state or 'WAIT'} {self.color.upper()}"
        if self.line:
            status += f'  lateral {1000*self.line.lateral:+.0f} mm  heading {degrees(self.line.heading):+.1f} deg'
        cv2.putText(split, status, (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.63, (40, 240, 40), 2)
        rgb = cv2.cvtColor(split, cv2.COLOR_BGR2RGB)
        output = Image(header=message.header, height=rgb.shape[0], width=rgb.shape[1],
                       encoding='rgb8', step=rgb.strides[0], data=rgb.tobytes())
        self.debug.publish(output)

    def control(self):
        now = monotonic()
        command = Twist()
        state = 'STOP'
        if self.received is not None and now - self.received <= self.timeout:
            if self.valid_count >= 3 and self.line is not None:
                state = 'TRACK'
                demand = self.lateral_gain * self.line.lateral + self.heading_gain * self.line.heading
                self.yaw_rate += float(np.clip(np.clip(demand, -0.45, 0.45) - self.yaw_rate, -0.08, 0.08))
                command.linear.x = self.sign * self.speed
                command.angular.z = self.yaw_rate
            elif self.state in ('TRACK', 'SLOW') and self.valid_at is not None and now - self.valid_at < self.stop_delay:
                state = 'SLOW'
                command.linear.x = self.sign * self.speed / 3
        if state != 'TRACK':
            self.yaw_rate = 0.0
        self.command.publish(command)
        if state != self.state:
            self.get_logger().info(f'巡线状态 {state}')
            self.state = state


def main(args=None):
    cv2.setNumThreads(1)
    rclpy.init(args=args)
    node = LineFollower()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.command.publish(Twist())
            rclpy.shutdown()
        node.destroy_node()
