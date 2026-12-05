"""从只读串口接收 IMU，按安装朝向重映射并发布 ROS 2 读数。"""

import fcntl
from math import radians
import os
import termios
from time import monotonic

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from tf_transformations import quaternion_from_euler, quaternion_multiply

from .wit import AXIS_ROTATIONS, WitParser, rotate_vector

FRAME_TIMEOUT = 0.75
RETRY_INTERVAL = 1.0


def open_uart(port, speed):
    descriptor = os.open(port, os.O_RDONLY | os.O_NOCTTY | os.O_NONBLOCK)
    try:
        options = termios.tcgetattr(descriptor)
        options[:6] = [0, 0, termios.CS8 | termios.CLOCAL | termios.CREAD, 0, speed, speed]
        options[6][termios.VMIN] = 1
        options[6][termios.VTIME] = 0
        termios.tcsetattr(descriptor, termios.TCSAFLUSH, options)
        fcntl.ioctl(descriptor, termios.TIOCEXCL)
        return descriptor
    except BaseException:
        os.close(descriptor)
        raise


class ImuSerial(Node):
    def __init__(self):
        super().__init__('tuzibot_wit_imu')
        self.declare_parameters('', [('port', '/dev/ttyUSB0'), ('baud', 115200), ('x_direction', 'unknown')])
        self.port = self.get_parameter('port').value
        baud = self.get_parameter('baud').value
        self.speed = getattr(termios, f'B{baud}', None)
        self.direction = self.get_parameter('x_direction').value
        if self.speed is None or self.direction not in AXIS_ROTATIONS:
            raise ValueError('串口波特率或 IMU 安装朝向无效')
        yaw, self.cosine, self.sine = AXIS_ROTATIONS[self.direction]
        self.to_sensor = quaternion_from_euler(0.0, 0.0, radians(-yaw))
        self.frame = 'imu_sensor' if self.direction == 'unknown' else 'imu_link'
        self.output = self.create_publisher(Imu, '/imu/data', qos_profile_sensor_data)
        self.descriptor = None
        self.next_open = 0.0
        self.last_frame = 0.0
        self.parser = WitParser()
        self.create_timer(0.01, self.read_uart)

    def close_uart(self):
        if self.descriptor is not None:
            try:
                fcntl.ioctl(self.descriptor, termios.TIOCNXCL)
            except OSError:
                # USB 已断开时，内核已移除串口。
                pass
            os.close(self.descriptor)
            self.descriptor = None
            self.parser = WitParser()

    def read_uart(self):
        now = monotonic()
        if self.descriptor is None:
            if now < self.next_open:
                return
            try:
                self.descriptor = open_uart(self.port, self.speed)
            except OSError as error:
                self.get_logger().warning(f'等待串口 IMU，{error}', throttle_duration_sec=5.0)
                self.next_open = now + RETRY_INTERVAL
                return
            self.last_frame = now
            self.get_logger().info(f'已打开串口 IMU {self.port}，坐标系 {self.frame}')
        try:
            data = os.read(self.descriptor, 4096)
            if not data:
                raise OSError('串口已断开')
        except BlockingIOError:
            data = b''
        except OSError as error:
            self.reconnect(now, str(error))
            return
        for acceleration, angular, angles in self.parser.feed(data):
            self.last_frame = now
            self.publish_sample(acceleration, angular, angles)
        if now - self.last_frame >= FRAME_TIMEOUT:
            self.reconnect(now, '有效姿态帧超时')

    def reconnect(self, now, reason):
        self.get_logger().warning(f'IMU 串口将重新连接，{reason}', throttle_duration_sec=5.0)
        self.close_uart()
        self.next_open = now + RETRY_INTERVAL

    def publish_sample(self, acceleration, angular, angles):
        message = Imu()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = self.frame
        quat = quaternion_multiply(quaternion_from_euler(*angles), self.to_sensor)
        message.orientation.x, message.orientation.y, message.orientation.z, message.orientation.w = map(float, quat)
        acc = message.linear_acceleration
        acc.x, acc.y, acc.z = rotate_vector(acceleration, self.cosine, self.sine)
        gyro = message.angular_velocity
        gyro.x, gyro.y, gyro.z = rotate_vector(angular, self.cosine, self.sine)
        self.output.publish(message)


def main():
    rclpy.init()
    node = None
    try:
        node = ImuSerial()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node:
            node.close_uart()
            node.destroy_node()
        rclpy.try_shutdown()
