"""用伪串口检查 IMU 数据中断和设备重新出现。"""

import os
from pathlib import Path
import pty
import signal
import struct
from subprocess import Popen, TimeoutExpired
from tempfile import TemporaryDirectory
from time import monotonic

import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu


def packet(kind, x, y, z):
    payload = struct.pack('<BB4h', 0x55, kind, x, y, z, 0)
    return payload + bytes([sum(payload) & 0xff])


def attach(path):
    master, slave = pty.openpty()
    path.symlink_to(os.ttyname(slave))
    os.close(slave)
    return master


def check(node, path, master):
    readings = []
    subscription = node.create_subscription(
        Imu, '/imu/data', readings.append, qos_profile_sensor_data)

    def stream(fd, raw_z):
        frame = packet(0x51, 0, 0, raw_z) + packet(0x52, 0, 0, 0) + packet(0x53, 0, 0, 0)
        expected = raw_z * 16 * 9.80665 / 32768
        end = monotonic() + 4
        while monotonic() < end:
            os.write(fd, frame)
            rclpy.spin_once(node, timeout_sec=.04)
            if readings and abs(readings[-1].linear_acceleration.z - expected) < .001:
                return
        raise AssertionError('未收到当前串口的新 IMU 样本')

    stream(master, 2048)
    silence = monotonic() + 1.9
    while monotonic() < silence:
        rclpy.spin_once(node, timeout_sec=.05)
    stream(master, 2150)
    print('IMU 无有效帧后重新打开原串口', flush=True)
    path.unlink()
    replacement = attach(path)
    os.close(master)
    try:
        stream(replacement, 2250)
        print('IMU 串口换设备后继续发布新数据', flush=True)
    finally:
        os.close(replacement)
        node.destroy_subscription(subscription)


if __name__ == '__main__':
    rclpy.init()
    check_node = rclpy.create_node('check_imu_reconnect')
    with TemporaryDirectory() as directory:
        port = Path(directory) / 'imu'
        fd = attach(port)
        child = Popen(['ros2', 'run', 'tuzibot_imu', 'wit_imu', '--ros-args', '-p', f'port:={port}'],
                      start_new_session=True)
        try:
            check(check_node, port, fd)
        finally:
            os.killpg(child.pid, signal.SIGINT)
            try:
                child.wait(timeout=5)
            except TimeoutExpired:
                child.kill()
                child.wait()
            check_node.destroy_node()
            rclpy.shutdown()
