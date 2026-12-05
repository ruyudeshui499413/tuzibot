"""将 ROS 2 状态提供给公网中转，并在本车执行短时遥控许可。"""
import base64
from collections import deque
import json
from math import degrees, isfinite
import os
from secrets import token_urlsafe
import threading
from time import monotonic, time
from urllib.parse import urlsplit
from urllib.request import Request, urlopen

import cv2
import numpy as np
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.logging import LoggingSeverity
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rcl_interfaces.msg import Log
from sensor_msgs.msg import BatteryState, Image, Imu, JointState
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool
from tf_transformations import euler_from_quaternion

from .ble_control import (
    BleControl, GEARS, PARK, STATUS, STATUS_DETAIL, imu_frame, power_frame, velocity as ble_velocity,
)

CAMERAS = ('front', 'rear', 'guide')
WHEELS = ('left_wheel_joint', 'right_wheel_joint')
VELOCITIES = {
    'forward': (0.07, 0.0),
    'reverse': (-0.07, 0.0),
    'left': (0.0, 0.25),
    'right': (0.0, -0.25),
}
COMMAND_TOPIC = '/tuzibot/remote/cmd_vel'
WHEEL_STOP_SPEED = 0.02  # rad/s
WHEEL_STOP_TIME = 0.20  # s


class Motion:
    def __init__(self):
        self.hold = None
        self.direction = None
        self.deadline = 0.0
        self.finished = deque(maxlen=32)

    def cancel(self):
        if self.hold:
            self.finished.append(self.hold)
        self.hold = self.direction = None

    def current(self, now):
        if now >= self.deadline:
            self.cancel()
        return self.direction

    def accept(self, command, sent_at, now):
        self.current(now)
        if not isinstance(command, dict):
            self.cancel()
            return
        hold = command.get('hold')
        direction = command.get('direction')
        remaining = command.get('remaining_ms')
        if not isinstance(hold, str) or direction not in VELOCITIES or type(remaining) is not int:
            self.cancel()
            return
        if self.hold != hold:
            self.cancel()
        if hold in self.finished:
            return
        self.hold = hold
        self.direction = direction
        # 请求传输时间按最坏情况扣除，迟到的响应不会延长本车许可。
        self.deadline = sent_at + min(650, max(0, remaining)) / 1000
        self.current(now)


class RemoteGateway(Node):
    def __init__(self):
        super().__init__('remote_gateway')
        self.declare_parameters('', [
            ('mode', 'mock'), ('enable_drive', False),
            ('transport', 'cloud'), ('ble_max_speed', 0.2), ('ble_adapter', 'hci0'),
            ('ble_control_hz', 50),
            ('arm_on_ble', False),
            ('relay_enabled', True),
            ('odom_topic', '/diff_drive_controller/odom'),
            ('front_topic', '/tuzibot_sim/forward/image'),
            ('rear_topic', '/tuzibot_sim/reverse/image'),
            ('guide_topic', '/tuzibot_sim/debug_image'),
        ])
        self.mode = self.get_parameter('mode').value
        if self.mode not in ('mock', 'vcan', 'hardware', 'gazebo'):
            raise ValueError('未知调试模式')
        self.enabled = self.get_parameter('enable_drive').value and self.mode != 'gazebo'
        self.transport = self.get_parameter('transport').value
        if self.transport not in ('cloud', 'ble'):
            raise ValueError('遥控链路须为 cloud 或 ble')
        ble_speed = self.get_parameter('ble_max_speed').value
        if ble_speed not in GEARS:
            raise ValueError('蓝牙最高挡须为 0.2、0.5 或 1.0 m/s')
        self.url = os.getenv('TUZIBOT_RELAY_URL', 'http://127.0.0.1:8080').rstrip('/')
        self.key = os.getenv('TUZIBOT_DEVICE_KEY', '')
        address = urlsplit(self.url)
        if (len(self.key) < 24 or address.username or address.password or address.query
                or address.fragment or not address.hostname
                or not (address.scheme == 'https' or (
                    address.scheme == 'http' and address.hostname in ('127.0.0.1', 'localhost', '::1')))):
            raise ValueError('配置车端密钥，并为公网中转使用 HTTPS 地址')
        self.device = token_urlsafe(18)
        self.lock = threading.Lock()
        self.done = threading.Event()
        self.motion = Motion()
        self.ble = BleControl(self.key, GEARS.index(ble_speed)) if self.transport == 'ble' else None
        self.arm_on_ble = self.get_parameter('arm_on_ble').value and self.ble is not None
        self.output_started = not self.arm_on_ble
        if self.arm_on_ble:
            self.ble_session = self.create_publisher(Bool, '/tuzibot/remote/ble_authenticated', 1)
            self.create_timer(0.15, self.publish_ble_session)
        self.ble_server = None
        self.parked = None
        self.parking_change = None
        self.parking_client = None
        if self.ble and self.mode == 'hardware':
            self.parking_client = self.create_client(SetBool, '/tuzibot/base/set_parking')
            self.create_subscription(Bool, '/tuzibot/base/parking_state', self.on_parking,
                                     QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.ble_target = None
        self.still_since = None
        self.ready = False
        self.can_ready = self.mode not in ('hardware', 'vcan')
        self.ready_since = float("inf")
        self.pose = self.wheels = self.imu = self.map_pose = None
        self.power = self.battery = self.voltage_percent = self.battery_still_since = None
        self.alarms = {}
        self.images = {}
        self.fault = None
        self.responses = {}
        self.disconnected = deque(maxlen=24)
        self.recovered = []
        self.last_offline_sample = 0.0
        self.velocity = self.create_publisher(Twist, COMMAND_TOPIC, 1) if self.enabled else None
        self.plans = self.create_publisher(String, '/barn_planner/request', 10)
        self.create_subscription(String, '/barn_planner/response', self.on_plan, 10)
        self.create_subscription(DiagnosticArray, '/diagnostics', self.on_diagnostics, 10)
        self.create_subscription(Log, '/rosout', self.on_log, 10)
        self.create_subscription(JointState, '/joint_states', self.on_joints, qos_profile_sensor_data)
        if self.mode in ('hardware', 'vcan'):
            self.create_subscription(Bool, '/tuzibot/base/can_ready', self.on_can_ready,
                                     QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(Imu, '/imu/data', self.on_imu, qos_profile_sensor_data)
        self.create_subscription(DiagnosticArray, '/tuzibot/base/power', self.on_power, qos_profile_sensor_data)
        self.create_subscription(BatteryState, '/battery_state', self.on_battery, qos_profile_sensor_data)
        self.create_subscription(PoseStamped, '/tuzibot/localization/pose', self.on_map_pose, qos_profile_sensor_data)
        self.create_subscription(
            Odometry, self.get_parameter('odom_topic').value, self.on_odom, qos_profile_sensor_data)
        for camera in CAMERAS:
            self.create_subscription(
                Image, self.get_parameter(f'{camera}_topic').value,
                lambda msg, name=camera: self.on_image(name, msg), qos_profile_sensor_data)
        ble_control_hz = self.get_parameter('ble_control_hz').value
        if ble_control_hz not in (50, 100):
            raise ValueError('蓝牙控制频率须为 50 或 100 Hz')
        self.create_timer(1.0 / ble_control_hz if self.ble else 0.05, self.control,
                          clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.workers = [
            threading.Thread(target=self.exchange, args=(path, task, period), daemon=True)
            for path, task, period in (('tick', self.tick, 0.14), ('jobs', self.jobs, 0.35))
        ] if self.get_parameter('relay_enabled').value else []
        for worker in self.workers:
            worker.start()
        if self.ble:
            from .bluetooth import BluetoothServer
            self.ble_server = BluetoothServer(self, self.get_parameter('ble_adapter').value)

    def on_odom(self, message):
        position = message.pose.pose.position
        twist = message.twist.twist
        values = (position.x, position.y, twist.linear.x, twist.angular.z)
        if all(isfinite(value) for value in values):
            with self.lock:
                self.pose = (monotonic(), dict(zip(('x', 'y', 'linear', 'angular'), values)))

    def on_joints(self, message):
        velocities = dict(zip(message.name, message.velocity))
        if all(name in velocities and isfinite(velocities[name]) for name in WHEELS):
            with self.lock:
                self.wheels = (monotonic(), {name: velocities[name] for name in WHEELS})

    def on_power(self, message):
        status = next((status for status in message.status if status.name == 'tuzibot_drive_power'), None)
        if status is None or status.level != DiagnosticStatus.OK:
            return
        expected = ('voltage_v', 'left_motor_a', 'right_motor_a')
        try:
            values = {field.key: float(field.value) for field in status.values if field.key in expected}
            voltage, left, right = (values[key] for key in expected)
        except (KeyError, ValueError):
            return
        if not 0.0 < voltage <= 100.0 or not all(abs(current) <= 100 for current in (left, right)):
            return
        now = monotonic()
        with self.lock:
            self.power = (now, values)
            wheels = self.fresh(self.wheels, now, 0.15)
            idle = wheels and all(abs(speed) <= WHEEL_STOP_SPEED for speed in wheels.values())
            if idle and max(abs(left), abs(right)) <= 1.0:
                if self.battery_still_since is None:
                    self.battery_still_since = now
                if now - self.battery_still_since >= 2.0:
                    # 当前 7 串三元锂电池的电压参考值，保留最近一次静置估算。
                    self.voltage_percent = round(max(0, min(100, 100 * (voltage - 23.8) / 5.6)))
            else:
                self.battery_still_since = None

    def on_battery(self, message):
        if not message.present:
            return
        fields = {}
        if 0.0 < message.voltage <= 100.0:
            fields['voltage_v'] = float(message.voltage)
        if abs(message.current) <= 500:
            fields['battery_a'] = float(message.current)
        if 0 <= message.percentage <= 1:
            fields['percent'] = round(100 * message.percentage)
        with self.lock:
            self.battery = (monotonic(), fields)

    def power_status(self, now):
        drive = self.fresh(self.power, now, 1.0) if self.can_ready else None
        battery = self.fresh(self.battery, now, 2.0)
        result = {**(drive or {}), **(battery or {})}
        if drive and 'percent' not in result and self.voltage_percent is not None:
            result.update(percent=self.voltage_percent, estimated=True)
        return result or None

    def on_map_pose(self, message):
        stamp = message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec
        age = self.get_clock().now().nanoseconds - stamp
        point, orientation = message.pose.position, message.pose.orientation
        quat = (orientation.x, orientation.y, orientation.z, orientation.w)
        if (message.header.frame_id != 'map' or not stamp or not -100_000_000 <= age <= 750_000_000
                or not all(map(isfinite, (point.x, point.y, *quat)))
                or not 0.9 < sum(value * value for value in quat) < 1.1):
            return
        yaw = float(euler_from_quaternion(quat)[2])
        with self.lock:
            self.map_pose = (monotonic() - max(age, 0) * 1e-9, {'x': point.x, 'y': point.y, 'yaw': yaw})

    def on_imu(self, message):
        q = message.orientation
        quat = (q.x, q.y, q.z, q.w)
        angular = message.angular_velocity
        acceleration = message.linear_acceleration
        gyro = (angular.x, angular.y, angular.z)
        accel = (acceleration.x, acceleration.y, acceleration.z)
        if (message.orientation_covariance[0] == -1 or not all(map(isfinite, (*quat, *gyro, *accel)))
                or not 0.9 < sum(value * value for value in quat) < 1.1):
            return
        with self.lock:
            self.imu = (monotonic(), {
                'angle': tuple(map(degrees, euler_from_quaternion(quat))),
                'gyro': tuple(map(degrees, gyro)),
                'accel': accel,
                'aligned': message.header.frame_id in ('imu_link', 'base_link'),
            })

    def on_image(self, name, message):
        with self.lock:
            self.images[name] = (monotonic(), message)

    def on_diagnostics(self, message):
        with self.lock:
            now = monotonic()
            for status in message.status[:32]:
                if status.level:
                    self.alarms[status.name] = (now, status.message[:300])
                else:
                    self.alarms.pop(status.name, None)

    def on_log(self, message):
        if message.level < LoggingSeverity.ERROR or 'tuzibot_base_hardware' not in message.name:
            return
        with self.lock:
            self.fault = message.msg[:300]

    def on_plan(self, message):
        try:
            reply = json.loads(message.data)
            with self.lock:
                if reply['id'] in self.responses:
                    self.responses[reply['id']] = reply
        except (ValueError, TypeError, KeyError):
            pass

    def ble_challenge(self, peer):
        with self.lock:
            return self.ble.challenge(peer, monotonic())

    def ble_authenticate(self, peer, frame):
        with self.lock:
            self.ble.authenticate(peer, frame, monotonic())

    def publish_ble_session(self):
        with self.lock:
            self.ble_session.publish(Bool(data=bool(self.ble.owner)))

    def on_parking(self, message):
        with self.lock:
            self.parked = message.data
            self.ble.cancel()

    def on_can_ready(self, message):
        with self.lock:
            self.can_ready = message.data
            if self.can_ready:
                self.output_started = True
                self.fault = None
            else:
                self.ready = False
                self.ready_since = float('inf')
                self.pose = self.wheels = None
                self.power = self.voltage_percent = self.battery_still_since = None
                self.motion.cancel()
                if self.ble:
                    self.ble.cancel()
                self.still_since = None

    def ble_command(self, peer, frame):
        with self.lock:
            now = monotonic()
            can_drive = self.ready and not self.parked and self.parking_change is None
            operation = self.ble.command(peer, frame, now, can_drive)
            if operation is None:
                return
            if self.parked is None or not self.parking_client.service_is_ready():
                raise ValueError('底盘驻车功能未就绪')
            if self.parking_change is not None:
                raise ValueError('正在切换驻车模式')
            wheels = self.fresh(self.wheels, now, 0.35)
            if (not self.ready or not wheels or self.ble.motion
                    or any(abs(speed) > WHEEL_STOP_SPEED for speed in wheels.values())):
                raise ValueError('请等两轮停稳后操作驻车')
            self.ble.cancel()
            target = operation == PARK
            self.parking_change = self.parking_client.call_async(SetBool.Request(data=target)), target

    def ble_disconnect(self, peer):
        with self.lock:
            self.ble.disconnect(peer)

    def ble_disconnect_all(self):
        with self.lock:
            self.ble.reset()

    def ble_status(self, peer):
        def scaled(value, bits):
            limit = 1 << (bits - 1)
            return min(limit - 1, max(-limit, round(value * 1000)))

        with self.lock:
            authorized = bool(self.ble.owner and (not peer or peer == self.ble.owner))
            now = monotonic()
            odom = self.fresh(self.pose, now, 0.35) if authorized and self.can_ready else None
            wheels = self.fresh(self.wheels, now, 0.35) if authorized and self.can_ready else None
            mode = {'mock': 1, 'vcan': 2, 'hardware': 3, 'gazebo': 4}[self.mode]
            fields = (int(self.ready and authorized), self.ble.max_gear,
                      scaled(odom['linear'], 16) if odom else 0, mode)
            if not authorized or not self.ble.detail:
                return STATUS.pack(*fields)
            alarm = authorized and (self.fault or any(now - stamp < 5 for stamp, _ in self.alarms.values()))
            flags = int(bool(wheels)) | (int(bool(odom)) << 1) | (int(bool(alarm)) << 2)
            flags |= 32
            if self.parked is not None:
                flags |= 8 | (16 if self.parked else 0)
            if self.parking_change is not None:
                flags |= 64
            left, right = (scaled(wheels[name], 16) if wheels else 0 for name in WHEELS)
            x, y = (scaled(odom[axis], 32) if odom else 0 for axis in ('x', 'y'))
            return STATUS_DETAIL.pack(*fields, left, right, x, y, flags)

    def ble_imu(self):
        with self.lock:
            if not self.ble.owner or not self.ble.detail:
                return None
            return imu_frame(self.fresh(self.imu, monotonic(), 0.6))

    def ble_power(self):
        with self.lock:
            if not self.ble.owner or not self.ble.detail:
                return None
            return power_frame(self.power_status(monotonic()))

    def ble_output(self, now):
        intent = self.ble.current(now)
        target = ble_velocity(intent) if intent else (0.0, 0.0)
        if intent and self.ble_target is None:
            self.ble_target = target
        # 换向或切挡先下发零速，待双轮反馈确认停稳后再转发目标。
        linear, angular = target if target == self.ble_target else (0.0, 0.0)

        wheels = self.fresh(self.wheels, now, 0.10) if self.ready else None
        stopped = (linear == angular == 0.0 and wheels and
                   all(abs(speed) <= WHEEL_STOP_SPEED for speed in wheels.values()))
        if stopped:
            if self.still_since is None:
                self.still_since = now
            if now - self.still_since >= WHEEL_STOP_TIME:
                self.ble_target = None
        else:
            self.still_since = None
        return linear, angular

    def control(self):
        if not self.velocity or not self.output_started:
            return
        now = monotonic()
        subscribers = self.get_subscriptions_info_by_topic(COMMAND_TOPIC)
        exclusive = (self.count_publishers(COMMAND_TOPIC) == 1
                     and sum(info.node_name == 'diff_drive_controller' for info in subscribers) == 1)
        with self.lock:
            if self.parking_change is not None:
                future, target = self.parking_change
                if future.done():
                    response = future.result()
                    if response.success:
                        self.parked = target
                    else:
                        self.get_logger().warning(response.message)
                    self.parking_change = None
            ready = bool(exclusive and self.can_ready and self.pose and now - self.pose[0] < 0.35
                         and self.wheels and now - self.wheels[0] < 0.35 and not self.fault)
            if ready and not self.ready:
                self.ready_since = now
            self.ready = ready
            if not ready or self.parked or self.parking_change is not None:
                self.motion.cancel()
                if self.ble:
                    self.ble.cancel()
            command = Twist()
            if self.ble:
                command.linear.x, command.angular.z = self.ble_output(now)
            else:
                direction = self.motion.current(now)
                if direction:
                    command.linear.x, command.angular.z = VELOCITIES[direction]
        self.velocity.publish(command)

    def status(self, now):
        return {
            'mode': self.mode,
            'recorded_at': time(),
            'drive_enabled': self.enabled,
            'drive_transport': self.transport,
            'can_ready': self.can_ready,
            'wheels': self.fresh(self.wheels, now, 0.5) if self.can_ready else None,
            'odom': self.fresh(self.pose, now, 0.5) if self.can_ready else None,
            'imu': self.fresh(self.imu, now, 0.6),
            'power': self.power_status(now),
            'map_pose': self.fresh(self.map_pose, now, 0.75),
            'cameras': {name: bool(self.fresh(self.images.get(name), now, 1.5)) for name in CAMERAS},
            'recovered': self.recovered,
            'alarms': ([self.fault] if self.fault else []) + [
                f'{name}: {alarm}' for name, (stamp, alarm) in self.alarms.items() if now - stamp < 5
            ][:8],
        }

    @staticmethod
    def fresh(sample, now, max_age):
        return sample[1] if sample and now - sample[0] < max_age else None

    def post(self, endpoint, payload):
        request = Request(
            f'{self.url}/v1/device/{endpoint}', data=json.dumps(payload, allow_nan=False).encode(),
            headers={'Content-Type': 'application/json', 'X-Tuzibot-Device': self.key},
        )
        with urlopen(request, timeout=0.55 if endpoint == 'tick' else 2.0) as response:
            return json.loads(response.read(768_001))

    def tick(self, previous):
        sent_at = monotonic()
        with self.lock:
            payload = {'device': self.device, 'drive_ready': self.ready and self.transport == 'cloud'}
            offline_count = len(self.disconnected)
            if offline_count:
                self.recovered = list(self.disconnected)
            if not previous or sent_at - previous >= 0.5 or offline_count:
                payload['state'] = self.status(sent_at)
                previous = sent_at
        reply = self.post('tick', payload)
        with self.lock:
            self.disconnected.clear()
            if self.transport == 'cloud' and self.ready and sent_at >= self.ready_since:
                self.motion.accept(reply.get('command'), sent_at, monotonic())
        return previous

    def snapshot(self, camera):
        with self.lock:
            image = self.fresh(self.images.get(camera), monotonic(), 1.5)
        if image is None:
            return {'ok': False, 'error': '相机未接入或图像已超时'}
        if image.encoding not in ('rgb8', 'bgr8') or image.step < image.width * 3:
            return {'ok': False, 'error': '相机需输出 RGB8 或 BGR8'}
        rows = np.frombuffer(image.data, dtype=np.uint8).reshape(image.height, image.step)
        pixels = rows[:, :image.width * 3].reshape(image.height, image.width, 3)
        if image.encoding == 'rgb8':
            pixels = cv2.cvtColor(pixels, cv2.COLOR_RGB2BGR)
        height, width = pixels.shape[:2]
        if width > 640:
            pixels = cv2.resize(pixels, (640, max(1, round(height * 640 / width))))
        encoded, jpeg = cv2.imencode('.jpg', pixels, [cv2.IMWRITE_JPEG_QUALITY, 76])
        if not encoded or len(jpeg) > 500_000:
            return {'ok': False, 'error': '图像编码失败或超过大小限制'}
        return {'ok': True, 'jpeg': base64.b64encode(jpeg).decode(), 'recorded_at': time()}

    def plan(self, job):
        request = {**job['request'], 'id': job['id']}
        with self.lock:
            self.responses[job['id']] = None
        try:
            if not self.plans.get_subscription_count():
                return {'ok': False, 'error': 'ROS 2 规划节点未接入'}
            self.plans.publish(String(data=json.dumps(request, allow_nan=False)))
            deadline = monotonic() + 4
            while monotonic() < deadline and not self.done.wait(0.05):
                with self.lock:
                    result = self.responses[job['id']]
                if result is not None:
                    return result
            return {'ok': False, 'error': 'ROS 2 规划响应超时'}
        finally:
            with self.lock:
                del self.responses[job['id']]

    def jobs(self, result):
        reply = self.post('jobs', {'device': self.device, 'result': result})
        job = reply.get('job')
        if not job:
            return None
        try:
            data = self.snapshot(job['camera']) if job['kind'] == 'snapshot' else self.plan(job)
        except Exception as error:
            self.get_logger().warning(f'试验任务失败：{error}')
            data = {'ok': False, 'error': '车端处理失败，请查看 ROS 2 日志'}
        return {'id': job['id'], 'data': data}

    def exchange(self, endpoint, task, period):
        value = None
        while not self.done.is_set():
            start = monotonic()
            try:
                value = task(value)
            except (OSError, ValueError) as error:
                if endpoint == 'tick':
                    with self.lock:
                        self.motion.cancel()
                        if start - self.last_offline_sample >= 1.0:
                            self.last_offline_sample = start
                            self.disconnected.append({
                                'recorded_at': time(),
                                'mode': self.mode,
                                'odom': self.fresh(self.pose, start, 0.5),
                                'fault': self.fault,
                            })
                self.get_logger().warning(
                    f'公网中转 {endpoint} 暂不可用：{error}', throttle_duration_sec=8.0)
            self.done.wait(max(0.0, period - (monotonic() - start)))

    def stop(self):
        self.done.set()
        if self.velocity and rclpy.ok():
            self.velocity.publish(Twist())
        if self.ble_server:
            self.ble_server.stop()
        for worker in self.workers:
            worker.join(timeout=2.1)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = RemoteGateway()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node:
            node.stop()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
