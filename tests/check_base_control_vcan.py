#!/usr/bin/env python3
"""在虚拟 CAN 上检查实际底盘插件的启动、给速、超时和停用。"""

import argparse
import json
from pathlib import Path
import signal
import socket
from statistics import median
from struct import Struct
from subprocess import PIPE, STDOUT, Popen, TimeoutExpired, check_output, run
from threading import Event, Thread
from time import monotonic

from ament_index_python.packages import get_package_prefix
from controller_manager_msgs.srv import (
    ListControllers, ListHardwareComponents, SetHardwareComponentState, SwitchController,
)
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from std_msgs.msg import Bool
from std_srvs.srv import SetBool


INTERFACE = 'vcan_tuzi'
FRAME = Struct('=IB3x8s')
COMPONENT = 'TuzibotBase'
CONTROLLER = 'diff_drive_controller'
NODE_ID = 1
PDO_INITIAL = {
    (0x1401, 1): (4, 0x300 + NODE_ID), (0x1401, 2): (1, 255),
    (0x1601, 0): (1, 0), (0x1601, 1): (4, 0), (0x1601, 2): (4, 0),
    (0x1800, 1): (4, 0x180 + NODE_ID), (0x1800, 2): (1, 255),
    (0x1800, 3): (2, 0), (0x1800, 5): (2, 0),
    (0x1A00, 0): (1, 1), (0x1A00, 1): (4, 0x606C0320), (0x1A00, 2): (4, 0),
    (0x1801, 1): (4, 0x280 + NODE_ID), (0x1801, 2): (1, 255),
    (0x1801, 3): (2, 0), (0x1801, 5): (2, 0),
    (0x1A01, 0): (1, 0), (0x1A01, 1): (4, 0), (0x1A01, 2): (4, 0),
}
STORED_TUNING = {
    (0x6083, 1): 80, (0x6083, 2): 110, (0x6084, 1): 80, (0x6084, 2): 90,
    (0x201d, 1): 220, (0x201d, 2): 230, (0x201e, 1): 2500, (0x201e, 2): 2600,
    (0x2018, 1): 50, (0x2018, 2): 55,
}


class SimulatedDrive(Thread):
    def __init__(self):
        super().__init__(daemon=True)
        self.done = Event()
        self.silent = Event()
        self.silent_velocity_pdo = Event()
        self.socket = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        self.socket.bind((INTERFACE,))
        self.socket.settimeout(0.001)
        self.registers = {(0x2000, 0): 200, (0x200f, 0): 1,
                          (0x2034, 1): 2, (0x2034, 2): 2, (0x2035, 0): 2840,
                          (0x6077, 3): 0xfff50014, **STORED_TUNING}
        self.registers.update({key: value for key, (_, value) in PDO_INITIAL.items()})
        self.control = 0
        self.targets = (0, 0)
        self.writes = []
        self.fault = 0
        self.coasting_until = 0.0
        self.stale_deceleration_readback = None
        self.skip_right_deceleration_write = True
        self.operational = False
        self.feedback_sent_at = [0.0, 0.0]
        self.pdo_targets = []
        self.nonzero_sdo_targets = 0

    def run(self):
        with self.socket:
            while not self.done.is_set():
                try:
                    can_id, size, data = FRAME.unpack(self.socket.recv(FRAME.size))
                except TimeoutError:
                    can_id, size, data = -1, 0, b''
                if self.silent.is_set():
                    continue
                if can_id == 0 and size == 2 and data[1] == NODE_ID:
                    self.operational = data[0] == 1
                elif can_id == 0x600 + NODE_ID and size == 8:
                    self.socket.send(FRAME.pack(0x580 + NODE_ID, 8, self.reply(data)))
                elif (can_id == 0x300 + NODE_ID and size == 8 and self.operational and
                      self.registers[(0x1601, 0)] == 2 and
                      self.registers[(0x1401, 1)] == can_id):
                    assert [self.registers[(0x1601, i)] for i in (1, 2)] == [0x60FF0120, 0x60FF0220]
                    targets = tuple(int.from_bytes(data[i:i+4], 'little', signed=True) for i in (0, 4))
                    self.pdo_targets.append((monotonic(), targets))
                    packed = (targets[1] & 0xffff) << 16 | (targets[0] & 0xffff)
                    self.writes.append((0x60ff, 3, packed))
                    if self.registers.get((0x200f, 0)) == 0:
                        self.set_targets(targets)
                if self.operational:
                    self.send_feedback()

    def set_targets(self, targets):
        self.targets = targets
        if self.control == 15:
            for axis, rpm in enumerate(targets, 1):
                position = (0x6064, axis)
                self.registers[position] = self.registers.get(position, 0) + 10 * rpm

    def send_feedback(self):
        now = monotonic()
        for channel in range(2):
            if channel == 1 and self.silent_velocity_pdo.is_set():
                continue
            comm, mapping = 0x1800 + channel, 0x1A00 + channel
            period = self.registers[(comm, 5)] / 2000
            cob = self.registers[(comm, 1)]
            if (period == 0 or self.registers[(mapping, 0)] != 2 or cob & 0x80000000 or
                    now - self.feedback_sent_at[channel] < period):
                continue
            self.feedback_sent_at[channel] = now
            values = []
            for axis in (1, 2):
                key = self.registers[(mapping, axis)]
                _, value = self.read(key >> 16, (key >> 8) & 0xff)
                values.append((value & 0xffffffff).to_bytes(4, 'little'))
            self.socket.send(FRAME.pack(cob, 8, b''.join(values)))

    def reply(self, data):
        index = int.from_bytes(data[1:3], 'little')
        subindex = data[3]
        key = index, subindex
        if data[0] == 0x40:
            reply, value = self.read(index, subindex)
        else:
            value = int.from_bytes(data[4:], 'little')
            self.writes.append((index, subindex, value))
            if key == (0x6084, 1) and value == 100:
                self.stale_deceleration_readback = self.registers[key]
            if key == (0x6084, 2) and value == 100 and self.skip_right_deceleration_write:
                self.skip_right_deceleration_write = False
                return bytes([0x60]) + data[1:4] + bytes(4)
            self.registers[key] = value
            if key == (0x6040, 0):
                self.control = value
            if key == (0x6060, 0):
                self.registers[(0x6061, 0)] = value
            if key == (0x60ff, 3):
                self.nonzero_sdo_targets += int(value != 0)
                if self.registers.get((0x200f, 0)) == 1:
                    self.set_targets(tuple(int.from_bytes(data[i:i+2], 'little', signed=True)
                                           for i in (4, 6)))
            if index == 0x60ff and subindex in (1, 2) and self.registers.get((0x200f, 0), 0) == 0:
                targets = list(self.targets)
                targets[subindex - 1] = int.from_bytes(data[4:8], 'little', signed=True)
                self.set_targets(tuple(targets))
            reply, value = 0x60, 0
        return bytes([reply]) + data[1:4] + (value & 0xffffffff).to_bytes(4, 'little')

    def read(self, index, subindex):
        if index == 0x6041:
            axis = {0: 0x1060, 6: 0x1021, 7: 0x1023, 15: 0x1027}[self.control]
            return 0x43, axis | axis << 16
        if index == 0x603f:
            return 0x43, self.fault
        if index == 0x60ff:
            return 0x43, self.targets[subindex - 1]
        if index == 0x606c:
            return 0x43, 10 if monotonic() < self.coasting_until else 10 * self.targets[subindex - 1]
        if (index, subindex) in PDO_INITIAL:
            width, _ = PDO_INITIAL[(index, subindex)]
            return 0x43 + 4 * (4 - width), self.registers[(index, subindex)]
        if (index, subindex) == (0x6084, 1) and self.stale_deceleration_readback is not None:
            value = self.stale_deceleration_readback
            self.stale_deceleration_readback = None
            return 0x43, value
        reply = 0x43 if index in (0x6064, 0x6077, 0x6083, 0x6084) else 0x4f if index == 0x6061 else 0x4b
        return reply, self.registers.get((index, subindex), 0)


def check(node, drive, fast_profile, use_pdo):
    def call(service_type, name, request):
        path = name if name.startswith('/') else f'/controller_manager/{name}'
        client = node.create_client(service_type, path)
        try:
            if not client.wait_for_service(timeout_sec=5):
                raise AssertionError(f'找不到服务 {name}')
            future = client.call_async(request)
            rclpy.spin_until_future_complete(node, future, timeout_sec=5)
            if not future.done():
                raise AssertionError(f'服务超时 {name}')
            return future.result()
        finally:
            node.destroy_client(client)

    def await_condition(condition, description, timeout=3):
        end = monotonic() + timeout
        while monotonic() < end:
            if condition():
                return
            rclpy.spin_once(node, timeout_sec=0.02)
        raise AssertionError(description)

    def controller_inactive():
        states = call(ListControllers, 'list_controllers', ListControllers.Request())
        return any(item.name == CONTROLLER and item.state == 'inactive'
                   for item in states.controller)

    def hardware_state(state):
        request = SetHardwareComponentState.Request(name=COMPONENT)
        request.target_state.label = state
        return call(SetHardwareComponentState, 'set_hardware_component_state', request)

    await_condition(controller_inactive, '差速控制器未初始化至 inactive', timeout=8)
    components = call(ListHardwareComponents, 'list_hardware_components',
                      ListHardwareComponents.Request()).component
    [component] = [item for item in components if item.name == COMPONENT]
    assert component.state.label == 'inactive' and not drive.writes
    print('实车插件成功加载为 inactive，初始阶段无驱动器写入', flush=True)

    check_drive = Path(get_package_prefix('tuzibot_base_hardware')) / 'lib/tuzibot_base_hardware/check_drive'

    def drive_ready():
        return run([check_drive, INTERFACE, str(NODE_ID)], timeout=1, check=False).returncode == 0

    assert drive_ready(), '双轮零速时只读检查失败'
    drive.coasting_until = monotonic() + .3
    assert not drive_ready(), '只读检查接受了轮速非零'
    drive.coasting_until = 0
    drive.fault = 0x200
    assert not drive_ready(), '只读检查接受了驱动器报警'
    drive.fault = 0
    assert not drive.writes, '使能前的只读检查写入了驱动器'
    print('使能预检在虚拟 CAN 下只读，拒绝非零轮速和驱动器报警', flush=True)

    assert hardware_state('active').ok
    assert drive.registers[(0x200f, 0)] == (0 if use_pdo else 1)
    if use_pdo:
        assert not any((index, sub) in STORED_TUNING for index, sub, _ in drive.writes)
        assert all(drive.registers[key] == value for key, value in STORED_TUNING.items())
        print('节点 1 与 200 ms 掉线保护通过，默认启动沿用已存驱动器参数', flush=True)
    else:
        enable_index = drive.writes.index((0x6040, 0, 15))
        overrides = {0x6083: 100, 0x6084: 100, 0x201d: 280, 0x201e: 2000, 0x2018: 100}
        for index, value in overrides.items():
            for axis in (1, 2):
                assert drive.registers[(index, axis)] == value
                assert (index, axis, value) in drive.writes[:enable_index]
        assert drive.writes.count((0x6084, 1, 100)) == 1
        assert drive.writes.count((0x6084, 2, 100)) == 2
    power = []
    node.create_subscription(DiagnosticArray, '/tuzibot/base/power', power.append, qos_profile_sensor_data)
    await_condition(lambda: power, '未转发驱动器供电反馈')
    assert {entry.key: float(entry.value) for entry in power[-1].status[0].values} == {
        'voltage_v': 28.4, 'left_motor_a': 2.0, 'right_motor_a': -1.1,
    }

    def switch_controller(active):
        request = SwitchController.Request(strictness=2)
        if active:
            request.activate_controllers = [CONTROLLER]
        else:
            request.deactivate_controllers = [CONTROLLER]
        request.timeout.sec = 2
        assert call(SwitchController, 'switch_controller', request).ok

    switch_controller(True)

    odometry = []
    subscription = node.create_subscription(Odometry, f'/{CONTROLLER}/odom', odometry.append, 10)
    publisher = node.create_publisher(Twist, '/cmd_vel', 10)
    await_condition(lambda: publisher.get_subscription_count() > 0, '速度话题未连通')

    def send_for(command, duration):
        end = monotonic() + duration
        while monotonic() < end:
            publisher.publish(command)
            rclpy.spin_once(node, timeout_sec=0.025)

    command = Twist()
    command.linear.x = 1.2 if fast_profile else 0.2
    send_for(command, 1.95 if fast_profile else 0.45)
    if fast_profile:
        assert drive.targets == (-116, 116), '差速控制器未限制车体线速度'
        first_target = next(value for index, subindex, value in drive.writes
                            if (index, subindex) == (0x60ff, 3) and value)
        assert 0 < first_target >> 16 <= 5, '启动给定未受差速控制器的加速度限制'
        command.angular.z = 1.1
        send_for(command, 0.78)
        assert drive.targets == (-79, 120), '转弯时未按轮速上限同比例缩放'
        command.linear.x = 1.0
        command.angular.z = 0.0
    else:
        assert (0x60ff, 3, 0x000afff6) in drive.writes
    assert any(message.pose.pose.position.x > 0.0 for message in odometry)
    if use_pdo:
        samples = [stamp for stamp, targets in drive.pdo_targets if targets != (0, 0)]
        intervals = [end - start for start, end in zip(samples, samples[1:])]
        assert len(intervals) >= 20 and .008 <= median(intervals) <= .012
        assert drive.nonzero_sdo_targets == 0
        assert drive.registers[(0x1800, 5)] == drive.registers[(0x1801, 5)] == 20
        print(f'虚拟 CAN 的双轮 RPDO 周期中位数 {median(intervals)*1000:.2f} ms', flush=True)
    await_condition(lambda: drive.targets == (0, 0), '速度指令超时后目标未归零')
    assert drive.control == 15
    print('差速速度输出、轮向、限速和指令超时通过', '1 m/s及120 rpm限速' if fast_profile else '10 rpm限速', flush=True)

    def set_parking(enabled):
        return call(SetBool, '/tuzibot/base/set_parking', SetBool.Request(data=enabled)).success

    # 等待零速给定和随后返回的轮速反馈都进入硬件插件。
    send_for(Twist(), .12)
    assert set_parking(True) and drive.registers[(0x2026, 4)] == 1
    publisher.publish(command)
    end = monotonic() + .32
    while monotonic() < end:
        rclpy.spin_once(node, timeout_sec=.02)
        assert drive.targets == (0, 0)
    assert set_parking(False) and drive.registers[(0x2026, 4)] == 0
    publisher.publish(command)
    await_condition(lambda: drive.targets != (0, 0), '解除驻车后新速度指令未生效')
    assert not set_parking(True)
    await_condition(lambda: drive.targets == (0, 0), '驻车联锁试验后目标未归零')
    send_for(Twist(), .12)
    print('真实硬件插件在虚拟 CAN 下确认驻车、速度联锁及解除驻车', flush=True)

    switch_controller(False)
    assert hardware_state('inactive').ok
    assert drive.control == 0 and drive.targets == (0, 0)
    assert all(drive.registers[key] == value for key, value in STORED_TUNING.items())
    if use_pdo:
        assert all(drive.registers[key] == value for key, (_, value) in PDO_INITIAL.items())
    assert hardware_state('active').ok
    switch_controller(True)
    print('正常停用和重新使能通过', flush=True)

    link = []
    node.create_subscription(Bool, '/tuzibot/base/can_ready', lambda msg: link.append(msg.data),
                             QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    await_condition(lambda: link and link[-1], 'CAN 初始状态未就绪')
    publisher.publish(command)
    await_condition(lambda: drive.targets != (0, 0), '断线试验前运动指令未生效')
    interrupted = drive.silent_velocity_pdo if use_pdo else drive.silent
    interrupted.set()
    await_condition(lambda: link and not link[-1], 'CAN 断线后仍报告就绪')
    if use_pdo:
        await_condition(lambda: drive.control == 0, '缺少速度 TPDO 后未停用驱动器')
    end = monotonic() + .2
    while monotonic() < end:
        publisher.publish(command)
        rclpy.spin_once(node, timeout_sec=.025)
    write_index = len(drive.writes)
    drive.coasting_until = monotonic() + 1.35
    interrupted.clear()
    end = monotonic() + 2.05
    while monotonic() < end:
        publisher.publish(command)
        rclpy.spin_once(node, timeout_sec=.025)
        if monotonic() < drive.coasting_until:
            assert not link[-1], '轮速仍非零时错误恢复了就绪状态'
    assert link[-1] and drive.control == 15
    assert drive.writes[write_index] == (0x6040, 0, 0)
    assert not any(value for i, sub, value in drive.writes[write_index:] if (i, sub) == (0x60ff, 3))
    # 先撤销旧目标，给控制器足够的时间按车体减速度上限回到零。
    send_for(Twist(), 1.95 if fast_profile else .5)
    publisher.publish(command)
    await_condition(lambda: drive.targets != (0, 0), 'CAN 恢复后新指令未生效')
    print('CAN 超时后自动重连，先清零，持续旧速度无效，新指令可用', flush=True)

    publisher.publish(command)
    await_condition(lambda: drive.targets != (0, 0), '故障测试前未重新给速')
    drive.fault = 0x200
    await_condition(lambda: drive.control == 0 and drive.targets == (0, 0), '故障后未停用')
    print('霍尔故障触发清零与解除使能', flush=True)
    node.destroy_subscription(subscription)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--fast-profile', action='store_true')
    parser.add_argument('--pdo', action='store_true')
    options = parser.parse_args()
    info = json.loads(check_output(['ip', '-details', '-json', 'link', 'show', INTERFACE]))
    if info[0]['linkinfo']['info_kind'] != 'vcan':
        raise RuntimeError('此验证只能使用虚拟 CAN 接口')

    drive = SimulatedDrive()
    drive.start()
    overrides = [] if options.pdo else [
        'can_mode:=sdo', 'driver_acceleration_ms:=100', 'driver_deceleration_ms:=100',
        'driver_speed_kp:=280', 'driver_speed_ki:=2000', 'driver_speed_smoothing:=100',
    ]
    launch = Popen(['ros2', 'launch', 'tuzibot_base_hardware', 'base_control.launch.py',
                    'use_mock_hardware:=false', f'can_interface:={INTERFACE}',
                    *overrides,
                    'left_direction:=-1', 'right_direction:=1',
                    'enable_parking:=true',
                    'max_wheel_rpm:=120' if options.fast_profile else 'max_wheel_rpm:=10'],
                   stdout=PIPE, stderr=STDOUT,
                   text=True)
    rclpy.init()
    node = rclpy.create_node('check_base_control')
    try:
        check(node, drive, options.fast_profile, options.pdo)
    finally:
        launch.send_signal(signal.SIGINT)
        try:
            output, _ = launch.communicate(timeout=8)
        except TimeoutExpired:
            launch.kill()
            output, _ = launch.communicate()
        node.destroy_node()
        rclpy.try_shutdown()
        drive.done.set()
        drive.join()
        print(output)


if __name__ == '__main__':
    main()
