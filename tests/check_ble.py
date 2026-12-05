"""用笔记本 BlueZ 和 ROS 2 模拟底盘验证蓝牙服务及控制帧。"""
import argparse
from contextlib import nullcontext
import hmac
import json
import os
from secrets import token_urlsafe
import signal
import subprocess
import tempfile
import threading
from time import monotonic, sleep
from urllib.error import HTTPError
from urllib.request import Request, urlopen
from unittest.mock import patch

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from gi.repository import GLib
from geometry_msgs.msg import Twist
from sensor_msgs.msg import BatteryState, Imu, JointState
from std_msgs.msg import Bool

from tuzibot_remote.ble_control import (
    FRAME, FORWARD, IMU_DETAIL, LEFT, POWER_DETAIL, REVERSE, RELEASE, START, KEEP, STOP, STATUS, STATUS_DETAIL,
    phone_key, velocity,
)
from tuzibot_remote.gateway import COMMAND_TOPIC, RemoteGateway
from tuzibot_remote.relay import make_server


def advertisement_count():
    command = ['busctl', '--system', 'get-property', 'org.bluez', '/org/bluez/hci0',
               'org.bluez.LEAdvertisingManager1', 'ActiveInstances']
    return int(subprocess.check_output(command, text=True).split()[-1])


def wait_for(predicate, description, timeout=5):
    deadline = monotonic() + timeout
    while monotonic() < deadline:
        if predicate():
            return
        sleep(0.02)
    raise AssertionError(description)


def authenticate(gateway, peer, master, detailed=True):
    nonce = gateway.ble_challenge(peer)
    identity = bytes(range(8))
    key = phone_key(master, identity)
    label = b'auth2:' if detailed else b'auth:'
    proof = hmac.digest(key, label + nonce, 'sha256')[:12]
    gateway.ble_authenticate(peer, identity + proof)
    return nonce, key


def frame(nonce, key, sequence, operation, gear=2, direction=FORWARD):
    body = FRAME.pack(sequence, operation, direction if operation != STOP else 0, gear)
    return body + hmac.digest(key, b'drive:' + nonce + body, 'sha256')[:12]


def check(verify_advertising=True):
    assert velocity((REVERSE, 1)) == (-0.5, 0.0)
    assert velocity((REVERSE, 2)) == (-0.5, 0.0)
    assert velocity((LEFT, 1)) == (0.0, 0.65)
    os.environ.update(ROS_DOMAIN_ID='98', ROS_LOCALHOST_ONLY='1')
    master, operator = token_urlsafe(28), token_urlsafe(28)
    server = make_server(('127.0.0.1', 0), master, operator)
    worker = threading.Thread(target=server.serve_forever, daemon=True)
    worker.start()
    os.environ['TUZIBOT_RELAY_URL'] = f'http://127.0.0.1:{server.server_port}'
    os.environ['TUZIBOT_DEVICE_KEY'] = master
    baseline = advertisement_count() if verify_advertising else None
    server_closed = False
    with tempfile.TemporaryFile(mode='w+') as log:
        base = subprocess.Popen(['ros2', 'launch', 'tuzibot_base_hardware', 'base_control.launch.py',
                                 f'cmd_vel_topic:={COMMAND_TOPIC}'],
                                stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        gateway = observer = executor = spin = None
        rclpy.init(args=['--ros-args', '-p', 'enable_drive:=true', '-p', 'transport:=ble', '-p', 'ble_max_speed:=1.0'])
        try:
            # 车端服务运行时可在独立 ROS 域验证控制帧，无需增加同名 BLE 广播。
            radio = nullcontext() if verify_advertising else patch('tuzibot_remote.bluetooth.BluetoothServer')
            with radio:
                gateway = RemoteGateway()
            observer = rclpy.create_node('verify_ble_mock')
            samples = {'wheel': 0.0, 'command': None, 'angular': 0.0}
            commands = []
            def wheels(msg):
                values = dict(zip(msg.name, msg.velocity))
                if 'left_wheel_joint' in values and 'right_wheel_joint' in values:
                    samples['wheel'] = .08255 * sum(values[name] for name in ('left_wheel_joint', 'right_wheel_joint')) / 2
            observer.create_subscription(JointState, '/joint_states', wheels, 10)
            def command(msg):
                samples['command'] = msg.linear.x
                samples['angular'] = msg.angular.z
                commands.append((monotonic(), msg.linear.x))

            observer.create_subscription(Twist, COMMAND_TOPIC, command, 10)
            imu_publisher = observer.create_publisher(Imu, '/imu/data', 10)
            executor = rclpy.executors.SingleThreadedExecutor()
            executor.add_node(gateway)
            executor.add_node(observer)
            spin = threading.Thread(target=executor.spin, daemon=True)
            spin.start()
            wait_for(lambda: gateway.ready, '模拟差速控制器未就绪')
            if verify_advertising:
                wait_for(lambda: advertisement_count() > baseline, 'BlueZ 未注册兔车广播')
                print('BlueZ 广播注册通过', flush=True)
            print('模拟差速控制器就绪', flush=True)

            headers = {'Content-Type': 'application/json', 'X-Tuzibot-Operator': operator}
            def cloud(path, data=None):
                request = Request(os.environ['TUZIBOT_RELAY_URL'] + path, headers=headers,
                                  data=json.dumps(data).encode() if data is not None else None)
                with urlopen(request, timeout=2) as response:
                    return json.load(response)
            wait_for(lambda: cloud('/v1/state')['state'].get('drive_transport') == 'ble', '中转状态未更新')
            try:
                cloud('/v1/drive/arm', {'direction': 'forward'})
                raise AssertionError('蓝牙模式接受了公网运动')
            except HTTPError as error:
                assert error.code == 409
            credentials = cloud('/v1/ble/credential', {})
            assert bytes.fromhex(credentials['key']) == phone_key(master, bytes.fromhex(credentials['id']))
            peer = '/test/phone'
            assert gateway.ble_imu() is None
            nonce, key = authenticate(gateway, peer, master)
            imu = Imu()
            imu.header.frame_id = 'imu_link'
            imu.orientation.w = 1.0
            imu.linear_acceleration.z = 9.81
            imu_publisher.publish(imu)
            want = (3, 0, 0, 0, 0, 0, 0, 0, 0, 981)
            wait_for(lambda: IMU_DETAIL.unpack(gateway.ble_imu()) == want, '未收到 IMU 蓝牙帧')
            power = observer.create_publisher(DiagnosticArray, '/tuzibot/base/power', 10)
            wait_for(power.get_subscription_count, '供电话题未连通')
            power.publish(DiagnosticArray(status=[DiagnosticStatus(
                name='tuzibot_drive_power',
                values=[KeyValue(key='voltage_v', value='28.4'),
                        KeyValue(key='left_motor_a', value='2.0'),
                        KeyValue(key='right_motor_a', value='-1.1')])]))
            wait_for(lambda: POWER_DETAIL.unpack(gateway.ble_power()) == (4, 3, 2840, 20, -11, 0, 0),
                     '供电状态未转为蓝牙帧')
            wait_for(lambda: (cloud('/v1/state')['state'].get('power') or {}).get('voltage_v') == 28.4,
                     '公网状态未包含实测电压')
            battery = observer.create_publisher(BatteryState, '/battery_state', 10)
            wait_for(battery.get_subscription_count, '电池话题未连通')
            battery.publish(BatteryState(present=True, voltage=28.38, current=-6.3, percentage=.72))
            wait_for(lambda: POWER_DETAIL.unpack(gateway.ble_power())[2::3] == (2838, -63),
                     '独立电池数据未优先转发')
            received = frame(nonce, key, 1, START)
            try:
                gateway.ble_command('/test/other', received)
                raise AssertionError('未授权手机发令成功')
            except ValueError:
                pass

            server.shutdown()
            server.server_close()
            server_closed = True
            gateway.ble_command(peer, received)
            wait_for(lambda: samples['command'] == 1.0, '网关未直接转发前进目标', timeout=.16)
            sequence = 1
            for _ in range(64):
                sleep(.06)
                sequence += 1
                gateway.ble_command(peer, frame(nonce, key, sequence, KEEP))
            assert .97 <= samples['wheel'] <= 1.01, samples
            ready, gear, speed, mode, left, right, x, y, flags = STATUS_DETAIL.unpack(gateway.ble_status(peer))
            assert (ready, gear, mode) == (1, 2, 1)
            assert 950 <= speed <= 1020 and left > 11000 and right > 11000, (speed, left, right)
            assert x > 500 and y == 0 and flags & 3 == 3
            assert len(gateway.ble_status('/test/other')) == STATUS.size
            assert IMU_DETAIL.unpack(gateway.ble_imu())[0] == 0
            print('蓝牙详细反馈含左右轮速、车速、里程计和状态位', flush=True)
            sequence += 1
            gateway.ble_command(peer, frame(nonce, key, sequence, RELEASE))
            wait_for(lambda: samples['command'] == 0.0, '松手未直接给零速目标', timeout=.24)
            wait_for(lambda: abs(samples['wheel']) < .01, '模拟轮未按限幅停稳', timeout=4.0)
            wait_for(lambda: gateway.ble_target is None, '松手后未确认双轮停稳')
            sequence += 1
            gateway.ble_command(peer, frame(nonce, key, sequence, START, gear=0, direction=LEFT))
            wait_for(lambda: samples['angular'] == .45 and samples['command'] == 0.0,
                     '网关未直接转发转向目标', timeout=.16)
            sequence += 1
            gateway.ble_command(peer, frame(nonce, key, sequence, STOP))
            wait_for(lambda: samples['angular'] == 0.0, '停止键未直接给零角速度', timeout=.24)
            wait_for(lambda: gateway.ble_target is None, '停止后未确认双轮停稳')
            print('前进和转向目标直接交给差速控制器，正常松手和停止键清零', flush=True)

            sequence += 1
            gateway.ble_command(peer, frame(nonce, key, sequence, START, gear=0))
            for _ in range(18):
                sleep(.06)
                sequence += 1
                gateway.ble_command(peer, frame(nonce, key, sequence, KEEP, gear=0))
            assert samples['command'] > .18
            mark = len(commands)
            sequence += 1
            gateway.ble_command(peer, frame(nonce, key, sequence, RELEASE, gear=0))
            sequence += 1
            gateway.ble_command(peer, frame(nonce, key, sequence, START, gear=0, direction=REVERSE))
            for _ in range(26):
                sleep(.06)
                sequence += 1
                gateway.ble_command(peer, frame(nonce, key, sequence, KEEP, gear=0, direction=REVERSE))
                if samples['command'] < -.01:
                    break
            assert samples['command'] < -.01, '停稳后未开始反向'
            zero_at = next(t for t, speed in commands[mark:] if speed == 0.0)
            reverse_at = next(t for t, speed in commands[mark:] if speed < 0)
            assert reverse_at - zero_at >= .18, '换向前的零速间隔过短'
            sequence += 1
            gateway.ble_command(peer, frame(nonce, key, sequence, STOP, gear=0))
            wait_for(lambda: samples['command'] == 0.0, '换向测试后未清零', timeout=.24)
            # 等待上一方向的停稳确认，避免把下一个用例当成再次换向。
            wait_for(lambda: gateway.ble_target is None, '未确认倒车停稳')
            print('前进切倒车先减速停稳，再反向起步', flush=True)

            sequence += 1
            gateway.ble_command(peer, frame(nonce, key, sequence, START, gear=0))
            wait_for(lambda: (samples['command'] or 0) > .015, '模拟 CAN 断线前未开始运动')
            gateway.on_can_ready(Bool(data=False))
            wait_for(lambda: samples['command'] == 0.0, 'CAN 断线后蓝牙速度未清零')
            assert STATUS_DETAIL.unpack(gateway.ble_status(peer))[0] == 0
            gateway.on_can_ready(Bool(data=True))
            wait_for(lambda: gateway.ready, 'CAN 恢复后网关未就绪')
            sequence += 1
            try:
                gateway.ble_command(peer, frame(nonce, key, sequence, KEEP, gear=0))
                raise AssertionError('CAN 恢复后旧蓝牙动作仍可续约')
            except ValueError:
                pass
            assert samples['command'] == 0.0
            print('CAN 断线撤销蓝牙动作，重连后旧续约被拒绝', flush=True)

            sequence += 1
            gateway.ble_command(peer, frame(nonce, key, sequence, START, gear=0))
            wait_for(lambda: (samples['command'] or 0) > .015, '低速指令未通过', timeout=.26)
            wait_for(lambda: samples['command'] == 0.0, '蓝牙断续后未停车', timeout=.44)
            sequence += 1
            try:
                gateway.ble_command(peer, frame(nonce, key, sequence, KEEP, gear=0))
                raise AssertionError('续约恢复了已超时的动作')
            except ValueError:
                pass
            try:
                gateway.ble_command(peer, frame(nonce, key, sequence, START, gear=0))
                raise AssertionError('重放命令获得控制')
            except ValueError:
                pass
            sequence += 1
            gateway.ble_command(peer, frame(nonce, key, sequence, START, gear=0))
            wait_for(lambda: (samples['command'] or 0) > .015, '新动作未进入', timeout=.26)
            gateway.ble_disconnect(peer)
            wait_for(lambda: samples['command'] == 0.0, '断连未停车', timeout=.24)
            print('断连、续约过期、重放拒绝与公网互斥通过', flush=True)

            old_generation = gateway.ble_server.generation if verify_advertising else None
            legacy_nonce, legacy_key = authenticate(gateway, peer, master, detailed=False)
            assert len(gateway.ble_status(peer)) == STATUS.size
            gateway.ble_command(peer, frame(legacy_nonce, legacy_key, 1, START, gear=0))
            wait_for(lambda: (samples['command'] or 0) > .015, '恢复前的低速指令未进入', timeout=.26)
            if verify_advertising:
                GLib.idle_add(gateway.ble_server.daemon_changed, 'org.bluez', ':1.old', ':1.new')
            else:
                gateway.ble_disconnect_all()
            wait_for(lambda: samples['command'] == 0.0, '守护进程更换时未清零', timeout=.24)
            if verify_advertising:
                wait_for(lambda: gateway.ble_server.generation > old_generation, '重启后未重新注册广播')
                assert advertisement_count() > baseline
            try:
                gateway.ble_command(peer, frame(legacy_nonce, legacy_key, 2, KEEP, gear=0))
                raise AssertionError('守护进程恢复后旧会话仍有效')
            except ValueError:
                pass
            authenticate(gateway, peer, master)
            assert len(gateway.ble_status(peer)) == STATUS_DETAIL.size
            print('蓝牙会话撤销后旧指令作废，同一手机可重新认证', flush=True)
        except Exception:
            log.seek(0)
            print(log.read()[-4500:])
            raise
        finally:
            if gateway:
                gateway.stop()
            if executor:
                executor.shutdown(timeout_sec=2)
            if spin:
                spin.join(timeout=3)
            if observer:
                observer.destroy_node()
            if gateway:
                gateway.destroy_node()
            rclpy.try_shutdown()
            os.killpg(base.pid, signal.SIGINT)
            base.wait(timeout=10)
            if not server_closed:
                server.shutdown()
                server.server_close()
            worker.join(timeout=2)
    if verify_advertising:
        wait_for(lambda: advertisement_count() == baseline, '测试广播未撤销', timeout=4)


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--without-bluez', action='store_true', help='只在模拟底盘上验证控制帧')
    check(verify_advertising=not parser.parse_args().without_bluez)
