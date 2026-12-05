"""在隔离域用模拟底盘验证公网协议、双轮反馈、路线、抓图和断联停车。"""
from contextlib import contextmanager
import json
import os
from math import pi
from secrets import token_urlsafe
import signal
import subprocess
import tempfile
import threading
from time import monotonic, sleep
from urllib.error import HTTPError
from urllib.request import Request, urlopen

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Image

from tuzibot_remote.gateway import Motion
from tuzibot_remote.relay import make_server


@contextmanager
def launch(port, key):
    env = dict(os.environ, TUZIBOT_RELAY_URL=f'http://127.0.0.1:{port}', TUZIBOT_DEVICE_KEY=key)
    with tempfile.TemporaryFile(mode='w+') as log:
        process = subprocess.Popen(
            ['ros2', 'launch', 'tuzibot_bringup', 'remote.launch.py'],
            env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True,
        )
        try:
            yield
        except Exception:
            log.seek(0)
            print(log.read()[-7000:])
            raise
        finally:
            os.killpg(process.pid, signal.SIGINT)
            process.wait(timeout=12)


def wait_until(probe, timeout=6):
    deadline = monotonic() + timeout
    while monotonic() < deadline:
        if result := probe():
            return result
        sleep(0.05)
    raise AssertionError('等待测试条件超时')


def test_motion():
    gate = Motion()
    command = {'hold': 'old', 'direction': 'forward', 'remaining_ms': 400}
    gate.accept(command, sent_at=0, now=0.5)
    assert gate.current(0.5) is None
    gate.accept(command, sent_at=0.5, now=0.5)
    assert gate.current(0.5) is None
    gate.accept({**command, 'hold': 'new'}, sent_at=0.5, now=0.5)
    assert gate.current(0.5) == 'forward'
    assert gate.current(0.91) is None
    print('车端拒绝迟到许可及其重复投递')


def run():
    test_motion()
    os.environ['ROS_DOMAIN_ID'] = '91'
    os.environ['ROS_LOCALHOST_ONLY'] = '1'
    device_key, operator_key = token_urlsafe(25), token_urlsafe(25)
    server = make_server(('127.0.0.1', 0), device_key, operator_key)
    port = server.server_port
    worker = threading.Thread(target=server.serve_forever, daemon=True)
    worker.start()

    def call(path, payload=None, key=operator_key, expected=200):
        request = Request(
            f'http://127.0.0.1:{port}/v1/{path}',
            headers={'X-Tuzibot-Operator': key, 'Content-Type': 'application/json'},
            data=json.dumps(payload).encode() if payload is not None else None,
        )
        try:
            with urlopen(request, timeout=2) as response:
                assert response.status == expected
                return json.load(response)
        except HTTPError as error:
            assert error.code == expected, (error.code, error.read())
            return None

    def read():
        return call('state')

    def hold(direction):
        permit = call('drive/arm', {'direction': direction})
        return {'hold': permit['hold']}

    def job(data):
        ticket = call('jobs', data)
        return wait_until(lambda: call('jobs/' + ticket['id']).get('result'))

    def speed():
        return (read()['state'].get('odom') or {}).get('linear', 0)

    try:
        with launch(port, device_key):
            call('state', key=device_key, expected=401)
            call('pair/issue', {}, key=device_key, expected=401)
            code = call('pair/issue', {})['code']
            mobile = call('pair/exchange', {'code': code}, key='')['operator_token']
            assert call('state', key=mobile)['state'] is not None
            call('pair/issue', {}, key=mobile, expected=401)
            call('pair/exchange', {'code': code}, key='', expected=401)
            call('state', key=mobile[:-1] + ('a' if mobile[-1] != 'a' else 'b'), expected=401)
            print('扫码绑定、单次使用、手机凭据校验通过')
            wait_until(lambda: read()['drive_ready'], timeout=15)
            assert read()['state']['mode'] == 'mock'
            pending = hold('forward')
            call('drive/stop', pending)
            call('drive/start', pending, expected=409)

            moving = hold('forward')
            call('drive/start', moving)
            for _ in range(10):
                call('drive/keep', moving)
                sleep(0.13)
            assert 0.055 <= speed() <= 0.071
            assert read()['state']['wheels']['left_wheel_joint'] > 0.6
            assert read()['state']['wheels']['right_wheel_joint'] > 0.6
            call('drive/stop', moving)
            wait_until(lambda: abs(speed()) < 0.001)
            call('drive/keep', moving, expected=409)
            print('前进限速，双轮反馈与松手停止通过')

            disconnected = hold('reverse')
            call('drive/start', disconnected)
            for _ in range(8):
                call('drive/keep', disconnected)
                sleep(0.13)
            assert -0.071 <= speed() <= -0.055
            start = monotonic()
            wait_until(lambda: abs(speed()) < 0.001)
            print(f'停止续约后，手机反馈在 {monotonic() - start:.2f} s 内显示停车')
            call('drive/keep', disconnected, expected=409)

            request = {
                'layout': {'rows': 2, 'tiers': 2, 'bays': 100},
                'start': {'x': 1.5, 'y': 6.975, 'yaw': 3.141592653589793},
                'target': {'kind': 'cage', 'row': 4, 'tier': 2, 'bay': 100},
            }
            plan = job({'kind': 'plan', 'request': request})
            assert plan['ok'] and len(plan['steps']) > 3
            assert abs(plan['steps'][-1]['x'] - 39.8) < 1e-8
            assert abs(plan['steps'][-1]['y'] - 0.825) < 1e-8
            station = job({'kind': 'plan', 'request': {
                **request, 'target': {'kind': 'station', 'name': '料仓 A'},
            }})
            assert station['ok'] and station['steps'][-1]['x'] < 0
            standby = job({'kind': 'plan', 'request': {
                **request, 'start': {'x': -.9, 'y': 3.9, 'yaw': 0.0},
                'layout': {**request['layout'], 'stations': [{'name': '主料仓', 'aisle': 1, 'end': 'near'}]},
            }})
            assert standby['ok'] and standby['steps'][0]['x'] == -.9
            print('现有 ROS 2 节点返回跨排笼位和料仓路线')

            missing = job({'kind': 'snapshot', 'camera': 'rear'})
            assert not missing['ok']
            rclpy.init()
            node = rclpy.create_node('sample_remote_camera')
            try:
                last_velocity = [None]
                node.create_subscription(
                    Odometry, '/diff_drive_controller/odom',
                    lambda message: last_velocity.__setitem__(0, message.twist.twist.angular.z), 10,
                )
                frames = node.create_publisher(Image, '/tuzibot_sim/forward/image', 1)
                places = node.create_publisher(PoseStamped, '/tuzibot/localization/pose', 1)
                row = bytes([255, 220, 20]) * 80 + bytes(2)
                frame = Image(height=60, width=80, step=len(row), encoding='rgb8', data=row * 60)
                node.create_timer(0.10, lambda: frames.publish(frame))
                spin = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
                spin.start()
                wait_until(lambda: read()['state']['cameras']['front'])
                wait_until(places.get_subscription_count)
                sample = PoseStamped()
                sample.header.frame_id = 'odom'
                sample.pose.position.x, sample.pose.position.y = 1.2, .825
                sample.pose.orientation.z = 1.0
                sample.pose.orientation.w = 0.0
                sample.header.stamp = node.get_clock().now().to_msg()
                places.publish(sample)
                sleep(.25)
                assert read()['state']['map_pose'] is None
                sample.header.frame_id = 'map'
                sample.header.stamp = node.get_clock().now().to_msg()
                places.publish(sample)
                position = wait_until(lambda: read()['state']['map_pose'], timeout=2)
                assert position == {'x': 1.2, 'y': .825, 'yaw': pi}
                wait_until(lambda: read()['state']['map_pose'] is None, timeout=2)
                print('当前位置只接受有效地图姿态并在过期后清除')
                image = job({'kind': 'snapshot', 'camera': 'front'})
                assert image['ok'] and image['jpeg'].startswith('/9j/')
                print('相机 JPEG 抓图和缺失相机报错通过')

                turning = hold('left')
                call('drive/start', turning)
                for _ in range(7):
                    call('drive/keep', turning)
                    sleep(0.13)
                assert 0.20 <= last_velocity[0] <= 0.251
                start = monotonic()
                cutoff = threading.Thread(target=server.shutdown, daemon=True)
                cutoff.start()
                wait_until(lambda: abs(last_velocity[0]) < 0.001, timeout=1.1)
                print(f'中转失联后，车端里程计在 {monotonic() - start:.2f} s 内确认停止')
                cutoff.join()
                server.server_close()
                with make_server(('127.0.0.1', port), device_key, operator_key) as restored:
                    recovery = threading.Thread(target=restored.serve_forever, daemon=True)
                    recovery.start()
                    try:
                        wait_until(lambda: read()['state'].get('recovered'))
                        assert abs(last_velocity[0]) < 0.001
                        call('drive/keep', turning, expected=409)
                        print('中转恢复后补传断联状态，旧动作未恢复')
                    finally:
                        restored.shutdown()
                        recovery.join()
            finally:
                rclpy.shutdown()
                spin.join(timeout=3)
                node.destroy_node()
    finally:
        server.shutdown()
        server.server_close()
        worker.join()


if __name__ == '__main__':
    run()
