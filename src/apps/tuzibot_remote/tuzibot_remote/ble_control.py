"""手机蓝牙凭据、短帧认证和本地遥控时限。"""
import hmac
from secrets import token_bytes
import struct

GEARS = (0.2, 0.5, 1.0)
WHEEL_RPM = (25, 60, 120)
DEADMAN = 0.30
START, KEEP, STOP, RELEASE, PARK, UNPARK = range(1, 7)
FORWARD, REVERSE, LEFT, RIGHT = (1, 2, 3, 4)
FRAME = struct.Struct('<IBBB')
STATUS = struct.Struct('<BBhB')
STATUS_DETAIL = struct.Struct('<BBhBhhiiB')
IMU_DETAIL = struct.Struct('<B9h')
POWER_DETAIL = struct.Struct('<BBHhhhB')


def power_frame(power):
    power = power or {}
    voltage = power.get('voltage_v')
    left, right = power.get('left_motor_a'), power.get('right_motor_a')
    current = power.get('battery_a')
    percent = power.get('percent')
    flags = (int(voltage is not None) | (2 if left is not None and right is not None else 0)
             | (4 if current is not None else 0) | (8 if percent is not None else 0)
             | (16 if power.get('estimated') else 0))
    return POWER_DETAIL.pack(4, flags, round((voltage or 0) * 100),
                             round((left or 0) * 10), round((right or 0) * 10),
                             round((current or 0) * 10), round(percent or 0))


def imu_frame(imu):
    if not imu:
        return IMU_DETAIL.pack(0, *([0] * 9))
    flags = 1 | (2 if imu['aligned'] else 0)
    values = [round(value * scale) for key, scale in (('angle', 100), ('gyro', 10), ('accel', 100))
              for value in imu[key]]
    return IMU_DETAIL.pack(flags, *(max(-32768, min(32767, value)) for value in values))


def phone_key(device_key, identity):
    return hmac.digest(device_key.encode(), b'tuzibot-ble-v1:' + identity, 'sha256')


def bluetooth_credential(device_key):
    identity = token_bytes(8)
    return {'id': identity.hex(), 'key': phone_key(device_key, identity).hex()}


class BleControl:
    def __init__(self, device_key, max_gear):
        self.device_key = device_key
        self.max_gear = max_gear
        self.reset()

    def reset(self):
        self.owner = None
        self.pending = None
        self.key = self.nonce = None
        self.sequence = 0
        self.detail = False
        self.motion = None
        self.deadline = 0.0

    def challenge(self, peer, now):
        if self.owner and self.owner != peer:
            raise ValueError('已有蓝牙遥控连接')
        if not peer:
            raise ValueError('缺少蓝牙设备标识')
        if self.owner:
            self.disconnect(peer)
        nonce = token_bytes(16) + b'\x02'
        self.pending = (peer, nonce, now + 10.0)
        return nonce

    def authenticate(self, peer, frame, now):
        if (len(frame) != 20 or not self.pending or self.pending[0] != peer
                or now >= self.pending[2]):
            raise ValueError('蓝牙认证已失效')
        _, nonce, _ = self.pending
        self.pending = None
        key = phone_key(self.device_key, frame[:8])
        legacy = hmac.compare_digest(frame[8:], hmac.digest(key, b'auth:' + nonce, 'sha256')[:12])
        detail = hmac.compare_digest(frame[8:], hmac.digest(key, b'auth2:' + nonce, 'sha256')[:12])
        if not legacy and not detail:
            raise ValueError('蓝牙身份校验失败')
        self.owner, self.key, self.nonce = peer, key, nonce
        self.detail = detail
        self.sequence = 0
        self.cancel()

    def disconnect(self, peer):
        if self.pending and self.pending[0] == peer:
            self.pending = None
        if self.owner == peer:
            self.owner = self.key = self.nonce = None
            self.detail = False
            self.cancel()

    def cancel(self):
        self.motion = None
        self.deadline = 0.0

    def current(self, now):
        if self.motion and now >= self.deadline:
            self.cancel()
        return self.motion

    def command(self, peer, frame, now, ready):
        if not self.owner or self.owner != peer or len(frame) != FRAME.size + 12:
            raise ValueError('蓝牙控制帧无效')
        payload = frame[:FRAME.size]
        tag = hmac.digest(self.key, b'drive:' + self.nonce + payload, 'sha256')[:12]
        if not hmac.compare_digest(frame[FRAME.size:], tag):
            raise ValueError('蓝牙控制帧校验失败')
        sequence, op, direction, gear = FRAME.unpack(payload)
        if sequence <= self.sequence:
            raise ValueError('蓝牙控制帧已过期')
        self.sequence = sequence
        self.current(now)
        if op in (STOP, RELEASE):
            self.cancel()
            return
        if op in (PARK, UNPARK):
            return op
        if not ready:
            self.cancel()
            raise ValueError('底盘未就绪')
        if direction not in (FORWARD, REVERSE, LEFT, RIGHT) or gear > self.max_gear:
            raise ValueError('方向或挡位超限')
        intent = (direction, gear)
        if (op == START and self.motion is None) or (op == KEEP and self.motion == intent):
            self.motion = intent
            self.deadline = now + DEADMAN
        else:
            raise ValueError('遥控已结束，请重新按住')


def velocity(intent):
    direction, gear = intent
    turn_speed = (0.45, 0.65, 0.85)[gear]
    return {
        FORWARD: (GEARS[gear], 0.0),
        REVERSE: (-min(GEARS[gear], 0.5), 0.0),
        LEFT: (0.0, turn_speed),
        RIGHT: (0.0, -turn_speed),
    }[direction]
