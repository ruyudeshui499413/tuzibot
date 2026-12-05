"""WIT 标准串口协议的加速度、角速度和姿态帧。"""

from math import radians
import struct

HEADER = 0x55
FRAME_SIZE = 11
TYPES = (0x51, 0x52, 0x53)
SCALES = (16 * 9.80665 / 32768, radians(2000) / 32768, radians(180) / 32768)
AXIS_ROTATIONS = {
    'front': (0, 1, 0),
    'left': (90, 0, 1),
    'rear': (180, -1, 0),
    'right': (-90, 0, -1),
    'unknown': (0, 1, 0),
}


class WitParser:
    def __init__(self):
        self.buffer = bytearray()
        self.sample = []

    def feed(self, data):
        self.buffer.extend(data)
        while len(self.buffer) >= FRAME_SIZE:
            if self.buffer[0] != HEADER:
                del self.buffer[0]
                self.sample.clear()
                continue
            frame = self.buffer[:FRAME_SIZE]
            if sum(frame[:-1]) & 0xff != frame[-1]:
                del self.buffer[0]
                self.sample.clear()
                continue
            del self.buffer[:FRAME_SIZE]
            kind = frame[1]
            if kind not in TYPES:
                continue
            index = TYPES.index(kind)
            if index == 0:
                self.sample.clear()
            if index != len(self.sample):
                self.sample.clear()
                continue
            values = struct.unpack_from('<3h', frame, 2)
            self.sample.append(tuple(value * SCALES[index] for value in values))
            if len(self.sample) == len(TYPES):
                yield tuple(self.sample)
                self.sample.clear()


def rotate_vector(vector, cosine, sine):
    x, y, z = vector
    return cosine * x - sine * y, sine * x + cosine * y, z
