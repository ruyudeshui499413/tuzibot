"""收发 Linux SocketCAN 标准帧。接口参数由台架管理员配置。"""

import socket
from struct import Struct


FRAME = Struct('=IB3x8s')
FILTER = Struct('=II')
STANDARD_ID_MASK = 0x7FF
FRAME_TYPE_MASK = 0xC0000000


class SocketCan:
    def __init__(self, interface, response_id):
        self.sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        try:
            mask = FRAME_TYPE_MASK | STANDARD_ID_MASK
            self.sock.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER, FILTER.pack(response_id, mask))
            self.sock.bind((interface,))
        except OSError:
            self.close()
            raise

    def send(self, can_id, data):
        self.sock.settimeout(0.10)
        self.sock.send(FRAME.pack(can_id, len(data), data))

    def receive(self, timeout):
        self.sock.settimeout(timeout)
        can_id, length, payload = FRAME.unpack(self.sock.recv(FRAME.size))
        return can_id, payload[:length]

    def close(self):
        self.sock.close()
