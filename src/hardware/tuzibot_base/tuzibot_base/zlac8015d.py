"""ZLAC8015D CANopen 反馈适配。对象字典依据厂家 CANopen 说明 v1.01。"""

from math import tau
from time import monotonic

from .feedback import WheelFeedback


class ZlacWheel:
    # 右侧台架只读取这四个对象。状态和故障由两个 16 位值组合。
    _STATUS = (0x6041, 0x00)
    _FAULT = (0x603F, 0x00)
    _RIGHT_POSITION = (0x6064, 0x02)
    _RIGHT_SPEED = (0x606C, 0x02)
    _OBJECTS = frozenset((_STATUS, _FAULT, _RIGHT_POSITION, _RIGHT_SPEED))

    def __init__(self, bus, node_id):
        if type(node_id) is not int or not 1 <= node_id <= 127:
            raise ValueError('CANopen 节点号必须为 1–127')
        self.bus = bus
        self.request_id = 0x600 + node_id
        self.response_id = 0x580 + node_id

    def _upload(self, address, signed=False):
        if address not in self._OBJECTS:
            raise ValueError('对象不在反馈读取范围内')
        index, subindex = address
        key = index.to_bytes(2, 'little') + bytes([subindex])
        self.bus.send(self.request_id, b'\x40' + key + bytes(4))
        deadline = monotonic() + 0.20
        while (remaining := deadline - monotonic()) > 0:
            try:
                can_id, data = self.bus.receive(remaining)
            except TimeoutError:
                break
            if can_id != self.response_id or len(data) != 8 or data[1:4] != key:
                continue
            if data[0] == 0x80:
                code = int.from_bytes(data[4:], 'little')
                raise OSError(f'SDO 0x{index:04x}:{subindex:02x} 拒绝读取 (0x{code:08x})')
            if data[0] != 0x43:
                raise OSError(f'SDO 0x{index:04x}:{subindex:02x} 返回意外格式 0x{data[0]:02x}')
            return int.from_bytes(data[4:], 'little', signed=signed)
        raise TimeoutError(f'SDO 0x{index:04x}:{subindex:02x} 无应答')

    def read(self):
        status = self._upload(self._STATUS)
        fault = self._upload(self._FAULT)
        position = self._upload(self._RIGHT_POSITION, signed=True)
        speed = self._upload(self._RIGHT_SPEED, signed=True)
        return WheelFeedback(speed * tau / 600, position, status >> 16, fault >> 16)
