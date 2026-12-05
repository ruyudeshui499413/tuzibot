#!/usr/bin/env python3
"""离线检查 ZLAC8015D 右轮反馈报文和协议边界。"""

import math
import unittest

from tuzibot_base.zlac8015d import ZlacWheel


class FakeCan:
    def __init__(self, readings):
        self.readings = iter(readings)
        self.sent = []
        self.pending = []

    def send(self, can_id, data):
        self.sent.append((can_id, data))
        code, value = next(self.readings)
        response = bytes([code]) + data[1:4] + (value & 0xFFFFFFFF).to_bytes(4, 'little')
        self.pending = [(can_id-0x80, response)]

    def receive(self, _timeout):
        if not self.pending:
            raise TimeoutError
        return self.pending.pop()


class FeedbackTest(unittest.TestCase):
    def test_right_channel_and_signed_feedback(self):
        bus = FakeCan([(0x43, 0x00400027), (0x43, 0x00020004), (0x43, -300), (0x43, -600)])
        result = ZlacWheel(bus, 5).read()
        self.assertEqual(result.status_word, 0x40)
        self.assertEqual(result.fault_code, 2)
        self.assertEqual(result.encoder_counts, -300)
        self.assertAlmostEqual(result.velocity_rad_s, -math.tau)
        expected = ('4041600000000000', '403f600000000000', '4064600200000000', '406c600200000000')
        self.assertEqual(bus.sent, [(0x605, bytes.fromhex(frame)) for frame in expected])

    def test_abort_is_reported(self):
        bus = FakeCan([(0x80, 0x06020000)])
        with self.assertRaisesRegex(OSError, '06020000'):
            ZlacWheel(bus, 1).read()
        self.assertEqual(len(bus.sent), 1)

    def test_control_object_is_rejected(self):
        bus = FakeCan([])
        with self.assertRaises(ValueError):
            ZlacWheel(bus, 1)._upload((0x6040, 0))
        self.assertEqual(bus.sent, [])


if __name__ == '__main__':
    unittest.main()
