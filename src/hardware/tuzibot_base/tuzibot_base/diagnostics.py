"""右轮台架只读入口，通过 ROS 2 发布反馈。"""

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
import rclpy
from rclpy.node import Node

from .feedback import MockWheel
from .socketcan import SocketCan
from .zlac8015d import ZlacWheel


class WheelDiagnostics(Node):
    def __init__(self):
        super().__init__('wheel_diagnostics')
        backend = self.declare_parameter('backend', 'mock').value
        interface = self.declare_parameter('can_interface', '').value
        node_id = self.declare_parameter('node_id', 1).value
        self.bus = None
        if backend == 'mock':
            self.source = MockWheel()
            self.hardware_id = 'mock'
        elif backend == 'zlac8015d_right':
            if not interface or not 1 <= node_id <= 127:
                raise ValueError('右轮读取需要明确指定 CAN 接口及有效节点号')
            self.bus = SocketCan(interface, 0x580 + node_id)
            self.source = ZlacWheel(self.bus, node_id)
            self.hardware_id = f'{interface}/ZLAC8015D/{node_id}'
        else:
            raise ValueError(f'未知的右轮反馈来源 {backend}')
        self.publisher = self.create_publisher(DiagnosticArray, 'diagnostics', 5)
        self.create_timer(1.0, self.publish_feedback)

    def publish_feedback(self):
        status = DiagnosticStatus(name='base/right_wheel', hardware_id=self.hardware_id)
        try:
            sample = self.source.read()
        except OSError as error:
            status.level = DiagnosticStatus.STALE
            status.message = str(error)
        else:
            status.level = DiagnosticStatus.ERROR if sample.fault_code or sample.status_word & 8 else DiagnosticStatus.OK
            status.message = '离线样例' if self.bus is None else '右轮反馈已读取'
            status.values = [
                KeyValue(key='velocity_rad_s', value=f'{sample.velocity_rad_s:.6f}'),
                KeyValue(key='encoder_counts', value=str(sample.encoder_counts)),
                KeyValue(key='status_word', value=f'0x{sample.status_word:04x}'),
                KeyValue(key='fault_code', value=f'0x{sample.fault_code:04x}'),
            ]
        message = DiagnosticArray(status=[status])
        message.header.stamp = self.get_clock().now().to_msg()
        self.publisher.publish(message)

    def destroy_node(self):
        if self.bus is not None:
            self.bus.close()
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = WheelDiagnostics()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
