#!/usr/bin/env python3
"""蓝牙认证后启动实车底盘。在驱动器可读前保持停用。"""

from pathlib import Path
from subprocess import DEVNULL, TimeoutExpired, run
from time import monotonic

from ament_index_python.packages import get_package_prefix
from controller_manager_msgs.srv import ListControllers, ListHardwareComponents
from controller_manager_msgs.srv import SetHardwareComponentState, SwitchController
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool


class BleActivation(Node):
    def __init__(self):
        super().__init__('tuzibot_ble_activation')
        self.interface = self.declare_parameter('can_interface', 'can0').value
        self.node_id = self.declare_parameter('node_id', 1).value
        self.device = self.declare_parameter('can_device', '').value
        hardware_package = 'tuzibot_base_hardware'
        self.check_drive = Path(get_package_prefix(hardware_package)) / 'lib' / hardware_package / 'check_drive'
        self.session_at = None
        self.create_subscription(Bool, '/tuzibot/remote/ble_authenticated', self.on_session, 1)
        manager = '/controller_manager/'
        self.hardware = self.create_client(ListHardwareComponents, manager + 'list_hardware_components')
        self.controllers = self.create_client(ListControllers, manager + 'list_controllers')
        self.set_state = self.create_client(SetHardwareComponentState, manager + 'set_hardware_component_state')
        self.switch = self.create_client(SwitchController, manager + 'switch_controller')

    def on_session(self, message):
        self.session_at = monotonic() if message.data else None

    def authenticated(self):
        return self.session_at is not None and monotonic() - self.session_at < 0.6

    def call(self, client, request):
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=3.0)
        if not future.done():
            raise RuntimeError(f'等待底盘服务超时，{client.srv_name}')
        return future.result()

    def driver_present(self):
        try:
            if self.device and not Path('/dev/canable').samefile(self.device):
                return False
            result = run([self.check_drive, self.interface, str(self.node_id)],
                         stdin=DEVNULL, timeout=0.25, check=False)
            return result.returncode == 0
        except (OSError, TimeoutExpired):
            return False

    def enable_if_ready(self):
        clients = (self.hardware, self.controllers, self.set_state, self.switch)
        if not self.authenticated() or not all(client.service_is_ready() for client in clients):
            return False
        hardware = self.call(self.hardware, ListHardwareComponents.Request()).component
        controller = self.call(self.controllers, ListControllers.Request()).controller
        base = next((item.state.label for item in hardware if item.name == 'TuzibotBase'), '')
        drive = next((item.state for item in controller if item.name == 'diff_drive_controller'), '')
        if base == drive == 'active':
            return True
        if base != 'inactive' or drive != 'inactive' or not self.driver_present():
            return False
        rclpy.spin_once(self, timeout_sec=0.0)
        if not self.authenticated():
            return False
        state = SetHardwareComponentState.Request(name='TuzibotBase')
        state.target_state.label = 'active'
        if not self.call(self.set_state, state).ok:
            raise RuntimeError('底盘未通过使能检查')
        keep_active = False
        switched = False
        try:
            if not self.authenticated():
                return False
            request = SwitchController.Request(
                strictness=SwitchController.Request.STRICT,
                activate_controllers=['diff_drive_controller'],
            )
            request.timeout.sec = 2
            switched = self.call(self.switch, request).ok
            if not switched:
                raise RuntimeError('差速控制器启动失败')
            if not self.authenticated():
                return False
            keep_active = True
            self.get_logger().info('手机已认证，双轮零速检查通过，底盘等待遥控指令')
            return True
        finally:
            if not keep_active:
                try:
                    if switched:
                        stop = SwitchController.Request(
                            strictness=SwitchController.Request.STRICT,
                            deactivate_controllers=['diff_drive_controller'],
                        )
                        stop.timeout.sec = 2
                        self.call(self.switch, stop)
                finally:
                    state.target_state.label = 'inactive'
                    if not self.call(self.set_state, state).ok:
                        self.get_logger().error('底盘未确认停用')


def main():
    rclpy.init()
    node = BleActivation()
    try:
        next_check = 0.0
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.15)
            now = monotonic()
            if now >= next_check:
                next_check = now + 0.5
                if node.enable_if_ready():
                    break
    except KeyboardInterrupt:
        pass
    except RuntimeError as error:
        node.get_logger().error(str(error))
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
