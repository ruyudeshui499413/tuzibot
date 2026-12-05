"""在 BlueZ 注册兔车 BLE 服务。D-Bus 线程只收发短帧。"""
import threading

import dbus
from dbus.mainloop.glib import DBusGMainLoop
import dbus.service
from gi.repository import GLib

PROPS = 'org.freedesktop.DBus.Properties'
OBJECTS = 'org.freedesktop.DBus.ObjectManager'
SERVICE = 'org.bluez.GattService1'
CHAR = 'org.bluez.GattCharacteristic1'
ADV = 'org.bluez.LEAdvertisement1'
ROOT = '/org/tuzibot/remote'
SERVICE_UUID = '13982e10-6c17-47ce-a3f4-af01b62e9c42'


def uid(number):
    return SERVICE_UUID.replace('e10-', f'e1{number}-', 1)


class Rejected(dbus.DBusException):
    _dbus_error_name = 'org.bluez.Error.NotAuthorized'


class Properties(dbus.service.Object):
    def __init__(self, bus, path, interface, values):
        super().__init__(bus, path)
        self.path = dbus.ObjectPath(path)
        self.interface = interface
        self.values = values

    @dbus.service.method(PROPS, in_signature='s', out_signature='a{sv}')
    def GetAll(self, interface):
        return self.values if interface == self.interface else {}


class Characteristic(Properties):
    def __init__(self, bus, service, number, flags, read=None, write=None):
        super().__init__(bus, f'{service.path}/char{number}', CHAR, {
            'UUID': uid(number), 'Service': service.path, 'Flags': dbus.Array(flags, signature='s'),
        })
        self.bluez = bus.get_name_owner('org.bluez')
        self.read = read
        self.write = write
        self.notifying = False

    def require_bluez(self, sender):
        if sender != self.bluez:
            raise Rejected('状态与控制特征只接受 BlueZ 调用')

    @dbus.service.method(CHAR, in_signature='a{sv}', out_signature='ay', sender_keyword='sender')
    def ReadValue(self, options, sender=None):
        self.require_bluez(sender)
        if self.read is None or int(options.get('offset', 0)) != 0:
            raise Rejected('读取无效')
        try:
            return dbus.ByteArray(self.read(str(options.get('device', ''))))
        except ValueError as error:
            raise Rejected(str(error)) from error

    @dbus.service.method(CHAR, in_signature='aya{sv}', out_signature='', sender_keyword='sender')
    def WriteValue(self, value, options, sender=None):
        self.require_bluez(sender)
        if self.write is None or int(options.get('offset', 0)) != 0 or options.get('prepare-authorize'):
            raise Rejected('写入无效')
        try:
            self.write(str(options.get('device', '')), bytes(value))
        except ValueError as error:
            raise Rejected(str(error)) from error

    @dbus.service.method(CHAR, sender_keyword='sender')
    def StartNotify(self, sender=None):
        self.require_bluez(sender)
        if 'notify' not in self.values['Flags']:
            raise Rejected('特征不支持通知')
        self.notifying = True

    @dbus.service.method(CHAR, sender_keyword='sender')
    def StopNotify(self, sender=None):
        self.require_bluez(sender)
        self.notifying = False

    @dbus.service.signal(PROPS, signature='sa{sv}as')
    def PropertiesChanged(self, interface, changed, invalidated):
        pass

    def publish(self, value):
        if self.notifying:
            self.PropertiesChanged(CHAR, {'Value': dbus.ByteArray(value)}, [])


class Application(dbus.service.Object):
    def __init__(self, bus, gateway):
        super().__init__(bus, ROOT)
        service = Properties(bus, ROOT + '/service0', SERVICE, {'UUID': SERVICE_UUID, 'Primary': True})
        self.status = Characteristic(bus, service, 4, ['read', 'notify'], read=gateway.ble_status)
        self.objects = [
            service,
            Characteristic(bus, service, 1, ['read'], read=gateway.ble_challenge),
            Characteristic(bus, service, 2, ['write'], write=gateway.ble_authenticate),
            Characteristic(bus, service, 3, ['write'], write=gateway.ble_command),
            self.status,
        ]

    @dbus.service.method(OBJECTS, out_signature='a{oa{sa{sv}}}')
    def GetManagedObjects(self):
        return {obj.path: {obj.interface: obj.values} for obj in self.objects}


class Advert(Properties):
    def __init__(self, bus, release):
        super().__init__(bus, ROOT + '/advert', ADV, {
            'Type': 'peripheral', 'LocalName': 'Tuzibot',
            'ServiceUUIDs': dbus.Array([SERVICE_UUID], signature='s'),
            'Timeout': dbus.UInt16(0),
        })
        self.release = release
        self.bluez = bus.get_name_owner('org.bluez')

    @dbus.service.method(ADV, sender_keyword='sender')
    def Release(self, sender=None):
        if sender == self.bluez:
            self.release()


class BluetoothServer:
    def __init__(self, gateway, adapter):
        self.gateway, self.adapter = gateway, adapter
        self.loop = None
        self.generation = 0
        self.ending = threading.Event()
        self.thread = threading.Thread(target=self.run, name='tuzibot-ble', daemon=True)
        self.thread.start()

    def run(self):
        DBusGMainLoop(set_as_default=True)
        while not self.ending.is_set():
            try:
                self.run_session()
            except (dbus.DBusException, OSError) as error:
                self.gateway.get_logger().warning(f'蓝牙服务等待恢复：{error}', throttle_duration_sec=5.0)
            finally:
                self.gateway.ble_disconnect_all()
            self.ending.wait(1.0)

    def daemon_changed(self, name, previous, current):
        loop = self.loop
        if name == 'org.bluez' and previous != current and loop:
            self.gateway.ble_disconnect_all()
            loop.quit()

    def run_session(self):
        bus = dbus.SystemBus(private=True)
        bus.set_exit_on_disconnect(False)
        self.loop = loop = GLib.MainLoop()
        timer = None
        adapter_path = '/org/bluez/' + self.adapter
        try:
            root = bus.get_object('org.bluez', adapter_path)
            adapter = dbus.Interface(root, PROPS)
            if not adapter.Get('org.bluez.Adapter1', 'Powered'):
                return
            app = Application(bus, self.gateway)
            advert = Advert(bus, loop.quit)
            gatt = dbus.Interface(root, 'org.bluez.GattManager1')
            radio = dbus.Interface(root, 'org.bluez.LEAdvertisingManager1')

            def failed(error):
                self.gateway.get_logger().warning(f'蓝牙注册等待重试：{error}', throttle_duration_sec=5.0)
                loop.quit()

            def advertised():
                self.generation += 1
                self.gateway.get_logger().info('BLE 兔车已广播')

            def registered():
                radio.RegisterAdvertisement(advert.path, {}, reply_handler=advertised, error_handler=failed)

            def state_changed(interface, values, invalidated, path):
                if interface == 'org.bluez.Device1' and 'Connected' in values and not values['Connected']:
                    self.gateway.ble_disconnect(str(path))
                if str(path) == adapter_path and interface == 'org.bluez.Adapter1' and 'Powered' in values:
                    if not values['Powered']:
                        loop.quit()

            def notify():
                if app.status.notifying:
                    app.status.publish(self.gateway.ble_status(''))
                    imu = self.gateway.ble_imu()
                    if imu is not None:
                        app.status.publish(imu)
                    power = self.gateway.ble_power()
                    if power is not None:
                        app.status.publish(power)
                return True

            bus.add_signal_receiver(self.daemon_changed, signal_name='NameOwnerChanged',
                                    dbus_interface='org.freedesktop.DBus', arg0='org.bluez')
            bus.add_signal_receiver(state_changed, signal_name='PropertiesChanged', dbus_interface=PROPS,
                                    bus_name='org.bluez', path_keyword='path')
            gatt.RegisterApplication(ROOT, {}, reply_handler=registered, error_handler=failed)
            timer = GLib.timeout_add(250, notify)
            if not self.ending.is_set():
                loop.run()
        finally:
            if timer is not None:
                GLib.source_remove(timer)
            bus.close()
            self.loop = None

    def stop(self):
        self.ending.set()
        loop = self.loop
        if loop:
            GLib.idle_add(loop.quit)
        self.thread.join(timeout=2)
