const sha256 = require('./vendor/sha256')
const SERVICE = '13982e10-6c17-47ce-a3f4-af01b62e9c42'
const uuid = number => SERVICE.replace('e10-', 'e1' + number + '-')
const directions = { forward: 1, reverse: 2, left: 3, right: 4 }
const encoder = text => Array.from(text, char => char.charCodeAt(0))
const hex = text => (text.match(/.{2}/g) || []).map(pair => parseInt(pair, 16))
const tag = (key, bytes) => sha256.hmac.array(key, bytes).slice(0, 12)
const START = 1
const KEEP = 2
const STOP = 3
const RELEASE = 4
const PARK = 5
const UNPARK = 6
const PEER_STORAGE = 'tuzibotBleDevice'

function parseStatus(value) {
  if (value.byteLength !== 5 && value.byteLength !== 18) return null
  const view = new DataView(value)
  const detailed = value.byteLength === 18
  const flags = detailed ? view.getUint8(17) : 2
  return {
    ready: view.getUint8(0) === 1, maxGear: Math.min(2, view.getUint8(1)),
    speed: flags & 2 ? view.getInt16(2, true) / 1000 : null,
    mode: view.getUint8(4),
    left: flags & 1 ? view.getInt16(5, true) / 1000 : null,
    right: flags & 1 ? view.getInt16(7, true) / 1000 : null,
    x: detailed && (flags & 2) ? view.getInt32(9, true) / 1000 : null,
    y: detailed && (flags & 2) ? view.getInt32(13, true) / 1000 : null,
    alarm: detailed ? Boolean(flags & 4) : null,
    parking: Boolean(flags & 8),
    parked: Boolean(flags & 16),
    softRelease: Boolean(flags & 32),
    changingParking: Boolean(flags & 64),
  }
}

function parseImu(value) {
  if (value.byteLength !== 19) return null
  const view = new DataView(value)
  const flags = view.getUint8(0)
  if (!(flags & 1)) return null
  const triple = (offset, scale) => [0, 2, 4].map(index => view.getInt16(offset + index, true) / scale)
  return {
    aligned: Boolean(flags & 2),
    angle: triple(1, 100),
    gyro: triple(7, 10),
    accel: triple(13, 100),
  }
}

function parsePower(value) {
  if (value.byteLength !== 11) return null
  const view = new DataView(value)
  const flags = view.getUint8(1)
  if (view.getUint8(0) !== 4 || !(flags & 15)) return null
  return {
    voltage_v: flags & 1 ? view.getUint16(2, true) / 100 : null,
    left_motor_a: flags & 2 ? view.getInt16(4, true) / 10 : null,
    right_motor_a: flags & 2 ? view.getInt16(6, true) / 10 : null,
    battery_a: flags & 4 ? view.getInt16(8, true) / 10 : null,
    percent: flags & 8 ? view.getUint8(10) : null,
    estimated: Boolean(flags & 16),
  }
}

function isTuzibot(device) {
  const name = (device.localName || device.name || '').toLowerCase()
  return device.deviceId && (name === 'tuzibot' ||
    (device.advertisServiceUUIDs || []).some(service => service.toLowerCase() === SERVICE))
}

function api(name, data = {}) {
  return new Promise((resolve, reject) => wx[name]({
    ...data, success: resolve, fail: result => reject(new Error(result.errMsg || '蓝牙操作失败')),
  }))
}

function authFrame(credential, nonce) {
  // 用认证帧的域名协商详细反馈，沿用原有 GATT 特征，避免依赖手机刷新服务缓存。
  const label = nonce.length === 17 && nonce[16] === 2 ? 'auth2:' : 'auth:'
  return Uint8Array.from([...hex(credential.id), ...tag(hex(credential.key), [...encoder(label), ...nonce])])
}

function driveFrame(key, nonce, sequence, op, direction, gear) {
  const payload = new Uint8Array(7)
  new DataView(payload.buffer).setUint32(0, sequence, true)
  payload.set([op, directions[direction] || 0, gear], 4)
  const signature = tag(hex(key), [...encoder('drive:'), ...nonce, ...payload])
  return Uint8Array.from([...payload, ...signature])
}

class Bluetooth {
  constructor(onStatus, onDisconnect, onImu = () => {}, onPower = () => {}) {
    this.onStatus = onStatus
    this.onDisconnect = onDisconnect
    this.closed = false
    this.connected = false
    this.sequence = 0
    this.serial = Promise.resolve()
    this.characteristics = {}
    this.onData = event => {
      if (event.deviceId !== this.deviceId || !event.value) return
      const id = event.characteristicId.toLowerCase()
      if (id === uuid(1) && this.awaitChallenge) this.awaitChallenge.resolve(new Uint8Array(event.value))
      if (id === uuid(4)) {
        if (event.value.byteLength === 19) {
          onImu(parseImu(event.value))
        } else if (event.value.byteLength === 11) {
          onPower(parsePower(event.value))
        } else {
          const status = parseStatus(event.value)
          if (status) this.onStatus(status)
        }
      }
    }
    this.onLink = ({ deviceId, connected }) => {
      if (this.deviceId === deviceId && !connected && this.connected && !this.closed) {
        this.close()
        this.onDisconnect()
      }
    }
  }

  async discover(services, duration) {
    let remove
    try {
      const device = await new Promise((resolve, reject) => {
        const handler = event => {
          const candidate = (event.devices || []).find(isTuzibot)
          if (candidate) resolve(candidate.deviceId)
        }
        const timer = setTimeout(() => {
          const error = new Error('没找到兔车蓝牙，请确认车端已开始广播')
          error.notFound = true
          reject(error)
        }, duration)
        remove = () => {
          clearTimeout(timer)
          wx.offBluetoothDeviceFound(handler)
        }
        this.cancelScan = () => reject(new Error('蓝牙扫描已结束'))
        wx.onBluetoothDeviceFound(handler)
        api('startBluetoothDevicesDiscovery', { services, allowDuplicatesKey: true }).catch(reject)
      })
      return device
    } finally {
      if (remove) remove()
      this.cancelScan = null
      await api('stopBluetoothDevicesDiscovery').catch(() => {})
    }
  }

  assertOpen() {
    if (this.closed) throw new Error('蓝牙连接已结束')
  }

  async connect(credential) {
    if (!credential || !/^[0-9a-f]{16}$/.test(credential.id) || !/^[0-9a-f]{64}$/.test(credential.key)) {
      throw new Error('蓝牙凭据无效，请联网刷新后再试')
    }
    this.credential = credential
    await api('openBluetoothAdapter', { mode: 'central' })
    this.assertOpen()
    wx.onBLEConnectionStateChange(this.onLink)
    wx.onBLECharacteristicValueChange(this.onData)
    const saved = wx.getStorageSync(PEER_STORAGE)
    if (typeof saved === 'string' && saved) {
      try {
        await this.openSession(saved, 2600)
        return
      } catch (_) {
        this.assertOpen()
        this.deviceId = null
        await api('closeBLEConnection', { deviceId: saved }).catch(() => {})
      }
    }

    let device
    try {
      device = await this.discover([SERVICE], 3500)
    } catch (error) {
      this.assertOpen()
      if (!error.notFound) throw error
      device = await this.discover([], 4500)
    }
    this.assertOpen()
    await this.openSession(device, 6000)
  }

  async openSession(deviceId, timeout) {
    this.deviceId = deviceId
    this.characteristics = {}
    const current = await api('getConnectedBluetoothDevices', { services: [SERVICE] })
      .catch(() => ({ devices: [] }))
    this.assertOpen()
    this.linking = current.devices.some(device => device.deviceId === deviceId)
      ? Promise.resolve()
      : api('createBLEConnection', { deviceId, timeout })
    await this.linking
    this.assertOpen()
    const { services } = await api('getBLEDeviceServices', { deviceId: this.deviceId })
    const service = services.find(item => item.uuid.toLowerCase() === SERVICE)
    if (!service) throw new Error('未找到兔车控制服务')
    this.serviceId = service.uuid
    const info = { deviceId: this.deviceId, serviceId: this.serviceId }
    const result = await api('getBLEDeviceCharacteristics', info)
    for (const item of result.characteristics) this.characteristics[item.uuid.toLowerCase()] = item.uuid
    if ([1, 2, 3, 4].some(number => !this.characteristics[uuid(number)])) {
      throw new Error('兔车蓝牙协议版本不匹配')
    }
    this.assertOpen()
    this.nonce = await this.readChallenge(info)
    this.assertOpen()
    await this.send(2, authFrame(this.credential, this.nonce))
    this.assertOpen()
    const status = { ...info, characteristicId: this.characteristics[uuid(4)] }
    await api('notifyBLECharacteristicValueChange', { ...status, state: true })
    this.assertOpen()
    this.connected = true
    wx.setStorageSync(PEER_STORAGE, this.deviceId)
    await api('readBLECharacteristicValue', status).catch(() => {})
  }

  readChallenge(info) {
    return new Promise((resolve, reject) => {
      const timeout = setTimeout(() => this.awaitChallenge.reject(new Error('蓝牙认证超时')), 2000)
      const finish = (action, value) => {
        clearTimeout(timeout)
        this.awaitChallenge = null
        action(value)
      }
      this.awaitChallenge = {
        resolve: value => finish(resolve, value),
        reject: error => finish(reject, error),
      }
      api('readBLECharacteristicValue', {
        ...info, characteristicId: this.characteristics[uuid(1)],
      }).catch(error => { if (this.awaitChallenge) this.awaitChallenge.reject(error) })
    })
  }

  send(number, frame) {
    this.assertOpen()
    return api('writeBLECharacteristicValue', {
      deviceId: this.deviceId, serviceId: this.serviceId, characteristicId: this.characteristics[uuid(number)],
      value: frame.buffer, writeType: 'write',
    })
  }

  command(op, direction = '', gear = 0) {
    const task = this.serial.catch(() => {}).then(() => {
      this.assertOpen()
      return this.send(3, driveFrame(this.credential.key, this.nonce, ++this.sequence, op, direction, gear))
    })
    this.serial = task
    return task
  }

  close() {
    if (this.closing) return this.closing
    this.closed = true
    this.connected = false
    if (this.cancelScan) this.cancelScan()
    if (this.awaitChallenge) this.awaitChallenge.reject(new Error('蓝牙连接已结束'))
    wx.offBLEConnectionStateChange(this.onLink)
    wx.offBLECharacteristicValueChange(this.onData)
    this.closing = Promise.resolve(this.linking).catch(() => {}).then(() => {
      if (this.deviceId) return api('closeBLEConnection', { deviceId: this.deviceId }).catch(() => {})
    })
    return this.closing
  }
}

module.exports = { Bluetooth, START, KEEP, STOP, RELEASE, PARK, UNPARK, authFrame, driveFrame, parseStatus, parseImu, parsePower }
