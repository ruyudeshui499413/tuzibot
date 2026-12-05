/* 模拟微信 BLE 回调，验证重复连接和状态帧解析。 */
const assert = require('node:assert/strict')
const { Bluetooth, parseStatus, parseImu, parsePower } = require('../src/apps/tuzibot_miniprogram/miniprogram/bluetooth')
const service = '13982e10-6c17-47ce-a3f4-af01b62e9c42'
const characteristic = n => service.replace('e10-', 'e1' + n + '-')
const store = new Map()
const steps = []
let found, dataReady
let peer = 'phone-old'

const status = new ArrayBuffer(18)
const fields = new DataView(status)
assert.deepEqual(parsePower(Uint8Array.from([4, 27, 24, 11, 20, 0, 245, 255, 0, 0, 82]).buffer), {
  voltage_v: 28.4, left_motor_a: 2, right_motor_a: -1.1,
  battery_a: null, percent: 82, estimated: true,
})
assert.equal(parsePower(new ArrayBuffer(11)), null)
fields.setUint8(0, 1)
fields.setUint8(1, 2)
fields.setInt16(2, 500, true)
fields.setUint8(4, 1)
fields.setInt16(5, 6100, true)
fields.setInt16(7, 6050, true)
fields.setInt32(9, 1840, true)
fields.setInt32(13, -20, true)
fields.setUint8(17, 7)

global.wx = {
  openBluetoothAdapter: o => o.success({}),
  onBLEConnectionStateChange() {},
  offBLEConnectionStateChange() {},
  onBLECharacteristicValueChange: cb => { dataReady = cb },
  offBLECharacteristicValueChange() {},
  onBluetoothDeviceFound: cb => { found = cb },
  offBluetoothDeviceFound() {},
  startBluetoothDevicesDiscovery(o) {
    steps.push('scan')
    o.success({})
    found({devices: [{deviceId: peer, localName: 'Tuzibot'}]})
  },
  stopBluetoothDevicesDiscovery: o => o.success({}),
  getStorageSync: key => store.get(key),
  setStorageSync: (key, value) => store.set(key, value),
  getConnectedBluetoothDevices: o => o.success({devices: []}),
  createBLEConnection(o) {
    steps.push('open:' + o.deviceId)
    if (o.deviceId === peer) o.success({})
    else o.fail({errMsg: 'not found'})
  },
  closeBLEConnection(o) {
    setTimeout(() => { steps.push('closed:' + o.deviceId); o.success({}) }, 10)
  },
  getBLEDeviceServices: o => o.success({services: [{uuid: service}]}),
  getBLEDeviceCharacteristics: o => o.success({characteristics: [1,2,3,4].map(n => ({uuid: characteristic(n)}))}),
  readBLECharacteristicValue(o) {
    const isStatus = o.characteristicId === characteristic(4)
    const value = isStatus ? status : Uint8Array.from([...new Uint8Array(16), 2]).buffer
    o.success({})
    dataReady({deviceId: o.deviceId, characteristicId: o.characteristicId, value})
  },
  writeBLECharacteristicValue: o => o.success({}),
  notifyBLECharacteristicValueChange: o => o.success({}),
}

async function check() {
  const credential = {id: '0'.repeat(16), key: '1'.repeat(64)}
  let data, imu
  const first = new Bluetooth(status => { data = status }, () => {}, sample => { imu = sample })
  await first.connect(credential)
  assert.deepEqual(data, {ready:true,maxGear:2,speed:.5,mode:1,left:6.1,right:6.05,x:1.84,y:-.02,alarm:true,
    parking:false,parked:false,softRelease:false,changingParking:false})
  fields.setUint8(17, 3 | 8 | 16 | 32 | 64)
  const parked = parseStatus(status)
  assert.ok(parked.parking && parked.parked && parked.softRelease && parked.changingParking)
  fields.setUint8(17, 7)
  const imuPacket = new ArrayBuffer(19)
  const imuFields = new DataView(imuPacket)
  const imuValues = [12, 213, -19, 0, -15, 3, -37, 2, 986]
  imuFields.setUint8(0, 3)
  imuValues.forEach((n, i) => imuFields.setInt16(1 + i * 2, n, true))
  dataReady({deviceId: peer, characteristicId: characteristic(4), value: imuPacket})
  assert.deepEqual(imu, {aligned:true,angle:[.12,2.13,-.19],gyro:[0,-1.5,.3],accel:[-.37,.02,9.86]})
  imuFields.setUint8(0, 0)
  assert.equal(parseImu(imuPacket), null)
  assert.equal(data.speed, .5)
  const old = parseStatus(status.slice(0,5))
  assert.equal(old.ready, true)
  assert.equal(old.left, null)
  assert.equal(old.alarm, null)
  await first.close()
  const second = new Bluetooth(() => {}, () => {})
  await second.connect(credential)
  assert.deepEqual(steps, ['scan','open:phone-old','closed:phone-old','open:phone-old'])
  await second.close()
  peer = 'phone-new'
  const third = new Bluetooth(() => {}, () => {})
  await third.connect(credential)
  assert.deepEqual(steps.slice(-4), ['open:phone-old','closed:phone-old','scan','open:phone-new'])
  await third.close()
  console.log('蓝牙状态解析、再次直连和地址变化后回扫通过')
}
check().catch(error => { console.error(error); process.exitCode = 1 })
