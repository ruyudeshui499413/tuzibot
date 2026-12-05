const connection = require('../../connection')
const { mapData, mapMethods } = require('../../map_page')
const { Bluetooth, START, KEEP, STOP, RELEASE, PARK, UNPARK } = require('../../bluetooth')
const modes = { mock: '模拟底盘', vcan: '虚拟 CAN', hardware: '实车', gazebo: 'Gazebo' }
const headings = { forward: '前进', reverse: '后退', left: '左转', right: '右转' }
const nap = ms => new Promise(resolve => setTimeout(resolve, ms))
const value = (number, places = 2) => typeof number === 'number' ? number.toFixed(places) : '—'
const emptyBleFeedback = {
  bleSpeed: '—', bleLeft: '—', bleRight: '—', bleX: '—', bleY: '—', bleAlarm: null,
  bleParking: false, bleParked: false, bleSoftRelease: false, bleChangingParking: false,
  bleImu: null,
  blePower: null,
}
const formatPower = sample => sample ? {
  voltage: value(sample.voltage_v),
  left: value(sample.left_motor_a, 1),
  right: value(sample.right_motor_a, 1),
  current: value(sample.battery_a, 1),
  percent: typeof sample.percent === 'number' ? value(sample.percent, 0) + '%' : '—',
  estimated: sample.estimated,
} : null
const formatImu = sample => sample ? {
  aligned: sample.aligned,
  rows: [
    { label: '姿态（°）', names: ['横滚', '俯仰', '航向'], values: sample.angle.map(x => value(x, 2)) },
    { label: '角速度（°/s）', names: ['X', 'Y', 'Z'], values: sample.gyro.map(x => value(x, 1)) },
    { label: '加速度（m/s²）', names: ['X', 'Y', 'Z'], values: sample.accel.map(x => value(x, 2)) },
  ],
} : null

Page({
  data: {
    tab: 'drive', config: connection.defaults, draft: connection.defaults, configured: false, settings: false, pairing: false,
    online: false, ready: false, label: '待绑定', mode: '—', age: '—', alarms: [],
    left: '—', right: '—', linear: '—', x: '—', y: '—',
    cloudImu: null, cloudPower: null,
    controlTransport: 'cloud', bleConnecting: false, bleConnected: false, bleReady: false,
    bleMaxGear: 0, bleGear: 0, bleMode: '—', ...emptyBleFeedback,
    motion: '', driveDetails: false, error: '', camera: 'front', image: '', imageCamera: '', cameras: {},
    busy: false, route: null, records: [], recovered: [],
    ...mapData,
  },
  ...mapMethods,

  onLoad() {
    this.initMap()
    const config = { ...connection.defaults, ...wx.getStorageSync('tuzibotConnection') }
    if (wx.cloud) wx.cloud.init({ env: config.env || connection.defaults.env })
    const configured = connection.valid(config)
    this.setData({
      config, draft: { ...config }, configured, label: configured ? '连接中' : '待绑定',
      controlTransport: wx.getStorageSync('tuzibotControlTransport') === 'ble' ? 'ble' : 'cloud',
      records: wx.getStorageSync('tuzibotRecords') || [],
    })
  },
  onShow() {
    this.visible = true
    this.refresh()
    if (this.data.configured) this.bleCredential().catch(() => {})
    this.poll = setInterval(() => this.refresh(), 750)
  },
  onHide() {
    this.visible = false
    this.updateMapPose(null)
    clearInterval(this.poll)
    this.release()
    this.closeBluetooth()
  },
  onUnload() { this.onHide() },
  onPageScroll(event) { this.mapScrollTop = event.scrollTop },

  call(method, path, data) { return connection.request(this.data.config, method, path, data) },

  async refresh() {
    if (!this.visible || !this.data.configured || this.polling) return
    this.polling = true
    const config = this.data.config
    try {
      const reply = await this.call('GET', '/v1/state')
      if (!this.visible || config !== this.data.config) return
      const state = reply.state || {}
      const odom = reply.online && state.odom || {}
      const wheels = reply.online && state.wheels || {}
      const ready = reply.online && reply.drive_ready
      this.setData({
        online: reply.online, ready, label: reply.online ? '车端在线' : '车端离线',
        mode: modes[state.mode] || '—', cameras: reply.online ? state.cameras || {} : {},
        age: reply.age_ms === null ? '—' : (reply.age_ms / 1000).toFixed(1) + ' s',
        alarms: reply.online ? state.alarms || [] : [],
        recovered: (state.recovered || []).slice().reverse().map(item => ({
          date: new Date(item.recorded_at * 1000).toLocaleString(),
          mode: modes[item.mode] || '—',
          linear: value(item.odom && item.odom.linear, 3),
          fault: item.fault,
        })),
        left: value(wheels.left_wheel_joint), right: value(wheels.right_wheel_joint),
        linear: value(odom.linear, 3), x: value(odom.x), y: value(odom.y),
        cloudImu: formatImu(reply.online && state.imu),
        cloudPower: formatPower(reply.online && state.power),
      })
      this.updateMapPose(reply.online && reply.age_ms <= 1200 ? state.map_pose : null)
      if (!ready && this.press && !this.press.bluetooth) this.release()
    } catch (_) {
      if (config === this.data.config) {
        this.updateMapPose(null)
        this.setData({
          online: false, ready: false, label: '中转未连接', age: '—', cameras: {},
          left: '—', right: '—', linear: '—', x: '—', y: '—', alarms: [], cloudImu: null, cloudPower: null,
        })
        if (this.press && !this.press.bluetooth) this.release()
      }
    } finally {
      this.polling = false
    }
  },

  pickTab(event) {
    this.release()
    const tab = event.currentTarget.dataset.tab
    this.setData({ tab, error: '' }, () => {
      if (tab === 'map') this.drawMap()
    })
  },
  scanPairing() {
    if (this.data.pairing) return
    wx.scanCode({
      scanType: ['qrCode'],
      success: result => this.pairFromCode(result.result),
    })
  },
  async pairFromCode(text) {
    if (this.data.pairing) return
    this.release()
    this.setData({ pairing: true, error: '' })
    try {
      const reply = await connection.exchangePairing(typeof text === 'string' ? text.trim() : '')
      const config = { ...connection.defaults, key: reply.operator_token }
      if (!connection.valid(config)) throw new Error('绑定失败，请重试')
      if (reply.ble_credential) this.storeBleCredential(config, reply.ble_credential)
      this.applyConnection(config)
    } catch (error) {
      this.setData({ error: error.message })
    } finally {
      this.setData({ pairing: false })
    }
  },
  showSettings() {
    this.release()
    this.setData({ settings: !this.data.settings, draft: { ...this.data.config }, error: '' })
  },
  editConnection(event) {
    this.setData({ ['draft.' + event.currentTarget.dataset.key]: event.detail.value.trim() })
  },
  saveConnection() {
    const config = { ...this.data.draft }
    if (!connection.valid(config)) {
      this.setData({ error: '填写云环境 ID、服务名和操作密钥。开发者工具可使用本机中转地址。' })
      return
    }
    this.applyConnection(config)
  },
  applyConnection(config) {
    if (!config.local && wx.cloud) wx.cloud.init({ env: config.env })
    wx.setStorageSync('tuzibotConnection', config)
    this.setData({ config, settings: false, configured: true, ready: false, online: false, label: '连接中', error: '' })
    this.refresh()
  },

  storeBleCredential(config, credential) {
    wx.setStorageSync('tuzibotBleCredential', { env: config.env, service: config.service, credential })
  },
  async bleCredential() {
    const config = this.data.config
    const saved = wx.getStorageSync('tuzibotBleCredential')
    if (saved && saved.env === config.env && saved.service === config.service) return saved.credential
    if (!this.data.configured) throw new Error('首次请联网扫码绑定兔车')
    const credential = await connection.request(config, 'POST', '/v1/ble/credential', {})
    this.storeBleCredential(config, credential)
    return credential
  },
  switchControl(event) {
    this.selectControlTransport(event.currentTarget.dataset.transport)
  },
  selectControlTransport(transport) {
    if (transport === this.data.controlTransport) return
    this.release()
    this.closeBluetooth()
    wx.setStorageSync('tuzibotControlTransport', transport)
    this.setData({ controlTransport: transport, bleGear: 0, error: '' })
  },
  toggleDriveDetails() {
    if (!this.press) this.setData({ driveDetails: !this.data.driveDetails })
  },
  chooseGear(event) {
    const gear = Number(event.currentTarget.dataset.gear)
    if (!this.press && this.data.bleReady && gear <= this.data.bleMaxGear) this.setData({ bleGear: gear })
  },
  toggleBluetooth() {
    if (this.data.bleConnected) this.disconnectBluetooth()
    else return this.connectBluetooth()
  },
  async connectBluetooth() {
    if (this.bluetooth) return
    this.selectControlTransport('ble')
    const client = new Bluetooth(status => {
      if (this.bluetooth !== client) return
      this.setData({
        bleReady: status.ready, bleMaxGear: status.maxGear, bleSpeed: value(status.speed, 3),
        bleLeft: value(status.left), bleRight: value(status.right),
        bleX: value(status.x, 3), bleY: value(status.y, 3), bleAlarm: status.alarm,
        bleParking: status.parking, bleParked: status.parked, bleSoftRelease: status.softRelease,
        bleChangingParking: status.changingParking,
        bleGear: Math.min(this.data.bleGear, status.maxGear),
        bleMode: ['—', '模拟底盘', '虚拟 CAN', '实车', 'Gazebo'][status.mode] || '—',
      })
      clearTimeout(this.bleStatusTimeout)
      this.bleStatusTimeout = setTimeout(() => {
        if (this.bluetooth !== client) return
        this.release()
        this.setData({ bleReady: false, ...emptyBleFeedback })
      }, 1200)
      if (this.press && this.press.bluetooth === client && !status.ready) this.release()
    }, () => {
      if (this.bluetooth === client) {
        this.release()
        this.closeBluetooth()
        this.setData({error: '蓝牙已断开，请重新连接并按住方向键'})
      }
    }, sample => {
      if (this.bluetooth !== client) return
      this.setData({ bleImu: formatImu(sample) })
      clearTimeout(this.imuTimeout)
      if (sample) this.imuTimeout = setTimeout(() => this.setData({ bleImu: null }), 1200)
    }, sample => {
      if (this.bluetooth !== client) return
      this.setData({ blePower: formatPower(sample) })
      clearTimeout(this.powerTimeout)
      if (sample) this.powerTimeout = setTimeout(() => this.setData({ blePower: null }), 1500)
    })
    this.bluetooth = client
    this.setData({ bleConnecting: true, error: '' })
    try {
      await this.bleClosing
      const credential = await this.bleCredential()
      if (this.bluetooth !== client) return
      await client.connect(credential)
      if (this.bluetooth === client) this.setData({ bleConnected: true, bleConnecting: false })
    } catch (error) {
      if (this.bluetooth === client) {
        this.closeBluetooth()
        this.setData({ error: error.message })
      }
    }
  },
  disconnectBluetooth() {
    this.release()
    this.closeBluetooth()
  },
  closeBluetooth() {
    if (!this.bluetooth) return
    this.bleClosing = this.bluetooth.close()
    this.bluetooth = null
    clearTimeout(this.bleStatusTimeout)
    clearTimeout(this.imuTimeout)
    clearTimeout(this.powerTimeout)
    this.setData({
      bleConnecting: false, bleConnected: false, bleReady: false,
      bleGear: 0, bleMode: '—', ...emptyBleFeedback,
    })
  },
  async beginBluetooth(direction) {
    if (this.press || !this.data.bleReady || !this.data.bleConnected || !this.visible || this.data.settings
        || this.data.bleParked || this.data.bleChangingParking || this.parkingRequest) return
    const press = { bluetooth: this.bluetooth, direction, gear: this.data.bleGear }
    this.press = press
    this.setData({motion: headings[direction], error: ''})
    try {
      await press.bluetooth.command(START, direction, press.gear)
      while (this.press === press) {
        const sent = Date.now()
        await press.bluetooth.command(KEEP, direction, press.gear)
        await nap(Math.max(0, 65 - (Date.now() - sent)))
      }
    } catch (error) {
      if (this.press === press) {
        this.release()
        this.setData({ error: error.message })
      }
    }
  },

  async begin(event) {
    const direction = event.currentTarget.dataset.direction
    if (this.data.controlTransport === 'ble') return this.beginBluetooth(direction)
    if (this.press || !this.data.ready || !this.visible || this.data.settings) return
    const press = { direction, config: this.data.config }
    this.press = press
    this.setData({ motion: '连接中', error: '' })
    try {
      const grant = await connection.request(press.config, 'POST', '/v1/drive/arm', { direction })
      press.hold = grant.hold
      if (this.press !== press) {
        this.sendStop(press)
        return
      }
      await connection.request(press.config, 'POST', '/v1/drive/start', { hold: press.hold })
      if (this.press !== press) {
        this.sendStop(press)
        return
      }
      this.setData({ motion: headings[direction] })
      while (this.press === press) {
        const sent = Date.now()
        await connection.request(press.config, 'POST', '/v1/drive/keep', { hold: press.hold })
        await nap(Math.max(0, 180 - (Date.now() - sent)))
      }
    } catch (error) {
      if (this.press === press) {
        this.release()
        this.setData({ error: error.message })
      }
    }
  },
  sendStop(press, op = STOP) {
    if (press.bluetooth) {
      press.bluetooth.command(op).catch(() => {})
    } else if (press.hold) {
      connection.request(press.config, 'POST', '/v1/drive/stop', { hold: press.hold }).catch(() => {})
    }
  },
  endPress(op) {
    const press = this.press
    this.press = null
    if (press) {
      this.sendStop(press, op)
      this.setData({ motion: '' })
    }
  },
  release() { this.endPress(STOP) },
  finishDrive() { this.endPress(this.data.bleSoftRelease ? RELEASE : STOP) },
  async toggleParking() {
    const client = this.bluetooth
    if (!client || !this.data.bleConnected || !this.data.bleReady || !this.data.bleParking
        || this.press || this.parkingRequest || this.data.bleChangingParking) return
    this.parkingRequest = true
    this.setData({ error: '' })
    try {
      await client.command(this.data.bleParked ? UNPARK : PARK)
    } catch (error) {
      if (this.bluetooth === client) this.setData({ error: error.message })
    } finally {
      this.parkingRequest = false
    }
  },
  stopAll() {
    this.release()
    if (this.data.controlTransport === 'ble') {
      if (this.bluetooth && this.data.bleConnected) this.bluetooth.command(STOP).catch(() => {})
    } else if (this.data.configured) {
      this.call('POST', '/v1/drive/stop', {}).catch(error => this.setData({ error: error.message }))
    }
  },

  selectCamera(event) { this.setData({ camera: event.currentTarget.dataset.camera }) },
  async job(payload) {
    const config = this.data.config
    const { id } = await connection.request(config, 'POST', '/v1/jobs', payload)
    const until = Date.now() + 10000
    while (Date.now() < until && this.visible && config === this.data.config) {
      await nap(300)
      const reply = await connection.request(config, 'GET', '/v1/jobs/' + id)
      if (reply.status === 'done') {
        if (!reply.result.ok) throw new Error(reply.result.error || '车端试验失败')
        return reply.result
      }
    }
    throw new Error('等待车端结果超时')
  },
  async capture() {
    if (this.data.busy || !this.data.online) return
    const camera = this.data.camera
    this.setData({ busy: true, error: '' })
    try {
      const { jpeg } = await this.job({ kind: 'snapshot', camera })
      const old = this.data.image
      const image = wx.env.USER_DATA_PATH + '/tuzibot-' + Date.now() + '.jpg'
      await new Promise((resolve, reject) => {
        wx.getFileSystemManager().writeFile({
          filePath: image, data: jpeg, encoding: 'base64', success: resolve, fail: reject,
        })
      })
      this.setData({ image, imageCamera: camera })
      this.discardImage(old)
    } catch (error) {
      this.setData({ error: error.message || error.errMsg })
    } finally {
      this.setData({ busy: false })
    }
  },
  saveRecord() {
    const time = Date.now()
    const record = {
      id: time, date: new Date(time).toLocaleString(), mode: this.data.mode,
      alarms: this.data.alarms.join('；'), target: this.data.route ? this.data.route.label : '',
      image: this.data.image, linear: this.data.linear,
    }
    const previous = this.data.records
    const records = [record, ...previous].slice(0, 12)
    wx.setStorageSync('tuzibotRecords', records)
    this.setData({ records })
    previous.slice(11).forEach(old => this.discardImage(old.image))
    wx.showToast({ title: '记录已保存', icon: 'success' })
  },
  discardImage(image) {
    if (image && image !== this.data.image && !this.data.records.some(item => item.image === image)) {
      wx.getFileSystemManager().unlink({ filePath: image, fail() {} })
    }
  },
})
