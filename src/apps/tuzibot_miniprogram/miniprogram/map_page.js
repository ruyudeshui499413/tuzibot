const { defaults, range, clamp, normalizeLayout, aisleLabels, BarnMap, projection } = require('./barn_map')
const { renderMap, tapOnMap } = require('./map_canvas')

const storageKey = 'tuzibotBarnLayout'
const origin = () => ({ zoom: 1, x: 0, y: 0 })
const cage = () => ({ row: 1, tier: 1, bay: 1, reverse: false, station: 0 })
const startOptions = { kinds: ['standby', 'cage', 'station', 'current'],
  names: ['主料仓待机点', '笼位', '料仓泊位', '当前位置'] }
const goalOptions = { kinds: ['cage', 'station'], names: ['笼位', '料仓泊位'] }

function formatPose(pose) {
  if (!pose) return '待定位'
  return 'X ' + pose.x.toFixed(2) + ' m　Y ' + pose.y.toFixed(2) + ' m　航向 ' +
    (pose.yaw * 180 / Math.PI).toFixed(0) + '°'
}

const mapData = {
  layout: defaults, layoutDraft: defaults, draftAisle: 1, draftAisles: aisleLabels(2),
  showConfig: false, showImport: false, showMapDetails: false, mapJson: '',
  startOptions, goalOptions, startKind: 0, goalKind: 0,
  startChoice: { ...cage(), kind: 'standby' }, goalChoice: { ...cage(), kind: 'cage' },
  headings: ['正向 · 朝棚尾', '反向 · 朝棚头'],
  rowOptions: [], tierOptions: [], bayOptions: [], stationNames: [],
  selectingStart: false, currentAvailable: false, startDetail: '', currentDetail: '待定位',
  startName: '主料仓待机点', goalName: '1 排 1 层 1 号',
}

const mapMethods = {
  initMap() {
    let layout = normalizeLayout(defaults)
    const saved = wx.getStorageSync(storageKey)
    if (saved) {
      try {
        layout = normalizeLayout(saved)
      } catch (_) {
        // 旧版或无效的本地配置从默认棚舍恢复。
      }
    }
    this.applyLocalMap(layout)
  },

  applyLocalMap(layout) {
    this.model = new BarnMap(layout)
    this.mapCamera = origin()
    this.mapRevision = (this.mapRevision || 0) + 1
    const start = { ...cage(), kind: 'standby' }
    const goal = { ...cage(), kind: 'cage' }
    this.setData({
      layout, route: null, startKind: 0, goalKind: 0, startChoice: start, goalChoice: goal,
      startName: this.model.name(start), goalName: this.model.name(goal),
      startDetail: formatPose(this.model.standby()), showConfig: false, showImport: false,
      rowOptions: range(layout.rows * 2).map(String), tierOptions: range(layout.tiers).map(String),
      bayOptions: range(layout.bays).map(String),
      stationNames: layout.stations.map((station, index) => index ? station.name : '主料仓'),
    }, () => this.drawMap())
    this.updateMapPose(this.lastMapPose)
  },

  openMapConfig() {
    if (this.data.showConfig) {
      this.setData({ showConfig: false, showImport: false }, () => this.drawMap())
      return
    }
    const layout = this.data.layout
    this.setData({
      showConfig: true, error: '', layoutDraft: { ...layout },
      draftAisle: this.model.aisleIndex(layout.stations[0].aisle), draftAisles: aisleLabels(layout.rows),
    }, () => this.drawMap())
  },

  editLayout(event) {
    const { key } = event.currentTarget.dataset
    const input = event.detail.value
    const n = input === '' ? null : Number(input)
    const fields = { ['layoutDraft.' + key]: n }
    if (key === 'rows' && Number.isInteger(n) && n >= 2 && n <= 4) {
      fields.draftAisles = aisleLabels(n)
      fields.draftAisle = clamp(this.data.draftAisle, 0, n)
    }
    this.setData(fields)
  },

  selectHopperAisle(event) { this.setData({ draftAisle: Number(event.detail.value) }) },
  toggleMapImport() { this.setData({ showImport: !this.data.showImport }, () => this.drawMap()) },
  editMapJson(event) { this.setData({ mapJson: event.detail.value }) },

  generateMap() {
    try {
      const draft = this.data.layoutDraft
      const [primary, ...otherStations] = draft.stations
      const aisle = primary.end === 'far' ? this.data.draftAisle : draft.rows - this.data.draftAisle
      this.saveMap({ ...draft, stations: [{ ...primary, aisle }, ...otherStations] })
    } catch (error) {
      this.setData({ error: error.message })
    }
  },

  importLayout() {
    try {
      this.saveMap(JSON.parse(this.data.mapJson))
    } catch (error) {
      this.setData({ error: '导入地图失败 · ' + error.message })
    }
  },

  saveMap(input) {
    const layout = normalizeLayout(input)
    wx.setStorageSync(storageKey, layout)
    this.setData({ error: '' })
    this.applyLocalMap(layout)
  },

  toggleMapDetails() { this.setData({ showMapDetails: !this.data.showMapDetails }) },
  selectMapPointMode(event) {
    this.setData({ selectingStart: event.currentTarget.dataset.which === 'start' })
  },

  chooseEndpoint(event) {
    const { which, field } = event.currentTarget.dataset
    const n = Number(event.detail.value)
    const choice = {}
    if (field === 'kind') choice.kind = (which === 'start' ? startOptions : goalOptions).kinds[n]
    else choice[field] = field === 'reverse' ? Boolean(n) : (field === 'station' ? n : n + 1)
    this.setEndpoint(which, choice)
  },

  setEndpoint(which, values) {
    const key = which === 'start' ? 'startChoice' : 'goalChoice'
    const choice = { ...this.data[key], ...values }
    if (choice.kind === 'current' && !this.currentPose) {
      this.setData({ error: '当前位置待定位，请先选一个站点' })
      return
    }
    this.mapRevision++
    const changes = { [key]: choice, route: null, error: '', selectingStart: which === 'start' }
    if (which === 'start') {
      changes.startKind = startOptions.kinds.indexOf(choice.kind)
      changes.startName = this.model.name(choice)
      changes.startDetail = formatPose(this.model.start(choice, this.currentPose))
    } else {
      changes.goalKind = goalOptions.kinds.indexOf(choice.kind)
      changes.goalName = this.model.name(choice)
    }
    this.setData(changes, () => this.drawMap())
  },

  updateMapPose(pose) {
    this.lastMapPose = pose || null
    if (!this.model) return
    const current = this.model.contains(pose) ? pose : null
    const before = this.currentPose
    this.currentPose = current
    if (before === current || (before && current &&
        before.x === current.x && before.y === current.y && before.yaw === current.yaw)) return
    const fields = { currentAvailable: Boolean(current), currentDetail: formatPose(current) }
    if (this.data.startChoice.kind === 'current') fields.startDetail = fields.currentDetail
    this.setData(fields, () => this.drawMap())
  },

  async plan() {
    if (this.data.busy || !this.data.online) return
    const { layout, startChoice, goalChoice, startName, goalName } = this.data
    const start = this.model.start(startChoice, this.currentPose)
    if (!start) {
      this.setData({ error: '当前位置待定位，请先选一个站点' })
      return
    }
    const revision = this.mapRevision
    const request = { layout, start, target: this.model.target(goalChoice) }
    this.setData({ busy: true, route: null, error: '' }, () => this.drawMap())
    try {
      const result = await this.job({ kind: 'plan', request })
      if (revision === this.mapRevision) {
        this.setData({ route: { start, steps: result.steps, label: startName + ' → ' + goalName } },
          () => this.drawMap())
      }
    } catch (error) {
      if (revision === this.mapRevision) this.setData({ error: error.message })
    } finally {
      this.setData({ busy: false })
    }
  },

  zoomMap(event) {
    const operation = event.currentTarget.dataset.operation
    if (operation === 'reset') this.mapCamera = origin()
    else {
      const zoom = clamp(this.mapCamera.zoom * (operation === 'in' ? 1.75 : 1 / 1.75), 1, 32)
      const scale = zoom / this.mapCamera.zoom
      this.mapCamera = zoom === 1 ? origin()
        : { zoom, x: this.mapCamera.x * scale, y: this.mapCamera.y * scale }
    }
    this.drawMap()
  },

  mapFinger(event, rect) {
    const touch = (event.changedTouches || event.touches || [])[0]
    if (!touch) return null
    if (Number.isFinite(touch.x) && Number.isFinite(touch.y)) return [touch.x, touch.y]
    if (Number.isFinite(touch.clientX) && Number.isFinite(touch.clientY)) {
      return [touch.clientX - rect.left, touch.clientY - rect.top + (this.mapScrollTop || 0) - rect.scrollTop]
    }
    return null
  },

  mapTouchStart(event) {
    if (!this.mapRect) return
    const fingers = this.mapFinger(event, this.mapRect)
    if (fingers) this.mapTouch = { from: fingers, camera: this.mapCamera, moved: false }
  },

  mapTouchMove(event) {
    if (!this.mapTouch) return
    const point = this.mapFinger(event, this.mapRect)
    if (!point) return
    const { from, camera } = this.mapTouch
    const dx = point[0] - from[0], dy = point[1] - from[1]
    if (Math.hypot(dx, dy) < 8 && !this.mapTouch.moved) return
    this.mapTouch.moved = true
    if (camera.zoom === 1) return
    this.mapCamera = { zoom: camera.zoom, x: camera.x + dx, y: camera.y + dy }
    this.paintMap()
  },

  mapTouchEnd(event) {
    const touch = this.mapTouch
    this.mapTouch = null
    if (!touch || touch.moved) return
    const point = this.mapFinger(event, this.mapRect)
    if (!point) return
    const view = projection(this.model, this.mapRect.width, this.mapRect.height, this.mapCamera)
    const selected = tapOnMap(this.model, view, ...point, this.data.selectingStart)
    if (selected) this.setEndpoint(this.data.selectingStart ? 'start' : 'goal', selected)
  },

  mapTouchCancel() { this.mapTouch = null },

  drawMap() {
    if (this.data.tab !== 'map' || !this.model || this.mapMeasuring) return
    this.mapMeasuring = true
    wx.createSelectorQuery().select('#barnCanvas').boundingClientRect(rect => {
      this.mapMeasuring = false
      if (!rect || rect.width < 50 || rect.height < 50 || this.data.tab !== 'map') return
      this.mapRect = { ...rect, scrollTop: this.mapScrollTop || 0 }
      this.paintMap()
    }).exec()
  },

  paintMap() {
    const { startChoice, goalChoice, route } = this.data
    const map = this.model, rect = this.mapRect
    const view = projection(map, rect.width, rect.height, this.mapCamera)
    renderMap(wx.createCanvasContext('barnCanvas', this), map, view, rect, {
      route, current: this.currentPose, start: route ? route.start : map.start(startChoice, this.currentPose),
      goal: goalChoice.kind === 'station' ? map.station(goalChoice.station) : map.cage(goalChoice),
      goalIsCage: goalChoice.kind === 'cage',
    })
  },
}

module.exports = { mapData, mapMethods }
