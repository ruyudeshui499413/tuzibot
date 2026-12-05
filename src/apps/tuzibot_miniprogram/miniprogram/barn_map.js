const HEADLAND = 2.2
const defaults = {
  rows: 2, tiers: 2, bays: 20, pitch: .4, aisle: 1.2, rack_depth: 2.1,
  stations: [{ name: '主料仓', end: 'near', aisle: 1 }],
}
const range = count => Array.from({ length: count }, (_, i) => i + 1)
const clamp = (n, low, high) => Math.max(low, Math.min(high, n))
const labelCage = cage => cage.row + ' 排 ' + cage.tier + ' 层 ' + cage.bay + ' 号'

function normalizeLayout(input) {
  const { rows, tiers, bays, pitch, aisle, rack_depth } = input
  for (const [value, low, high, label] of [
    [rows, 2, 4, '双面笼列'], [tiers, 1, 4, '层数'], [bays, 20, 200, '每排每层笼位'],
    [pitch, .25, 2, '笼位节距'], [aisle, 1, 3, '过道净宽'], [rack_depth, .6, 3.5, '笼架宽'],
  ]) {
    if (!Number.isFinite(value) || value < low || value > high ||
        (['双面笼列', '层数', '每排每层笼位'].includes(label) && !Number.isInteger(value))) {
      throw new Error(label + '应在 ' + low + '–' + high + ' 范围内')
    }
  }
  const stations = input.stations == null ? defaults.stations : input.stations
  if (!Array.isArray(stations)) throw new Error('料仓配置无效')
  const names = new Set(), slots = new Set()
  const validStations = (stations.length ? stations : defaults.stations).map(item => {
    const slot = item && item.end + '/' + item.aisle
    if (!item || typeof item.name !== 'string' || !item.name.trim() ||
        !['near', 'far'].includes(item.end) || !Number.isInteger(item.aisle) ||
        item.aisle < 0 || item.aisle > rows || names.has(item.name) || slots.has(slot)) {
      throw new Error('料仓名称和位置须有效且唯一')
    }
    names.add(item.name)
    slots.add(slot)
    return { name: item.name, end: item.end, aisle: item.aisle }
  })
  return { rows, tiers, bays, pitch, aisle, rack_depth, stations: validStations }
}

function aisleLabels(columns) {
  return ['1 排外侧', ...range(columns - 1).map(n => (n * 2) + '、' + (n * 2 + 1) + ' 排之间'),
    (columns * 2) + ' 排外侧']
}

class BarnMap {
  constructor(layout) {
    this.layout = layout
    this.length = layout.bays * layout.pitch
    this.width = layout.rows * layout.rack_depth + (layout.rows + 1) * layout.aisle
    this.headAtFar = layout.stations[0].end === 'far'
    this.forwardYaw = this.headAtFar ? Math.PI : 0
  }

  view(x, y) {
    return this.headAtFar ? [this.length - x, y] : [x, this.width - y]
  }

  // 棚头视角与地图坐标的变换可逆。
  pose(along, across, yaw) {
    const [x, y] = this.view(along, across)
    return { x, y, yaw }
  }

  rackLeft(column) {
    return this.layout.aisle + column * (this.layout.aisle + this.layout.rack_depth)
  }

  aisleIndex(physical) {
    return this.headAtFar ? physical : this.layout.rows - physical
  }

  cage(choice, starting = false) {
    const { row, bay, reverse } = choice
    const leftSide = row % 2 === 1
    const left = this.rackLeft(Math.floor((row - 1) / 2))
    const across = leftSide ? left - .375 : left + this.layout.rack_depth + .375
    const facesHead = starting ? reverse : leftSide
    return this.pose((bay - .5) * this.layout.pitch, across,
      facesHead ? Math.PI - this.forwardYaw : this.forwardYaw)
  }

  station(index) {
    const station = this.layout.stations[index]
    const y = clamp(station.aisle * (this.layout.aisle + this.layout.rack_depth) + this.layout.aisle / 2,
      .68, this.width - .68)
    return station.end === 'far' ? { x: this.length + 1.5, y, yaw: 0 } : { x: -1.5, y, yaw: Math.PI }
  }

  standby() {
    return { ...this.station(0), x: this.headAtFar ? this.length + .9 : -.9, yaw: this.forwardYaw }
  }

  contains(pose) {
    return pose && [pose.x, pose.y, pose.yaw].every(Number.isFinite) &&
      pose.x >= -HEADLAND && pose.x <= this.length + HEADLAND && pose.y >= 0 && pose.y <= this.width
  }

  cageAt(along, across) {
    if (along < 0 || along >= this.length || across < this.layout.aisle) return null
    const column = Math.floor((across - this.layout.aisle) / (this.layout.aisle + this.layout.rack_depth))
    const offset = across - this.rackLeft(column)
    if (column >= this.layout.rows || offset >= this.layout.rack_depth) return null
    return { kind: 'cage', row: column * 2 + (offset < this.layout.rack_depth / 2 ? 1 : 2),
      bay: Math.floor(along / this.layout.pitch) + 1 }
  }

  start(choice, current) {
    switch (choice.kind) {
      case 'standby': return this.standby()
      case 'station': return this.station(choice.station)
      case 'cage': return this.cage(choice, true)
      case 'current': return this.contains(current) ? current : null
    }
  }

  target(choice) {
    if (choice.kind === 'station') return { kind: 'station', name: this.layout.stations[choice.station].name }
    return { kind: 'cage', row: choice.row, tier: choice.tier, bay: choice.bay }
  }

  name(choice) {
    switch (choice.kind) {
      case 'standby': return '主料仓待机点'
      case 'station': return (choice.station === 0 ? '主料仓' : this.layout.stations[choice.station].name) + '泊位'
      case 'cage': return labelCage(choice)
      case 'current': return '当前位置'
    }
  }
}

function projection(map, width, height, camera) {
  // 示意图分别缩放横纵轴，完整展示长棚。规划使用真实米制坐标。
  const sx = (width - 36) * camera.zoom / map.width
  const sy = (height - 42) * camera.zoom / (map.length + 2 * HEADLAND)
  const originX = width / 2 - sx * map.width / 2 + camera.x
  const originY = height / 2 + sy * map.length / 2 + camera.y
  return {
    sx, sy,
    screen: (along, across) => [originX + across * sx, originY - along * sy],
    point: pose => {
      const [along, across] = map.view(pose.x, pose.y)
      return [originX + across * sx, originY - along * sy]
    },
    location: (x, y) => [(originY - y) / sy, (x - originX) / sx],
  }
}

module.exports = { HEADLAND, defaults, range, clamp, normalizeLayout, aisleLabels, BarnMap, projection }
