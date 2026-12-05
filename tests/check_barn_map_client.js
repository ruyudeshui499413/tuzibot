const assert = require('node:assert/strict')
const { BarnMap, defaults, normalizeLayout, projection, aisleLabels } =
  require('../src/apps/tuzibot_miniprogram/miniprogram/barn_map')
const { tapOnMap } = require('../src/apps/tuzibot_miniprogram/miniprogram/map_canvas')
const { mapData, mapMethods } = require('../src/apps/tuzibot_miniprogram/miniprogram/map_page')

const saved = new Map()
global.wx = { getStorageSync: key => saved.get(key), setStorageSync: (key, value) => saved.set(key, value) }
const page = {
  ...mapMethods,
  data: { ...mapData, tab: 'map', online: true },
  setData(fields, callback) { Object.assign(this.data, fields); if (callback) callback() },
  drawMap() {},
}

async function check() {
  page.initMap()
  assert.equal(page.data.startChoice.kind, 'standby')
  assert.equal(page.data.currentDetail, '待定位')
  assert.deepEqual(aisleLabels(2), ['1 排外侧', '2、3 排之间', '4 排外侧'])
  assert.deepEqual(page.model.standby(), { x: -.9, y: 3.9, yaw: 0 })

  for (const end of ['near', 'far']) {
    const map = new BarnMap(normalizeLayout({
      ...defaults, bays: 100, stations: [{ name: '主料仓', end, aisle: 0 }],
    }))
    const place = { kind: 'cage', row: 4, tier: 2, bay: 100 }
    const normal = end === 'near'
    const point = map.cage(place)
    assert.ok(Math.abs(point.x - (normal ? 39.8 : .2)) < 1e-9)
    assert.ok(Math.abs(point.y - (normal ? .825 : 6.975)) < 1e-9)
    assert.equal(map.cage(place, true).yaw, normal ? 0 : Math.PI)
    assert.equal(map.cage({ ...place, reverse: true }, true).yaw, normal ? Math.PI : 0)
    const view = projection(map, 340, 320, { zoom: 2, x: 0, y: 110 })
    const [x, y] = view.screen(39.8, map.rackLeft(1) + 1.7)
    assert.deepEqual(tapOnMap(map, view, x, y, true), { kind: 'cage', row: 4, bay: 100 })
    assert.equal(tapOnMap(map, view, ...view.screen(14.0, .5), true), null)
    const [stationX, stationY] = view.point(map.station(0))
    assert.deepEqual(tapOnMap(map, view, stationX + 11, stationY, true), { kind: 'station', station: 0 })
    const [waitX, waitY] = view.point(map.standby())
    assert.deepEqual(tapOnMap(map, view, waitX - 11, waitY, true), { kind: 'standby' })
    assert.equal(tapOnMap(map, view, waitX - 11, waitY, false), null)
  }

  page.setEndpoint('start', { kind: 'current' })
  assert.equal(page.data.startChoice.kind, 'standby')
  const position = { x: 2, y: .65, yaw: Math.PI }
  page.updateMapPose(position)
  page.setEndpoint('start', { kind: 'current' })
  assert.equal(page.data.startChoice.kind, 'current')
  page.saveMap({ ...defaults, bays: 200 })
  assert.equal(page.data.startChoice.kind, 'standby')
  page.setEndpoint('goal', { bay: 200, row: 4, tier: 2 })
  page.job = async ({ request }) => {
    assert.deepEqual(request.start, page.model.standby())
    assert.deepEqual(request.target, { kind: 'cage', row: 4, tier: 2, bay: 200 })
    return { steps: [] }
  }
  await page.plan()
  assert.match(page.data.route.label, /4 排 2 层 200 号/)
  page.setEndpoint('start', { kind: 'current' })
  page.updateMapPose(null)
  await page.plan()
  assert.equal(page.data.route, null)
  assert.match(page.data.error, /待定位/)
  console.log('离线生成、棚头视角、点选限制、待机点和真实起点校验通过')
}

check().catch(error => { console.error(error); process.exitCode = 1 })
