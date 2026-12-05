const { HEADLAND } = require('./barn_map')

function markers(map, view) {
  const stations = map.layout.stations.map((_, index) => {
    const [x, y] = view.point(map.station(index))
    return { kind: 'station', station: index, x: x + 11, y }
  })
  const [x, y] = view.point(map.standby())
  return [...stations, { kind: 'standby', x: x - 11, y }]
}

function tapOnMap(map, view, x, y, selectingStart) {
  let hit = null
  let closest = 14
  for (const marker of markers(map, view)) {
    const distance = Math.hypot(x - marker.x, y - marker.y)
    if (distance < closest) {
      hit = marker
      closest = distance
    }
  }
  if (hit) {
    if (hit.kind === 'standby') return selectingStart ? { kind: 'standby' } : null
    return { kind: 'station', station: hit.station }
  }
  return map.cageAt(...view.location(x, y))
}

function renderMap(ctx, map, view, rect, points) {
  const { layout, width, length } = map
  const rectangle = (start, end, left, right, color) => {
    const [x, y] = view.screen(end, left)
    ctx.setFillStyle(color)
    ctx.fillRect(x, y, (right - left) * view.sx, (end - start) * view.sy)
  }
  const text = (label, x, y, size, color) => {
    ctx.setFontSize(size)
    ctx.setTextAlign('center')
    ctx.setFillStyle(color)
    ctx.fillText(label, x, y)
  }
  const dot = (x, y, radius, color) => {
    ctx.setFillStyle(color)
    ctx.beginPath()
    ctx.arc(x, y, radius, 0, Math.PI * 2)
    ctx.fill()
  }

  ctx.setFillStyle('#edf2ef')
  ctx.fillRect(0, 0, rect.width, rect.height)
  rectangle(-HEADLAND, length + HEADLAND, 0, width, '#fafaf7')
  rectangle(-HEADLAND, 0, 0, width, '#ebeadb')
  rectangle(length, length + HEADLAND, 0, width, '#ebeadb')
  for (let column = 0; column < layout.rows; column++) {
    const left = map.rackLeft(column)
    const right = left + layout.rack_depth
    const center = (left + right) / 2
    rectangle(0, length, left, center, column % 2 ? '#cbdfd7' : '#b7d3c7')
    rectangle(0, length, center, right, column % 2 ? '#b7d3c7' : '#cbdfd7')
    const gap = layout.pitch * view.sy
    if (gap >= 5) {
      ctx.setStrokeStyle('#9cbaad')
      ctx.setLineWidth(.75)
      ctx.beginPath()
      for (let bay = 1; bay < layout.bays; bay++) {
        const [a, y] = view.screen(bay * layout.pitch, left)
        if (y < 0 || y > rect.height) continue
        const [b] = view.screen(0, right)
        ctx.moveTo(a, y)
        ctx.lineTo(b, y)
      }
      ctx.stroke()
    }
    const labelY = Math.max(12, Math.min(rect.height - 36, view.screen(0, 0)[1] - 6))
    text((column * 2 + 1) + '排', view.screen(0, (left + center) / 2)[0], labelY, 10, '#254c41')
    text((column * 2 + 2) + '排', view.screen(0, (center + right) / 2)[0], labelY, 10, '#254c41')
  }

  if (points.route) {
    let previous = points.route.start
    for (const step of points.route.steps) {
      const [x, y] = view.point(step)
      ctx.setStrokeStyle(step.action === 'reverse' ? '#7356a2' : '#08755d')
      ctx.setLineDash(step.action === 'reverse' ? [4, 3] : [])
      ctx.setLineWidth(2)
      ctx.beginPath()
      if (step.action === 'turn') ctx.arc(x, y, 3, 0, Math.PI * 2)
      else {
        ctx.moveTo(...view.point(previous))
        ctx.lineTo(x, y)
      }
      ctx.stroke()
      previous = step
    }
    ctx.setLineDash([])
  }

  for (const marker of markers(map, view)) {
    dot(marker.x, marker.y, 9, marker.kind === 'standby' ? '#286989' : '#a65622')
    text(marker.kind === 'standby' ? '待' : '料', marker.x, marker.y + 4, 10, '#fff')
  }
  for (const [pose, label, color] of [
    [points.current, '车', '#273850'], [points.start, '起', '#17678b'], [points.goal, '终', '#b64d23'],
  ]) {
    if (!pose) continue
    const [x, y] = view.point(pose)
    const yaw = pose.yaw + (label === '终' && points.goalIsCage ? Math.PI / 2 : 0)
    const [tipX, tipY] = view.point({ x: pose.x + Math.cos(yaw), y: pose.y + Math.sin(yaw) })
    const norm = Math.hypot(tipX - x, tipY - y)
    ctx.setStrokeStyle(color)
    ctx.setLineWidth(2)
    ctx.beginPath()
    ctx.moveTo(x, y)
    ctx.lineTo(x + 13 * (tipX - x) / norm, y + 13 * (tipY - y) / norm)
    ctx.stroke()
    dot(x, y, 7, color)
    text(label, x, y + 3, 9, '#fff')
  }
  ctx.draw()
}

module.exports = { renderMap, tapOnMap }
