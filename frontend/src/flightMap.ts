import type { Flight, Point, Scene } from './types'

// A standalone north-up map independent of dashboard zoom and playback position.
export function flightMap(scene: Scene, flight: Flight) {
  const [x0, y0] = scene.bounds_min
  const [x1, y1] = scene.bounds_max
  const scale = Math.min(1080 / (y1 - y0), 730 / (x1 - x0))
  const u = (p: Point) => 600 + ((y1 + y0) / 2 - p[1]) * scale
  const v = (p: Point) => 500 + ((x1 + x0) / 2 - p[0]) * scale
  const points = (path: Point[]) => path.map(p => u(p).toFixed(2) + ',' + v(p).toFixed(2)).join(' ')
  const mark = (p: Point | null, label: string, color: string) => p ?
    `<g transform="translate(${u(p)} ${v(p)})"><circle r="9" fill="${color}" stroke="#09131f" stroke-width="3"/>
    <circle cy="-30" r="15" fill="${color}"/><text y="-24" fill="#09131f" text-anchor="middle" font-weight="bold">${label}</text></g>` : ''
  const obstacleShapes = scene.obstacles.map(o => {
    const width = o.size[1] * scale, height = o.size[0] * scale
    const active = Math.abs(o.center[2] - (flight.start?.[2] ?? 0)) <= o.size[2] / 2 + 1.25
    const shape = o.shape === 'box'
      ? `<rect x="${-width / 2}" y="${-height / 2}" width="${width}" height="${height}" rx="3"/>`
      : `<ellipse rx="${width / 2}" ry="${height / 2}"/>`
    return `<g transform="translate(${u(o.center)} ${v(o.center)})" fill="${active ? '#425b75' : 'none'}" stroke="#718ba6">${shape}</g>`
  }).join('')
  const stops = [...(flight.prior_starts ?? []), flight.start, ...(flight.pickup ? [flight.pickup] : []), flight.goal]
  const letter = (i: number) => i < 26 ? String.fromCharCode(65 + i) : String(i + 1)
  const impact = flight.collision_position
  const outcome = impact ? 'Collision detected' : flight.destination_reached ? 'Destination reached' : 'Incomplete flight'
  const seconds = flight.timestamps.at(-1)?.toFixed(1) ?? '—'
  const spacing = scale * 10
  const coordinates = (p: Point | null) => p?.map(n => n.toFixed(1)).join(', ') ?? '—'
  return `<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 1200 1020" width="1200" height="1020" font-family="Segoe UI, sans-serif" font-size="18" fill="#eff5ff">
    <title>AirSim · ${outcome}</title>
    <rect width="1200" height="1020" fill="#0c1522"/>
    <text x="40" y="54" font-size="29" font-weight="bold">AirSim  /  Flight report</text>
    <text x="1160" y="54" text-anchor="end" font-size="22" fill="${flight.destination_reached ? '#42dfc3' : '#ff947c'}">${outcome}</text>
    <text x="40" y="95" fill="#9eb3cc">A  (${coordinates(stops[0])})    →    ${letter(stops.length - 1)}  (${coordinates(flight.goal)})    ·    X north, Y west, Z up    ·    metres</text>
    <defs><pattern id="grid" patternUnits="userSpaceOnUse" width="${spacing}" height="${spacing}"><path d="M0 ${spacing}V0H${spacing}" fill="none" stroke="#25394e" stroke-width="2"/></pattern></defs>
    <rect x="30" y="120" width="1140" height="760" fill="url(#grid)" stroke="#374b60" rx="12"/>
    <text x="55" y="157">N ↑</text>
    ${obstacleShapes}
    <polyline fill="none" points="${points(flight.path)}" stroke="#e3eeff" stroke-width="8" stroke-dasharray="6 9"/>
    <polyline fill="none" points="${points(flight.trajectory)}" stroke="#26dabc" stroke-width="5" stroke-linejoin="round"/>
    ${stops.map((p,i) => mark(p, letter(i), p === flight.pickup ? '#bd9aff' : i === stops.length - 1 ? '#ffba64' : '#42dfc3')).join('')}${mark(impact, '×', '#ff657c')}
    ${flight.pickup ? `<text x="1160" y="95" text-anchor="end" fill="#bd9aff">Pickup ${letter(stops.length - 2)} · ${flight.pickup_reached ? 'Reached' : 'Not reached'}</text>` : ''}
    <text x="40" y="925" fill="#42dfc3">━  Flown</text><text x="170" y="925">┅  Planned</text>
    <text x="1160" y="925" text-anchor="end" fill="#9eb3cc">${scene.obstacles.length} mapped actors   ·   10 m grid   ·   ${flight.trajectory.length} position samples</text>
    <text x="40" y="980" font-size="21">${flight.distance_m.toFixed(1)} m flown    ·    ${seconds} s    ·    ${flight.min_clearance_m?.toFixed(2) ?? '—'} m estimated min. clearance    ·    ${impact ? 'Collision at (' + coordinates(impact) + ')' : 'No collision reported'}</text>
  </svg>`
}
