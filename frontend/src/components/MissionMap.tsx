import { useEffect, useRef, useState } from 'react'
import { endpoints, letter, roles, type Endpoint, type Point, type Scene } from '../types'
import Icon from './Icon'

interface Props {
  scene: Scene
  prior: Point[]
  points: Record<Endpoint, Point | null>
  labels: Record<Endpoint, string>
  altitude: number
  plan: Point[]
  track: Point[]
  drone?: Point
  collision?: Point | null
  locked: boolean
  continuing: boolean
  onPick: (role: Endpoint, point: Point) => void
  live: boolean
}

const clamp = (n: number, min: number, max: number) => Math.max(min, Math.min(n, max))
const reset = { zoom: 1, dx: 0, dy: 0 }
const coords = (p: Point) => p.slice(0, 2).map(n => n.toFixed(1)).join(', ')
const colors = { start: '#42daca', pickup: '#bd9aff', goal: '#ffba64' }
const icons = { start: 'pin', pickup: 'package', goal: 'flag' } as const

export default function MissionMap({ scene, prior, points, labels, altitude, plan, track, drone, collision, locked, continuing, onPick, live }: Props) {
  const box = useRef<HTMLDivElement>(null)
  const menu = useRef<HTMLDivElement>(null)
  const [selected, setSelected] = useState<Point | null>(null)
  const [size, setSize] = useState([750, 480])
  const [view, setView] = useState(reset)
  const [cursor, setCursor] = useState<Point | null>(null)
  const drag = useRef<{ x: number, y: number, dx: number, dy: number, moved: boolean } | null>(null)
  const [w, h] = size
  useEffect(() => {
    const observer = new ResizeObserver(([entry]) => {
      const { width, height } = entry.contentRect
      if (width && height) setSize([width, height])
    })
    observer.observe(box.current!)
    return () => observer.disconnect()
  }, [])

  useEffect(() => {
    if (!selected) return
    const dismiss = (e: PointerEvent) => {
      if (!menu.current?.contains(e.target as Node)) setSelected(null)
    }
    const escape = (e: KeyboardEvent) => {
      if (e.key === 'Escape') setSelected(null)
    }
    document.addEventListener('pointerdown', dismiss)
    document.addEventListener('keydown', escape)
    return () => {
      document.removeEventListener('pointerdown', dismiss)
      document.removeEventListener('keydown', escape)
    }
  }, [selected])

  // AirSim north points up. The project's positive Y points west.
  const [x0, y0] = scene.bounds_min
  const [x1, y1] = scene.bounds_max
  const base = Math.min((w - 106) / (y1 - y0), (h - 84) / (x1 - x0))
  const scale = base * view.zoom
  const midX = (x0 + x1) / 2
  const midY = (y0 + y1) / 2
  const u = (p: Point) => w / 2 + view.dx + (midY - p[1]) * scale
  const v = (p: Point) => h / 2 + view.dy + (midX - p[0]) * scale
  const fromPixel = (x: number, y: number): Point => [
    Math.round((midX - (y - h / 2 - view.dy) / scale) * 10) / 10,
    Math.round((midY - (x - w / 2 - view.dx) / scale) * 10) / 10,
    altitude,
  ]
  const toLine = (points: Point[]) => points.map(p => u(p) + ',' + v(p)).join(' ')
  function zoomBy(factor: number, x = 0, y = 0) {
    const zoom = clamp(view.zoom * factor, 1, 30)
    const ratio = zoom / view.zoom
    setView(zoom === 1 ? reset : { zoom, dx: x + (view.dx - x) * ratio, dy: y + (view.dy - y) * ratio })
  }
  function fitRoute() {
    const stops = Object.values(points).filter((p): p is Point => !!p)
    const route = [...stops, ...plan, ...track]
    if (!route.length) return setView(reset)
    const xs = route.map(p => p[0]), ys = route.map(p => p[1])
    const a = Math.min(...xs), b = Math.max(...xs), c = Math.min(...ys), d = Math.max(...ys)
    const zoom = clamp(Math.min((w - 104) / (d - c + 14), (h - 118) / (b - a + 14)) / base, 1, 30)
    setView({ zoom, dx: ((c + d) / 2 - midY) * base * zoom, dy: ((a + b) / 2 - midX) * base * zoom })
  }
  useEffect(() => {
    const element = box.current!
    function wheel(e: WheelEvent) {
      e.preventDefault()
      setSelected(null)
      const rect = element.getBoundingClientRect()
      zoomBy(e.deltaY < 0 ? 1.25 : 0.8, e.clientX - rect.left - w / 2, e.clientY - rect.top - h / 2)
    }
    element.addEventListener('wheel', wheel, { passive: false })
    return () => element.removeEventListener('wheel', wheel)
  })
  const grid = [0.5, 1, 2, 5, 10, 20, 50, 100].find(n => n * scale >= 28) ?? 100
  const origin: Point = [0, 0, 0]
  const markers: [string, Point, string][] = prior.map((p, i) => [letter(i), p, '#a5bad5'])
  for (const key of endpoints) {
    const p = points[key]
    if (p) markers.push([labels[key], p, colors[key]])
  }
  const outside = selected && (selected[0] < x0 || selected[0] >= x1 || selected[1] < y0 || selected[1] >= y1)
  return <div className={'map' + (locked ? '' : ' picking')} ref={box}>
    <svg className="plot" width="100%" height="100%" role="img" aria-label="AirSim obstacle map, planned route and recorded flight"
      onPointerDown={e => {
        if (e.button !== 0 || !e.isPrimary) return
        e.currentTarget.setPointerCapture(e.pointerId)
        drag.current = { x: e.clientX, y: e.clientY, dx: view.dx, dy: view.dy, moved: false }
      }}
      onPointerMove={e => {
        if (!e.isPrimary) return
        const rect = e.currentTarget.getBoundingClientRect()
        setCursor(fromPixel(e.clientX - rect.left, e.clientY - rect.top))
        const d = drag.current
        if (!d) return
        const dx = e.clientX - d.x, dy = e.clientY - d.y
        if (Math.hypot(dx, dy) > 4) d.moved = true
        if (d.moved) setView({ zoom: view.zoom, dx: d.dx + dx, dy: d.dy + dy })
      }}
      onPointerLeave={() => setCursor(null)}
      onPointerCancel={() => { drag.current = null }}
      onPointerUp={e => {
        if (!e.isPrimary || e.button !== 0) return
        if (drag.current && !drag.current.moved && !locked) {
          const rect = e.currentTarget.getBoundingClientRect()
          setSelected(fromPixel(e.clientX - rect.left, e.clientY - rect.top))
        }
        drag.current = null
      }}>
      <defs>
        <pattern id="grid" patternUnits="userSpaceOnUse" x={u(origin)} y={v(origin)} width={grid * scale} height={grid * scale}>
          <path d={'M0 ' + grid * scale + 'V0H' + grid * scale} fill="none" stroke="#284156" strokeWidth="1.2" />
        </pattern>
        <pattern id="roof" width="6" height="6" patternUnits="userSpaceOnUse">
          <path d="M-1 1L1-1M0 6L6 0M5 7L7 5" stroke="#84a1bc" opacity=".2" />
        </pattern>
      </defs>
      <rect width={w} height={h} fill="url(#grid)" />
      <path d={'M0 ' + v(origin) + 'h' + w + 'M' + u(origin) + ' 0v' + h} stroke="#3b546a" strokeDasharray="4 5" />
      <rect x={u(scene.bounds_max)} y={v(scene.bounds_max)} width={(y1 - y0) * scale} height={(x1 - x0) * scale}
        stroke="#4a647a" strokeDasharray="5 6" fill="#152c42" fillOpacity=".2" />
      {scene.obstacles.map(o => {
        const [dx, dy, dz] = o.size
        const active = Math.abs(o.center[2] - altitude) <= dz / 2 + 1.25
        const width = dy * scale, height = dx * scale
        return <g key={o.id} transform={'translate(' + u(o.center) + ' ' + v(o.center) + ')'}
          fill={active ? '#415772' : 'url(#roof)'} stroke={active ? '#7896b7' : '#526780'} strokeWidth={active ? 1.2 : 0.6}>
          <title>{o.id} · ({coords(o.center)}) · top {(o.center[2] + dz / 2).toFixed(1)} m</title>
          {o.shape === 'box'
            ? <rect x={-width / 2} y={-height / 2} width={width} height={height} rx="2" />
            : <ellipse rx={Math.max(1.8, width / 2)} ry={Math.max(1.8, height / 2)} />}
        </g>
      })}
      <g strokeLinejoin="round" strokeLinecap="round" fill="none">
        <polyline points={toLine(plan)} stroke="#08111f" strokeWidth="6" />
        <polyline points={toLine(plan)} stroke="#e3eeff" strokeWidth="2.5" strokeDasharray="5 6" />
        <polyline points={toLine(track)} stroke="#20e8bf" strokeOpacity=".18" strokeWidth="11" />
        <polyline points={toLine(track)} stroke="#20e8bf" strokeWidth="3.5" />
      </g>
      {markers.map(([label, p, color]) => <g key={label} transform={'translate(' + u(p) + ' ' + v(p) + ')'}>
        <title>{label} · {coords(p)}</title>
        <path d="M0 -8v-12" stroke={color} strokeWidth="2" />
        <circle cy="-27" r="11" fill={color} stroke="#0c1320" strokeWidth="2" />
        <text y="-23" textAnchor="middle" fontSize="12" fontWeight="800" fill="#091729">{label}</text>
        <circle r="5" fill={color} stroke="#091729" strokeWidth="2" />
      </g>)}
      {drone && <g transform={'translate(' + u(drone) + ' ' + v(drone) + ')'}>
        <title>Drone · {coords(drone)}</title>
        <circle r="15" fill="#3498ff" opacity=".24" className={live ? 'ping' : ''}/>
        <circle r="9" fill="#187ce4" stroke="white" strokeWidth="2" />
        <path d="M-4-4L4 4M-4 4L4-4" stroke="white" strokeWidth="2" />
      </g>}
      {collision && <g transform={'translate(' + u(collision) + ' ' + v(collision) + ')'}>
        <circle r="12" fill="#e74057" stroke="white" strokeWidth="2" />
        <path d="M-5-5L5 5M-5 5L5-5" stroke="white" strokeWidth="2.5" />
      </g>}
      {selected && !locked && <g transform={'translate(' + u(selected) + ' ' + v(selected) + ')'}>
        <circle r="9" stroke="white" fill="#0a1728" strokeWidth="1.5" />
        <circle r="3.5" fill="white" />
      </g>}
    </svg>
    <div className="north">N<svg width="20" height="22" viewBox="0 0 20 22"><path fill="#e1e8f4" d="M10 1L2 21l8-5 8 5Z" /><path fill="#7694ac" d="M10 1v15l8 5Z" /></svg></div>
    <div className="maptools">
      <button title="Zoom in" aria-label="Zoom in" onClick={() => zoomBy(1.4)}><Icon name="plus" /></button>
      <button title="Zoom out" aria-label="Zoom out" onClick={() => zoomBy(1 / 1.4)}><Icon name="minus" /></button>
      <button title="Fit route" aria-label="Fit route" onClick={fitRoute}><Icon name="route" /></button>
      <button title="Full map" aria-label="Full map" onClick={() => setView(reset)}><Icon name="fit" /></button>
    </div>
    {!locked && !selected && <span className="prompt">Click map to set a point</span>}
    {!locked && selected && <div ref={menu} className="point-menu" role="group" aria-label="Set map point"
      style={{
        left: clamp(u(selected) + (u(selected) + 210 > w ? -202 : 16), 6, w - 192),
        top: clamp(v(selected) - 36, 6, h - 188),
      }}>
      <div className="row"><span>X {selected[0]} · Y {selected[1]}</span>
        <button aria-label="Close point menu" onClick={() => setSelected(null)}><Icon name="close" size={15} /></button>
      </div>
      {outside ? <p>Choose a point inside the dashed scene boundary.</p> : endpoints.map(key =>
        <button key={key} disabled={continuing && key === 'start'}
          onClick={() => { onPick(key, selected); setSelected(null) }}>
          <b style={{ color: colors[key] }}><Icon name={icons[key]} /></b>
          {roles[key]}{continuing && key === 'start' && <small>Locked</small>}
        </button>
      )}
    </div>}
    <div className="scale"><span style={{ width: grid * scale }} />{grid} m</div>
    <div className="readout">{cursor ? 'X, Y  ' + coords(cursor) : 'Drag to pan'} · {Math.round(view.zoom * 100)}%</div>
  </div>
}
