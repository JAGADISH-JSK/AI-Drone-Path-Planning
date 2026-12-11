import { useMemo, useRef, useState, type PointerEvent } from 'react'
import type { Obstacle, Point3D, Scenario } from '../types'

interface MissionMapProps {
  scenario: Scenario
  start: Point3D
  goal: Point3D
  route: Point3D[]
  trajectory?: Point3D[]
  dronePosition?: Point3D
  obstaclePositions?: Record<string, Point3D>
  liveMessage?: string
}

interface DragState {
  x: number
  y: number
  panX: number
  panY: number
}

function routePoints(points: Point3D[]) {
  return points.map(([x, y]) => `${x},${y}`).join(' ')
}

function ObstacleShape({
  obstacle,
  position,
}: {
  obstacle: Obstacle
  position: Point3D
}) {
  const [cx, cy] = position
  const [sx, sy] = obstacle.size
  const common = {
    fill: obstacle.color,
    fillOpacity: obstacle.is_dynamic ? 0.62 : 0.38,
    stroke: obstacle.color,
    strokeWidth: 0.45,
    strokeDasharray: obstacle.is_dynamic ? '1.2 0.9' : undefined,
  }

  if (obstacle.shape === 'box') {
    return (
      <rect
        x={cx - sx / 2}
        y={cy - sy / 2}
        width={sx}
        height={sy}
        rx={0.35}
        {...common}
      />
    )
  }

  return <circle cx={cx} cy={cy} r={Math.max(sx, sy) / 2} {...common} />
}

export function MissionMap({
  scenario,
  start,
  goal,
  route,
  trajectory = [],
  dronePosition,
  obstaclePositions,
  liveMessage,
}: MissionMapProps) {
  const [zoom, setZoom] = useState(1)
  const [pan, setPan] = useState({ x: 0, y: 0 })
  const dragStart = useRef<DragState | null>(null)

  const bounds = useMemo(
    () => ({
      minX: scenario.bounds_min[0],
      minY: scenario.bounds_min[1],
      maxX: scenario.bounds_max[0],
      maxY: scenario.bounds_max[1],
    }),
    [scenario],
  )
  const spanX = bounds.maxX - bounds.minX
  const spanY = bounds.maxY - bounds.minY
  const viewWidth = spanX / zoom
  const viewHeight = spanY / zoom
  const viewX = bounds.minX + spanX / 2 - viewWidth / 2 + pan.x
  const viewY = bounds.minY + spanY / 2 - viewHeight / 2 + pan.y
  const labelOffset = Math.max(spanX, spanY) * 0.025

  const resetView = () => {
    setZoom(1)
    setPan({ x: 0, y: 0 })
  }

  const changeZoom = (delta: number) => {
    setZoom((current) => Math.min(4, Math.max(1, current + delta)))
  }

  const handlePointerDown = (event: PointerEvent<SVGSVGElement>) => {
    event.currentTarget.setPointerCapture(event.pointerId)
    dragStart.current = {
      x: event.clientX,
      y: event.clientY,
      panX: pan.x,
      panY: pan.y,
    }
  }

  const handlePointerMove = (event: PointerEvent<SVGSVGElement>) => {
    if (!dragStart.current) return
    const rect = event.currentTarget.getBoundingClientRect()
    const dx = ((event.clientX - dragStart.current.x) / rect.width) * viewWidth
    const dy = ((event.clientY - dragStart.current.y) / rect.height) * viewHeight
    setPan({
      x: dragStart.current.panX - dx,
      y: dragStart.current.panY - dy,
    })
  }

  return (
    <div className="relative overflow-hidden rounded-2xl border border-slate-800 bg-slate-950">
      <div className="absolute left-4 top-4 z-10 rounded-xl border border-slate-700 bg-slate-950/90 px-3 py-2 text-xs text-slate-300 shadow-xl backdrop-blur">
        {liveMessage || `Drag to pan · Zoom ${Math.round(zoom * 100)}%`}
      </div>
      <div className="absolute right-4 top-4 z-10 flex gap-2">
        <button type="button" onClick={() => changeZoom(0.5)} className="map-control" aria-label="Zoom in">
          +
        </button>
        <button type="button" onClick={() => changeZoom(-0.5)} className="map-control" aria-label="Zoom out">
          −
        </button>
        <button type="button" onClick={resetView} className="map-control px-3" aria-label="Reset map view">
          Reset
        </button>
      </div>

      <svg
        role="img"
        aria-label={`Mission map for ${scenario.name}. Green line shows the planned route, blue marker is the pickup, and amber marker is the destination.`}
        viewBox={`${viewX} ${viewY} ${viewWidth} ${viewHeight}`}
        preserveAspectRatio="xMidYMid meet"
        className="h-[58vh] min-h-[460px] w-full cursor-grab touch-none active:cursor-grabbing"
        onPointerDown={handlePointerDown}
        onPointerMove={handlePointerMove}
        onPointerUp={() => {
          dragStart.current = null
        }}
        onPointerCancel={() => {
          dragStart.current = null
        }}
      >
        <defs>
          <pattern id="map-grid" width={scenario.resolution} height={scenario.resolution} patternUnits="userSpaceOnUse">
            <path d={`M ${scenario.resolution} 0 L 0 0 0 ${scenario.resolution}`} fill="none" stroke="#334155" strokeWidth="0.12" />
          </pattern>
        </defs>
        <rect x={bounds.minX} y={bounds.minY} width={spanX} height={spanY} fill="#0f172a" />
        <rect x={bounds.minX} y={bounds.minY} width={spanX} height={spanY} fill="url(#map-grid)" />

        {scenario.obstacles.map((obstacle) => (
          <ObstacleShape
            key={obstacle.id}
            obstacle={obstacle}
            position={obstaclePositions?.[obstacle.id] ?? obstacle.center}
          />
        ))}

        {route.length > 1 && (
          <polyline
            points={routePoints(route)}
            fill="none"
            stroke="#22c55e"
            strokeWidth="0.72"
            strokeLinecap="round"
            strokeLinejoin="round"
          />
        )}

        {trajectory.length > 1 && (
          <polyline
            points={routePoints(trajectory)}
            fill="none"
            stroke="#38bdf8"
            strokeWidth="0.62"
            strokeLinecap="round"
            strokeLinejoin="round"
          />
        )}

        <g>
          <circle cx={start[0]} cy={start[1]} r={1.15} fill="#2563eb" stroke="#dbeafe" strokeWidth="0.45" />
          <circle cx={start[0]} cy={start[1]} r={2.25} fill="none" stroke="#60a5fa" strokeWidth="0.3" opacity="0.7" />
          <text x={start[0]} y={start[1] - labelOffset} textAnchor="middle" fill="#ffffff" fontSize="1.35" fontWeight="700">
            Pickup
          </text>
        </g>

        <g>
          <circle cx={goal[0]} cy={goal[1]} r={1.55} fill="#f59e0b" stroke="#fff7ed" strokeWidth="0.55" />
          <circle cx={goal[0]} cy={goal[1]} r={3.1} fill="none" stroke="#fbbf24" strokeWidth="0.45" opacity="0.8" />
          <text x={goal[0]} y={goal[1] - labelOffset} textAnchor="middle" fill="#ffffff" fontSize="1.55" fontWeight="800">
            Destination
          </text>
        </g>

        {dronePosition && (
          <g>
            <circle cx={dronePosition[0]} cy={dronePosition[1]} r={1.1} fill="#e0f2fe" stroke="#0284c7" strokeWidth="0.45" />
            <circle cx={dronePosition[0]} cy={dronePosition[1]} r={2.5} fill="none" stroke="#0ea5e9" strokeWidth="0.35" opacity="0.75" />
          </g>
        )}
      </svg>

      <div className="absolute bottom-4 left-4 flex flex-wrap gap-3 rounded-xl border border-slate-700 bg-slate-950/90 px-3 py-2 text-xs text-slate-300 shadow-xl backdrop-blur">
        <span><i className="legend-dot bg-green-500" /> Planned route</span>
        <span><i className="legend-dot bg-blue-500" /> Pickup</span>
        <span><i className="legend-dot bg-amber-400" /> Destination</span>
        <span><i className="legend-dot bg-red-500" /> Obstacle</span>
      </div>
    </div>
  )
}
