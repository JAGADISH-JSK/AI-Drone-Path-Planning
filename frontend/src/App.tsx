import { useEffect, useRef, useState } from 'react'
import { fly, preview, readFlight, readScene, readStatus, stop } from './api'
import { endpoints, letter, roles, type Endpoint, type Flight, type Plan, type Point, type Scene } from './types'
import MissionMap from './components/MissionMap'
import { flightMap } from './flightMap'
import Icon from './components/Icon'
import './App.css'

const initial = { start: ['', ''], pickup: ['', ''], goal: ['', ''], altitude: '3' }
const xy = (p?: Point | null) => p ? p.slice(0, 2).map(String) : ['', '']
const flightFields = (flight: Flight) => ({
  start: xy(flight.start), pickup: xy(flight.pickup), goal: xy(flight.goal), altitude: String(flight.start?.[2] ?? 3),
})
const pastStops = (f: Flight) => [...f.prior_starts, f.start!, ...(f.pickup ? [f.pickup] : [])]
const fmt = (n?: number | null) => n == null ? '—' : n.toFixed(1)
const errorText = (e: unknown) => e instanceof Error ? e.message : String(e)
function download(scene: Scene, flight: Flight, map = false) {
  const link = document.createElement('a')
  const content = map ? flightMap(scene, flight) : JSON.stringify({ coordinates: 'metres, X north, Y west, Z up', scene, flight }, null, 2)
  link.href = URL.createObjectURL(new Blob([content], { type: map ? 'image/svg+xml' : 'application/json' }))
  link.download = 'airsim-' + flight.id.slice(0, 8) + (map ? '.svg' : '.json')
  link.click()
  setTimeout(() => URL.revokeObjectURL(link.href), 5000)
}

export default function App() {
  const [scene, setScene] = useState<Scene | null>(null)
  const [online, setOnline] = useState(false)
  const [loading, setLoading] = useState(true)
  const [fields, setFields] = useState(initial)
  const [editing, setEditing] = useState<Endpoint | null>(null)
  const [plan, setPlan] = useState<Plan | null>(null)
  const [flight, setFlight] = useState<Flight | null>(null)
  const [previous, setPrevious] = useState<Flight | null>(null)
  const [busy, setBusy] = useState('')
  const [error, setError] = useState('')
  const [playing, setPlaying] = useState(false)
  const [frame, setFrame] = useState<number | null>(null)
  const [stopping, setStopping] = useState(false)
  const previousId = useRef('')
  const running = flight?.status === 'running'
  const locked = !!busy || running || loading
  const altitude = Number(fields.altitude)
  const point = (key: Endpoint): Point | null => fields[key].every(s => s !== '' && Number.isFinite(+s))
    ? [Number(fields[key][0]), Number(fields[key][1]), altitude] : null
  const points = { start: point('start'), pickup: point('pickup'), goal: point('goal') }
  const { start, pickup, goal } = points
  const hasPickup = fields.pickup.some(value => value !== '')
  const validAltitude = altitude >= 2 && altitude <= 100
  const valid = !!start && !!goal && (!hasPickup || !!pickup) && validAltitude
  const history = previous ? pastStops(previous) : flight?.prior_starts ?? []
  const from = letter(history.length), to = letter(history.length + (hasPickup ? 2 : 1))
  const labels = { start: from, pickup: hasPickup ? letter(history.length + 1) : '+', goal: to }
  const path = flight?.path.length ? flight.path : plan?.path ?? []
  const trace = (flight ?? previous)?.trajectory ?? []
  const last = trace.length - 1
  const index = frame ?? last
  const drone = trace[index] ?? (running ? undefined : scene?.current_position)
  const impact = flight?.collision_position
  const done = !!flight && !running
  const summary = impact ? 'Collision detected' : flight?.destination_reached ? 'Destination reached'
    : running ? flight.message : done ? (flight.status === 'stopped' ? 'Flight stopped' : 'Flight unsuccessful')
    : busy || (plan ? 'Route ready' : 'Awaiting route')

  async function loadScene() {
    setLoading(true)
    setError('')
    try {
      const data = await readScene()
      setScene(data)
      setOnline(true)
    } catch (e) {
      setOnline(false)
      setError(errorText(e))
    } finally { setLoading(false) }
  }

  useEffect(() => {
    let active = true
    let timer: number
    async function poll() {
      let delay = 1600
      try {
        const data = await readFlight()
        if (!active) return
        if (data.status === 'running') delay = 220
        const isNew = !!data.id && data.id !== previousId.current
        if (isNew && data.start && data.goal) {
          previousId.current = data.id
          setFields(flightFields(data))
          setPrevious(null)
          setFrame(null)
          setEditing(null)
          setPlaying(false)
          setPlan(null)
          setError('')
        }
        if (data.id) setFlight(current => isNew || data.status === 'running' || current?.status === 'running' ? data : current)
        if (data.status === 'running') setOnline(true)
      } catch {
        if (active) setOnline(false)
      }
      if (active) timer = window.setTimeout(poll, delay)
    }
    void poll()
    const check = window.setInterval(() => {
      void readStatus().then(s => { if (active) setOnline(s.connected) }).catch(() => { if (active) setOnline(false) })
    }, 6000)
    return () => { active = false; clearTimeout(timer); clearInterval(check) }
  }, [])

  const started = useRef(false)
  useEffect(() => {
    if (!started.current) { started.current = true; void loadScene() }
  }, [])

  const times = flight?.timestamps
  useEffect(() => {
    if (!playing || !times || frame === null) return
    const timer = window.setTimeout(() => {
      if (frame >= times.length - 2) { setFrame(null); setPlaying(false) }
      else setFrame(frame + 1)
    }, Math.max(10, 1000 * (times[frame + 1] - times[frame])))
    return () => clearTimeout(timer)
  }, [playing, frame, times])

  function edit(next: typeof fields, editor: Endpoint | null = null) {
    setFields(next)
    setPlan(null)
    setError('')
    setEditing(editor)
    setPlaying(false)
    setFrame(null)
    if (flight?.position) setScene(s => s && ({ ...s, current_position: flight.position! }))
    setFlight(null)
  }
  function continueFlight() {
    if (!flight?.goal) return
    setPrevious(flight)
    edit({ ...initial, start: fields.goal, altitude: fields.altitude })
  }
  function backToReview() {
    if (!previous) return
    edit(flightFields(previous))
    setFlight(previous)
    setPrevious(null)
  }
  async function planRoute() {
    if (!valid || !start || !goal) return
    setBusy('Planning route')
    setEditing(null)
    setError('')
    setPlan(null)
    try {
      const result = await preview(start, goal, pickup, previous?.id)
      if (!result.success) throw new Error(result.message)
      setPlan(result)
    } catch (e) { setError(errorText(e)) }
    finally { setBusy('') }
  }
  async function launch() {
    if (!valid || !start || !goal || !plan) return
    setBusy('Preparing flight')
    setError('')
    setStopping(false)
    setEditing(null)
    try {
      await fly(start, goal, pickup, previous?.id)
      const data = await readFlight()
      previousId.current = data.id
      setFields(flightFields(data))
      setPrevious(null)
      setFlight(data)
    } catch (e) { setError(errorText(e)) }
    finally { setBusy(''); setStopping(false) }
  }
  async function halt() {
    setStopping(true)
    try { await stop() } catch (e) { setError(errorText(e)); setStopping(false) }
  }

  return <main>
    <header>
      <div className="brand"><span className="logo"><Icon name="drone" size={26} /></span>
        <h1>AirSim</h1><span className="divider" /><span className="subtitle">Flight console</span>
      </div>
      <div className="connection">
        <span className={'badge ' + (online ? 'ok' : '')}><i />{loading ? 'Reading scene' : online ? 'Connected' : 'Offline'}</span>
        <button disabled={locked} title="Refresh scene" aria-label="Refresh scene" onClick={() => { setPrevious(null); edit(fields); void loadScene() }}><Icon name="refresh" /></button>
      </div>
    </header>
    <div className="workspace">
      <aside className="panel">
        <div className="title"><h2><Icon name="route" size={19} /> Mission setup</h2>
          <button disabled={locked || !!previous} title="Swap source and destination" aria-label="Swap source and destination" onClick={() => edit({ ...fields, start: fields.goal, goal: fields.start })}><Icon name="swap" /></button>
        </div>
        <div className="controls">
          <div className="stops">
            {endpoints.map(key => {
              const fixed = locked || (!!previous && key === 'start')
              const value = points[key]
              const title = roles[key]
              return <div key={key} className="point">
                <div className="row">
                  <b className={'marker ' + key}>{labels[key]}</b>
                  <div className="point-info">
                    <h3>{title}{key === 'pickup' && flight?.pickup_reached && <small>Reached</small>}</h3>
                    <small>{value ? 'X ' + value[0] + '   Y ' + value[1] : key === 'pickup' && !hasPickup ? 'Optional' : 'Select on map'}</small>
                  </div>
                  {!fixed && <div className="point-actions">
                    <button aria-label={'Edit ' + title} title={'Edit ' + title + ' coordinates'} aria-expanded={editing === key}
                      onClick={() => setEditing(editing === key ? null : key)}><Icon name={editing === key ? 'check' : 'edit'} size={15} /></button>
                    {fields[key].some(Boolean) && <button aria-label={'Remove ' + title} title={'Remove ' + title}
                      onClick={() => edit({ ...fields, [key]: ['', ''] })}><Icon name="close" size={16} /></button>}
                  </div>}
                </div>
                {editing === key && !fixed && <div className="pair">{['X', 'Y'].map((axis, i) =>
                  <label key={axis}>{axis}<input type="number" step="any" aria-label={title + ' ' + axis} value={fields[key][i]}
                    onChange={e => edit({ ...fields, [key]: fields[key].map((n, j) => i === j ? e.target.value : n) }, key)} /></label>
                )}</div>}
              </div>
            })}
          </div>
          <div className="height">
            <div className="row"><h3><Icon name="altitude" />Flight altitude</h3>
              <label><input type="number" aria-label="Flight altitude" step="0.5" min={2} max={100} value={fields.altitude} disabled={locked || !!previous}
                onChange={e => edit({ ...fields, altitude: e.target.value })} />m</label></div>
            <input type="range" aria-label="Altitude slider" min={2} max={100} step={0.5} value={altitude} disabled={locked || !!previous} onChange={e => edit({ ...fields, altitude: e.target.value })} />
          </div>
          <p className="helper">{previous ? 'Continue at ' + from + ' from the hovering drone.' : flight && drone ? 'Drone XYZ · ' + drone.map(fmt).join(', ') + ' m' : 'Click the map and choose a role for each point.'}<br/>X north · Y west · Z up, in metres.</p>
          {(!validAltitude || error) && <p className="error" role="alert">{error || 'Choose an altitude from 2 to 100 m.'}</p>}
          {plan && !flight && <p className="preview">{fmt(plan.path_length_m)} m planned · {plan.path.length} waypoints</p>}
          <div className="actions">
            {done && flight.destination_reached && <button className="primary" disabled={locked || !online || !scene} onClick={continueFlight}><Icon name="route" />Continue from {to}</button>}
            {previous && <button className="back" disabled={locked} onClick={backToReview}>Back to flight review</button>}
            {done && <button className="secondary" disabled={locked} onClick={() => edit({ ...initial, altitude: fields.altitude })}><Icon name="plus" />New mission</button>}
            {!done && !running && <button className="secondary" disabled={locked || !valid || !scene || !online} onClick={planRoute}><Icon name="route" />{busy === 'Planning route' ? 'Planning…' : 'Plan route'}</button>}
            {running ? <button className="danger" disabled={stopping} onClick={halt}><Icon name="stop" />{stopping ? 'Stopping…' : 'Stop flight'}</button>
            : done ? <div className="exports">
              <button className="secondary" disabled={!scene} onClick={() => scene && flight && download(scene, flight, true)}><Icon name="download" />Save map</button>
              <button className="secondary" title="Export flight data as JSON" disabled={!scene} onClick={() => scene && flight && download(scene, flight)}>Data · JSON</button>
            </div>
            : <button className="primary" disabled={locked || !plan || !online} onClick={launch}><Icon name="launch" />{busy === 'Preparing flight' ? 'Launching…' : previous ? 'Fly ' + from + (pickup ? ' via ' + labels.pickup : '') + ' to ' + to : 'Start flight'}</button>}
          </div>
        </div>
      </aside>
      <section className="panel chart">
        <div className="title"><h2><Icon name="layers" size={19} />Scene map</h2>
          <span className="meta">{scene ? scene.obstacles.length + ' actors · ' + (running ? 'Live' : done ? 'Flight review' : 'Top view') : 'AirSim'}</span>
        </div>
        {scene ? <MissionMap key={running ? 'live' : 'map'} scene={scene} prior={history} points={points} labels={labels}
          altitude={altitude} plan={path} track={trace.slice(0, index + 1)} drone={drone}
          locked={locked} continuing={!!previous} collision={impact} live={running}
          onPick={(key, p) => { if (!locked) edit({ ...fields, [key]: xy(p) }) }} />
        : <div className="empty">{loading ? 'Mapping the AirSim scene…' : 'Open AirSim and refresh the scene.'}</div>}
        <div className="legend">
          <span><i className="block" />Obstacle</span><span><i className="dashed" />Planned</span><span><i className="solid" />Flown</span>
          <span><i className="dot" />Drone</span>{impact && <span className="alert">✕ Collision</span>}
        </div>
      </section>
      <section className="panel telemetry">
        <div className="result">
          <h2 aria-live="polite" className={impact || flight?.status === 'error' ? 'alert' : ''}>
            <Icon name={flight?.destination_reached ? 'check' : 'pulse'} size={20} />{summary}
          </h2>
          <small>{impact ? (flight?.collision_object || 'Impact') + ' · ' + impact.map(fmt).join(', ') :
            running && flight.distance_to_goal_m != null ? fmt(flight.distance_to_goal_m) + ' m remaining' :
            done ? (flight?.destination_reached ? trace.length + ' position samples' : flight?.message) :
            plan ? 'Ready for AirSim' : !start ? 'Select a source on the map' : !goal ? 'Select a destination on the map' : !valid ? 'Check the route points' : 'Plan a route to begin'}</small>
        </div>
        <div className="metrics">
          {[
            ['Flight time', fmt(times?.[last]), 's'],
            ['Distance flown', fmt(flight?.distance_m), 'm'],
            ['Est. clearance', fmt(flight?.min_clearance_m), 'm'],
            ['Collisions', impact ? '1' : trace.length ? '0' : '—', ''],
          ].map(([label, value, unit]) => <div key={label}><small>{label}</small><strong>{value} <em>{unit}</em></strong></div>)}
        </div>
        {done && times && last > 0 && <div className="playback">
          <button onClick={() => { setPlaying(!playing); if (index === last) setFrame(0) }}>
            <Icon name={playing ? 'pause' : 'play'} size={15} />{playing ? 'Pause' : frame === null ? 'Replay' : 'Resume'}</button>
          <input aria-label="Flight playback" type="range" min={0} max={last} value={index} onChange={e => { setPlaying(false); setFrame(+e.target.value) }} />
          <span>{fmt(times[index])} / {fmt(times[last])} s</span>
        </div>}
      </section>
    </div>
  </main>
}
