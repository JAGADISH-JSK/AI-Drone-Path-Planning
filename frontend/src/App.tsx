import { useEffect, useMemo, useState, type Dispatch, type SetStateAction } from 'react'
import { getAirSimLiveState, getAirSimScene, getAirSimStatus, getScenarios, planMission, runMission } from './api'
import { MissionMap } from './components/MissionMap'
import type { AirSimLiveState, AirSimScene, MissionResult, PlanResult, Point3D, Scenario } from './types'

function NumberField({
  label,
  value,
  onChange,
  disabled = false,
}: {
  label: string
  value: number
  onChange: (value: number) => void
  disabled?: boolean
}) {
  return (
    <label className="field-label">
      {label}
      <input
        type="number"
        step="0.5"
        value={value}
        onChange={(event) => onChange(Number(event.target.value))}
        disabled={disabled}
        className="field-input disabled:cursor-not-allowed disabled:opacity-60"
      />
    </label>
  )
}

function Metric({ label, value, tone = 'slate' }: { label: string; value: string; tone?: 'slate' | 'green' | 'amber' }) {
  return (
    <div className="rounded-xl border border-slate-800 bg-slate-900/70 px-4 py-3">
      <p className="text-xs uppercase tracking-[0.18em] text-slate-500">{label}</p>
      <p className={`mt-1 text-lg font-semibold ${tone === 'green' ? 'text-green-400' : tone === 'amber' ? 'text-amber-300' : 'text-slate-100'}`}>
        {value}
      </p>
    </div>
  )
}

function App() {
  const [scenarios, setScenarios] = useState<Scenario[]>([])
  const [airSimScene, setAirSimScene] = useState<AirSimScene | null>(null)
  const [backend, setBackend] = useState<'virtual' | 'airsim'>('virtual')
  const [scenarioName, setScenarioName] = useState('')
  const [start, setStart] = useState<Point3D>([0, 0, 0])
  const [goal, setGoal] = useState<Point3D>([0, 0, 0])
  const [dynamicReplanning, setDynamicReplanning] = useState(true)
  const [flightAltitude, setFlightAltitude] = useState(2)
  const [plan, setPlan] = useState<PlanResult | null>(null)
  const [mission, setMission] = useState<MissionResult | null>(null)
  const [stepIndex, setStepIndex] = useState(0)
  const [playing, setPlaying] = useState(false)
  const [liveMissionActive, setLiveMissionActive] = useState(false)
  const [liveDronePosition, setLiveDronePosition] = useState<Point3D | null>(null)
  const [liveMissionMessage, setLiveMissionMessage] = useState('')
  const [liveMissionState, setLiveMissionState] = useState<AirSimLiveState | null>(null)
  const [loading, setLoading] = useState<'plan' | 'mission' | null>(null)
  const [error, setError] = useState('')

  useEffect(() => {
    getScenarios()
      .then((items) => {
        setScenarios(items)
        const first = items[0]
        if (first) {
          setScenarioName(first.name)
          setStart(first.start)
          setGoal(first.goal)
        }
      })
      .catch((reason: unknown) => {
        setError(reason instanceof Error ? reason.message : 'Unable to load scenarios')
      })
  }, [])

  useEffect(() => {
    if (!playing || !mission) return
    const timer = window.setInterval(() => {
      setStepIndex((current) => {
        if (current >= mission.steps.length - 1) {
          setPlaying(false)
          return current
        }
        return current + 1
      })
    }, 160)
    return () => window.clearInterval(timer)
  }, [mission, playing])

  useEffect(() => {
    if (!liveMissionActive) return
    const timer = window.setInterval(() => {
      void getAirSimLiveState()
        .then((state) => {
          if (state.position) setLiveDronePosition(state.position)
          setLiveMissionMessage(state.message)
          setLiveMissionState(state)
          if (state.status === 'complete' || state.status === 'error') {
            setLiveMissionActive(false)
          }
        })
        .catch(() => {
          setLiveMissionActive(false)
        })
    }, 250)
    return () => window.clearInterval(timer)
  }, [liveMissionActive])

  const scenario = useMemo(
    () => backend === 'airsim'
      ? airSimScene
      : scenarios.find((item) => item.name === scenarioName),
    [airSimScene, backend, scenarioName, scenarios],
  )

  const loadAirSimScene = async () => {
    setLoading('plan')
    setError('')
    try {
      const status = await getAirSimStatus()
      if (!status.connected) {
        throw new Error(status.message)
      }
      const scene = await getAirSimScene()
      setAirSimScene(scene)
      setStart(scene.start)
      setGoal([
        Math.min(scene.bounds_max[0] - 2, scene.current_position[0] + 10),
        Math.min(scene.bounds_max[1] - 2, scene.current_position[1] + 10),
        scene.start[2],
      ])
      setFlightAltitude(2)
      setPlan(null)
      setMission(null)
    } catch (reason) {
      setError(reason instanceof Error ? reason.message : 'Unable to load the AirSim scene')
    } finally {
      setLoading(null)
    }
  }

  const selectBackend = (nextBackend: 'virtual' | 'airsim') => {
    setBackend(nextBackend)
    if (nextBackend === 'airsim') {
      setDynamicReplanning(false)
    }
    setPlan(null)
    setMission(null)
    setError('')
    if (nextBackend === 'airsim') {
      void loadAirSimScene()
      return
    }
    const selected = scenarios.find((item) => item.name === scenarioName)
    if (selected) {
      setStart(selected.start)
      setGoal(selected.goal)
    }
  }

  const selectScenario = (name: string) => {
    const selected = scenarios.find((item) => item.name === name)
    if (!selected) return
    setScenarioName(name)
    setStart(selected.start)
    setGoal(selected.goal)
    setPlan(null)
    setMission(null)
    setStepIndex(0)
    setError('')
  }

  const updatePoint = (
    setter: Dispatch<SetStateAction<Point3D>>,
    index: number,
    value: number,
  ) => {
    setter((current) => {
      const next = [...current] as Point3D
      next[index] = value
      return next
    })
  }

  const requestPayload = {
    scenario_name: scenarioName,
    start,
    goal,
    dynamic_replanning: dynamicReplanning,
    backend,
    flight_altitude_m: flightAltitude,
  }

  const handlePlan = async () => {
    setLoading('plan')
    setError('')
    try {
      const result = await planMission(requestPayload)
      setPlan(result)
      setMission(null)
      setStepIndex(0)
      if (!result.success) setError(result.message)
    } catch (reason) {
      setError(reason instanceof Error ? reason.message : 'Planning failed')
    } finally {
      setLoading(null)
    }
  }

  const handleMission = async () => {
    setLoading('mission')
    setError('')
    const isAirSimMission = backend === 'airsim'
    if (isAirSimMission) {
      setLiveDronePosition(start)
      setLiveMissionMessage('Repositioning to pickup...')
      setLiveMissionState(null)
      setLiveMissionActive(true)
    }
    try {
      const result = await runMission(requestPayload)
      setMission(result)
      setPlan({
        success: result.success,
        path: result.initial_path,
        raw_path: result.initial_path,
        nodes_expanded: 0,
        planning_time_ms: result.initial_plan_time_ms,
        path_length_m: result.total_path_length_m,
        message: result.termination_reason,
      })
      setStepIndex(0)
      setPlaying(!isAirSimMission)
      if (!result.success) setError(result.termination_reason)
    } catch (reason) {
      setError(reason instanceof Error ? reason.message : 'Mission failed')
    } finally {
      setLiveMissionActive(false)
      setLoading(null)
    }
  }

  const currentStep = mission?.steps[stepIndex]
  const visibleRoute = currentStep?.active_path?.length
    ? currentStep.active_path
    : plan?.path ?? mission?.initial_path ?? []
  const visibleTrajectory = mission?.trajectory.slice(0, stepIndex + 1) ?? []

  if (!scenario) {
    return <main className="grid min-h-screen place-items-center bg-slate-950 text-slate-300">Loading mission workspace…</main>
  }

  return (
    <main className="min-h-screen bg-slate-950 text-slate-100">
      <header className="border-b border-slate-800 bg-slate-950/95">
        <div className="mx-auto flex max-w-[1600px] items-center justify-between px-5 py-4 lg:px-8">
          <div>
            <p className="text-xs font-semibold uppercase tracking-[0.24em] text-green-400">Autonomous navigation</p>
            <h1 className="mt-1 text-xl font-semibold tracking-tight text-white">Drone path planning workspace</h1>
          </div>
          <div className="rounded-full border border-green-500/30 bg-green-500/10 px-3 py-1 text-xs text-green-300">FastAPI + React</div>
        </div>
      </header>

      <div className="mx-auto grid max-w-[1600px] gap-5 px-5 py-6 lg:grid-cols-[320px_minmax(0,1fr)] lg:px-8">
        <aside className="space-y-5">
          <section className="panel">
            <div className="panel-heading">
              <p className="panel-eyebrow">Mission setup</p>
              <h2>Flight parameters</h2>
            </div>

            <label className="field-label">
              Backend
              <select
                value={backend}
                onChange={(event) => selectBackend(event.target.value as 'virtual' | 'airsim')}
                className="field-input"
              >
                <option value="virtual">Virtual 3D</option>
                <option value="airsim">Microsoft AirSim</option>
              </select>
            </label>

            <label className="field-label mt-4">
              Scenario
              <select
                value={backend === 'airsim' ? 'AirSim Live Scene' : scenarioName}
                onChange={(event) => selectScenario(event.target.value)}
                disabled={backend === 'airsim'}
                className="field-input disabled:cursor-not-allowed disabled:opacity-60"
              >
                {backend === 'airsim' && <option value="AirSim Live Scene">AirSim Live Scene</option>}
                {scenarios.map((item) => (
                  <option key={item.name} value={item.name}>{item.name}</option>
                ))}
              </select>
            </label>

            <p className="mt-4 text-sm leading-6 text-slate-400">{scenario.description}</p>
            {backend === 'airsim' && (
              <p className="mt-3 rounded-xl border border-amber-500/30 bg-amber-500/10 px-3 py-3 text-xs leading-5 text-amber-200">
                The map uses live supported Blocks actors and the current drone position from AirSim. Unsupported scene objects are not included.
              </p>
            )}

            <div className="mt-5">
              <p className="mb-2 text-xs font-semibold uppercase tracking-[0.18em] text-slate-500">Pickup / start</p>
              <div className="grid grid-cols-3 gap-2">
                {(['X', 'Y', 'Z'] as const).map((axis, index) => (
                  <NumberField
                    key={axis}
                    label={axis}
                    value={start[index]}
                    onChange={(value) => updatePoint(setStart, index, value)}
                    disabled={backend === 'airsim' && axis === 'Z'}
                  />
                ))}
              </div>
            </div>

            <div className="mt-4">
              <p className="mb-2 text-xs font-semibold uppercase tracking-[0.18em] text-slate-500">Destination</p>
              <div className="grid grid-cols-3 gap-2">
                {(['X', 'Y', 'Z'] as const).map((axis, index) => (
                  <NumberField
                    key={axis}
                    label={axis}
                    value={goal[index]}
                    onChange={(value) => updatePoint(setGoal, index, value)}
                    disabled={backend === 'airsim' && axis === 'Z'}
                  />
                ))}
              </div>
            </div>

            {backend === 'airsim' && (
              <label className="field-label mt-4">
                Flight altitude (m)
                <input
                  type="number"
                  min={2}
                  max={100}
                  step={0.5}
                  value={flightAltitude}
                  onChange={(event) => setFlightAltitude(Number(event.target.value))}
                  className="field-input"
                />
              </label>
            )}

            <label className={`mt-5 flex items-center justify-between rounded-xl border border-slate-800 bg-slate-950/60 px-3 py-3 text-sm text-slate-300 ${backend === 'airsim' ? 'opacity-60' : ''}`}>
              Dynamic replanning
              <input
                type="checkbox"
                checked={dynamicReplanning}
                onChange={(event) => setDynamicReplanning(event.target.checked)}
                disabled={backend === 'airsim'}
                className="h-4 w-4 accent-green-500"
              />
            </label>
            {backend === 'airsim' && (
              <p className="mt-2 text-xs leading-5 text-slate-500">
                AirSim missions use static A* planning from the live scene. The drone follows the planned route and avoids mapped obstacles.
              </p>
            )}

            <div className="mt-5 grid gap-2">
              <button type="button" onClick={handlePlan} disabled={loading !== null} className="primary-button">
                {loading === 'plan' ? 'Planning route…' : 'Plan route'}
              </button>
              <button type="button" onClick={handleMission} disabled={loading !== null} className="secondary-button">
                {loading === 'mission' ? 'Running mission…' : 'Run mission'}
              </button>
            </div>

            {error && <div role="alert" className="mt-4 rounded-xl border border-red-500/30 bg-red-500/10 px-3 py-3 text-sm text-red-200">{error}</div>}
          </section>

          <section className="panel">
            <div className="panel-heading">
              <p className="panel-eyebrow">Planning result</p>
              <h2>{plan?.success ? 'Route available' : 'Waiting for route'}</h2>
            </div>
            {plan ? (
              <div className="space-y-3 text-sm">
                <div className="flex justify-between text-slate-400"><span>Route length</span><strong className="text-slate-100">{plan.path_length_m.toFixed(1)} m</strong></div>
                <div className="flex justify-between text-slate-400"><span>Planning time</span><strong className="text-slate-100">{plan.planning_time_ms.toFixed(1)} ms</strong></div>
                <div className="flex justify-between text-slate-400"><span>Waypoints</span><strong className="text-slate-100">{plan.path.length}</strong></div>
              </div>
            ) : (
              <p className="text-sm text-slate-500">Choose your coordinates and plan a route to inspect the map.</p>
            )}
          </section>
        </aside>

        <section className="min-w-0 space-y-5">
          <div className="flex flex-wrap items-end justify-between gap-3">
            <div>
              <p className="text-xs font-semibold uppercase tracking-[0.22em] text-slate-500">Live mission map</p>
              <h2 className="mt-1 text-2xl font-semibold text-white">{scenario.name}</h2>
            </div>
            <div className="text-right text-xs text-slate-500">
              <p>Bounds: {scenario.bounds_min.slice(0, 2).join(', ')} → {scenario.bounds_max.slice(0, 2).join(', ')}</p>
              <p>Altitude: {scenario.bounds_min[2]}–{scenario.bounds_max[2]} m</p>
            </div>
          </div>

          <MissionMap
            scenario={scenario}
            start={start}
            goal={goal}
            route={visibleRoute}
            trajectory={visibleTrajectory}
            dronePosition={liveDronePosition ?? currentStep?.position}
            obstaclePositions={currentStep?.obstacle_positions}
            liveMessage={liveMissionMessage}
          />

          {mission && (
            <section className="panel">
              <div className="flex flex-wrap items-center justify-between gap-4">
                <div>
                  <p className="panel-eyebrow">Mission telemetry</p>
                  <h2>{mission.success ? 'Destination reached' : 'Mission stopped safely'}</h2>
                </div>
                <button
                  type="button"
                  onClick={() => {
                    if (stepIndex >= mission.steps.length - 1) setStepIndex(0)
                    setPlaying((current) => !current)
                  }}
                  className="secondary-button w-auto"
                >
                  {playing ? 'Pause' : 'Play flight'}
                </button>
              </div>

              <div className="mt-5 grid grid-cols-2 gap-3 md:grid-cols-4">
                <Metric label="Flight time" value={`${mission.navigation_time_s.toFixed(1)} s`} />
                <Metric label="Path length" value={`${mission.total_path_length_m.toFixed(1)} m`} />
                <Metric label="Collisions" value={`${mission.collision_count}`} tone={mission.collision_count ? 'amber' : 'green'} />
                <Metric label="Min clearance" value={`${mission.min_clearance_m.toFixed(1)} m`} tone="green" />
              </div>

              <div className="mt-5">
                <input
                  type="range"
                  min={0}
                  max={Math.max(0, mission.steps.length - 1)}
                  value={stepIndex}
                  onChange={(event) => {
                    setPlaying(false)
                    setStepIndex(Number(event.target.value))
                  }}
                  className="w-full accent-green-500"
                  aria-label="Mission playback position"
                />
                <div className="mt-2 flex justify-between text-xs text-slate-500">
                  <span>Start</span>
                  <span>{currentStep?.timestamp.toFixed(1) ?? '0.0'} s · {currentStep?.replanned_this_step ? 'Route replanned' : 'Tracking route'}</span>
                  <span>Destination</span>
                </div>
              </div>
            </section>
          )}

          {backend === 'airsim' && (liveMissionActive || mission) && (
            <section className="panel">
              <div className="flex flex-wrap items-center justify-between gap-3">
                <div>
                  <p className="panel-eyebrow">Live mission output</p>
                  <h2>
                    {liveMissionState?.destination_reached || mission?.reached_goal
                      ? 'Destination reached'
                      : liveMissionActive
                        ? liveMissionMessage
                        : 'Mission complete'}
                  </h2>
                </div>
                <span className={`rounded-full border px-3 py-1 text-xs ${
                  liveMissionState?.destination_reached || mission?.reached_goal
                    ? 'border-green-500/30 bg-green-500/10 text-green-300'
                    : 'border-sky-500/30 bg-sky-500/10 text-sky-300'
                }`}>
                  {liveMissionState?.destination_reached || mission?.reached_goal ? 'Reached' : 'In progress'}
                </span>
              </div>
              <div className="mt-5 grid grid-cols-2 gap-3 md:grid-cols-4">
                <Metric
                  label="Route"
                  value={liveMissionState?.route_planned || plan?.success ? 'Planned' : 'Waiting'}
                  tone="green"
                />
                <Metric
                  label="Objects"
                  value={`${liveMissionState?.objects_detected ?? scenario.obstacles.length} mapped`}
                  tone="amber"
                />
                <Metric
                  label="Distance to goal"
                  value={
                    liveMissionState?.distance_to_goal_m !== null &&
                    liveMissionState?.distance_to_goal_m !== undefined
                      ? `${liveMissionState.distance_to_goal_m.toFixed(1)} m`
                      : 'Calculating'
                  }
                />
                <Metric
                  label="Destination"
                  value={liveMissionState?.destination_reached || mission?.reached_goal ? 'Reached' : 'Not reached'}
                  tone={liveMissionState?.destination_reached || mission?.reached_goal ? 'green' : 'slate'}
                />
              </div>
            </section>
          )}
        </section>
      </div>
    </main>
  )
}

export default App
