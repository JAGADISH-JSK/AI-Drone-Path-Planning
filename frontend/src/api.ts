import type { Flight, Plan, Point, Scene } from './types'

async function request<T>(path: string, body?: object): Promise<T> {
  const response = await fetch('/api/' + path, body ? {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify(body),
  } : { cache: 'no-store' })
  if (!response.ok) {
    const error = await response.json().catch(() => null)
    throw new Error(typeof error?.detail === 'string' ? error.detail : 'Request failed (' + response.status + ')')
  }
  return response.json()
}

const mission = (start: Point, goal: Point, pickup: Point | null, continue_from?: string) => ({
  scenario_name: 'AirSim Live Scene', backend: 'airsim', dynamic_replanning: false,
  start, goal, pickup, continue_from, flight_altitude_m: start[2],
})

export const readScene = () => request<Scene>('airsim/scene')
export const readFlight = () => request<Flight>('airsim/live-state')
export const readStatus = () => request<{connected: boolean}>('airsim/status')
export const preview = (...args: Parameters<typeof mission>) => request<Plan>('plan', mission(...args))
export const fly = (...args: Parameters<typeof mission>) => request<{success: boolean}>('missions', mission(...args))
export const stop = () => request('airsim/stop', {})
