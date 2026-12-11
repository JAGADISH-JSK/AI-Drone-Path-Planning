import type { AirSimLiveState, AirSimScene, AirSimStatus, MissionResult, PlanResult, Scenario } from './types'

async function request<T>(path: string, options?: RequestInit): Promise<T> {
  const response = await fetch(`/api${path}`, {
    ...options,
    headers: {
      'Content-Type': 'application/json',
      ...options?.headers,
    },
  })

  if (!response.ok) {
    const body = await response.json().catch(() => null)
    throw new Error(body?.detail ?? `Request failed with status ${response.status}`)
  }

  return response.json() as Promise<T>
}

export function getScenarios() {
  return request<Scenario[]>('/scenarios')
}

export function getAirSimStatus() {
  return request<AirSimStatus>('/airsim/status')
}

export function getAirSimScene() {
  return request<AirSimScene>('/airsim/scene')
}

export function getAirSimLiveState() {
  return request<AirSimLiveState>('/airsim/live-state')
}

export function planMission(payload: {
  scenario_name: string
  start: [number, number, number]
  goal: [number, number, number]
  dynamic_replanning: boolean
  backend: 'virtual' | 'airsim'
  flight_altitude_m: number
}) {
  return request<PlanResult>('/plan', {
    method: 'POST',
    body: JSON.stringify(payload),
  })
}

export function runMission(payload: {
  scenario_name: string
  start: [number, number, number]
  goal: [number, number, number]
  dynamic_replanning: boolean
  backend: 'virtual' | 'airsim'
  flight_altitude_m: number
}) {
  return request<MissionResult>('/missions', {
    method: 'POST',
    body: JSON.stringify(payload),
  })
}
