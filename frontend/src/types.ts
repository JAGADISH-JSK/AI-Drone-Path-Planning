export type Point = [number, number, number]
export const roles = { start: 'Source', pickup: 'Pickup', goal: 'Destination' } as const
export type Endpoint = keyof typeof roles
export const endpoints = Object.keys(roles) as Endpoint[]
export const letter = (i: number) => i < 26 ? String.fromCharCode(65 + i) : String(i + 1)

export interface Obstacle {
  id: string
  center: Point
  size: Point
  shape: 'box' | 'cylinder' | 'sphere'
}

export interface Scene {
  bounds_min: Point
  bounds_max: Point
  obstacles: Obstacle[]
  current_position: Point
}

export interface Flight {
  id: string
  status: 'idle' | 'running' | 'complete' | 'stopped' | 'error'
  start: Point | null
  pickup: Point | null
  pickup_reached: boolean
  goal: Point | null
  position: Point | null
  message: string
  destination_reached: boolean
  distance_to_goal_m: number | null
  path: Point[]
  prior_starts: Point[]
  leg_indices: number[]
  trajectory: Point[]
  timestamps: number[]
  distance_m: number
  min_clearance_m: number | null
  collision_position: Point | null
  collision_object: string
}

export interface Plan {
  success: boolean
  path: Point[]
  path_length_m: number
  message: string
}
