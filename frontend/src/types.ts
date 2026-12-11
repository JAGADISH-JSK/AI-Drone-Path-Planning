export type Point3D = [number, number, number]

export interface Obstacle {
  id: string
  center: Point3D
  size: Point3D
  shape: 'box' | 'cylinder' | 'sphere'
  is_dynamic: boolean
  initially_known: boolean
  color: string
}

export interface Scenario {
  name: string
  description: string
  bounds_min: Point3D
  bounds_max: Point3D
  resolution: number
  start: Point3D
  goal: Point3D
  obstacles: Obstacle[]
}

export interface AirSimStatus {
  connected: boolean
  message: string
}

export interface AirSimScene extends Scenario {
  current_position: Point3D
}

export interface AirSimLiveState {
  status: 'idle' | 'running' | 'complete' | 'error'
  position: Point3D | null
  message: string
  route_planned: boolean
  objects_detected: number
  destination_reached: boolean
  distance_to_goal_m: number | null
}

export interface PlanResult {
  success: boolean
  path: Point3D[]
  raw_path: Point3D[]
  nodes_expanded: number
  planning_time_ms: number
  path_length_m: number
  message: string
}

export interface MissionStep {
  timestamp: number
  position: Point3D
  active_path: Point3D[]
  obstacle_positions: Record<string, Point3D>
  replanned_this_step: boolean
}

export interface MissionResult {
  success: boolean
  reached_goal: boolean
  collision_count: number
  total_path_length_m: number
  straight_line_distance_m: number
  navigation_time_s: number
  initial_plan_time_ms: number
  mean_replan_time_ms: number
  max_replan_time_ms: number
  min_clearance_m: number
  termination_reason: string
  initial_path: Point3D[]
  trajectory: Point3D[]
  steps: MissionStep[]
}
