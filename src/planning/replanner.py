"""Closed-loop navigation pipeline: Mapping -> A* Planning -> Collision Checking -> Dynamic Replanning."""

from __future__ import annotations

from dataclasses import dataclass, field, replace
import math
import numpy as np

from src.environment.models import (
    MissionStep,
    Obstacle3D,
    ObstacleShape,
    ReplanEvent,
    WorldSpec,
)
from src.environment.voxel_grid import VoxelGrid3D
from src.perception.opencv_mapper import OpenCVObstacleMapper
from src.planning.astar_3d import AStar3DPlanner, PlanResult, compute_path_length
from src.planning.collision import TrajectoryCollisionChecker
from src.simulation.backend import SimulationBackend
from src.simulation.virtual_backend import VirtualDroneBackend


def flight_grid(world: WorldSpec, altitude: float) -> VoxelGrid3D:
    """Shared fixed-height preview and execution grid. Never snap user endpoints."""
    res = world.resolution
    grid = VoxelGrid3D(
        (*world.bounds_min[:2], altitude - res / 2),
        (*world.bounds_max[:2], altitude + res / 2),
        resolution=res,
        inflation_radius_m=world.drone_radius + 1.5,
    )
    # Include surfaces just above/below the flight plane and small objects
    # between voxel centres. Use a conservative footprint for round actors.
    footprints = []
    for obstacle in world.obstacles:
        cx, cy, cz = obstacle.center
        hx, hy, hz = obstacle.half_extents()
        if obstacle.shape == ObstacleShape.SPHERE:
            hx = hy = hz = max(hx, hy, hz)
        if abs(altitude - cz) > hz + world.drone_radius + 0.6:
            continue
        footprints.append(replace(
            obstacle, center=(cx, cy, altitude), shape=ObstacleShape.BOX,
            size=(2 * hx + res, 2 * hy + res, res),
        ))
    grid.stamp_obstacles(footprints, include_unknown=True)
    for name, point in (("Source", world.start), ("Destination", world.goal)):
        if not all(lo <= p < hi for p, lo, hi in zip(point[:2], world.bounds_min, world.bounds_max)):
            raise ValueError(f"{name} is outside the scene bounds.")
        if grid.is_occupied_world(point):
            raise ValueError(f"{name} is blocked or too close to an obstacle or map edge.")
    x, y, z = world.start
    for offset in (1.5, 1.0, 0.5):
        if any(o.distance_to_point((x, y, z - offset), 0) < world.drone_radius + 0.5
               for o in world.obstacles):
            raise ValueError("Start is too close to an obstacle for vertical takeoff.")
    return grid


def plan_legs(planner: AStar3DPlanner, grid: VoxelGrid3D, world: WorldSpec,
              stops: list[tuple[float, float, float]], spacing: float,
              fixed_height: bool) -> list[PlanResult]:
    """Preview and flight must use the same stops, with no snapping at a pickup."""
    points = [world.start, *stops]
    if fixed_height:
        for point in stops[:-1]:
            if not all(lo <= p < hi for p, lo, hi in zip(point[:2], world.bounds_min, world.bounds_max)):
                raise ValueError("Pickup is outside the scene bounds.")
            if grid.is_occupied_world(point):
                raise ValueError("Pickup is blocked or too close to an obstacle or map edge.")
        if any(math.dist(a, b) < 1.5 for a, b in zip(points, points[1:])):
            raise ValueError("Choose consecutive stops at least 1.5 m apart.")
    legs = []
    for start, end in zip(points, points[1:]):
        result = planner.plan(start, end, grid, subdivide_max_step_m=spacing)
        legs.append(result)
        if not result.success:
            break
    return legs


@dataclass
class MissionResult:
    scenario_name: str
    mode_label: str  # e.g. "Dynamic A* + OpenCV" or "Static A* (No Replan)"
    success: bool
    reached_goal: bool
    collision_count: int
    total_path_length_m: float
    straight_line_distance_m: float
    navigation_time_s: float
    initial_plan_time_ms: float
    replan_events: list[ReplanEvent] = field(default_factory=list)
    mean_replan_time_ms: float = 0.0
    max_replan_time_ms: float = 0.0
    min_clearance_m: float = float("inf")
    trajectory: list[tuple[float, float, float]] = field(default_factory=list)
    initial_path: list[tuple[float, float, float]] = field(default_factory=list)
    steps: list[MissionStep] = field(default_factory=list)
    route_waypoints: list[tuple[float, float, float]] = field(default_factory=list)
    termination_reason: str = ""


class NavigationPipeline:
    """Orchestrates the 5-stage methodology loop from the project poster."""

    def __init__(
        self,
        world: WorldSpec,
        backend: SimulationBackend | None = None,
        enable_dynamic_replanning: bool = True,
        dt: float = 0.25,
        goal_tolerance_m: float = 1.2,
        waypoint_tolerance_m: float = 0.75,
        safety_margin_m: float = 1.0,
        capture_visuals: bool = True,
        include_unknown_static_obstacles: bool = False,
        waypoint_spacing_m: float = 1.5,
        fixed_altitude_m: float | None = None,
    ) -> None:
        if not math.isfinite(waypoint_spacing_m) or waypoint_spacing_m <= 0.0:
            raise ValueError("waypoint_spacing_m must be a finite positive distance")
        self.world = world
        self.backend: SimulationBackend = backend or VirtualDroneBackend(world)
        self.enable_dynamic_replanning = enable_dynamic_replanning
        self.dt = dt
        self.goal_tolerance_m = goal_tolerance_m
        self.waypoint_tolerance_m = waypoint_tolerance_m
        self.waypoint_spacing_m = waypoint_spacing_m
        self.capture_visuals = capture_visuals
        self.fixed_height = fixed_altitude_m is not None

        inflation_radius = world.drone_radius + safety_margin_m
        if fixed_altitude_m is not None:
            if not math.isfinite(fixed_altitude_m):
                raise ValueError("fixed_altitude_m must be finite")
            self.voxel_grid = flight_grid(world, fixed_altitude_m)
        else:
            self.voxel_grid = VoxelGrid3D(
                bounds_min=world.bounds_min,
                bounds_max=world.bounds_max,
                resolution=world.resolution,
                inflation_radius_m=inflation_radius,
            )
            mapped_obstacles = [
                obs for obs in world.obstacles
                if obs.initially_known or (include_unknown_static_obstacles and not obs.is_dynamic)
            ]
            self.voxel_grid.stamp_obstacles(
                mapped_obstacles, t=0.0, include_unknown=True, value=1
            )

        self.mapper = OpenCVObstacleMapper(
            ground_clearance_m=max(0.45, world.resolution * 0.5),
            critical_dist_m=4.5,
            warning_dist_m=9.0,
        )
        self.planner = AStar3DPlanner(connectivity=26, heuristic_weight=1.0)
        self.collision_checker = TrajectoryCollisionChecker(
            lookahead_distance_m=world.sensor_range_m + 2.0
        )

    def run_mission(
        self,
        midflight_injections: list[tuple[float, Obstacle3D]] | None = None,
        intermediate_waypoints: list[tuple[float, float, float]] | None = None,
    ) -> MissionResult:
        """Execute a mission through intermediate stops before reaching the destination."""
        pending_injections = list(midflight_injections or [])

        route_waypoints = list(intermediate_waypoints or [])
        route_waypoints.append(self.world.goal)
        leg_paths: list[list[tuple[float, float, float]]] = []
        initial_path: list[tuple[float, float, float]] = []
        initial_plan_time_ms = 0.0
        route_distance = 0.0
        leg_start = self.world.start
        legs = plan_legs(self.planner, self.voxel_grid, self.world, route_waypoints,
                         self.waypoint_spacing_m, self.fixed_height)
        for leg_goal, plan in zip(route_waypoints, legs):
            route_distance += float(
                np.linalg.norm(np.asarray(leg_goal) - np.asarray(leg_start))
            )
            initial_plan_time_ms += plan.planning_time_ms
            if not plan.success:
                return MissionResult(
                    scenario_name=self.world.name,
                    mode_label="Dynamic A* + OpenCV" if self.enable_dynamic_replanning else "Static A* (Baseline)",
                    success=False,
                    reached_goal=False,
                    collision_count=0,
                    total_path_length_m=0.0,
                    straight_line_distance_m=route_distance,
                    navigation_time_s=0.0,
                    initial_plan_time_ms=initial_plan_time_ms,
                    route_waypoints=route_waypoints,
                    termination_reason=f"Initial planning failed: {plan.message}",
                )
            leg_path = list(plan.path)
            leg_paths.append(leg_path)
            initial_path.extend(leg_path if not initial_path else leg_path[1:])
            leg_start = leg_goal

        follow_path = getattr(self.backend, "follow_path", None)
        if not self.enable_dynamic_replanning and callable(follow_path):
            publish_route = getattr(self.backend, "publish_route", None)
            if callable(publish_route):
                publish_route(initial_path)
            state = self.backend.reset()
            trajectory = [state.position]
            flown_states = []
            final_state = state
            # Finish each leg explicitly. AirSim lookahead can cut through a turn
            # and miss a pickup if both legs are sent as one continuous path.
            for index, leg_path in enumerate(leg_paths):
                samples = follow_path(leg_path[1:])
                flown_states.extend(samples)
                trajectory.extend(sample.position for sample in samples)
                final_state = samples[-1] if samples else final_state
                colliding, clearance = self.backend.check_collision()
                stop_reason = getattr(self.backend, "stop_reason", "")
                if colliding or stop_reason:
                    break
                if index < len(leg_paths) - 1 and math.dist(final_state.position, leg_path[-1]) > self.goal_tolerance_m:
                    stop_reason = "Pickup not reached. Flight stopped."
                    break
            reached_goal = (
                not colliding and not stop_reason and float(
                    np.linalg.norm(
                        np.asarray(final_state.position) - np.asarray(self.world.goal)
                    )
                )
                <= self.goal_tolerance_m
            )
            steps = [
                MissionStep(
                    step_index=index,
                    timestamp=drone_state.timestamp,
                    drone_state=drone_state,
                    active_path=list(initial_path),
                    detected_obstacles=[],
                    obstacle_positions={
                        obstacle.obstacle_id: position
                        for obstacle, position in self.backend.get_active_obstacles()
                    },
                )
                for index, drone_state in enumerate([state, *flown_states])
            ]
            termination_reason = stop_reason or (
                "Collision detected; mission stopped"
                if colliding
                else "Reached all mission waypoints"
                if reached_goal
                else "Destination not reached"
            )
            return MissionResult(
                scenario_name=self.world.name,
                mode_label="Static A* (Continuous AirSim path)",
                success=reached_goal and not colliding,
                reached_goal=reached_goal,
                collision_count=1 if colliding else 0,
                total_path_length_m=compute_path_length(trajectory),
                straight_line_distance_m=route_distance,
                navigation_time_s=final_state.timestamp,
                initial_plan_time_ms=initial_plan_time_ms,
                min_clearance_m=clearance,
                trajectory=trajectory,
                initial_path=initial_path,
                steps=steps,
                route_waypoints=route_waypoints,
                termination_reason=termination_reason,
            )

        state = self.backend.reset()
        leg_idx = 0
        active_path = leg_paths[leg_idx]
        wp_idx = 1 if len(active_path) > 1 else 0

        trajectory: list[tuple[float, float, float]] = [state.position]
        steps: list[MissionStep] = []
        replan_events: list[ReplanEvent] = []

        collision_count = 0
        was_colliding = False
        min_clearance = state.min_obstacle_clearance
        reached_goal = False
        termination_reason = "Max simulation time exceeded"

        max_steps = int(math.ceil(self.world.max_sim_time_s / self.dt))
        for step_idx in range(max_steps):
            # Trigger any user-configured live obstacle injections
            while pending_injections and state.timestamp >= pending_injections[0][0]:
                _, injected_obs = pending_injections.pop(0)
                self.backend.add_dynamic_obstacle(injected_obs)

            # Stage 2: Obstacle Mapping (OpenCV RGB + Depth -> VoxelGrid3D)
            frame = self.backend.get_camera_frame()
            perception = self.mapper.process_frame(
                frame,
                self.voxel_grid,
                update_grid=self.enable_dynamic_replanning,
            )

            # Stage 4 & 5: Collision Checking & Dynamic Replanning
            replanned_this_step = False
            replan_failure_reason: str | None = None
            remaining = (
                active_path[wp_idx:]
                if wp_idx < len(active_path)
                else [route_waypoints[leg_idx]]
            )
            if self.enable_dynamic_replanning:
                chk = self.collision_checker.check_path(
                    state.position, remaining, self.voxel_grid
                )

                # Also react if OpenCV sees an immediate critical obstacle directly ahead
                critical_ahead = any(
                    d.severity == "CRITICAL" and d.min_distance_m < 3.6
                    for d in perception.detected_obstacles
                )

                if chk.is_blocked or critical_ahead:
                    reason = chk.reason if chk.is_blocked else "Critical proximity obstacle detected by OpenCV"
                    replan_res = self.planner.plan(
                        state.position,
                        route_waypoints[leg_idx],
                        self.voxel_grid,
                        subdivide_max_step_m=self.waypoint_spacing_m,
                    )
                    replan_events.append(
                        ReplanEvent(
                            timestamp=state.timestamp,
                            step_index=step_idx,
                            drone_position=state.position,
                            reason=reason,
                            replan_time_ms=replan_res.planning_time_ms,
                            success=replan_res.success,
                            old_remaining_waypoints=len(remaining),
                            new_waypoints=len(replan_res.path),
                        )
                    )
                    if replan_res.success and len(replan_res.path) > 0:
                        active_path = replan_res.path
                        if self.voxel_grid.is_occupied_world(state.position, use_inflated=True):
                            wp_idx = 0
                        else:
                            wp_idx = 1 if len(active_path) > 1 else 0
                        replanned_this_step = True
                    else:
                        replan_failure_reason = replan_res.message

            # Select current target waypoint
            while wp_idx < len(active_path) - 1:
                dist_wp = float(
                    np.linalg.norm(
                        np.asarray(active_path[wp_idx]) - np.asarray(state.position)
                    )
                )
                if dist_wp <= self.waypoint_tolerance_m:
                    wp_idx += 1
                else:
                    break

            target_wp = (
                active_path[wp_idx]
                if wp_idx < len(active_path)
                else route_waypoints[leg_idx]
            )

            # Record step telemetry
            obs_pos = {obs.obstacle_id: pos for obs, pos in self.backend.get_active_obstacles()}
            steps.append(
                MissionStep(
                    step_index=step_idx,
                    timestamp=state.timestamp,
                    drone_state=state,
                    active_path=list(active_path),
                    detected_obstacles=perception.detected_obstacles,
                    annotated_bgr=perception.annotated_bgr if self.capture_visuals else None,
                    depth_colormap_bgr=perception.depth_colormap_bgr if self.capture_visuals else None,
                    replanned_this_step=replanned_this_step,
                    obstacle_positions=obs_pos,
                )
            )

            if replan_failure_reason is not None:
                termination_reason = (
                    f"Stopped safely: dynamic replanning failed: {replan_failure_reason}"
                )
                break

            # Advance drone simulation
            state = self.backend.step_towards(target_wp, self.dt)
            trajectory.append(state.position)

            colliding_now, clearance_now = self.backend.check_collision()
            min_clearance = min(min_clearance, clearance_now)
            if colliding_now and not was_colliding:
                collision_count += 1
            was_colliding = colliding_now
            if colliding_now:
                termination_reason = "Collision detected; mission stopped"
                break

            dist_waypoint = float(
                np.linalg.norm(
                    np.asarray(route_waypoints[leg_idx]) - np.asarray(state.position)
                )
            )
            if dist_waypoint <= self.goal_tolerance_m:
                if leg_idx < len(route_waypoints) - 1:
                    leg_idx += 1
                    active_path = leg_paths[leg_idx]
                    wp_idx = 0
                else:
                    reached_goal = True
                    termination_reason = "Reached all mission waypoints"
                    break

        total_len = compute_path_length(trajectory)
        replan_times = [e.replan_time_ms for e in replan_events]
        mean_replan = float(np.mean(replan_times)) if replan_times else 0.0
        max_replan = float(np.max(replan_times)) if replan_times else 0.0

        return MissionResult(
            scenario_name=self.world.name,
            mode_label="Dynamic A* + OpenCV" if self.enable_dynamic_replanning else "Static A* (Baseline)",
            success=(reached_goal and collision_count == 0),
            reached_goal=reached_goal,
            collision_count=collision_count,
            total_path_length_m=total_len,
            straight_line_distance_m=route_distance,
            navigation_time_s=state.timestamp,
            initial_plan_time_ms=initial_plan_time_ms,
            replan_events=replan_events,
            mean_replan_time_ms=mean_replan,
            max_replan_time_ms=max_replan,
            min_clearance_m=min_clearance,
            trajectory=trajectory,
            initial_path=initial_path,
            steps=steps,
            route_waypoints=route_waypoints,
            termination_reason=termination_reason,
        )
