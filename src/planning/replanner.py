"""Closed-loop navigation pipeline: Mapping -> A* Planning -> Collision Checking -> Dynamic Replanning."""

from __future__ import annotations

from dataclasses import dataclass, field
import math
import numpy as np

from src.environment.models import (
    MissionStep,
    Obstacle3D,
    ReplanEvent,
    WorldSpec,
)
from src.environment.voxel_grid import VoxelGrid3D
from src.perception.opencv_mapper import OpenCVObstacleMapper
from src.planning.astar_3d import AStar3DPlanner, compute_path_length
from src.planning.collision import TrajectoryCollisionChecker
from src.simulation.backend import SimulationBackend
from src.simulation.virtual_backend import VirtualDroneBackend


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
        safety_margin_m: float = 0.55,
        capture_visuals: bool = True,
    ) -> None:
        self.world = world
        self.backend: SimulationBackend = backend or VirtualDroneBackend(world)
        self.enable_dynamic_replanning = enable_dynamic_replanning
        self.dt = dt
        self.goal_tolerance_m = goal_tolerance_m
        self.waypoint_tolerance_m = waypoint_tolerance_m
        self.capture_visuals = capture_visuals

        inflation_radius = world.drone_radius + safety_margin_m
        self.voxel_grid = VoxelGrid3D(
            bounds_min=world.bounds_min,
            bounds_max=world.bounds_max,
            resolution=world.resolution,
            inflation_radius_m=inflation_radius,
        )
        # Stamp initially known static obstacles into the prior map
        self.voxel_grid.stamp_obstacles(world.obstacles, t=0.0, include_unknown=False, value=1)

        self.mapper = OpenCVObstacleMapper(
            ground_clearance_m=max(0.45, world.resolution * 0.5),
            critical_dist_m=4.5,
            warning_dist_m=9.0,
        )
        self.planner = AStar3DPlanner(connectivity=26, heuristic_weight=1.08)
        self.collision_checker = TrajectoryCollisionChecker(
            lookahead_distance_m=world.sensor_range_m + 2.0
        )

    def run_mission(
        self,
        midflight_injections: list[tuple[float, Obstacle3D]] | None = None,
    ) -> MissionResult:
        """Execute full autonomous navigation mission from start to goal."""
        state = self.backend.reset()
        pending_injections = list(midflight_injections or [])

        # Stage 3: Initial A* Path Planning
        init_plan = self.planner.plan(self.world.start, self.world.goal, self.voxel_grid)
        if not init_plan.success:
            return MissionResult(
                scenario_name=self.world.name,
                mode_label="Dynamic A* + OpenCV" if self.enable_dynamic_replanning else "Static A* (Baseline)",
                success=False,
                reached_goal=False,
                collision_count=0,
                total_path_length_m=0.0,
                straight_line_distance_m=float(
                    np.linalg.norm(np.asarray(self.world.goal) - np.asarray(self.world.start))
                ),
                navigation_time_s=0.0,
                initial_plan_time_ms=init_plan.planning_time_ms,
                termination_reason=f"Initial planning failed: {init_plan.message}",
            )

        active_path = list(init_plan.path)
        initial_path = list(init_plan.path)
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
            remaining = active_path[wp_idx:] if wp_idx < len(active_path) else [self.world.goal]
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
                        state.position, self.world.goal, self.voxel_grid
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

            target_wp = active_path[wp_idx] if wp_idx < len(active_path) else self.world.goal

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

            # Advance drone simulation
            state = self.backend.step_towards(target_wp, self.dt)
            trajectory.append(state.position)

            colliding_now, clearance_now = self.backend.check_collision()
            min_clearance = min(min_clearance, clearance_now)
            if colliding_now and not was_colliding:
                collision_count += 1
            was_colliding = colliding_now

            dist_goal = float(
                np.linalg.norm(np.asarray(self.world.goal) - np.asarray(state.position))
            )
            if dist_goal <= self.goal_tolerance_m:
                reached_goal = True
                termination_reason = "Reached goal destination"
                break

        total_len = compute_path_length(trajectory)
        straight_dist = float(
            np.linalg.norm(np.asarray(self.world.goal) - np.asarray(self.world.start))
        )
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
            straight_line_distance_m=straight_dist,
            navigation_time_s=state.timestamp,
            initial_plan_time_ms=init_plan.planning_time_ms,
            replan_events=replan_events,
            mean_replan_time_ms=mean_replan,
            max_replan_time_ms=max_replan,
            min_clearance_m=min_clearance,
            trajectory=trajectory,
            initial_path=initial_path,
            steps=steps,
            termination_reason=termination_reason,
        )
