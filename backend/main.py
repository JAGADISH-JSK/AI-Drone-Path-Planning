from __future__ import annotations

import math
from uuid import uuid4
from pathlib import Path
from threading import Lock, Event

from fastapi import FastAPI, HTTPException
from fastapi.middleware.cors import CORSMiddleware
from fastapi.responses import FileResponse
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel, ConfigDict, Field

from src.environment.models import Obstacle3D, ObstacleShape, WorldSpec
from src.environment.voxel_grid import VoxelGrid3D
from src.planning.astar_3d import AStar3DPlanner
from src.planning.replanner import MissionResult, NavigationPipeline, flight_grid, plan_legs
from src.simulation.airsim_backend import (
    AirSimBackend,
    check_airsim_status,
    get_airsim_scene_snapshot,
    scene_map_bounds,
)
from src.simulation.scenarios import clone_scenario, get_scenario_catalog


Point3D = tuple[float, float, float]
PROJECT_ROOT = Path(__file__).resolve().parents[1]
FRONTEND_DIST = PROJECT_ROOT / "frontend" / "dist"
_live_mission_lock = Lock()
_flight_lock = Lock()
_stop = Event()

app = FastAPI(
    title="AI Drone Path Planning API",
    version="1.0.0",
)
app.add_middleware(
    CORSMiddleware,
    allow_origins=[
        "http://localhost:5173",
        "http://127.0.0.1:5173",
        "http://localhost:4173",
        "http://127.0.0.1:4173",
    ],
    allow_methods=["*"],
    allow_headers=["*"],
)


class MissionRequest(BaseModel):
    model_config = ConfigDict(extra="forbid", allow_inf_nan=False)

    scenario_name: str = Field(min_length=1)
    start: Point3D
    goal: Point3D
    pickup: Point3D | None = None
    dynamic_replanning: bool = True
    backend: str = Field(default="virtual", pattern="^(virtual|airsim)$")
    flight_altitude_m: float = Field(default=2.0, ge=2.0, le=100.0)
    continue_from: str | None = None

    def pickup_at_altitude(self) -> Point3D | None:
        if self.pickup is None:
            return None
        if self.backend != "airsim":
            return self.pickup
        return (*self.pickup[:2], self.flight_altitude_m)


class PlanRequest(MissionRequest):
    include_unknown_static_obstacles: bool = True


class ObstacleResponse(BaseModel):
    id: str
    center: Point3D
    size: Point3D
    shape: ObstacleShape
    is_dynamic: bool
    initially_known: bool
    color: str


class ScenarioResponse(BaseModel):
    name: str
    description: str
    bounds_min: Point3D
    bounds_max: Point3D
    resolution: float
    start: Point3D
    goal: Point3D
    obstacles: list[ObstacleResponse]


class AirSimStatusResponse(BaseModel):
    connected: bool
    message: str


class AirSimSceneResponse(ScenarioResponse):
    current_position: Point3D


class AirSimLiveStateResponse(BaseModel):
    id: str = ""
    status: str = "idle"
    start: Point3D | None = None
    pickup: Point3D | None = None
    pickup_reached: bool = False
    goal: Point3D | None = None
    position: Point3D | None = None
    message: str = ""
    route_planned: bool = False
    objects_detected: int = 0
    destination_reached: bool = False
    distance_to_goal_m: float | None = None
    path: list[Point3D] = Field(default_factory=list)
    prior_starts: list[Point3D] = Field(default_factory=list)
    leg_indices: list[int] = Field(default_factory=list)
    trajectory: list[Point3D] = Field(default_factory=list)
    timestamps: list[float] = Field(default_factory=list)
    distance_m: float = 0
    min_clearance_m: float | None = None
    collision_position: Point3D | None = None
    collision_object: str = ""


_live = AirSimLiveStateResponse()


class PlanResponse(BaseModel):
    success: bool
    path: list[Point3D]
    raw_path: list[Point3D]
    nodes_expanded: int
    planning_time_ms: float
    path_length_m: float
    message: str


class MissionStepResponse(BaseModel):
    timestamp: float
    position: Point3D
    active_path: list[Point3D]
    obstacle_positions: dict[str, Point3D]
    replanned_this_step: bool


class MissionResponse(BaseModel):
    success: bool
    reached_goal: bool
    collision_count: int
    total_path_length_m: float
    straight_line_distance_m: float
    navigation_time_s: float
    initial_plan_time_ms: float
    mean_replan_time_ms: float
    max_replan_time_ms: float
    min_clearance_m: float
    termination_reason: str
    initial_path: list[Point3D]
    trajectory: list[Point3D]
    steps: list[MissionStepResponse]


def _world_for_request(request: MissionRequest) -> WorldSpec:
    if request.backend == "airsim":
        try:
            obstacles, current_position = get_airsim_scene_snapshot()
            bounds_min, bounds_max = scene_map_bounds(obstacles, current_position)
        except (RuntimeError, ValueError) as exc:
            raise HTTPException(status_code=503, detail=str(exc)) from exc
        world = WorldSpec(
            name="AirSim Live Scene",
            description="Live Microsoft AirSim scene mapped from supported Blocks actors.",
            bounds_min=bounds_min,
            bounds_max=bounds_max,
            resolution=1.0,
            start=current_position,
            goal=request.goal,
            obstacles=obstacles,
            cruise_speed_mps=2.0,
        )
    else:
        try:
            world = clone_scenario(request.scenario_name)
        except KeyError as exc:
            raise HTTPException(status_code=404, detail=str(exc)) from exc

    world.start = request.start
    world.goal = request.goal
    if request.backend == "airsim":
        flight_altitude_m = request.flight_altitude_m
        world.start = (request.start[0], request.start[1], flight_altitude_m)
        world.goal = (request.goal[0], request.goal[1], flight_altitude_m)
        if request.continue_from:
            with _live_mission_lock:
                if (_live.id != request.continue_from or not _live.destination_reached
                        or _live.goal != world.start):
                    raise HTTPException(409, "The previous destination has changed. Refresh the console.")
            if math.dist(current_position, world.start) > 1.2:
                raise HTTPException(409, "The drone moved away from the previous destination. Start a new mission.")
            # Depart where AirSim actually settled. Retain the selected cruise height.
            world.start = (*current_position[:2], flight_altitude_m)
    return world


def _dynamic_replanning_enabled(request: MissionRequest) -> bool:
    return request.backend == "virtual" and request.dynamic_replanning


class _LiveAirSimBackend(AirSimBackend):
    continuing = False
    elapsed_before_leg = 0.0
    last_overlay = -1.0
    legs_started = 0

    def publish_route(self, path):
        with _live_mission_lock:
            _live.path.extend(path)

    def overlay(self, message):
        try:
            self.client.simPrintLogMessage("Flight console  ", message, 0)
        except Exception:
            # Some AirSim builds omit the on-screen logging RPC.
            self.last_overlay = math.inf

    def _record(self, state):
        with _live_mission_lock:
            if _live.trajectory:
                _live.distance_m += math.dist(_live.trajectory[-1], state.position)
            _live.trajectory.append(state.position)
            _live.timestamps.append(self.elapsed_before_leg + state.timestamp)
            _live.position = state.position
            _live.distance_to_goal_m = math.dist(state.position, self.world.goal)
            _live.min_clearance_m = min(
                self._min_clearance,
                _live.min_clearance_m if _live.min_clearance_m is not None else math.inf,
            )
            _live.collision_position = self.collision_position
            _live.collision_object = self.collision_object
            leg = len(_live.leg_indices)
        if state.timestamp - self.last_overlay >= 0.5:
            self.last_overlay = state.timestamp
            x, y, z = state.position
            self.overlay(f"Leg {leg}   X {x:.1f}   Y {y:.1f}   Z {z:.1f} m")

    def reset(self):
        with _live_mission_lock:
            _live.route_planned = True
            _live.message = "Resuming flight" if self.continuing else "Launching at the selected source"
        state = self.resume_here() if self.continuing else super().reset()
        self._record(state)
        return state

    def follow_path(self, path, on_state=None):
        with _live_mission_lock:
            if self.legs_started:
                _live.pickup_reached = True
                _live.leg_indices.append(len(_live.trajectory))
                _live.message = "Pickup reached · Flying to destination"
            else:
                _live.message = "Flying to pickup" if _live.pickup else "Following route"
            self.legs_started += 1

        def publish(state):
            self._record(state)
            if on_state is not None:
                on_state(state)

        return super().follow_path(path, on_state=publish)


def _serialize_obstacle(obstacle: Obstacle3D) -> ObstacleResponse:
    return ObstacleResponse(
        id=obstacle.obstacle_id,
        center=obstacle.center,
        size=obstacle.size,
        shape=obstacle.shape,
        is_dynamic=obstacle.is_dynamic,
        initially_known=obstacle.initially_known,
        color=obstacle.color,
    )


def _serialize_mission(result: MissionResult) -> MissionResponse:
    min_clearance_m = (
        result.min_clearance_m
        if math.isfinite(result.min_clearance_m)
        else 9999.0
    )
    return MissionResponse(
        success=result.success,
        reached_goal=result.reached_goal,
        collision_count=result.collision_count,
        total_path_length_m=result.total_path_length_m,
        straight_line_distance_m=result.straight_line_distance_m,
        navigation_time_s=result.navigation_time_s,
        initial_plan_time_ms=result.initial_plan_time_ms,
        mean_replan_time_ms=result.mean_replan_time_ms,
        max_replan_time_ms=result.max_replan_time_ms,
        min_clearance_m=min_clearance_m,
        termination_reason=result.termination_reason,
        initial_path=result.initial_path,
        trajectory=result.trajectory,
        steps=[
            MissionStepResponse(
                timestamp=step.timestamp,
                position=step.drone_state.position,
                active_path=step.active_path,
                obstacle_positions=step.obstacle_positions,
                replanned_this_step=step.replanned_this_step,
            )
            for step in result.steps
        ],
    )


@app.get("/api/health")
def health() -> dict[str, str]:
    return {"status": "ok"}


@app.get("/api/scenarios", response_model=list[ScenarioResponse])
def scenarios() -> list[ScenarioResponse]:
    return [
        ScenarioResponse(
            name=world.name,
            description=world.description,
            bounds_min=world.bounds_min,
            bounds_max=world.bounds_max,
            resolution=world.resolution,
            start=world.start,
            goal=world.goal,
            obstacles=[_serialize_obstacle(obstacle) for obstacle in world.obstacles],
        )
        for world in get_scenario_catalog().values()
    ]


@app.get("/api/airsim/status", response_model=AirSimStatusResponse)
def airsim_status() -> AirSimStatusResponse:
    connected, message = check_airsim_status()
    return AirSimStatusResponse(connected=connected, message=message)


@app.get("/api/airsim/scene", response_model=AirSimSceneResponse)
def airsim_scene() -> AirSimSceneResponse:
    connected, message = check_airsim_status()
    if not connected:
        raise HTTPException(status_code=503, detail=message)
    try:
        obstacles, current_position = get_airsim_scene_snapshot()
        bounds_min, bounds_max = scene_map_bounds(obstacles, current_position)
    except (RuntimeError, ValueError) as exc:
        raise HTTPException(status_code=503, detail=str(exc)) from exc

    return AirSimSceneResponse(
        name="AirSim Live Scene",
        description="Live Microsoft AirSim scene mapped from supported Blocks actors.",
        bounds_min=bounds_min,
        bounds_max=bounds_max,
        resolution=1.0,
        start=(current_position[0], current_position[1], max(2.0, current_position[2])),
        goal=(current_position[0], current_position[1], max(2.0, current_position[2])),
        current_position=current_position,
        obstacles=[_serialize_obstacle(obstacle) for obstacle in obstacles],
    )


@app.get("/api/airsim/live-state", response_model=AirSimLiveStateResponse)
def airsim_live_state() -> AirSimLiveStateResponse:
    with _live_mission_lock:
        return _live.model_copy(deep=True)


@app.post("/api/airsim/stop")
def stop_flight():
    with _live_mission_lock:
        if _live.status != "running":
            raise HTTPException(409, "There is no active flight.")
        _stop.set()
    return {"status": "stopping"}


@app.post("/api/plan", response_model=PlanResponse)
def plan(request: PlanRequest) -> PlanResponse:
    world = _world_for_request(request)
    if request.backend == "airsim":
        try:
            grid = flight_grid(world, world.start[2])
        except ValueError as exc:
            raise HTTPException(422, str(exc)) from exc
    else:
        grid = VoxelGrid3D(
            bounds_min=world.bounds_min, bounds_max=world.bounds_max,
            resolution=world.resolution, inflation_radius_m=world.drone_radius + 1.0,
        )
        mapped_obstacles = [
            o for o in world.obstacles
            if o.initially_known or (request.include_unknown_static_obstacles and not o.is_dynamic)
        ]
        grid.stamp_obstacles(mapped_obstacles, include_unknown=True)
    pickup = request.pickup_at_altitude()
    stops = [pickup, world.goal] if pickup else [world.goal]
    airsim = request.backend == "airsim"
    try:
        legs = plan_legs(AStar3DPlanner(connectivity=26, heuristic_weight=1.0),
                         grid, world, stops, 3.0 if airsim else 1.5, airsim)
    except ValueError as exc:
        raise HTTPException(422, str(exc)) from exc
    success = legs[-1].success
    return PlanResponse(
        success=success,
        path=[p for i, leg in enumerate(legs) for p in leg.path[int(i > 0):]] if success else [],
        raw_path=[p for i, leg in enumerate(legs) for p in leg.raw_path[int(i > 0):]] if success else [],
        nodes_expanded=sum(leg.nodes_expanded for leg in legs),
        planning_time_ms=sum(leg.planning_time_ms for leg in legs),
        path_length_m=sum(leg.path_length_m for leg in legs) if success else 0,
        message=legs[-1].message,
    )


@app.post("/api/missions", response_model=MissionResponse)
def run_mission(request: MissionRequest) -> MissionResponse:
    world = _world_for_request(request)
    pickup = request.pickup_at_altitude()
    intermediate = [pickup] if pickup else []
    if request.backend != "airsim":
        return _serialize_mission(NavigationPipeline(
            world=world, enable_dynamic_replanning=_dynamic_replanning_enabled(request),
            capture_visuals=False, include_unknown_static_obstacles=True,
        ).run_mission(intermediate_waypoints=intermediate))

    global _live
    if not _flight_lock.acquire(blocking=False):
        raise HTTPException(409, "An AirSim flight is already running.")
    backend = None
    try:
        with _live_mission_lock:
            if request.continue_from and request.continue_from != _live.id:
                raise HTTPException(409, "Flight changed during planning. Refresh the console.")
            _stop.clear()
            if request.continue_from:
                if _live.start is not None:
                    _live.prior_starts.append(_live.start)
                if _live.pickup is not None:
                    _live.prior_starts.append(_live.pickup)
                _live.start = _live.goal
            else:
                _live = AirSimLiveStateResponse(start=world.start)
            _live.leg_indices.append(len(_live.trajectory))
            _live.id = uuid4().hex
            _live.pickup = pickup
            _live.pickup_reached = False
            _live.goal = world.goal
            _live.status = "running"
            _live.message = "Checking route"
            _live.objects_detected = len(world.obstacles)
            _live.route_planned = False
            _live.destination_reached = False
            _live.distance_to_goal_m = math.dist(world.start, world.goal)
        backend = _LiveAirSimBackend(world)
        backend.stop_requested = _stop
        backend.continuing = bool(request.continue_from)
        backend.elapsed_before_leg = _live.timestamps[-1] if _live.timestamps else 0
        pipeline = NavigationPipeline(
            world=world, backend=backend, enable_dynamic_replanning=False,
            capture_visuals=False, fixed_altitude_m=world.start[2], waypoint_spacing_m=3.0,
        )
        result = pipeline.run_mission(intermediate_waypoints=intermediate)
        backend.overlay("Destination reached" if result.success else result.termination_reason)
        with _live_mission_lock:
            _live.status = "complete" if result.success else "stopped" if _stop.is_set() else "error"
            _live.message = result.termination_reason
            _live.destination_reached = result.success
            _live.collision_position = backend.collision_position
            _live.collision_object = backend.collision_object
        return _serialize_mission(result)
    except HTTPException:
        raise
    except Exception as exc:
        with _live_mission_lock:
            _live.status = "stopped" if _stop.is_set() else "error"
            _live.message = str(exc)
            if backend:
                _live.collision_position = backend.collision_position
                _live.collision_object = backend.collision_object
        if backend and _live.route_planned:
            try:
                backend.client.cancelLastTask(backend.vehicle_name)
                backend.client.hoverAsync(vehicle_name=backend.vehicle_name).get()
            except Exception:
                pass  # Preserve the original simulator error if the connection was lost.
        raise HTTPException(422 if isinstance(exc, ValueError) else 503, str(exc)) from exc
    finally:
        _flight_lock.release()
        if backend:
            backend.client.client.close()


if FRONTEND_DIST.exists():
    app.mount("/assets", StaticFiles(directory=FRONTEND_DIST / "assets"), name="assets")

    @app.get("/", include_in_schema=False)
    def frontend() -> FileResponse:
        return FileResponse(FRONTEND_DIST / "index.html")
