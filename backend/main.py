from __future__ import annotations

import math
from pathlib import Path
from threading import Lock

from fastapi import FastAPI, HTTPException
from fastapi.middleware.cors import CORSMiddleware
from fastapi.responses import FileResponse
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel, ConfigDict, Field

from src.environment.models import Obstacle3D, ObstacleShape, WorldSpec
from src.environment.voxel_grid import VoxelGrid3D
from src.planning.astar_3d import AStar3DPlanner
from src.planning.replanner import MissionResult, NavigationPipeline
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
_live_mission_state: dict[str, object] = {
    "status": "idle",
    "position": None,
    "message": "",
    "route_planned": False,
    "objects_detected": 0,
    "destination_reached": False,
    "distance_to_goal_m": None,
}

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
    model_config = ConfigDict(extra="forbid")

    scenario_name: str = Field(min_length=1)
    start: Point3D
    goal: Point3D
    dynamic_replanning: bool = True
    backend: str = Field(default="virtual", pattern="^(virtual|airsim)$")
    flight_altitude_m: float = Field(default=2.0, ge=2.0, le=100.0)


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
    status: str
    position: Point3D | None
    message: str
    route_planned: bool
    objects_detected: int
    destination_reached: bool
    distance_to_goal_m: float | None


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
    return world


def _dynamic_replanning_enabled(request: MissionRequest) -> bool:
    return request.backend == "virtual" and request.dynamic_replanning


def _set_live_mission_state(
    status: str,
    position: Point3D | None,
    message: str = "",
    *,
    route_planned: bool | None = None,
    objects_detected: int | None = None,
    destination_reached: bool | None = None,
    distance_to_goal_m: float | None = None,
) -> None:
    with _live_mission_lock:
        _live_mission_state["status"] = status
        _live_mission_state["position"] = position
        _live_mission_state["message"] = message
        if route_planned is not None:
            _live_mission_state["route_planned"] = route_planned
        if objects_detected is not None:
            _live_mission_state["objects_detected"] = objects_detected
        if destination_reached is not None:
            _live_mission_state["destination_reached"] = destination_reached
        if distance_to_goal_m is not None:
            _live_mission_state["distance_to_goal_m"] = distance_to_goal_m


class _LiveAirSimBackend(AirSimBackend):
    def reset(self):
        _set_live_mission_state("running", self.get_drone_state().position, "Repositioning to pickup...")
        state = super().reset()
        _set_live_mission_state("running", state.position, "Following planned route")
        return state

    def step_towards(self, target: Point3D, dt: float):
        state = super().step_towards(target, dt)
        _set_live_mission_state("running", state.position)
        return state

    def follow_path(self, path: list[Point3D], on_state=None):
        def publish(state):
            distance_to_goal_m = float(
                math.dist(state.position, self.world.goal)
            )
            _set_live_mission_state(
                "running",
                state.position,
                "Following planned route",
                destination_reached=distance_to_goal_m <= 1.2,
                distance_to_goal_m=distance_to_goal_m,
            )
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
        status = str(_live_mission_state["status"])
        position = _live_mission_state["position"]
        message = str(_live_mission_state["message"])
        route_planned = bool(_live_mission_state["route_planned"])
        objects_detected = int(_live_mission_state["objects_detected"])
        destination_reached = bool(_live_mission_state["destination_reached"])
        distance_to_goal_m = _live_mission_state["distance_to_goal_m"]
    return AirSimLiveStateResponse(
        status=status,
        position=position if isinstance(position, tuple) else None,
        message=message,
        route_planned=route_planned,
        objects_detected=objects_detected,
        destination_reached=destination_reached,
        distance_to_goal_m=(
            float(distance_to_goal_m)
            if isinstance(distance_to_goal_m, (int, float))
            else None
        ),
    )


@app.post("/api/plan", response_model=PlanResponse)
def plan(request: PlanRequest) -> PlanResponse:
    world = _world_for_request(request)
    grid_bounds_min = world.bounds_min
    grid_bounds_max = world.bounds_max
    if request.backend == "airsim":
        flight_altitude_m = world.start[2]
        grid_bounds_min = (
            world.bounds_min[0],
            world.bounds_min[1],
            flight_altitude_m - 0.5,
        )
        grid_bounds_max = (
            world.bounds_max[0],
            world.bounds_max[1],
            flight_altitude_m + 0.5,
        )
    grid = VoxelGrid3D(
        bounds_min=grid_bounds_min,
        bounds_max=grid_bounds_max,
        resolution=world.resolution,
        inflation_radius_m=world.drone_radius + 1.0,
    )
    mapped_obstacles = [
        obstacle
        for obstacle in world.obstacles
        if obstacle.initially_known
        or (request.include_unknown_static_obstacles and not obstacle.is_dynamic)
    ]
    grid.stamp_obstacles(mapped_obstacles, t=0.0, include_unknown=True, value=1)
    result = AStar3DPlanner(connectivity=26, heuristic_weight=1.0).plan(
        request.start,
        request.goal,
        grid,
        subdivide_max_step_m=3.0 if request.backend == "airsim" else 1.5,
    )
    return PlanResponse(
        success=result.success,
        path=result.path,
        raw_path=result.raw_path,
        nodes_expanded=result.nodes_expanded,
        planning_time_ms=result.planning_time_ms,
        path_length_m=result.path_length_m,
        message=result.message,
    )


@app.post("/api/missions", response_model=MissionResponse)
def run_mission(request: MissionRequest) -> MissionResponse:
    world = _world_for_request(request)
    try:
        backend = _LiveAirSimBackend(world) if request.backend == "airsim" else None
        if request.backend == "airsim":
            initial_state = backend.get_drone_state()
            _set_live_mission_state(
                "running",
                initial_state.position,
                "Repositioning to pickup...",
                route_planned=True,
                objects_detected=len(world.obstacles),
                destination_reached=False,
                distance_to_goal_m=float(
                    math.dist(initial_state.position, world.goal)
                ),
            )
        result = NavigationPipeline(
            world=world,
            backend=backend,
            enable_dynamic_replanning=_dynamic_replanning_enabled(request),
            capture_visuals=False,
            include_unknown_static_obstacles=True,
            fixed_altitude_m=world.start[2] if request.backend == "airsim" else None,
        ).run_mission()
        if request.backend == "airsim":
            _set_live_mission_state(
                "complete",
                result.trajectory[-1] if result.trajectory else world.start,
                result.termination_reason,
                route_planned=True,
                objects_detected=len(world.obstacles),
                destination_reached=result.reached_goal,
                distance_to_goal_m=(
                    float(math.dist(result.trajectory[-1], world.goal))
                    if result.trajectory
                    else None
                ),
            )
        return _serialize_mission(result)
    except Exception as exc:
        if request.backend == "airsim":
            _set_live_mission_state("error", world.start, str(exc))
        raise


if FRONTEND_DIST.exists():
    app.mount("/assets", StaticFiles(directory=FRONTEND_DIST / "assets"), name="assets")

    @app.get("/", include_in_schema=False)
    def frontend() -> FileResponse:
        return FileResponse(FRONTEND_DIST / "index.html")
