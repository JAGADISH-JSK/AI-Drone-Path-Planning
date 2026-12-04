"""Tests for 3D A* planning, collision checking, and dynamic replanning."""

from src.environment.models import Obstacle3D, ObstacleShape, WorldSpec
from src.environment.voxel_grid import VoxelGrid3D
from src.planning.astar_3d import AStar3DPlanner
from src.planning.replanner import NavigationPipeline
from src.simulation.scenarios import clone_scenario


def test_astar_avoids_known_wall():
    world = WorldSpec(
        name="WallTest",
        description="Single central wall",
        bounds_min=(0.0, 0.0, 0.0),
        bounds_max=(24.0, 24.0, 10.0),
        resolution=1.0,
        start=(3.0, 12.0, 5.0),
        goal=(20.0, 12.0, 5.0),
        obstacles=[
            Obstacle3D("Wall", (12.0, 12.0, 5.0), (2.0, 10.0, 8.0), shape=ObstacleShape.BOX)
        ],
    )
    grid = VoxelGrid3D(world.bounds_min, world.bounds_max, resolution=1.0, inflation_radius_m=1.1)
    grid.stamp_obstacles(world.obstacles, t=0.0, include_unknown=False, value=1)

    planner = AStar3DPlanner()
    res = planner.plan(world.start, world.goal, grid)
    assert res.success
    assert len(res.path) >= 2
    for pt in res.path:
        assert not grid.is_occupied_world(pt, use_inflated=True)


def test_dynamic_replanning_avoids_popup_obstacle():
    world = clone_scenario("Pop-Up Surprise")
    dyn_pipe = NavigationPipeline(world=world, enable_dynamic_replanning=True, capture_visuals=False)
    dyn_res = dyn_pipe.run_mission()

    assert dyn_res.success
    assert dyn_res.collision_count == 0
    assert len(dyn_res.replan_events) >= 1
    assert dyn_res.mean_replan_time_ms > 0.0
    assert dyn_res.total_path_length_m >= dyn_res.straight_line_distance_m * 0.95


def test_midflight_injection_triggers_replan():
    world = WorldSpec(
        name="ClearCorridor",
        description="Empty corridor with injected obstacle",
        bounds_min=(0.0, 0.0, 0.0),
        bounds_max=(30.0, 30.0, 10.0),
        resolution=1.0,
        start=(3.0, 15.0, 5.0),
        goal=(26.0, 15.0, 5.0),
        obstacles=[],
        cruise_speed_mps=4.0,
        sensor_range_m=14.0,
    )
    injected = Obstacle3D(
        "Surprise-Box", (16.0, 15.0, 5.0), (3.0, 5.0, 7.0),
        shape=ObstacleShape.BOX, is_dynamic=True, appear_time=1.0, initially_known=False,
    )
    pipe = NavigationPipeline(world=world, enable_dynamic_replanning=True, capture_visuals=False)
    res = pipe.run_mission(midflight_injections=[(1.0, injected)])
    assert res.success
    assert res.collision_count == 0
    assert len(res.replan_events) >= 1
