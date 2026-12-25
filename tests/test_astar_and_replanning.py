"""Tests for 3D A* planning, collision checking, and dynamic replanning."""

from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np

from src.environment.models import CameraFrame, DroneState, Obstacle3D, ObstacleShape, WorldSpec
from src.environment.voxel_grid import VoxelGrid3D
from src.planning.astar_3d import AStar3DPlanner, PlanResult
from src.planning.collision import CollisionCheckResult
from src.planning.replanner import NavigationPipeline
from src.perception.opencv_mapper import OpenCVObstacleMapper
from src.simulation.scenarios import clone_scenario
from src.simulation.airsim_backend import (
    AirSimBackend,
    scene_map_bounds,
    scene_objects_to_obstacles,
)
from src.simulation.virtual_backend import VirtualDroneBackend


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
    pickup = (12.0, 15.0, 5.0)
    res = pipe.run_mission(
        midflight_injections=[(1.0, injected)],
        intermediate_waypoints=[pickup],
    )
    pickup_idx = next(
        i
        for i, position in enumerate(res.trajectory)
        if sum((a - b) ** 2 for a, b in zip(position, pickup)) ** 0.5
        <= pipe.goal_tolerance_m
    )
    assert res.success
    assert res.collision_count == 0
    assert len(res.replan_events) >= 1
    assert pickup_idx < len(res.trajectory) - 1


def test_mission_plans_source_pickup_and_destination_legs():
    pickup = (9.0, 12.0, 2.0)
    world = WorldSpec(
        name="PickupRoute",
        description="Empty route with a pickup waypoint",
        bounds_min=(0.0, 0.0, 0.0),
        bounds_max=(20.0, 20.0, 8.0),
        resolution=1.0,
        start=(2.0, 2.0, 2.0),
        goal=(16.0, 2.0, 2.0),
        cruise_speed_mps=4.0,
        sensor_range_m=8.0,
        max_sim_time_s=30.0,
    )
    class RecordingBackend(VirtualDroneBackend):
        def __init__(self, mission_world):
            self.events = []
            super().__init__(mission_world)
            self.events.clear()

        def reset(self):
            self.events.append("reset")
            return super().reset()

    backend = RecordingBackend(world)
    pipe = NavigationPipeline(
        world=world,
        backend=backend,
        enable_dynamic_replanning=False,
        capture_visuals=False,
    )
    plan = pipe.planner.plan

    def record_plan(start, goal, grid, **kwargs):
        backend.events.append("plan")
        return plan(start, goal, grid, **kwargs)

    pipe.planner.plan = record_plan
    res = pipe.run_mission(intermediate_waypoints=[pickup])

    pickup_idx = next(
        i
        for i, position in enumerate(res.trajectory)
        if sum((a - b) ** 2 for a, b in zip(position, pickup)) ** 0.5
        <= pipe.goal_tolerance_m
    )
    assert res.success
    assert backend.events[:3] == ["plan", "plan", "reset"]
    assert res.route_waypoints == [pickup, world.goal]
    assert pickup in res.initial_path
    assert pickup_idx < len(res.trajectory) - 1
    assert sum((a - b) ** 2 for a, b in zip(res.trajectory[-1], world.goal)) ** 0.5 <= (
        pipe.goal_tolerance_m
    )


def test_mission_stops_safely_if_dynamic_replan_fails():
    world = WorldSpec(
        name="BlockedMission",
        description="A failed dynamic replan must not follow the stale path",
        bounds_min=(0.0, 0.0, 0.0),
        bounds_max=(20.0, 20.0, 8.0),
        resolution=1.0,
        start=(2.0, 2.0, 2.0),
        goal=(16.0, 2.0, 2.0),
        max_sim_time_s=10.0,
    )

    class RecordingBackend(VirtualDroneBackend):
        def __init__(self, mission_world):
            self.move_count = 0
            super().__init__(mission_world)

        def step_towards(self, target, dt):
            self.move_count += 1
            return super().step_towards(target, dt)

    backend = RecordingBackend(world)
    backend.move_count = 0
    pipe = NavigationPipeline(
        world=world,
        backend=backend,
        enable_dynamic_replanning=True,
        capture_visuals=False,
    )
    initial_plan = pipe.planner.plan
    plan_calls = 0

    def fail_replans(start, goal, grid, **kwargs):
        nonlocal plan_calls
        plan_calls += 1
        if plan_calls == 1:
            return initial_plan(start, goal, grid, **kwargs)
        return PlanResult(
            success=False,
            path=[],
            raw_path=[],
            nodes_expanded=1,
            planning_time_ms=1.0,
            path_length_m=0.0,
            message="No safe route",
        )

    pipe.planner.plan = fail_replans
    pipe.collision_checker.check_path = lambda *_: CollisionCheckResult(
        is_blocked=True,
        blocked_waypoint_idx=0,
        blocked_point=world.goal,
        reason="Test obstruction",
        lookahead_checked_m=1.0,
    )

    result = pipe.run_mission()

    assert not result.success
    assert result.termination_reason == "Stopped safely: dynamic replanning failed: No safe route"
    assert backend.move_count == 0


def test_airsim_uses_capped_velocity_commands_for_closed_loop_waypoints():
    world = WorldSpec(
        name="AirSimTimeout",
        description="AirSim movement command timeout test",
        cruise_speed_mps=4.0,
    )
    backend = object.__new__(AirSimBackend)
    backend.world = world
    backend.vehicle_name = ""
    backend._sim_time = 0.0
    backend.speed_mps = 2.0
    backend._airsim = SimpleNamespace(
        DrivetrainType=SimpleNamespace(ForwardOnly=0),
        YawMode=lambda is_rate, yaw_or_rate: (is_rate, yaw_or_rate),
    )
    backend.client = Mock()
    backend.client.moveToPositionAsync.return_value = SimpleNamespace(join=Mock())
    backend.get_drone_state = Mock(return_value=SimpleNamespace(position=(0.0, 0.0, 0.0)))

    backend.step_towards((10.0, 0.0, 0.0), dt=0.25)

    command = backend.client.moveToPositionAsync.call_args
    assert command.args[:4] == (10.0, -0.0, -4.0, 2.0)
    assert command.kwargs["timeout_sec"] >= 10.0 / 2.0 * 4.0 + 2.0
    assert command.kwargs["drivetrain"] == 0
    assert command.kwargs["yaw_mode"] == (False, 0.0)


def test_airsim_reset_repositions_to_requested_pickup_without_scene_reset():
    world = WorldSpec(
        name="AirSimPickup",
        description="AirSim pickup reposition test",
        start=(12.0, 8.0, 3.0),
        goal=(20.0, 18.0, 3.0),
        cruise_speed_mps=2.0,
    )
    backend = object.__new__(AirSimBackend)
    backend.world = world
    backend.vehicle_name = ""
    backend.speed_mps = 2.0
    backend._sim_time = 0.0
    backend._collided = True
    backend._airsim = SimpleNamespace(
        Pose=lambda pt, q: (pt, q), Vector3r=lambda *xyz: xyz,
        to_quaternion=lambda *angles: angles,
    )
    backend.stop_requested = Mock()
    backend.stop_requested.is_set.return_value = False
    backend.client = Mock()
    backend.client.simIsPause.return_value = False
    backend.get_drone_state = Mock(
        return_value=DroneState(position=world.start, timestamp=0.0)
    )
    backend.check_collision = Mock(return_value=(False, float("inf")))

    state = backend.reset()

    backend.client.reset.assert_not_called()
    backend.client.enableApiControl.assert_called_once_with(True, "")
    backend.client.armDisarm.assert_called_once_with(True, "")
    command = backend.client.simSetVehiclePose.call_args
    assert command.args[0][0] == (12.0, -8.0, -1.5)
    backend.client.takeoffAsync.assert_called_once()
    backend.client.moveToPositionAsync.assert_not_called()
    assert state.position == world.start
    assert not backend._collided


def test_airsim_uses_one_continuous_path_command():
    world = WorldSpec(
        name="AirSimContinuous",
        description="AirSim continuous route test",
        start=(0.0, 0.0, 2.0),
        goal=(10.0, 10.0, 2.0),
        cruise_speed_mps=2.0,
    )
    backend = object.__new__(AirSimBackend)
    backend.world = world
    backend.vehicle_name = ""
    backend.speed_mps = 2.0
    backend._sim_time = 0.0
    backend._airsim = SimpleNamespace(
        Vector3r=lambda x, y, z: (x, y, z),
        DrivetrainType=SimpleNamespace(ForwardOnly=0),
        YawMode=lambda is_rate, yaw_or_rate: (is_rate, yaw_or_rate),
    )
    backend.client = Mock()
    backend.stop_requested = Mock()
    backend.stop_requested.is_set.return_value = False
    backend.client.moveOnPathAsync.return_value = SimpleNamespace(
        attach_callback=lambda callback: callback(None), get=Mock()
    )
    backend.get_drone_state = Mock(
        return_value=DroneState(position=world.goal, timestamp=1.0)
    )

    states = backend.follow_path(
        [(0.0, 0.0, 2.0), (5.0, 5.0, 2.0), (10.0, 10.0, 2.0)]
    )

    backend.client.moveOnPathAsync.assert_called_once()
    assert backend.client.moveToPositionAsync.call_count == 0
    assert len(states) == 1


def test_perception_projects_pixels_using_camera_world_rotation():
    angle = np.pi / 2.0
    rotation_world = np.array(
        [
            [np.cos(angle), -np.sin(angle), 0.0],
            [np.sin(angle), np.cos(angle), 0.0],
            [0.0, 0.0, 1.0],
        ]
    )
    frame = CameraFrame(
        rgb=np.zeros((3, 3, 3), dtype=np.uint8),
        depth=np.full((3, 3), 2.0, dtype=np.float32),
        position=(10.0, 10.0, 5.0),
        yaw_rad=0.0,
        fov_deg=60.0,
        max_range_m=10.0,
        timestamp=0.0,
        rotation_world=rotation_world,
    )
    grid = VoxelGrid3D(
        bounds_min=(0.0, 0.0, 0.0),
        bounds_max=(20.0, 20.0, 10.0),
        resolution=1.0,
        inflation_radius_m=1.0,
    )

    output = OpenCVObstacleMapper(min_contour_area_px=0).process_frame(
        frame, grid, update_grid=False
    )

    center_hit = output.world_hit_points[4]
    assert np.allclose(center_hit, (10.0, 12.0, 5.0), atol=1e-5)


def test_airsim_scene_objects_are_converted_to_world_obstacles():
    positions = {
        "TemplateCube_Rounded_124": SimpleNamespace(
            x_val=38.1, y_val=-16.5, z_val=-1.5
        ),
        "Cone_5": SimpleNamespace(x_val=34.5, y_val=-34.4, z_val=-1.7),
    }
    scales = {
        "TemplateCube_Rounded_124": SimpleNamespace(x_val=10.0, y_val=10.0, z_val=5.0),
        "Cone_5": SimpleNamespace(x_val=5.0, y_val=5.0, z_val=5.0),
    }
    client = Mock()
    client.simListSceneObjects.return_value = [
        "Ground",
        "TemplateCube_Rounded_124",
        "Cone_5",
    ]
    client.simGetObjectPose.side_effect = lambda name: SimpleNamespace(
        position=positions[name]
    )
    client.simGetObjectScale.side_effect = lambda name: scales[name]

    obstacles = scene_objects_to_obstacles(client)

    assert [obstacle.obstacle_id for obstacle in obstacles] == [
        "TemplateCube_Rounded_124",
        "Cone_5",
    ]
    assert obstacles[0].center == (38.1, 16.5, 1.5)
    assert obstacles[0].size == (10.0, 10.0, 5.0)
    assert obstacles[0].shape == ObstacleShape.BOX
    assert obstacles[1].center == (34.5, 34.4, 1.7)
    assert obstacles[1].shape == ObstacleShape.CYLINDER


def test_airsim_scene_map_bounds_include_scene_objects_and_drone_position():
    obstacles = [
        Obstacle3D(
            "BlocksCube",
            (35.0, 60.0, 4.0),
            (10.0, 8.0, 6.0),
            initially_known=True,
        )
    ]

    bounds_min, bounds_max = scene_map_bounds(
        obstacles, current_position=(20.0, 30.0, 5.0), margin_m=10.0
    )

    assert bounds_min == (10.0, 20.0, 0.0)
    assert bounds_max == (50.0, 74.0, 12.0)


def test_airsim_scene_map_bounds_include_negative_drone_altitude():
    obstacle = Obstacle3D(
        "Ground-Block",
        (5.0, 5.0, 1.0),
        (2.0, 2.0, 2.0),
    )
    bounds_min, bounds_max = scene_map_bounds(
        [obstacle],
        current_position=(0.0, 0.0, -0.7),
        margin_m=10.0,
    )

    assert bounds_min[2] == -3.7


def test_mission_stops_after_first_collision():
    world = WorldSpec(
        name="CollisionStop",
        description="A collision must stop further waypoint commands",
        bounds_min=(0.0, 0.0, 0.0),
        bounds_max=(20.0, 20.0, 8.0),
        resolution=1.0,
        start=(2.0, 2.0, 2.0),
        goal=(16.0, 2.0, 2.0),
        max_sim_time_s=10.0,
    )

    class CollisionBackend(VirtualDroneBackend):
        def __init__(self, mission_world):
            self.move_count = 0
            super().__init__(mission_world)

        def step_towards(self, target, dt):
            self.move_count += 1
            state = super().step_towards(target, dt)
            self.state.collided = True
            return state

        def check_collision(self):
            if self.move_count:
                return True, 0.0
            return False, float("inf")

    backend = CollisionBackend(world)
    backend.move_count = 0
    result = NavigationPipeline(
        world=world,
        backend=backend,
        enable_dynamic_replanning=False,
        capture_visuals=False,
    ).run_mission()

    assert not result.success
    assert result.collision_count == 1
    assert result.termination_reason == "Collision detected; mission stopped"
    assert backend.move_count == 1


def test_preflight_route_avoids_static_obstacles_visible_on_scenario_map():
    wall = Obstacle3D(
        "Visible-Wall",
        (11.0, 11.0, 4.0),
        (2.0, 8.0, 8.0),
        shape=ObstacleShape.BOX,
        initially_known=False,
    )
    world = WorldSpec(
        name="PreflightMap",
        description="A static obstacle visible on the preflight map",
        bounds_min=(0.0, 0.0, 0.0),
        bounds_max=(24.0, 24.0, 10.0),
        resolution=1.0,
        start=(3.0, 11.0, 4.0),
        goal=(21.0, 11.0, 4.0),
        obstacles=[wall],
    )
    pipe = NavigationPipeline(
        world=world,
        enable_dynamic_replanning=True,
        capture_visuals=False,
        include_unknown_static_obstacles=True,
    )

    plan = pipe.planner.plan(world.start, world.goal, pipe.voxel_grid)

    assert plan.success
    assert not pipe.voxel_grid.line_of_sight_world(world.start, world.goal)
    assert all(
        not pipe.voxel_grid.is_occupied_world(point)
        for point in plan.path
    )


def test_fixed_altitude_planning_keeps_air_sim_route_level():
    world = WorldSpec(
        name="FixedAltitude",
        description="AirSim route stays at one altitude",
        bounds_min=(0.0, 0.0, 0.0),
        bounds_max=(20.0, 20.0, 12.0),
        resolution=1.0,
        start=(2.0, 2.0, 2.0),
        goal=(18.0, 18.0, 2.0),
        cruise_speed_mps=2.0,
    )
    pipe = NavigationPipeline(
        world=world,
        enable_dynamic_replanning=False,
        capture_visuals=False,
        fixed_altitude_m=2.0,
    )

    plan = pipe.planner.plan(world.start, world.goal, pipe.voxel_grid)

    assert plan.success
    assert pipe.voxel_grid.shape[2] == 1
    assert all(point[2] == 2.0 for point in plan.path)
