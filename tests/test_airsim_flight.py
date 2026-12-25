"""Regression tests for custom starts, fixed-height routing and collision reporting."""
from threading import Event
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from fastapi.testclient import TestClient

from backend.main import app
from src.environment.models import DroneState, Obstacle3D, WorldSpec
from src.simulation.airsim_backend import AirSimBackend


@pytest.fixture
def scene(monkeypatch):
    block = Obstacle3D("Block", (0, 0, 3), (6, 6, 6))
    monkeypatch.setattr("backend.main.get_airsim_scene_snapshot", lambda: ([block], (0, 9, 2)))
    return dict(scenario_name="AirSim", backend="airsim", start=[-9, 0, 0], goal=[9, 0, 0],
                flight_altitude_m=3)


def test_preview_keeps_custom_endpoints_and_detours(scene):
    response = TestClient(app).post("/api/plan", json=scene)
    assert response.status_code == 200
    result = response.json()
    assert result["success"]
    path = result["path"]
    assert path[0] == [-9, 0, 3]
    assert path[-1] == [9, 0, 3]
    assert all(p[2] == 3 for p in path)
    assert max(abs(p[1]) for p in path) > 4
    assert result["path_length_m"] > 18


@pytest.mark.parametrize(("field", "value"), [
    ("start", [0, 0, 3]), ("goal", [2, 0, 3]), ("start", [-90, 0, 3]), ("goal", [-9, 0, 3]),
])
def test_invalid_endpoint_never_snaps_to_a_different_point(scene, field, value):
    response = TestClient(app).post("/api/plan", json={**scene, field: value})
    assert response.status_code == 422


def test_collision_between_polls_is_latched_once_and_old_impact_ignored():
    backend = object.__new__(AirSimBackend)
    backend.client = Mock()
    backend.vehicle_name = ""
    backend._collided = False
    backend._min_clearance = 2
    backend._collision_stamp = 12
    info = SimpleNamespace(has_collided=False, time_stamp=12, object_name="Cube",
                           position=SimpleNamespace(x_val=1, y_val=4, z_val=-3))
    backend.client.simGetCollisionInfo.return_value = info
    assert backend.check_collision() == (False, 2)
    info.time_stamp = 13
    assert backend.check_collision() == (True, 0)
    assert backend.collision_position == (1, -4, 3)
    info.object_name = "Ground"
    info.time_stamp = 14
    assert backend.check_collision() == (True, 0)
    assert backend.collision_object == "Cube"


def test_single_segment_is_flown_and_contact_stops_motion():
    backend = object.__new__(AirSimBackend)
    backend.client = Mock()
    backend._airsim = Mock()
    backend.world = WorldSpec(name="Short", description="", start=(0, 0, 3), goal=(2, 0, 3))
    backend.vehicle_name = ""
    backend.speed_mps = 2
    backend.stop_requested = Event()
    impact = DroneState(position=(1, 0, 3), collided=True, timestamp=0.5)
    backend.get_drone_state = Mock(return_value=impact)
    assert backend.follow_path([backend.world.goal]) == [impact]
    backend.client.moveOnPathAsync.assert_called_once()
    backend.client.cancelLastTask.assert_called_once()
    backend.client.hoverAsync.assert_called_once()
    assert backend.stop_reason == "Collision detected"


def test_continuation_uses_actual_hover_without_placing_or_taking_off():
    backend = object.__new__(AirSimBackend)
    backend.client = Mock()
    backend.client.simIsPause.return_value = False
    backend.client.getMultirotorState.return_value.landed_state = 1
    backend._airsim = SimpleNamespace(LandedState=SimpleNamespace(Flying=1))
    backend.world = WorldSpec(name="Leg two", description="", start=(53, -33, 3))
    backend.vehicle_name = ""
    backend.stop_requested = Event()
    hovering = DroneState(position=(53.1, -32.9, 3.3))
    backend.get_drone_state = Mock(return_value=hovering)
    assert backend.resume_here() == hovering
    backend.client.simSetVehiclePose.assert_not_called()
    backend.client.takeoffAsync.assert_not_called()
    backend.client.armDisarm.assert_not_called()
    backend.client.reset.assert_not_called()
    backend.client.getMultirotorState.return_value.landed_state = 0
    with pytest.raises(RuntimeError, match="landed"):
        backend.resume_here()


def test_continuation_rejects_stale_flight_id(scene):
    response = TestClient(app).post("/api/plan", json={**scene, "continue_from": "expired"})
    assert response.status_code == 409


def test_preview_routes_through_pickup_at_selected_altitude(scene):
    response = TestClient(app).post("/api/plan", json={**scene, "pickup": [2, 10, 0]})
    assert response.status_code == 200
    route = response.json()
    assert route["success"]
    assert route["path"].count([2, 10, 3]) == 1
    assert route["path"][0] == [-9, 0, 3]
    assert route["path"][-1] == [9, 0, 3]
    assert route["path_length_m"] > 26


@pytest.mark.parametrize("pickup", [[0, 0, 3], [9, 0, 3], [-9, 0, 3], [100, 0, 3]])
def test_preview_rejects_blocked_duplicate_or_outside_pickup(scene, pickup):
    response = TestClient(app).post("/api/plan", json={**scene, "pickup": pickup})
    assert response.status_code == 422


@pytest.mark.parametrize("miss_pickup", [True, False])
def test_pickup_flight_only_continues_after_arrival(monkeypatch, scene, miss_pickup):
    import backend.main as api
    monkeypatch.setattr(api, "_live", api.AirSimLiveStateResponse())
    starts = []
    targets = []

    def connect(self, world):
        self.world = world
        self.client = Mock()
        self._min_clearance = 2
        self.collision_object = ""
        self.collision_position = None
        self.stop_reason = ""
        self._sim_time = 0

    def reset(self):
        starts.append(self.world.start)
        return DroneState(position=self.world.start)

    def follow(self, path, on_state):
        targets.append(path[-1])
        position = self.world.start if miss_pickup else path[-1]
        sample = DroneState(position=position, timestamp=float(len(targets)))
        on_state(sample)
        return [sample]

    monkeypatch.setattr(AirSimBackend, "__init__", connect)
    monkeypatch.setattr(AirSimBackend, "reset", reset)
    monkeypatch.setattr(AirSimBackend, "follow_path", follow)
    monkeypatch.setattr(AirSimBackend, "check_collision", lambda self: (False, 2))
    client = TestClient(app)
    payload = {**scene, "pickup": [2, 10, 0]}
    preview = client.post("/api/plan", json=payload).json()
    result = client.post("/api/missions", json=payload).json()
    live = client.get("/api/airsim/live-state").json()
    assert starts == [(-9, 0, 3)]
    assert live["path"] == preview["path"] == result["initial_path"]
    assert live["pickup"] == [2, 10, 3]
    assert live["pickup_reached"] == result["success"] == (not miss_pickup)
    if miss_pickup:
        assert targets == [(2, 10, 3)]
        assert "Pickup not reached" in result["termination_reason"]
    else:
        assert targets == [(2, 10, 3), (9, 0, 3)]
        assert live["leg_indices"] == [0, 2]

