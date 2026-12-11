from fastapi.testclient import TestClient

from backend.main import (
    MissionRequest,
    _dynamic_replanning_enabled,
    _serialize_mission,
    _world_for_request,
    app,
)
from src.environment.models import Obstacle3D
from src.planning.replanner import MissionResult


client = TestClient(app)


def test_scenarios_endpoint_returns_map_data():
    response = client.get("/api/scenarios")

    assert response.status_code == 200
    scenarios = response.json()
    assert scenarios
    assert scenarios[0]["bounds_min"]
    assert scenarios[0]["bounds_max"]
    assert scenarios[0]["obstacles"]


def test_plan_endpoint_returns_visible_route():
    response = client.post(
        "/api/plan",
        json={
            "scenario_name": "Pop-Up Surprise",
            "start": [3.0, 3.0, 5.0],
            "goal": [36.0, 36.0, 6.0],
            "dynamic_replanning": True,
        },
    )

    assert response.status_code == 200
    payload = response.json()
    assert payload["success"]
    assert payload["path"][0] == [3.0, 3.0, 5.0]
    assert payload["path"][-1] == [36.0, 36.0, 6.0]


def test_unknown_scenario_returns_not_found():
    response = client.post(
        "/api/plan",
        json={
            "scenario_name": "Missing",
            "start": [0.0, 0.0, 0.0],
            "goal": [1.0, 1.0, 1.0],
        },
    )

    assert response.status_code == 404


def test_airsim_status_returns_a_graceful_result():
    response = client.get("/api/airsim/status")

    assert response.status_code == 200
    assert "connected" in response.json()
    assert "message" in response.json()


def test_airsim_missions_always_disable_dynamic_replanning():
    request = MissionRequest(
        scenario_name="Pop-Up Surprise",
        start=[0.0, 0.0, 0.0],
        goal=[10.0, 10.0, 0.0],
        dynamic_replanning=True,
        backend="airsim",
    )

    assert not _dynamic_replanning_enabled(request)


def test_airsim_world_uses_safe_flight_altitude(monkeypatch):
    obstacle = Obstacle3D(
        "Ground-Block",
        (5.0, 5.0, 1.0),
        (2.0, 2.0, 2.0),
    )
    monkeypatch.setattr(
        "backend.main.get_airsim_scene_snapshot",
        lambda: ([obstacle], (0.0, 0.0, -0.7)),
    )
    monkeypatch.setattr(
        "backend.main.scene_map_bounds",
        lambda *_: ((-10.0, -10.0, -4.0), (10.0, 10.0, 12.0)),
    )
    request = MissionRequest(
        scenario_name="Pop-Up Surprise",
        start=[0.0, 0.0, -0.7],
        goal=[10.0, 10.0, -0.7],
        backend="airsim",
    )

    world = _world_for_request(request)

    assert world.start == (0.0, 0.0, 2.0)
    assert world.goal == (10.0, 10.0, 2.0)


def test_mission_response_uses_strict_json_for_unbounded_clearance():
    result = MissionResult(
        scenario_name="Test",
        mode_label="Static A*",
        success=True,
        reached_goal=True,
        collision_count=0,
        total_path_length_m=1.0,
        straight_line_distance_m=1.0,
        navigation_time_s=1.0,
        initial_plan_time_ms=1.0,
        min_clearance_m=float("inf"),
    )

    payload = _serialize_mission(result).model_dump_json()

    assert "Infinity" not in payload
    assert '"min_clearance_m":9999.0' in payload


def test_airsim_live_state_endpoint_is_available():
    response = client.get("/api/airsim/live-state")

    assert response.status_code == 200
    assert response.json()["status"] in {"idle", "running", "complete", "error"}
    assert "route_planned" in response.json()
    assert "objects_detected" in response.json()
    assert "destination_reached" in response.json()
    assert "distance_to_goal_m" in response.json()
