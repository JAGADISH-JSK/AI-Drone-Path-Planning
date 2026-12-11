"""Interactive 3D & 2D autonomous drone mission simulator with real-time animated flight."""

from __future__ import annotations

import math
import time
import cv2
import numpy as np
import pandas as pd
import plotly.graph_objects as go
import streamlit as st

from src.environment.models import MissionStep, Obstacle3D, ObstacleShape, WorldSpec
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


@st.cache_data(max_entries=16, show_spinner=False)
def _run_cached_mission(
    scenario_name: str,
    start: tuple[float, float, float],
    goal: tuple[float, float, float],
    enable_dynamic: bool,
    inject_enabled: bool,
    inj_x: float,
    inj_y: float,
    inj_z: float,
    inj_t: float,
) -> tuple[WorldSpec, MissionResult]:
    world = clone_scenario(scenario_name)
    world.start = start
    world.goal = goal
    injections = None
    if inject_enabled:
        injections = [
            (
                inj_t,
                Obstacle3D(
                    obstacle_id="Injected-Hazard",
                    center=(inj_x, inj_y, inj_z),
                    size=(3.2, 3.2, 6.0),
                    shape=ObstacleShape.BOX,
                    is_dynamic=True,
                    appear_time=inj_t,
                    color="#dc2626",
                    initially_known=False,
                ),
            )
        ]
    pipeline = NavigationPipeline(
        world=world,
        enable_dynamic_replanning=enable_dynamic,
        capture_visuals=True,
        include_unknown_static_obstacles=True,
    )
    result = pipeline.run_mission(midflight_injections=injections)
    return world, result


@st.cache_data(ttl=5, max_entries=2, show_spinner=False)
def _load_airsim_scene_snapshot() -> tuple[
    tuple[Obstacle3D, ...], tuple[float, float, float]
]:
    obstacles, position = get_airsim_scene_snapshot()
    return tuple(obstacles), position


@st.cache_data(max_entries=32, show_spinner=False)
def _plan_route_preview(
    scenario_name: str,
    start: tuple[float, float, float],
    goal: tuple[float, float, float],
    scene_obstacles: tuple[Obstacle3D, ...] | None = None,
    scene_bounds: tuple[
        tuple[float, float, float], tuple[float, float, float]
    ] | None = None,
    waypoint_spacing_m: float = 1.5,
) -> tuple[bool, list[tuple[float, float, float]], str]:
    world = clone_scenario(scenario_name)
    world.start = start
    world.goal = goal
    if scene_obstacles is not None:
        world.obstacles = list(scene_obstacles)
    if scene_bounds is not None:
        world.bounds_min, world.bounds_max = scene_bounds
    grid = VoxelGrid3D(
        bounds_min=world.bounds_min,
        bounds_max=world.bounds_max,
        resolution=world.resolution,
        inflation_radius_m=world.drone_radius + 1.0,
    )
    map_obstacles = [
        obstacle
        for obstacle in world.obstacles
        if obstacle.initially_known or not obstacle.is_dynamic
    ]
    grid.stamp_obstacles(map_obstacles, t=0.0, include_unknown=True, value=1)
    planner = AStar3DPlanner(connectivity=26, heuristic_weight=1.0)
    plan = planner.plan(
        start, goal, grid, subdivide_max_step_m=waypoint_spacing_m
    )
    if not plan.success:
        return False, [], plan.message
    return True, plan.path, "A* planned a route from the pickup point to the destination."


def _apply_area_map_selection() -> None:
    chart_state = st.session_state.get("mission_area_map", {})
    points = chart_state.get("selection", {}).get("points", [])
    if not points:
        return

    scenario_name = st.session_state.get("mission_scenario")
    catalog = get_scenario_catalog()
    if scenario_name not in catalog:
        return
    world = catalog[scenario_name]
    bounds = st.session_state.get("mission_area_bounds")
    bounds_min, bounds_max = bounds if bounds is not None else (
        world.bounds_min,
        world.bounds_max,
    )
    endpoints_by_scenario = st.session_state.applied_mission_endpoints
    current = endpoints_by_scenario.get(scenario_name, (world.start, world.goal))
    if len(current) == 3:
        current = (current[1], current[2])
    endpoints = list(current)

    point = points[-1]
    resolution = world.resolution
    ix = int(np.clip(math.floor((float(point["x"]) - bounds_min[0]) / resolution), 0, 10**6))
    iy = int(np.clip(math.floor((float(point["y"]) - bounds_min[1]) / resolution), 0, 10**6))
    x = float(bounds_min[0] + (ix + 0.5) * resolution)
    y = float(bounds_min[1] + (iy + 0.5) * resolution)

    role = st.session_state.get("waypoint_to_place", "Pickup / Start")
    role_index = {"Pickup / Start": 0, "Destination": 1}[role]
    endpoints[role_index] = (x, y, endpoints[role_index][2])
    endpoints_by_scenario[scenario_name] = tuple(endpoints)

    widget_prefix = ("source", "destination")[role_index]
    st.session_state[f"{widget_prefix}_x_{scenario_name}"] = x
    st.session_state[f"{widget_prefix}_y_{scenario_name}"] = y


def _build_area_map(
    world: WorldSpec,
    start: tuple[float, float, float],
    goal: tuple[float, float, float],
    route: list[tuple[float, float, float]],
) -> go.Figure:
    fig = go.Figure()
    nx = int(math.ceil((world.bounds_max[0] - world.bounds_min[0]) / world.resolution))
    ny = int(math.ceil((world.bounds_max[1] - world.bounds_min[1]) / world.resolution))
    xs = world.bounds_min[0] + (np.arange(nx) + 0.5) * world.resolution
    ys = world.bounds_min[1] + (np.arange(ny) + 0.5) * world.resolution
    grid_x, grid_y = np.meshgrid(xs, ys, indexing="ij")
    fig.add_trace(
        go.Scattergl(
            x=grid_x.ravel(),
            y=grid_y.ravel(),
            mode="markers",
            marker=dict(size=10, color="rgba(100, 116, 139, 0.24)"),
            hovertemplate="Set waypoint at X=%{x:.1f}, Y=%{y:.1f}<extra></extra>",
            name="Selectable map cells",
            showlegend=False,
        )
    )

    shapes = []
    for obstacle in world.obstacles:
        cx, cy, _ = obstacle.center
        hx, hy, _ = obstacle.half_extents()
        shape = {
            "type": "circle" if obstacle.shape == ObstacleShape.SPHERE else "rect",
            "x0": cx - hx,
            "y0": cy - hy,
            "x1": cx + hx,
            "y1": cy + hy,
            "fillcolor": obstacle.color,
            "opacity": 0.25 if obstacle.is_dynamic else 0.4,
            "line": {
                "color": obstacle.color,
                "width": 2,
                "dash": "dash" if obstacle.is_dynamic else "solid",
            },
        }
        shapes.append(shape)
    fig.update_layout(shapes=shapes)

    if route:
        points = np.asarray(route)
        fig.add_trace(
            go.Scatter(
                x=points[:, 0],
                y=points[:, 1],
                mode="lines",
                line=dict(color="#16a34a", width=5),
                customdata=points[:, 2],
                hovertemplate=(
                    "Route altitude: %{customdata:.1f} m"
                    "<extra>Planned A* route</extra>"
                ),
                name="Planned A* route",
            )
        )

    fig.add_trace(
        go.Scatter(
            x=[start[0], goal[0]],
            y=[start[1], goal[1]],
            mode="markers+text",
            text=["Pickup / Start", "Destination"],
            textposition="top center",
            marker=dict(
                size=[13, 14],
                color=["#2563eb", "#f59e0b"],
                symbol=["circle", "star"],
            ),
            name="Mission points",
        )
    )
    fig.update_layout(
        height=520,
        clickmode="event+select",
        dragmode=False,
        margin=dict(l=10, r=10, t=20, b=10),
        xaxis=dict(
            title="X (m)",
            range=[world.bounds_min[0], world.bounds_max[0]],
            dtick=max(1, int(5 / world.resolution)),
            scaleanchor="y",
            scaleratio=1,
        ),
        yaxis=dict(
            title="Y (m)",
            range=[world.bounds_min[1], world.bounds_max[1]],
            dtick=max(1, int(5 / world.resolution)),
        ),
        legend=dict(orientation="h", yanchor="bottom", y=1.01, xanchor="left", x=0),
    )
    return fig


def _add_box_mesh(fig: go.Figure, center, size, color: str, name: str, opacity: float = 0.45) -> None:
    cx, cy, cz = center
    hx, hy, hz = size[0] / 2.0, size[1] / 2.0, size[2] / 2.0
    x = [cx - hx, cx + hx, cx + hx, cx - hx, cx - hx, cx + hx, cx + hx, cx - hx]
    y = [cy - hy, cy - hy, cy + hy, cy + hy, cy - hy, cy - hy, cy + hy, cy + hy]
    z = [cz - hz, cz - hz, cz - hz, cz - hz, cz + hz, cz + hz, cz + hz, cz + hz]
    i = [7, 0, 0, 0, 4, 4, 6, 6, 4, 0, 3, 2]
    j = [3, 4, 1, 2, 5, 6, 5, 2, 0, 1, 6, 3]
    k = [0, 7, 2, 3, 6, 7, 1, 1, 5, 5, 7, 6]
    fig.add_trace(
        go.Mesh3d(
            x=x, y=y, z=z, i=i, j=j, k=k,
            color=color, opacity=opacity, name=name, hoverinfo="name", showlegend=False,
        )
    )


def _add_cylinder_mesh(fig: go.Figure, center, size, color: str, name: str, opacity: float = 0.65) -> None:
    cx, cy, cz = center
    r = max(size[0], size[1]) / 2.0
    hz = size[2] / 2.0
    n = 14
    theta = np.linspace(0, 2 * np.pi, n, endpoint=False)
    xb = cx + r * np.cos(theta)
    yb = cy + r * np.sin(theta)
    x = np.concatenate([xb, xb])
    y = np.concatenate([yb, yb])
    z = np.concatenate([np.full(n, cz - hz), np.full(n, cz + hz)])

    i_idx, j_idx, k_idx = [], [], []
    for idx in range(n):
        nxt = (idx + 1) % n
        i_idx.extend([idx, nxt])
        j_idx.extend([nxt, nxt + n])
        k_idx.extend([idx + n, idx + n])
    fig.add_trace(
        go.Mesh3d(
            x=x, y=y, z=z, i=i_idx, j=j_idx, k=k_idx,
            color=color, opacity=opacity, name=name, hoverinfo="name", showlegend=False,
        )
    )


def _add_sphere_mesh(fig: go.Figure, center, size, color: str, name: str, opacity: float = 0.72) -> None:
    cx, cy, cz = center
    r = max(size) / 2.0
    phi = np.linspace(0, np.pi, 9)
    theta = np.linspace(0, 2 * np.pi, 14)
    pp, tt = np.meshgrid(phi, theta)
    x = (cx + r * np.sin(pp) * np.cos(tt)).flatten()
    y = (cy + r * np.sin(pp) * np.sin(tt)).flatten()
    z = (cz + r * np.cos(pp)).flatten()
    fig.add_trace(
        go.Mesh3d(
            x=x, y=y, z=z, alphahull=0,
            color=color, opacity=opacity, name=name, hoverinfo="name", showlegend=False,
        )
    )


def _add_quadcopter_and_fov(
    fig: go.Figure,
    pos: tuple[float, float, float],
    yaw_rad: float,
    fov_deg: float,
    collided: bool,
) -> None:
    """Render an intuitive 3D X-quadcopter drone + forward camera FOV pyramid."""
    px, py, pz = pos
    arm = 0.95
    cy, sy = math.cos(yaw_rad), math.sin(yaw_rad)

    def rot(lx: float, ly: float, lz: float = 0.0) -> tuple[float, float, float]:
        return (px + lx * cy - ly * sy, py + lx * sy + ly * cy, pz + lz)

    # X-frame arms
    fl = rot(arm * 0.7, arm * 0.7)
    fr = rot(arm * 0.7, -arm * 0.7)
    rl = rot(-arm * 0.7, arm * 0.7)
    rr = rot(-arm * 0.7, -arm * 0.7)
    nose = rot(arm * 1.15, 0.0)

    fig.add_trace(
        go.Scatter3d(
            x=[fl[0], rr[0], None, fr[0], rl[0], None, px, nose[0]],
            y=[fl[1], rr[1], None, fr[1], rl[1], None, py, nose[1]],
            z=[fl[2], rr[2], None, fr[2], rl[2], None, pz, nose[2]],
            mode="lines",
            line=dict(color="#ef4444" if collided else "#0f172a", width=6),
            name="Drone frame",
            showlegend=False,
        )
    )
    # 4 rotors + center body
    fig.add_trace(
        go.Scatter3d(
            x=[fl[0], fr[0], rl[0], rr[0], px],
            y=[fl[1], fr[1], rl[1], rr[1], py],
            z=[fl[2], fr[2], rl[2], rr[2], pz],
            mode="markers",
            marker=dict(
                size=[7, 7, 7, 7, 9],
                color=["#22d3ee", "#22d3ee", "#6366f1", "#6366f1", "#ef4444" if collided else "#10b981"],
            ),
            name="Drone",
        )
    )

    # Forward camera FOV pyramid (6m visual sensor cone)
    cone_d = 6.5
    half_w = cone_d * math.tan(math.radians(fov_deg * 0.45))
    half_h = half_w * 0.65
    c1 = rot(cone_d, half_w, half_h)
    c2 = rot(cone_d, -half_w, half_h)
    c3 = rot(cone_d, -half_w, -half_h)
    c4 = rot(cone_d, half_w, -half_h)
    fig.add_trace(
        go.Scatter3d(
            x=[px, c1[0], None, px, c2[0], None, px, c3[0], None, px, c4[0], None, c1[0], c2[0], c3[0], c4[0], c1[0]],
            y=[py, c1[1], None, py, c2[1], None, py, c3[1], None, py, c4[1], None, c1[1], c2[1], c3[1], c4[1], c1[1]],
            z=[pz, c1[2], None, pz, c2[2], None, pz, c3[2], None, pz, c4[2], None, c1[2], c2[2], c3[2], c4[2], c1[2]],
            mode="lines",
            line=dict(color="rgba(14, 165, 233, 0.55)", width=2),
            name="Camera FOV",
        )
    )


def _build_3d_scene(world: WorldSpec, result: MissionResult, step_idx: int) -> go.Figure:
    fig = go.Figure()
    step = result.steps[step_idx]
    t_now = step.timestamp

    # Render active obstacles with true 3D shapes
    for obs in world.obstacles:
        if obs.obstacle_id in step.obstacle_positions:
            pos = step.obstacle_positions[obs.obstacle_id]
            label = f"{obs.obstacle_id} ({'Dynamic' if obs.is_dynamic else 'Static'})"
            opacity = 0.72 if obs.is_dynamic else 0.46
            if obs.shape == ObstacleShape.CYLINDER:
                _add_cylinder_mesh(fig, pos, obs.size, obs.color, label, opacity=opacity)
            elif obs.shape == ObstacleShape.SPHERE:
                _add_sphere_mesh(fig, pos, obs.size, obs.color, label, opacity=opacity)
            else:
                _add_box_mesh(fig, pos, obs.size, obs.color, label, opacity=opacity)

    # Render any dynamically injected hazard if present
    known_ids = {o.obstacle_id for o in world.obstacles}
    for oid, pos in step.obstacle_positions.items():
        if oid not in known_ids:
            _add_box_mesh(fig, pos, (3.2, 3.2, 6.0), "#dc2626", oid, opacity=0.78)

    # Initial planned A* path
    if result.initial_path:
        ip = np.asarray(result.initial_path)
        fig.add_trace(
            go.Scatter3d(
                x=ip[:, 0], y=ip[:, 1], z=ip[:, 2],
                mode="lines",
                line=dict(color="#16a34a", width=4),
                name="Initial A* route",
            )
        )

    # Flown trajectory up to current step
    tr = np.asarray(result.trajectory[: step_idx + 2])
    fig.add_trace(
        go.Scatter3d(
            x=tr[:, 0], y=tr[:, 1], z=tr[:, 2],
            mode="lines",
            line=dict(color="#4f46e5", width=6),
            name="Flown trajectory",
        )
    )

    # Current active remaining planned route
    if step.active_path:
        ap = np.asarray(step.active_path)
        fig.add_trace(
            go.Scatter3d(
                x=ap[:, 0], y=ap[:, 1], z=ap[:, 2],
                mode="lines+markers",
                line=dict(color="#22c55e", width=4),
                marker=dict(size=3, color="#22c55e"),
                name="Active A* plan",
            )
        )

    # Replan markers up to current time
    past_replans = [e for e in result.replan_events if e.timestamp <= t_now + 1e-6]
    if past_replans:
        rp = np.asarray([e.drone_position for e in past_replans])
        fig.add_trace(
            go.Scatter3d(
                x=rp[:, 0], y=rp[:, 1], z=rp[:, 2],
                mode="markers",
                marker=dict(size=7, color="#ef4444", symbol="diamond"),
                name="Replan point",
            )
        )

    # Pickup/start and destination markers
    fig.add_trace(
        go.Scatter3d(
            x=[world.start[0]], y=[world.start[1]], z=[world.start[2]],
            mode="markers+text",
            marker=dict(size=7, color="#10b981"),
            text=["Pickup / Start"],
            name="Pickup / Start",
        )
    )
    fig.add_trace(
        go.Scatter3d(
            x=[world.goal[0]], y=[world.goal[1]], z=[world.goal[2]],
            mode="markers", marker=dict(size=9, color="#f59e0b", symbol="cross"), name="Goal",
        )
    )
    # 3D Quadcopter Drone + Camera FOV
    _add_quadcopter_and_fov(
        fig,
        step.drone_state.position,
        step.drone_state.yaw_rad,
        world.sensor_fov_deg,
        step.drone_state.collided,
    )

    fig.update_layout(
        height=500,
        uirevision="drone_3d_camera",
        margin=dict(l=0, r=0, t=24, b=0),
        scene=dict(
            xaxis=dict(title="X (m)", range=[world.bounds_min[0], world.bounds_max[0]]),
            yaxis=dict(title="Y (m)", range=[world.bounds_min[1], world.bounds_max[1]]),
            zaxis=dict(title="Z (m)", range=[world.bounds_min[2], world.bounds_max[2]]),
            aspectmode="manual",
            aspectratio=dict(x=1.0, y=1.0, z=0.45),
        ),
        legend=dict(orientation="h", yanchor="bottom", y=1.01, xanchor="left", x=0),
    )
    return fig


def _build_2d_slice(world: WorldSpec, result: MissionResult, step_idx: int) -> go.Figure:
    fig = go.Figure()
    step = result.steps[step_idx]
    t_now = step.timestamp

    known_ids = {o.obstacle_id for o in world.obstacles}
    for obs in world.obstacles:
        if obs.obstacle_id not in step.obstacle_positions:
            continue
        pos = step.obstacle_positions[obs.obstacle_id]
        hx, hy, _ = obs.half_extents()
        if obs.shape == ObstacleShape.BOX:
            fig.add_shape(
                type="rect",
                x0=pos[0] - hx, y0=pos[1] - hy, x1=pos[0] + hx, y1=pos[1] + hy,
                fillcolor=obs.color, opacity=0.48, line=dict(color=obs.color, width=1.5),
            )
        else:
            r = max(hx, hy)
            fig.add_shape(
                type="circle",
                x0=pos[0] - r, y0=pos[1] - r, x1=pos[0] + r, y1=pos[1] + r,
                fillcolor=obs.color, opacity=0.48, line=dict(color=obs.color, width=1.5),
            )
    for oid, pos in step.obstacle_positions.items():
        if oid not in known_ids:
            fig.add_shape(
                type="rect",
                x0=pos[0] - 1.6, y0=pos[1] - 1.6, x1=pos[0] + 1.6, y1=pos[1] + 1.6,
                fillcolor="#dc2626", opacity=0.65, line=dict(color="#dc2626", width=2),
            )

    if result.initial_path:
        ip = np.asarray(result.initial_path)
        fig.add_trace(
            go.Scatter(
                x=ip[:, 0], y=ip[:, 1], mode="lines",
                line=dict(color="#16a34a", width=4),
                name="Initial A*",
            )
        )

    tr = np.asarray(result.trajectory[: step_idx + 2])
    fig.add_trace(
        go.Scatter(
            x=tr[:, 0], y=tr[:, 1], mode="lines",
            line=dict(color="#4f46e5", width=3.5),
            name="Flown path",
        )
    )

    if step.active_path:
        ap = np.asarray(step.active_path)
        fig.add_trace(
            go.Scatter(
                x=ap[:, 0], y=ap[:, 1], mode="lines",
                line=dict(color="#22c55e", width=3),
                name="Active plan",
            )
        )

    past_replans = [e for e in result.replan_events if e.timestamp <= t_now + 1e-6]
    if past_replans:
        rp = np.asarray([e.drone_position for e in past_replans])
        fig.add_trace(
            go.Scatter(
                x=rp[:, 0], y=rp[:, 1], mode="markers",
                marker=dict(size=9, color="#ef4444", symbol="triangle-up"),
                name="Replan",
            )
        )

    dp = step.drone_state.position
    fig.add_trace(
        go.Scatter(
            x=[world.start[0], world.goal[0], dp[0]],
            y=[world.start[1], world.goal[1], dp[1]],
            mode="markers+text",
            text=["Pickup / Start", "Destination", "Drone"],
            textposition="top center",
            marker=dict(size=[10, 12, 11], color=["#10b981", "#f59e0b", "#0ea5e9"]),
            showlegend=False,
        )
    )
    fig.update_layout(
        height=500,
        uirevision="drone_2d_slice",
        margin=dict(l=10, r=10, t=24, b=10),
        xaxis=dict(title="X (m)", range=[world.bounds_min[0], world.bounds_max[0]], scaleanchor="y", scaleratio=1),
        yaxis=dict(title="Y (m)", range=[world.bounds_min[1], world.bounds_max[1]]),
        legend=dict(orientation="h", yanchor="bottom", y=1.01, xanchor="left", x=0),
    )
    return fig


def _explain_step(step: MissionStep, is_last: bool, result: MissionResult) -> tuple[str, str]:
    """Return (level, explanation) describing what the drone AI is doing right now."""
    if step.drone_state.collided:
        return (
            "error",
            f"t = {step.timestamp:.2f}s — Collision occurred; the mission did not reach the destination safely.",
        )
    if step.replanned_this_step:
        matching = [e for e in result.replan_events if e.step_index == step.step_index]
        detail = matching[0].reason if matching else "Obstacle blocked planned path"
        lat = f"{matching[0].replan_time_ms:.1f} ms" if matching else ""
        return (
            "warning",
            f"t = {step.timestamp:.2f}s — DYNAMIC REPLAN ({lat}): {detail}. A* generated a new collision-free 3D detour!",
        )
    if is_last and result.success:
        return (
            "success",
            f"t = {step.timestamp:.2f}s — Destination reached safely with 0 collisions! Total flown distance: {result.total_path_length_m:.2f} m.",
        )
    if step.detected_obstacles:
        nearest = step.detected_obstacles[0]
        return (
            "info",
            f"t = {step.timestamp:.2f}s — OpenCV depth camera sees {len(step.detected_obstacles)} obstacle(s) ahead (nearest: {nearest.min_distance_m:.1f} m, {nearest.severity}). Updating 3D voxel map.",
        )
    return (
        "info",
        f"t = {step.timestamp:.2f}s — Corridor ahead is clear. Drone cruising along active 3D A* trajectory toward goal.",
    )


def _render_frame(world: WorldSpec, result: MissionResult, step_idx: int, key_suffix: str) -> None:
    current_step = result.steps[step_idx]
    is_last = step_idx == len(result.steps) - 1
    level, msg = _explain_step(current_step, is_last, result)

    if level == "success":
        st.success(msg, title="Mission step status")
    elif level == "warning":
        st.warning(msg, title="Dynamic obstacle avoidance active")
    elif level == "error":
        st.error(msg, title="Collision detected")
    else:
        st.info(msg, title="Autonomous flight telemetry")

    col_3d, col_2d = st.columns([1.2, 1.0])
    with col_3d:
        with st.container(border=True):
            st.subheader("3D navigation space (drag to rotate)")
            fig_3d = _build_3d_scene(world, result, step_idx)
            st.plotly_chart(fig_3d, width="stretch", key=f"plot3d_{key_suffix}")

    with col_2d:
        with st.container(border=True):
            st.subheader("Top-down 2D slice")
            fig_2d = _build_2d_slice(world, result, step_idx)
            st.plotly_chart(fig_2d, width="stretch", key=f"plot2d_{key_suffix}")

    col_cam, col_tel = st.columns([1.2, 1.0])
    with col_cam:
        with st.container(border=True):
            st.subheader(f"OpenCV onboard perception (t = {current_step.timestamp:.2f}s)")
            c1, c2 = st.columns(2)
            with c1:
                if current_step.annotated_bgr is not None:
                    rgb_view = cv2.cvtColor(current_step.annotated_bgr, cv2.COLOR_BGR2RGB)
                    st.image(
                        rgb_view,
                        caption="Annotated RGB obstacle detection",
                        alt="Forward RGB camera view with OpenCV bounding boxes",
                        width="stretch",
                    )
            with c2:
                if current_step.depth_colormap_bgr is not None:
                    depth_rgb = cv2.cvtColor(current_step.depth_colormap_bgr, cv2.COLOR_BGR2RGB)
                    st.image(
                        depth_rgb,
                        caption="Metric depth map (TURBO colormap)",
                        alt="Simulated depth sensor colormap",
                        width="stretch",
                    )

            if current_step.detected_obstacles:
                obs_rows = [
                    {
                        "Severity": d.severity,
                        "Min distance (m)": round(d.min_distance_m, 2),
                        "Mean distance (m)": round(d.mean_distance_m, 2),
                        "World X": round(d.world_centroid[0], 1),
                        "World Y": round(d.world_centroid[1], 1),
                        "World Z": round(d.world_centroid[2], 1),
                    }
                    for d in current_step.detected_obstacles
                ]
                st.dataframe(
                    pd.DataFrame(obs_rows),
                    hide_index=True,
                    width="stretch",
                    alt="Obstacles detected in current OpenCV camera frame",
                )
            else:
                st.caption("No above-ground obstacles detected within sensor frustum at this step.")

    with col_tel:
        with st.container(border=True):
            st.subheader("Dynamic replanning event log")
            visible_replans = [e for e in result.replan_events if e.timestamp <= current_step.timestamp + 1e-6]
            if visible_replans:
                replan_df = pd.DataFrame(
                    [
                        {
                            "Time (s)": round(e.timestamp, 2),
                            "Step": e.step_index,
                            "Latency (ms)": round(e.replan_time_ms, 2),
                            "Waypoints": f"{e.old_remaining_waypoints} -> {e.new_waypoints}",
                            "Trigger reason": e.reason,
                        }
                        for e in visible_replans
                    ]
                )
                st.dataframe(
                    replan_df,
                    hide_index=True,
                    width="stretch",
                    alt="Dynamic A* replanning events log",
                )
            else:
                st.info(
                    "No dynamic replans triggered up to this timestamp.",
                    title="Path remained clear",
                )


st.title("AI-based drone path planning and obstacle avoidance")
st.caption("Watch the 3D quadcopter find a path, detect obstacles via OpenCV, replan in real time, and reach the goal.")

if "applied_mission_endpoints" not in st.session_state:
    st.session_state.applied_mission_endpoints = {}

catalog = get_scenario_catalog()
scenario_names = list(catalog.keys())
selected_backend = st.session_state.get("mission_backend_choice", "Virtual 3D")
airsim_ok, airsim_msg = check_airsim_status()
scene_obstacles: tuple[Obstacle3D, ...] | None = None
scene_position: tuple[float, float, float] | None = None
scene_bounds: tuple[
    tuple[float, float, float], tuple[float, float, float]
] | None = None
scene_map_error: str | None = None
if selected_backend == "Microsoft AirSim" and airsim_ok:
    try:
        with st.spinner("Reading Blocks objects and the current drone position..."):
            scene_obstacles, scene_position = _load_airsim_scene_snapshot()
        scene_bounds = scene_map_bounds(list(scene_obstacles), scene_position)
    except (RuntimeError, ValueError) as exc:
        scene_map_error = str(exc)

for scenario_name, endpoints in list(st.session_state.applied_mission_endpoints.items()):
    if len(endpoints) == 3:
        start, goal = endpoints[1], endpoints[2]
        st.session_state.applied_mission_endpoints[scenario_name] = (start, goal)
        for prefix, endpoint in (("source", start), ("destination", goal)):
            for axis, value in zip(("x", "y", "z"), endpoint):
                st.session_state[f"{prefix}_{axis}_{scenario_name}"] = value

with st.sidebar:
    st.subheader("Simulation controls")
    selected_scenario = st.selectbox(
        "Scenario", scenario_names, index=0, key="mission_scenario"
    )
    scenario_defaults = catalog[selected_scenario]
    coordinate_bounds_min, coordinate_bounds_max = (
        scene_bounds
        if selected_backend == "Microsoft AirSim" and scene_bounds is not None
        else (scenario_defaults.bounds_min, scenario_defaults.bounds_max)
    )
    coordinate_start_default = (
        scene_position
        if selected_backend == "Microsoft AirSim" and scene_position is not None
        else scenario_defaults.start
    )
    coordinate_goal_default = tuple(
        float(
            np.clip(
                scenario_defaults.goal[axis],
                coordinate_bounds_min[axis],
                coordinate_bounds_max[axis] - 0.001,
            )
        )
        for axis in range(3)
    )
    previous_backend = st.session_state.get("last_mission_backend_choice")
    if previous_backend is not None and previous_backend != selected_backend:
        reset_start = (
            coordinate_start_default
            if selected_backend == "Microsoft AirSim"
            else scenario_defaults.start
        )
        reset_goal = (
            coordinate_goal_default
            if selected_backend == "Microsoft AirSim"
            else scenario_defaults.goal
        )
        st.session_state.applied_mission_endpoints[selected_scenario] = (
            reset_start,
            reset_goal,
        )
        for prefix, endpoint in (("source", reset_start), ("destination", reset_goal)):
            for axis, value in zip(("x", "y", "z"), endpoint):
                st.session_state[f"{prefix}_{axis}_{selected_scenario}"] = value
    st.session_state.last_mission_backend_choice = selected_backend
    for prefix, endpoint in (
        ("source", coordinate_start_default),
        ("destination", coordinate_goal_default),
    ):
        for axis, value in zip(("x", "y", "z"), endpoint):
            widget_key = f"{prefix}_{axis}_{selected_scenario}"
            if widget_key not in st.session_state:
                st.session_state[widget_key] = value
    with st.form("mission_endpoints", border=True):
        st.caption("The pickup point is the drone's starting position.")
        source_column, destination_column = st.columns(2)
        with source_column:
            st.markdown("**Pickup / Start**")
            source_x = st.number_input(
                "Pickup / Start X (m)",
                min_value=float(coordinate_bounds_min[0]),
                max_value=float(coordinate_bounds_max[0] - 0.001),
                step=float(scenario_defaults.resolution),
                key=f"source_x_{selected_scenario}",
            )
            source_y = st.number_input(
                "Pickup / Start Y (m)",
                min_value=float(coordinate_bounds_min[1]),
                max_value=float(coordinate_bounds_max[1] - 0.001),
                step=float(scenario_defaults.resolution),
                key=f"source_y_{selected_scenario}",
            )
            source_z = st.number_input(
                "Pickup / Start Z (m)",
                min_value=float(coordinate_bounds_min[2]),
                max_value=float(coordinate_bounds_max[2] - 0.001),
                step=float(scenario_defaults.resolution),
                key=f"source_z_{selected_scenario}",
            )
        with destination_column:
            st.markdown("**Destination**")
            destination_x = st.number_input(
                "Destination X (m)",
                min_value=float(coordinate_bounds_min[0]),
                max_value=float(coordinate_bounds_max[0] - 0.001),
                step=float(scenario_defaults.resolution),
                key=f"destination_x_{selected_scenario}",
            )
            destination_y = st.number_input(
                "Destination Y (m)",
                min_value=float(coordinate_bounds_min[1]),
                max_value=float(coordinate_bounds_max[1] - 0.001),
                step=float(scenario_defaults.resolution),
                key=f"destination_y_{selected_scenario}",
            )
            destination_z = st.number_input(
                "Destination Z (m)",
                min_value=float(coordinate_bounds_min[2]),
                max_value=float(coordinate_bounds_max[2] - 0.001),
                step=float(scenario_defaults.resolution),
                key=f"destination_z_{selected_scenario}",
            )
        endpoints_submitted = st.form_submit_button("Apply coordinates", width="stretch")

    mission_endpoints = st.session_state.applied_mission_endpoints
    if endpoints_submitted:
        mission_endpoints[selected_scenario] = (
            (source_x, source_y, source_z),
            (destination_x, destination_y, destination_z),
        )
    defaults = (coordinate_start_default, coordinate_goal_default)
    endpoints = mission_endpoints.get(selected_scenario, defaults)
    start, goal = endpoints

    planner_mode = st.segmented_control(
        "Navigation mode",
        ["Dynamic A* + OpenCV", "Static A* (Baseline)"],
        default="Dynamic A* + OpenCV",
    )
    backend_choice = st.segmented_control(
        "Simulation backend",
        ["Virtual 3D", "Microsoft AirSim"],
        default="Virtual 3D",
        key="mission_backend_choice",
    )

    if backend_choice == "Microsoft AirSim":
        if airsim_ok:
            st.success(airsim_msg, title="AirSim connected")
            if scene_map_error is not None:
                st.error(scene_map_error, title="Could not read the AirSim scene map")
        else:
            st.warning(airsim_msg, title="AirSim server not detected")

    with st.container(border=True):
        inject_obs = st.toggle("Inject unexpected mid-flight obstacle", value=False)
        inj_x = st.slider("Obstacle X (m)", 8.0, 34.0, 18.0, 1.0, disabled=not inject_obs)
        inj_y = st.slider("Obstacle Y (m)", 8.0, 34.0, 18.0, 1.0, disabled=not inject_obs)
        inj_z = st.slider("Obstacle Z (m)", 2.0, 9.0, 5.0, 0.5, disabled=not inject_obs)
        inj_t = st.slider("Appear time (s)", 0.5, 8.0, 2.0, 0.5, disabled=not inject_obs)

enable_dyn = planner_mode == "Dynamic A* + OpenCV"

world = clone_scenario(selected_scenario)
world.start = start
world.goal = goal
if backend_choice == "Microsoft AirSim" and scene_obstacles is not None:
    world.obstacles = list(scene_obstacles)
    world.bounds_min, world.bounds_max = scene_bounds
st.session_state.mission_area_bounds = (world.bounds_min, world.bounds_max)
preview_ok, preview_path, preview_message = _plan_route_preview(
    selected_scenario,
    start,
    goal,
    scene_obstacles if backend_choice == "Microsoft AirSim" else None,
    scene_bounds if backend_choice == "Microsoft AirSim" else None,
    3.0 if backend_choice == "Microsoft AirSim" else 1.5,
)

st.subheader("Area map and planned route")
st.caption(
    "Choose Pickup / Start or Destination, then click a grid cell. The green line shows "
    "the planned route from pickup to destination. Hover over the line to see altitude; "
    "the 2D view shows obstacle footprints even when the route passes above or below them."
)
st.caption(
    f"Selectable map area: X {world.bounds_min[0]:.1f} to {world.bounds_max[0]:.1f} m, "
    f"Y {world.bounds_min[1]:.1f} to {world.bounds_max[1]:.1f} m."
)
if backend_choice == "Microsoft AirSim":
    if scene_obstacles is not None:
        st.warning(
            "Click any grid cell to choose Pickup / Start and Destination. This map's "
            "selectable bounds expand around supported Blocks actors and the current "
            "drone position. Actor sizes are approximated from scale; unsupported objects "
            "may be missing. Verify the map before flight.",
            title="AirSim scene map (approximate)",
        )
    elif scene_map_error is None:
        st.warning(
            "The AirSim scene map is unavailable. The app will not run a mission using "
            "the unrelated preset obstacle map.",
            title="AirSim scene map required",
        )
st.caption("Dashed outlines are moving obstacles; onboard sensing can trigger a dynamic replan around them.")
st.selectbox(
    "Click map to set",
    ["Pickup / Start", "Destination"],
    index=0,
    key="waypoint_to_place",
)
area_map = _build_area_map(world, start, goal, preview_path)
st.plotly_chart(
    area_map,
    key="mission_area_map",
    on_select=_apply_area_map_selection,
    selection_mode="points",
    width="stretch",
    alt="Scenario obstacle map with clickable pickup and destination cells and green A* route",
)
if preview_ok:
    st.success(preview_message, title="Route planned")
else:
    st.warning(
        f"No complete route is currently available: {preview_message}",
        title="A* could not plan both legs",
    )

run_mission = st.button(
    "Run mission",
    type="primary",
    icon=":material/play_arrow:",
    width="stretch",
    disabled=not preview_ok
    or (
        backend_choice == "Microsoft AirSim"
        and (not airsim_ok or scene_obstacles is None)
    ),
)

mission_key = (
    selected_scenario,
    start,
    goal,
    enable_dyn,
    backend_choice,
    inject_obs,
    inj_x,
    inj_y,
    inj_z,
    inj_t,
)
if run_mission:
    if backend_choice == "Microsoft AirSim":
        with st.spinner("Flying live mission in Microsoft AirSim..."):
            backend = AirSimBackend(world)
            pipeline = NavigationPipeline(
                world=world,
                backend=backend,
                enable_dynamic_replanning=enable_dyn,
                include_unknown_static_obstacles=True,
                waypoint_spacing_m=3.0,
            )
            result = pipeline.run_mission()
    else:
        world, result = _run_cached_mission(
            selected_scenario,
            start,
            goal,
            enable_dyn,
            inject_obs,
            inj_x,
            inj_y,
            inj_z,
            inj_t,
        )
    st.session_state.mission_cache["latest_world"] = world
    st.session_state.mission_cache["latest_result"] = result
    st.session_state.mission_cache["completed_mission_key"] = mission_key

if st.session_state.mission_cache.get("completed_mission_key") != mission_key:
    st.info(
        "Review the green route above, then click **Run mission** when you are ready.",
        title="Ready to fly",
    )
    st.stop()

world = st.session_state.mission_cache["latest_world"]
result = st.session_state.mission_cache["latest_result"]

# Poster Evaluation Metrics KPI Row
with st.container(horizontal=True):
    st.metric("Navigation status", "Safe arrival" if result.success else "Failed / Collided", border=True)
    st.metric("Path length", f"{result.total_path_length_m:.2f} m", border=True)
    st.metric("Navigation time", f"{result.navigation_time_s:.2f} s", border=True)
    st.metric("Collision count", str(result.collision_count), border=True)
    st.metric(
        "Replan events",
        f"{len(result.replan_events)} ({result.mean_replan_time_ms:.1f} ms avg)",
        border=True,
    )

if not result.success:
    st.error(
        f"The mission stopped before reaching the destination: {result.termination_reason}",
        title="Mission did not complete",
    )

if not result.steps:
    st.warning("No mission steps were recorded (initial path planning failed).")
    st.stop()

max_idx = len(result.steps) - 1

# Playback controls row
ctrl1, ctrl2, ctrl3 = st.columns([1.3, 1.2, 3.0], vertical_alignment="bottom")
with ctrl1:
    play_clicked = st.button(
        "Play real-time 3D flight",
        type="primary",
        icon=":material/flight_takeoff:",
        width="stretch",
    )
with ctrl2:
    speed_label = st.segmented_control(
        "Playback speed",
        ["1x", "2x", "4x"],
        default="2x",
    )
with ctrl3:
    step_idx = st.slider(
        "Mission timeline step",
        min_value=0,
        max_value=max_idx,
        value=max_idx,
        format="Step %d",
    )

frame_slot = st.empty()

if play_clicked:
    delay_map = {"1x": 0.25, "2x": 0.12, "4x": 0.05}
    frame_delay = delay_map.get(speed_label or "2x", 0.12)
    for idx in range(0, max_idx + 1):
        with frame_slot.container():
            _render_frame(world, result, idx, key_suffix=f"live_{idx}")
        time.sleep(frame_delay)
else:
    with frame_slot.container():
        _render_frame(world, result, step_idx, key_suffix="static")
