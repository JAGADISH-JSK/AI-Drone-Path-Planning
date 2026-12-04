"""Interactive 3D & 2D autonomous drone mission simulator and playback dashboard."""

from __future__ import annotations

import cv2
import numpy as np
import pandas as pd
import plotly.graph_objects as go
import streamlit as st

from src.environment.models import Obstacle3D, ObstacleShape, WorldSpec
from src.planning.replanner import MissionResult, NavigationPipeline
from src.simulation.airsim_backend import AirSimBackend, check_airsim_status
from src.simulation.scenarios import clone_scenario, get_scenario_catalog


@st.cache_data(max_entries=16, show_spinner=False)
def _run_cached_mission(
    scenario_name: str,
    enable_dynamic: bool,
    inject_enabled: bool,
    inj_x: float,
    inj_y: float,
    inj_z: float,
    inj_t: float,
) -> tuple[WorldSpec, MissionResult]:
    world = clone_scenario(scenario_name)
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
    )
    result = pipeline.run_mission(midflight_injections=injections)
    return world, result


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
            x=x,
            y=y,
            z=z,
            i=i,
            j=j,
            k=k,
            color=color,
            opacity=opacity,
            name=name,
            hoverinfo="name",
            showlegend=False,
        )
    )


def _build_3d_scene(world: WorldSpec, result: MissionResult, step_idx: int) -> go.Figure:
    fig = go.Figure()
    step = result.steps[step_idx]
    t_now = step.timestamp

    # Render active obstacles at current timestamp
    for obs in world.obstacles:
        if obs.obstacle_id in step.obstacle_positions:
            pos = step.obstacle_positions[obs.obstacle_id]
            _add_box_mesh(
                fig,
                pos,
                obs.size,
                obs.color,
                f"{obs.obstacle_id} ({'Dynamic' if obs.is_dynamic else 'Static'})",
                opacity=0.62 if obs.is_dynamic else 0.42,
            )

    # Render any dynamically injected hazard if present in step.obstacle_positions
    known_ids = {o.obstacle_id for o in world.obstacles}
    for oid, pos in step.obstacle_positions.items():
        if oid not in known_ids:
            _add_box_mesh(fig, pos, (3.2, 3.2, 6.0), "#dc2626", oid, opacity=0.75)

    # Initial planned A* path
    if result.initial_path:
        ip = np.asarray(result.initial_path)
        fig.add_trace(
            go.Scatter3d(
                x=ip[:, 0],
                y=ip[:, 1],
                z=ip[:, 2],
                mode="lines",
                line=dict(color="#94a3b8", width=3, dash="dash"),
                name="Initial A* route",
            )
        )

    # Flown trajectory up to current step
    tr = np.asarray(result.trajectory[: step_idx + 2])
    fig.add_trace(
        go.Scatter3d(
            x=tr[:, 0],
            y=tr[:, 1],
            z=tr[:, 2],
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
                x=ap[:, 0],
                y=ap[:, 1],
                z=ap[:, 2],
                mode="lines+markers",
                line=dict(color="#06b6d4", width=4),
                marker=dict(size=3, color="#06b6d4"),
                name="Active A* plan",
            )
        )

    # Replan markers up to current time
    past_replans = [e for e in result.replan_events if e.timestamp <= t_now + 1e-6]
    if past_replans:
        rp = np.asarray([e.drone_position for e in past_replans])
        fig.add_trace(
            go.Scatter3d(
                x=rp[:, 0],
                y=rp[:, 1],
                z=rp[:, 2],
                mode="markers",
                marker=dict(size=7, color="#ef4444", symbol="diamond"),
                name="Replan point",
            )
        )

    # Start, Goal, and Current Drone
    fig.add_trace(
        go.Scatter3d(
            x=[world.start[0]],
            y=[world.start[1]],
            z=[world.start[2]],
            mode="markers",
            marker=dict(size=7, color="#10b981"),
            name="Start",
        )
    )
    fig.add_trace(
        go.Scatter3d(
            x=[world.goal[0]],
            y=[world.goal[1]],
            z=[world.goal[2]],
            mode="markers",
            marker=dict(size=9, color="#f59e0b", symbol="cross"),
            name="Goal",
        )
    )
    dp = step.drone_state.position
    fig.add_trace(
        go.Scatter3d(
            x=[dp[0]],
            y=[dp[1]],
            z=[dp[2]],
            mode="markers",
            marker=dict(size=9, color="#f43f5e" if step.drone_state.collided else "#22d3ee"),
            name="Drone",
        )
    )

    fig.update_layout(
        height=490,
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

    # Draw obstacles as top-down shapes
    known_ids = {o.obstacle_id for o in world.obstacles}
    for obs in world.obstacles:
        if obs.obstacle_id not in step.obstacle_positions:
            continue
        pos = step.obstacle_positions[obs.obstacle_id]
        hx, hy, _ = obs.half_extents()
        if obs.shape == ObstacleShape.BOX:
            fig.add_shape(
                type="rect",
                x0=pos[0] - hx,
                y0=pos[1] - hy,
                x1=pos[0] + hx,
                y1=pos[1] + hy,
                fillcolor=obs.color,
                opacity=0.48,
                line=dict(color=obs.color, width=1.5),
            )
        else:
            r = max(hx, hy)
            fig.add_shape(
                type="circle",
                x0=pos[0] - r,
                y0=pos[1] - r,
                x1=pos[0] + r,
                y1=pos[1] + r,
                fillcolor=obs.color,
                opacity=0.48,
                line=dict(color=obs.color, width=1.5),
            )
    for oid, pos in step.obstacle_positions.items():
        if oid not in known_ids:
            fig.add_shape(
                type="rect",
                x0=pos[0] - 1.6,
                y0=pos[1] - 1.6,
                x1=pos[0] + 1.6,
                y1=pos[1] + 1.6,
                fillcolor="#dc2626",
                opacity=0.65,
                line=dict(color="#dc2626", width=2),
            )

    if result.initial_path:
        ip = np.asarray(result.initial_path)
        fig.add_trace(
            go.Scatter(
                x=ip[:, 0], y=ip[:, 1], mode="lines",
                line=dict(color="#94a3b8", width=2, dash="dash"),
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
                line=dict(color="#06b6d4", width=2),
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
            text=["Start", "Goal", "Drone"],
            textposition="top center",
            marker=dict(size=[10, 12, 11], color=["#10b981", "#f59e0b", "#0ea5e9"]),
            showlegend=False,
        )
    )

    fig.update_layout(
        height=490,
        margin=dict(l=10, r=10, t=24, b=10),
        xaxis=dict(title="X (m)", range=[world.bounds_min[0], world.bounds_max[0]], scaleanchor="y", scaleratio=1),
        yaxis=dict(title="Y (m)", range=[world.bounds_min[1], world.bounds_max[1]]),
        legend=dict(orientation="h", yanchor="bottom", y=1.01, xanchor="left", x=0),
    )
    return fig


st.title("AI-based drone path planning and obstacle avoidance")
st.caption("Simulation-based 3D autonomous navigation with OpenCV obstacle mapping and dynamic A* replanning.")

catalog = get_scenario_catalog()
scenario_names = list(catalog.keys())

with st.sidebar:
    st.subheader("Simulation controls")
    selected_scenario = st.selectbox("Scenario", scenario_names, index=0)
    planner_mode = st.segmented_control(
        "Navigation mode",
        ["Dynamic A* + OpenCV", "Static A* (Baseline)"],
        default="Dynamic A* + OpenCV",
    )
    backend_choice = st.segmented_control(
        "Simulation backend",
        ["Virtual 3D", "Microsoft AirSim"],
        default="Virtual 3D",
    )

    airsim_ok, airsim_msg = check_airsim_status()
    if backend_choice == "Microsoft AirSim":
        if airsim_ok:
            st.success(airsim_msg, title="AirSim connected")
        else:
            st.warning(airsim_msg, title="AirSim server not detected")

    with st.container(border=True):
        inject_obs = st.toggle("Inject unexpected mid-flight obstacle", value=False)
        inj_x = st.slider("Obstacle X (m)", 8.0, 34.0, 18.0, 1.0, disabled=not inject_obs)
        inj_y = st.slider("Obstacle Y (m)", 8.0, 34.0, 18.0, 1.0, disabled=not inject_obs)
        inj_z = st.slider("Obstacle Z (m)", 2.0, 9.0, 5.0, 0.5, disabled=not inject_obs)
        inj_t = st.slider("Appear time (s)", 0.5, 8.0, 2.0, 0.5, disabled=not inject_obs)

    run_live_airsim = st.button(
        "Run mission",
        type="primary",
        icon=":material/play_arrow:",
        width="stretch",
    )

enable_dyn = planner_mode == "Dynamic A* + OpenCV"

if backend_choice == "Microsoft AirSim" and run_live_airsim:
    if not airsim_ok:
        st.error(airsim_msg, title="Cannot launch live AirSim mission")
        st.stop()
    world = clone_scenario(selected_scenario)
    with st.spinner("Flying live mission in Microsoft AirSim..."):
        backend = AirSimBackend(world)
        pipeline = NavigationPipeline(world=world, backend=backend, enable_dynamic_replanning=enable_dyn)
        result = pipeline.run_mission()
else:
    world, result = _run_cached_mission(
        selected_scenario,
        enable_dyn,
        inject_obs,
        inj_x,
        inj_y,
        inj_z,
        inj_t,
    )

st.session_state.mission_cache["latest_world"] = world
st.session_state.mission_cache["latest_result"] = result

# Scenario description banner
if result.success:
    st.success(
        f"{world.description} — {result.termination_reason}.",
        title=f"{world.name} ({result.mode_label})",
    )
else:
    st.error(
        f"{world.description} — {result.termination_reason} (Collisions: {result.collision_count}).",
        title=f"{world.name} ({result.mode_label})",
    )

# Poster Evaluation Metrics KPI Row
with st.container(horizontal=True):
    st.metric(
        "Navigation status",
        "Safe arrival" if result.success else "Failed / Collided",
        border=True,
    )
    st.metric(
        "Path length",
        f"{result.total_path_length_m:.2f} m",
        border=True,
    )
    st.metric(
        "Navigation time",
        f"{result.navigation_time_s:.2f} s",
        border=True,
    )
    st.metric(
        "Collision count",
        str(result.collision_count),
        border=True,
    )
    st.metric(
        "Replan events",
        f"{len(result.replan_events)} ({result.mean_replan_time_ms:.1f} ms avg)",
        border=True,
    )

if not result.steps:
    st.warning("No mission steps were recorded (initial path planning failed).")
    st.stop()

# Flight timeline scrubber
max_idx = len(result.steps) - 1
step_idx = st.slider(
    "Mission timeline step",
    min_value=0,
    max_value=max_idx,
    value=max_idx,
    format="Step %d",
)
current_step = result.steps[step_idx]

col_3d, col_2d = st.columns([1.15, 1.0])
with col_3d:
    with st.container(border=True):
        st.subheader("3D navigation space")
        fig_3d = _build_3d_scene(world, result, step_idx)
        st.plotly_chart(fig_3d, width="stretch")

with col_2d:
    with st.container(border=True):
        st.subheader("Top-down 2D slice")
        fig_2d = _build_2d_slice(world, result, step_idx)
        st.plotly_chart(fig_2d, width="stretch")

# OpenCV Sensor View + Replanning Telemetry
col_cam, col_tel = st.columns([1.15, 1.0])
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
        if result.replan_events:
            replan_df = pd.DataFrame(
                [
                    {
                        "Time (s)": round(e.timestamp, 2),
                        "Step": e.step_index,
                        "Latency (ms)": round(e.replan_time_ms, 2),
                        "Waypoints": f"{e.old_remaining_waypoints} -> {e.new_waypoints}",
                        "Trigger reason": e.reason,
                    }
                    for e in result.replan_events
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
                "No dynamic replans were triggered during this run.",
                title="Path remained clear",
            )
