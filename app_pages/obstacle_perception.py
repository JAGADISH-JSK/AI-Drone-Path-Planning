"""Deep-dive inspection of OpenCV obstacle segmentation and 3D voxel occupancy mapping."""

from __future__ import annotations

import cv2
import numpy as np
import plotly.graph_objects as go
import streamlit as st

from src.environment.voxel_grid import VoxelGrid3D
from src.perception.opencv_mapper import OpenCVObstacleMapper
from src.planning.replanner import NavigationPipeline
from src.simulation.scenarios import clone_scenario, get_scenario_catalog
from src.simulation.virtual_backend import VirtualDroneBackend


@st.cache_data(max_entries=8, show_spinner=False)
def _replay_for_perception(scenario_name: str):
    world = clone_scenario(scenario_name)
    pipeline = NavigationPipeline(world=world, enable_dynamic_replanning=True, capture_visuals=True)
    result = pipeline.run_mission()
    return world, result


st.title("OpenCV obstacle detection and 3D voxel mapping")
st.caption("Inspect how forward depth and RGB frames are segmented with OpenCV and projected into the 3D occupancy grid.")

catalog = get_scenario_catalog()
scenario = st.selectbox("Select scenario to inspect", list(catalog.keys()), index=0)
world, result = _replay_for_perception(scenario)

if not result.steps:
    st.warning("No telemetry steps recorded.")
    st.stop()

step_idx = st.slider("Inspect flight step", 0, len(result.steps) - 1, min(10, len(result.steps) - 1))
step = result.steps[step_idx]

# Reconstruct perception output & voxel grid up to step_idx for clean visualization
voxel_grid = VoxelGrid3D(
    world.bounds_min,
    world.bounds_max,
    resolution=world.resolution,
    inflation_radius_m=world.drone_radius + 0.35,
)
voxel_grid.stamp_obstacles(world.obstacles, t=0.0, include_unknown=False, value=1)

backend = VirtualDroneBackend(world)
backend.state = step.drone_state
frame = backend.get_camera_frame()
mapper = OpenCVObstacleMapper(ground_clearance_m=max(0.45, world.resolution * 0.5))
perception = mapper.process_frame(frame, voxel_grid, update_grid=True)

with st.container(horizontal=True):
    st.metric("Frame timestamp", f"{step.timestamp:.2f} s", border=True)
    st.metric("Detected obstacle blobs", str(len(perception.detected_obstacles)), border=True)
    st.metric("3D obstacle hit points", str(len(perception.world_hit_points)), border=True)
    st.metric("Newly mapped voxels", str(perception.new_voxels_marked), border=True)

c1, c2, c3 = st.columns(3)
with c1:
    with st.container(border=True):
        st.markdown("**1. Annotated RGB feed**")
        st.image(
            cv2.cvtColor(perception.annotated_bgr, cv2.COLOR_BGR2RGB),
            alt="OpenCV annotated RGB obstacle feed",
            width="stretch",
        )
with c2:
    with st.container(border=True):
        st.markdown("**2. Metric depth map**")
        st.image(
            cv2.cvtColor(perception.depth_colormap_bgr, cv2.COLOR_BGR2RGB),
            alt="Metric depth map colormap",
            width="stretch",
        )
with c3:
    with st.container(border=True):
        st.markdown("**3. Morphological binary mask**")
        mask_upscaled = cv2.resize(
            perception.obstacle_mask,
            (perception.annotated_bgr.shape[1], perception.annotated_bgr.shape[0]),
            interpolation=cv2.INTER_NEAREST,
        )
        st.image(
            mask_upscaled,
            alt="Binary obstacle mask after OpenCV morphological filtering",
            width="stretch",
        )

with st.container(border=True):
    st.subheader("3D occupancy voxel projection (raw vs safety-inflated)")
    raw_pts = voxel_grid.occupied_world_centers(raw_only=True)
    inf_pts = voxel_grid.occupied_world_centers(raw_only=False)

    fig = go.Figure()
    if len(inf_pts) > 0:
        fig.add_trace(
            go.Scatter3d(
                x=inf_pts[:, 0], y=inf_pts[:, 1], z=inf_pts[:, 2],
                mode="markers",
                marker=dict(size=3, color="#f59e0b", opacity=0.18),
                name="Safety-inflated voxels",
            )
        )
    if len(raw_pts) > 0:
        fig.add_trace(
            go.Scatter3d(
                x=raw_pts[:, 0], y=raw_pts[:, 1], z=raw_pts[:, 2],
                mode="markers",
                marker=dict(size=5, color="#4f46e5", opacity=0.75),
                name="Occupied voxels",
            )
        )
    if len(perception.world_hit_points) > 0:
        pts = perception.world_hit_points[::4]
        fig.add_trace(
            go.Scatter3d(
                x=pts[:, 0], y=pts[:, 1], z=pts[:, 2],
                mode="markers",
                marker=dict(size=3, color="#ef4444", opacity=0.9),
                name="Live depth hits",
            )
        )
    dp = step.drone_state.position
    fig.add_trace(
        go.Scatter3d(
            x=[dp[0]], y=[dp[1]], z=[dp[2]],
            mode="markers",
            marker=dict(size=9, color="#10b981"),
            name="Drone pose",
        )
    )
    fig.update_layout(
        height=460,
        margin=dict(l=0, r=0, t=10, b=0),
        scene=dict(
            xaxis=dict(title="X (m)", range=[world.bounds_min[0], world.bounds_max[0]]),
            yaxis=dict(title="Y (m)", range=[world.bounds_min[1], world.bounds_max[1]]),
            zaxis=dict(title="Z (m)", range=[world.bounds_min[2], world.bounds_max[2]]),
        ),
    )
    st.plotly_chart(fig, width="stretch")
