"""Matplotlib publication-ready visualizations for 3D trajectories and evaluation metrics."""

from __future__ import annotations

from pathlib import Path
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
import numpy as np
import pandas as pd

from src.environment.models import ObstacleShape, WorldSpec
from src.planning.replanner import MissionResult


def _box_faces(center: tuple[float, float, float], size: tuple[float, float, float]):
    cx, cy, cz = center
    hx, hy, hz = size[0] / 2.0, size[1] / 2.0, size[2] / 2.0
    x0, x1 = cx - hx, cx + hx
    y0, y1 = cy - hy, cy + hy
    z0, z1 = cz - hz, cz + hz
    verts = [
        [(x0, y0, z0), (x1, y0, z0), (x1, y1, z0), (x0, y1, z0)],
        [(x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1)],
        [(x0, y0, z0), (x1, y0, z0), (x1, y0, z1), (x0, y0, z1)],
        [(x0, y1, z0), (x1, y1, z0), (x1, y1, z1), (x0, y1, z1)],
        [(x0, y0, z0), (x0, y1, z0), (x0, y1, z1), (x0, y0, z1)],
        [(x1, y0, z0), (x1, y1, z0), (x1, y1, z1), (x1, y0, z1)],
    ]
    return verts


def plot_mission_overview_2d_3d(
    world: WorldSpec,
    result: MissionResult,
    save_path: str | Path | None = None,
) -> plt.Figure:
    """Create a 2-panel Matplotlib figure: 3D trajectory + Top-Down 2D slice with replan markers."""
    fig = plt.figure(figsize=(13, 5.5), dpi=130)
    ax3d = fig.add_subplot(1, 2, 1, projection="3d")
    ax2d = fig.add_subplot(1, 2, 2)

    # 3D Obstacle rendering
    t_end = result.navigation_time_s
    for obs in world.obstacles:
        pos = obs.position_at(t_end if obs.is_dynamic else 0.0)
        color = obs.color
        alpha = 0.45 if obs.is_dynamic else 0.35
        if obs.shape == ObstacleShape.BOX:
            faces = _box_faces(pos, obs.size)
            poly = Poly3DCollection(faces, facecolors=color, edgecolors="#1e293b", linewidths=0.4, alpha=alpha)
            ax3d.add_collection3d(poly)
        else:
            r = max(obs.size[0], obs.size[1]) / 2.0
            ax3d.scatter([pos[0]], [pos[1]], [pos[2]], s=(r * 90), color=color, alpha=0.65)

        # 2D footprint
        hx, hy, _ = obs.half_extents()
        if obs.shape == ObstacleShape.BOX:
            rect = plt.Rectangle(
                (pos[0] - hx, pos[1] - hy),
                obs.size[0],
                obs.size[1],
                facecolor=color,
                edgecolor="#1e293b",
                alpha=0.45,
                linewidth=0.8,
            )
            ax2d.add_patch(rect)
        else:
            circ = plt.Circle(
                (pos[0], pos[1]),
                radius=max(hx, hy),
                facecolor=color,
                edgecolor="#1e293b",
                alpha=0.45,
                linewidth=0.8,
            )
            ax2d.add_patch(circ)

    # Plot initial planned path vs actual flown trajectory
    if result.initial_path:
        ip = np.asarray(result.initial_path)
        ax3d.plot(ip[:, 0], ip[:, 1], ip[:, 2], "--", color="#94a3b8", linewidth=1.6, label="Initial A* Path")
        ax2d.plot(ip[:, 0], ip[:, 1], "--", color="#94a3b8", linewidth=1.8, label="Initial A* Path")

    if result.trajectory:
        tr = np.asarray(result.trajectory)
        ax3d.plot(tr[:, 0], tr[:, 1], tr[:, 2], "-", color="#4f46e5", linewidth=2.4, label="Flown Trajectory")
        ax2d.plot(tr[:, 0], tr[:, 1], "-", color="#4f46e5", linewidth=2.5, label="Flown Trajectory")

    # Start, Goal, and Replan markers
    ax3d.scatter(*world.start, color="#10b981", s=70, label="Start")
    ax3d.scatter(*world.goal, color="#f59e0b", marker="*", s=130, label="Goal")
    ax2d.scatter(world.start[0], world.start[1], color="#10b981", s=80, zorder=5, label="Start")
    ax2d.scatter(world.goal[0], world.goal[1], color="#f59e0b", marker="*", s=150, zorder=5, label="Goal")

    if result.replan_events:
        rp = np.asarray([e.drone_position for e in result.replan_events])
        ax3d.scatter(rp[:, 0], rp[:, 1], rp[:, 2], color="#ef4444", marker="^", s=55, label="Replan Event")
        ax2d.scatter(rp[:, 0], rp[:, 1], color="#ef4444", marker="^", s=65, zorder=6, label="Replan Event")

    ax3d.set_xlim(world.bounds_min[0], world.bounds_max[0])
    ax3d.set_ylim(world.bounds_min[1], world.bounds_max[1])
    ax3d.set_zlim(world.bounds_min[2], world.bounds_max[2])
    ax3d.set_xlabel("X (m)")
    ax3d.set_ylabel("Y (m)")
    ax3d.set_zlabel("Altitude Z (m)")
    ax3d.set_title(f"3D Navigation: {result.scenario_name}")
    ax3d.legend(loc="upper left", fontsize=8)

    ax2d.set_xlim(world.bounds_min[0], world.bounds_max[0])
    ax2d.set_ylim(world.bounds_min[1], world.bounds_max[1])
    ax2d.set_aspect("equal", adjustable="box")
    ax2d.grid(True, linestyle=":", alpha=0.5)
    ax2d.set_xlabel("X (m)")
    ax2d.set_ylabel("Y (m)")
    ax2d.set_title(
        f"Top-Down View ({result.mode_label})\n"
        f"Len={result.total_path_length_m:.1f}m | Time={result.navigation_time_s:.1f}s | Collisions={result.collision_count}"
    )
    ax2d.legend(loc="upper left", fontsize=8)

    fig.tight_layout()
    if save_path is not None:
        Path(save_path).parent.mkdir(parents=True, exist_ok=True)
        fig.savefig(save_path, bbox_inches="tight")
    return fig


def plot_benchmark_comparison(
    df: pd.DataFrame,
    save_path: str | Path | None = None,
) -> plt.Figure:
    """Plot poster evaluation metrics comparing Static A* vs Dynamic A* + OpenCV."""
    fig, axes = plt.subplots(1, 3, figsize=(14, 4.5), dpi=130)
    scenarios = list(df["scenario"].unique())
    modes = list(df["mode"].unique())
    x = np.arange(len(scenarios))
    width = 0.36 if len(modes) > 1 else 0.55

    palette = {
        "Static A* (Baseline)": "#94a3b8",
        "Dynamic A* + OpenCV": "#4f46e5",
    }

    # Panel 1: Collision Count
    ax = axes[0]
    for i, m in enumerate(modes):
        sub = df[df["mode"] == m].set_index("scenario").reindex(scenarios)
        offset = (i - (len(modes) - 1) / 2.0) * width
        ax.bar(x + offset, sub["collision_count"], width, label=m, color=palette.get(m, "#0ea5e9"))
    ax.set_title("Collision Count (Lower is Better)")
    ax.set_xticks(x)
    ax.set_xticklabels(scenarios, rotation=22, ha="right", fontsize=8)
    ax.set_ylabel("Collisions")
    ax.grid(axis="y", linestyle=":", alpha=0.5)
    ax.legend(fontsize=8)

    # Panel 2: Path Length (m)
    ax = axes[1]
    for i, m in enumerate(modes):
        sub = df[df["mode"] == m].set_index("scenario").reindex(scenarios)
        offset = (i - (len(modes) - 1) / 2.0) * width
        ax.bar(x + offset, sub["path_length_m"], width, label=m, color=palette.get(m, "#0ea5e9"))
    ax.set_title("Path Length (m)")
    ax.set_xticks(x)
    ax.set_xticklabels(scenarios, rotation=22, ha="right", fontsize=8)
    ax.set_ylabel("Meters")
    ax.grid(axis="y", linestyle=":", alpha=0.5)

    # Panel 3: Mean Replanning Time (ms) for Dynamic mode
    ax = axes[2]
    dyn_df = df[df["mode"] == "Dynamic A* + OpenCV"]
    if not dyn_df.empty:
        sub = dyn_df.set_index("scenario").reindex(scenarios)
        ax.bar(x, sub["mean_replan_time_ms"], 0.5, color="#10b981", label="Mean Replan (ms)")
        ax.plot(x, sub["max_replan_time_ms"], "o--", color="#ef4444", label="Max Replan (ms)")
        ax.legend(fontsize=8)
    ax.set_title("Dynamic Replanning Latency (ms)")
    ax.set_xticks(x)
    ax.set_xticklabels(scenarios, rotation=22, ha="right", fontsize=8)
    ax.set_ylabel("Milliseconds")
    ax.grid(axis="y", linestyle=":", alpha=0.5)

    fig.tight_layout()
    if save_path is not None:
        Path(save_path).parent.mkdir(parents=True, exist_ok=True)
        fig.savefig(save_path, bbox_inches="tight")
    return fig
