"""Core data models for 3D autonomous drone navigation and obstacle avoidance."""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum
from typing import Literal
import numpy as np


class ObstacleShape(str, Enum):
    BOX = "box"
    CYLINDER = "cylinder"
    SPHERE = "sphere"


@dataclass
class Obstacle3D:
    """Represents a 3D static, dynamic (moving), or pop-up obstacle."""

    obstacle_id: str
    center: tuple[float, float, float]
    size: tuple[float, float, float]  # (sx, sy, sz) full extents for box; (diameter, diameter, height) for cylinder/sphere
    shape: ObstacleShape = ObstacleShape.BOX
    velocity: tuple[float, float, float] = (0.0, 0.0, 0.0)
    is_dynamic: bool = False
    appear_time: float = 0.0  # > 0.0 simulates unexpected obstacle appearing mid-flight
    color: str = "#ef4444"
    bounds: tuple[float, float, float, float] | None = None  # optional (x_min, x_max, y_min, y_max) patrol box
    initially_known: bool = True

    def position_at(self, t: float) -> tuple[float, float, float]:
        """Compute obstacle center at simulation time t (supports bouncing within patrol bounds)."""
        if t < self.appear_time:
            return self.center
        dt = max(0.0, t - self.appear_time)
        cx, cy, cz = self.center
        vx, vy, vz = self.velocity
        nx = cx + vx * dt
        ny = cy + vy * dt
        nz = cz + vz * dt

        if self.bounds is not None:
            x_min, x_max, y_min, y_max = self.bounds
            nx = _reflect_coordinate(nx, x_min, x_max)
            ny = _reflect_coordinate(ny, y_min, y_max)
        return (nx, ny, nz)

    def is_active(self, t: float) -> bool:
        return t >= self.appear_time

    def half_extents(self) -> tuple[float, float, float]:
        return (self.size[0] / 2.0, self.size[1] / 2.0, self.size[2] / 2.0)

    def distance_to_point(self, point: tuple[float, float, float], t: float) -> float:
        """Signed-like clearance distance from point to obstacle surface (<= 0 means inside)."""
        if not self.is_active(t):
            return float("inf")
        cx, cy, cz = self.position_at(t)
        hx, hy, hz = self.half_extents()
        px, py, pz = point

        if self.shape == ObstacleShape.SPHERE:
            r = max(hx, hy, hz)
            dist = float(np.linalg.norm([px - cx, py - cy, pz - cz]))
            return dist - r

        if self.shape == ObstacleShape.CYLINDER:
            r = max(hx, hy)
            radial = float(np.hypot(px - cx, py - cy)) - r
            vertical = abs(pz - cz) - hz
            if radial <= 0.0 and vertical <= 0.0:
                return max(radial, vertical)
            return float(np.hypot(max(radial, 0.0), max(vertical, 0.0)))

        # BOX
        dx = abs(px - cx) - hx
        dy = abs(py - cy) - hy
        dz = abs(pz - cz) - hz
        if dx <= 0.0 and dy <= 0.0 and dz <= 0.0:
            return max(dx, dy, dz)
        return float(np.linalg.norm([max(dx, 0.0), max(dy, 0.0), max(dz, 0.0)]))


def _reflect_coordinate(val: float, low: float, high: float) -> float:
    span = high - low
    if span <= 1e-9:
        return low
    offset = (val - low) % (2.0 * span)
    if offset > span:
        return high - (offset - span)
    return low + offset


@dataclass
class DroneState:
    position: tuple[float, float, float]
    velocity: tuple[float, float, float] = (0.0, 0.0, 0.0)
    yaw_rad: float = 0.0
    timestamp: float = 0.0
    collided: bool = False
    min_obstacle_clearance: float = float("inf")


@dataclass
class CameraFrame:
    """Forward-facing drone sensor output (RGB + Depth in meters)."""

    rgb: np.ndarray  # H x W x 3 uint8 (BGR for OpenCV)
    depth: np.ndarray  # H x W float32 (meters)
    position: tuple[float, float, float]
    yaw_rad: float
    fov_deg: float
    max_range_m: float
    timestamp: float
    rotation_world: np.ndarray | None = None


@dataclass
class DetectedObstacle:
    """Obstacle blob detected in the OpenCV depth/RGB pipeline."""

    bbox: tuple[int, int, int, int]  # x, y, w, h in image pixels
    centroid_px: tuple[int, int]
    min_distance_m: float
    mean_distance_m: float
    world_centroid: tuple[float, float, float]
    severity: Literal["CRITICAL", "WARNING", "SAFE"]


@dataclass
class ReplanEvent:
    timestamp: float
    step_index: int
    drone_position: tuple[float, float, float]
    reason: str
    replan_time_ms: float
    success: bool
    old_remaining_waypoints: int
    new_waypoints: int


@dataclass
class MissionStep:
    step_index: int
    timestamp: float
    drone_state: DroneState
    active_path: list[tuple[float, float, float]]
    detected_obstacles: list[DetectedObstacle]
    annotated_bgr: np.ndarray | None = None
    depth_colormap_bgr: np.ndarray | None = None
    replanned_this_step: bool = False
    obstacle_positions: dict[str, tuple[float, float, float]] = field(default_factory=dict)


@dataclass
class WorldSpec:
    """Full specification of a 3D navigation scenario."""

    name: str
    description: str
    bounds_min: tuple[float, float, float] = (0.0, 0.0, 0.0)
    bounds_max: tuple[float, float, float] = (40.0, 40.0, 14.0)
    resolution: float = 1.0
    start: tuple[float, float, float] = (2.0, 2.0, 4.0)
    goal: tuple[float, float, float] = (36.0, 36.0, 6.0)
    obstacles: list[Obstacle3D] = field(default_factory=list)
    drone_radius: float = 0.65
    cruise_speed_mps: float = 4.0
    sensor_range_m: float = 14.0
    sensor_fov_deg: float = 90.0
    max_sim_time_s: float = 60.0
