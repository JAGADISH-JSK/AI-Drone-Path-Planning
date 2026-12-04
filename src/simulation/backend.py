"""Simulation backend interface shared by the built-in 3D engine and Microsoft AirSim."""

from __future__ import annotations

from typing import Protocol
from src.environment.models import CameraFrame, DroneState, Obstacle3D


class SimulationBackend(Protocol):
    """Unified interface for Virtual 3D Simulation and Microsoft AirSim."""

    def reset(self) -> DroneState:
        ...

    def get_drone_state(self) -> DroneState:
        ...

    def get_camera_frame(self) -> CameraFrame:
        ...

    def step_towards(self, target: tuple[float, float, float], dt: float) -> DroneState:
        ...

    def check_collision(self) -> tuple[bool, float]:
        """Return (is_colliding, min_clearance_meters)."""
        ...

    def get_active_obstacles(self) -> list[tuple[Obstacle3D, tuple[float, float, float]]]:
        ...

    def add_dynamic_obstacle(self, obstacle: Obstacle3D) -> None:
        ...
