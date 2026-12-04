"""Unit tests for VoxelGrid3D occupancy mapping, inflation, and line of sight."""

import numpy as np

from src.environment.models import Obstacle3D, ObstacleShape
from src.environment.voxel_grid import VoxelGrid3D


def test_world_grid_roundtrip():
    grid = VoxelGrid3D((0.0, 0.0, 0.0), (20.0, 20.0, 10.0), resolution=1.0, inflation_radius_m=0.5)
    idx = grid.world_to_grid((5.2, 7.8, 3.1))
    assert idx == (5, 7, 3)
    center = grid.grid_to_world(idx)
    assert center == (5.5, 7.5, 3.5)


def test_inflation_and_line_of_sight():
    grid = VoxelGrid3D((0.0, 0.0, 0.0), (20.0, 20.0, 10.0), resolution=1.0, inflation_radius_m=1.2)
    wall = Obstacle3D("wall", (10.0, 10.0, 5.0), (2.0, 6.0, 6.0), shape=ObstacleShape.BOX)
    grid.stamp_obstacles([wall], t=0.0, include_unknown=False, value=1)

    assert grid.is_occupied_world((10.5, 10.5, 5.5), use_inflated=False)
    assert grid.is_occupied_world((11.5, 10.5, 5.5), use_inflated=True)
    assert not grid.line_of_sight_world((5.0, 10.0, 5.0), (15.0, 10.0, 5.0), use_inflated=True)
    assert grid.line_of_sight_world((5.0, 3.0, 5.0), (15.0, 3.0, 5.0), use_inflated=True)


def test_mark_world_points_updates_dynamic_layer():
    grid = VoxelGrid3D((0.0, 0.0, 0.0), (20.0, 20.0, 10.0), resolution=1.0, inflation_radius_m=1.0)
    pts = np.array([[8.4, 8.4, 4.4], [8.6, 8.6, 4.6]])
    marked = grid.mark_world_points(pts, value=2)
    assert marked == 1
    assert grid.is_occupied_world((8.5, 8.5, 4.5), use_inflated=False)
    grid.clear_dynamic()
    assert not grid.is_occupied_world((8.5, 8.5, 4.5), use_inflated=False)
