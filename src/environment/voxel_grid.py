"""3D Voxel Occupancy Grid for A* planning, OpenCV obstacle mapping, and collision checking."""

from __future__ import annotations

import math
from typing import Iterable
import numpy as np

from src.environment.models import Obstacle3D, ObstacleShape


class VoxelGrid3D:
    """Discrete 3D occupancy grid with safety-radius inflation."""

    def __init__(
        self,
        bounds_min: tuple[float, float, float],
        bounds_max: tuple[float, float, float],
        resolution: float = 1.0,
        inflation_radius_m: float = 0.75,
    ) -> None:
        self.bounds_min = np.asarray(bounds_min, dtype=np.float64)
        self.bounds_max = np.asarray(bounds_max, dtype=np.float64)
        self.resolution = float(resolution)
        self.inflation_radius_m = float(inflation_radius_m)

        spans = self.bounds_max - self.bounds_min
        self.shape: tuple[int, int, int] = (
            max(1, int(math.ceil(spans[0] / self.resolution))),
            max(1, int(math.ceil(spans[1] / self.resolution))),
            max(1, int(math.ceil(spans[2] / self.resolution))),
        )
        # Raw occupied cells (0 = free, 1 = static obstacle, 2 = dynamic/sensed obstacle)
        self.raw_grid = np.zeros(self.shape, dtype=np.uint8)
        # Inflated binary grid used directly by A* and collision checker
        self.inflated_grid = np.zeros(self.shape, dtype=bool)
        self._inflation_offsets = self._compute_sphere_offsets(
            self.inflation_radius_m / self.resolution
        )

    @staticmethod
    def _compute_sphere_offsets(radius_in_cells: float) -> np.ndarray:
        r_ceil = int(math.ceil(radius_in_cells))
        if r_ceil <= 0:
            return np.zeros((1, 3), dtype=np.int32)
        rng = np.arange(-r_ceil, r_ceil + 1)
        dx, dy, dz = np.meshgrid(rng, rng, rng, indexing="ij")
        # Include 3D Euclidean distance <= radius_in_cells (plus small diagonal margin)
        thresh = max(radius_in_cells * radius_in_cells, 2.05) if radius_in_cells >= 1.0 else radius_in_cells * radius_in_cells
        mask = (dx * dx + dy * dy + dz * dz) <= (thresh + 0.05)
        return np.column_stack([dx[mask], dy[mask], dz[mask]]).astype(np.int32)

    def in_bounds_idx(self, idx: tuple[int, int, int]) -> bool:
        ix, iy, iz = idx
        nx, ny, nz = self.shape
        return 0 <= ix < nx and 0 <= iy < ny and 0 <= iz < nz

    def world_to_grid(self, point: tuple[float, float, float]) -> tuple[int, int, int]:
        rel = (np.asarray(point, dtype=np.float64) - self.bounds_min) / self.resolution
        ix = int(np.clip(math.floor(rel[0]), 0, self.shape[0] - 1))
        iy = int(np.clip(math.floor(rel[1]), 0, self.shape[1] - 1))
        iz = int(np.clip(math.floor(rel[2]), 0, self.shape[2] - 1))
        return (ix, iy, iz)

    def grid_to_world(self, idx: tuple[int, int, int]) -> tuple[float, float, float]:
        return (
            float(self.bounds_min[0] + (idx[0] + 0.5) * self.resolution),
            float(self.bounds_min[1] + (idx[1] + 0.5) * self.resolution),
            float(self.bounds_min[2] + (idx[2] + 0.5) * self.resolution),
        )

    def clear_dynamic(self) -> None:
        """Clear transient dynamic/sensor-mapped obstacles while keeping static map."""
        self.raw_grid[self.raw_grid == 2] = 0
        self.rebuild_inflated()

    def clear_all(self) -> None:
        self.raw_grid.fill(0)
        self.inflated_grid.fill(False)

    def mark_voxel(self, idx: tuple[int, int, int], value: int = 2, inflate: bool = True) -> None:
        if not self.in_bounds_idx(idx):
            return
        if self.raw_grid[idx] == 1 and value == 2:
            return
        self.raw_grid[idx] = value
        if inflate:
            self._inflate_single(idx)

    def mark_world_points(
        self,
        points: np.ndarray,
        value: int = 2,
        clear_previous_dynamic: bool = False,
    ) -> int:
        """Rasterize Nx3 world points into the occupancy grid and update inflation."""
        if clear_previous_dynamic:
            self.raw_grid[self.raw_grid == 2] = 0

        if points.size == 0:
            if clear_previous_dynamic:
                self.rebuild_inflated()
            return 0

        rel = np.floor((points - self.bounds_min) / self.resolution).astype(np.int32)
        valid = (
            (rel[:, 0] >= 0)
            & (rel[:, 0] < self.shape[0])
            & (rel[:, 1] >= 0)
            & (rel[:, 1] < self.shape[1])
            & (rel[:, 2] >= 0)
            & (rel[:, 2] < self.shape[2])
        )
        rel = rel[valid]
        if len(rel) == 0:
            if clear_previous_dynamic:
                self.rebuild_inflated()
            return 0

        unique_idx = np.unique(rel, axis=0)
        ix, iy, iz = unique_idx[:, 0], unique_idx[:, 1], unique_idx[:, 2]
        if value == 1:
            self.raw_grid[ix, iy, iz] = 1
        else:
            mask_non_static = self.raw_grid[ix, iy, iz] != 1
            self.raw_grid[ix[mask_non_static], iy[mask_non_static], iz[mask_non_static]] = 2

        self.rebuild_inflated()
        return int(len(unique_idx))

    def stamp_obstacles(
        self,
        obstacles: Iterable[Obstacle3D],
        t: float = 0.0,
        include_unknown: bool = False,
        value: int = 1,
    ) -> None:
        """Rasterize analytical 3D obstacles into the voxel grid."""
        xs = self.bounds_min[0] + (np.arange(self.shape[0]) + 0.5) * self.resolution
        ys = self.bounds_min[1] + (np.arange(self.shape[1]) + 0.5) * self.resolution
        zs = self.bounds_min[2] + (np.arange(self.shape[2]) + 0.5) * self.resolution
        gx, gy, gz = np.meshgrid(xs, ys, zs, indexing="ij")

        for obs in obstacles:
            if not obs.is_active(t):
                continue
            if not include_unknown and not obs.initially_known:
                continue
            cx, cy, cz = obs.position_at(t)
            hx, hy, hz = obs.half_extents()
            if obs.shape == ObstacleShape.SPHERE:
                r = max(hx, hy, hz)
                occ = ((gx - cx) ** 2 + (gy - cy) ** 2 + (gz - cz) ** 2) <= (r * r)
            elif obs.shape == ObstacleShape.CYLINDER:
                r = max(hx, hy)
                occ = (((gx - cx) ** 2 + (gy - cy) ** 2) <= (r * r)) & (np.abs(gz - cz) <= hz)
            else:
                occ = (np.abs(gx - cx) <= hx) & (np.abs(gy - cy) <= hy) & (np.abs(gz - cz) <= hz)

            if value == 1:
                self.raw_grid[occ] = 1
            else:
                self.raw_grid[occ & (self.raw_grid != 1)] = value

        self.rebuild_inflated()

    def _inflate_single(self, idx: tuple[int, int, int]) -> None:
        pts = self._inflation_offsets + np.array(idx, dtype=np.int32)
        valid = (
            (pts[:, 0] >= 0)
            & (pts[:, 0] < self.shape[0])
            & (pts[:, 1] >= 0)
            & (pts[:, 1] < self.shape[1])
            & (pts[:, 2] >= 0)
            & (pts[:, 2] < self.shape[2])
        )
        pts = pts[valid]
        self.inflated_grid[pts[:, 0], pts[:, 1], pts[:, 2]] = True

    def _apply_boundary_margin(self) -> None:
        """Mark outermost boundary voxels that violate drone_radius/inflation margin."""
        # A voxel center at (i + 0.5) * res is (i + 0.5) * res from the world wall.
        # Keep at least half-resolution + 0.25*inflation_radius clearance from walls/floor/ceiling.
        min_wall_dist = max(self.resolution * 0.55, self.inflation_radius_m * 0.6)
        nx, ny, nz = self.shape
        if nx > 2 and (0.5 * self.resolution) < min_wall_dist:
            self.inflated_grid[0, :, :] = True
            self.inflated_grid[-1, :, :] = True
        if ny > 2 and (0.5 * self.resolution) < min_wall_dist:
            self.inflated_grid[:, 0, :] = True
            self.inflated_grid[:, -1, :] = True
        if nz > 2 and (0.5 * self.resolution) < min_wall_dist:
            self.inflated_grid[:, :, 0] = True
            self.inflated_grid[:, :, -1] = True

    def rebuild_inflated(self) -> None:
        """Recompute inflated occupancy grid from raw_grid using morphological shifts."""
        occupied = self.raw_grid > 0
        if not np.any(occupied):
            self.inflated_grid.fill(False)
            self._apply_boundary_margin()
            return

        if len(self._inflation_offsets) <= 1:
            self.inflated_grid = occupied.copy()
            self._apply_boundary_margin()
            return

        inflated = np.zeros_like(occupied, dtype=bool)
        nx, ny, nz = self.shape
        for dx, dy, dz in self._inflation_offsets:
            src_x0 = max(0, -dx)
            src_x1 = min(nx, nx - dx)
            src_y0 = max(0, -dy)
            src_y1 = min(ny, ny - dy)
            src_z0 = max(0, -dz)
            src_z1 = min(nz, nz - dz)

            dst_x0 = max(0, dx)
            dst_x1 = min(nx, nx + dx)
            dst_y0 = max(0, dy)
            dst_y1 = min(ny, ny + dy)
            dst_z0 = max(0, dz)
            dst_z1 = min(nz, nz + dz)

            inflated[dst_x0:dst_x1, dst_y0:dst_y1, dst_z0:dst_z1] |= occupied[
                src_x0:src_x1, src_y0:src_y1, src_z0:src_z1
            ]
        self.inflated_grid = inflated
        self._apply_boundary_margin()

    def is_occupied_idx(self, idx: tuple[int, int, int], use_inflated: bool = True) -> bool:
        if not self.in_bounds_idx(idx):
            return True
        if use_inflated:
            return bool(self.inflated_grid[idx])
        return bool(self.raw_grid[idx] > 0)

    def is_occupied_world(self, point: tuple[float, float, float], use_inflated: bool = True) -> bool:
        rel = (np.asarray(point, dtype=np.float64) - self.bounds_min) / self.resolution
        if np.any(rel < 0) or np.any(rel >= self.shape):
            return True
        idx = self.world_to_grid(point)
        return self.is_occupied_idx(idx, use_inflated=use_inflated)

    def line_of_sight_world(
        self,
        p1: tuple[float, float, float],
        p2: tuple[float, float, float],
        step_m: float | None = None,
        use_inflated: bool = True,
    ) -> bool:
        """Check whether the straight segment p1 -> p2 is collision-free in the grid."""
        a = np.asarray(p1, dtype=np.float64)
        b = np.asarray(p2, dtype=np.float64)
        dist = float(np.linalg.norm(b - a))
        if dist < 1e-6:
            return not self.is_occupied_world(p1, use_inflated=use_inflated)
        step = step_m if step_m is not None else self.resolution * 0.4
        n_steps = max(2, int(math.ceil(dist / step)))
        for alpha in np.linspace(0.0, 1.0, n_steps):
            pt = a + alpha * (b - a)
            if self.is_occupied_world((float(pt[0]), float(pt[1]), float(pt[2])), use_inflated=use_inflated):
                return False
        return True

    def occupied_world_centers(self, raw_only: bool = False) -> np.ndarray:
        """Return Nx3 array of occupied voxel centers in world coordinates."""
        mask = (self.raw_grid > 0) if raw_only else self.inflated_grid
        coords = np.argwhere(mask)
        if len(coords) == 0:
            return np.empty((0, 3), dtype=np.float64)
        return self.bounds_min + (coords + 0.5) * self.resolution
