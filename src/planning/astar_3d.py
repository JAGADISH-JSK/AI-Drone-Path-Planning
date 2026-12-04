"""3D A* path planning on VoxelGrid3D with diagonal safety guards and LOS smoothing."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import heapq
import math
import time
import numpy as np

from src.environment.voxel_grid import VoxelGrid3D


@dataclass
class PlanResult:
    success: bool
    path: list[tuple[float, float, float]]
    raw_path: list[tuple[float, float, float]]
    nodes_expanded: int
    planning_time_ms: float
    path_length_m: float
    message: str = "OK"


def _build_moves(connectivity: int) -> list[tuple[int, int, int, float]]:
    moves: list[tuple[int, int, int, float]] = []
    for dx in (-1, 0, 1):
        for dy in (-1, 0, 1):
            for dz in (-1, 0, 1):
                if dx == 0 and dy == 0 and dz == 0:
                    continue
                manhattan = abs(dx) + abs(dy) + abs(dz)
                if connectivity == 6 and manhattan != 1:
                    continue
                cost = math.sqrt(dx * dx + dy * dy + dz * dz)
                moves.append((dx, dy, dz, cost))
    return moves


_MOVES_26 = _build_moves(26)
_MOVES_6 = _build_moves(6)


def compute_path_length(points: list[tuple[float, float, float]]) -> float:
    if len(points) < 2:
        return 0.0
    arr = np.asarray(points, dtype=np.float64)
    diffs = np.diff(arr, axis=0)
    return float(np.sum(np.linalg.norm(diffs, axis=1)))


class AStar3DPlanner:
    """Fast 3D A* planner operating on VoxelGrid3D."""

    def __init__(
        self,
        connectivity: int = 26,
        heuristic_weight: float = 1.05,
        altitude_change_penalty: float = 0.08,
        max_expansions: int = 120_000,
    ) -> None:
        if connectivity not in (6, 26):
            raise ValueError("connectivity must be 6 or 26")
        self.connectivity = connectivity
        self.moves = _MOVES_26 if connectivity == 26 else _MOVES_6
        self.heuristic_weight = heuristic_weight
        self.altitude_change_penalty = altitude_change_penalty
        self.max_expansions = max_expansions

    def plan(
        self,
        start_world: tuple[float, float, float],
        goal_world: tuple[float, float, float],
        voxel_grid: VoxelGrid3D,
        smooth: bool = True,
        subdivide_max_step_m: float = 1.5,
    ) -> PlanResult:
        t0 = time.perf_counter()

        start_idx = voxel_grid.world_to_grid(start_world)
        goal_idx = voxel_grid.world_to_grid(goal_world)

        # If start or goal falls inside an inflated boundary cell, snap to nearest free cell
        if voxel_grid.is_occupied_idx(start_idx, use_inflated=True):
            snapped = self._nearest_free_voxel(start_idx, voxel_grid, max_radius=4)
            if snapped is None:
                elapsed = (time.perf_counter() - t0) * 1000.0
                return PlanResult(
                    success=False,
                    path=[],
                    raw_path=[],
                    nodes_expanded=0,
                    planning_time_ms=elapsed,
                    path_length_m=0.0,
                    message="Start position is completely trapped inside occupied voxels.",
                )
            start_idx = snapped

        if voxel_grid.is_occupied_idx(goal_idx, use_inflated=True):
            snapped_g = self._nearest_free_voxel(goal_idx, voxel_grid, max_radius=4)
            if snapped_g is None:
                elapsed = (time.perf_counter() - t0) * 1000.0
                return PlanResult(
                    success=False,
                    path=[],
                    raw_path=[],
                    nodes_expanded=0,
                    planning_time_ms=elapsed,
                    path_length_m=0.0,
                    message="Goal position is completely trapped inside occupied voxels.",
                )
            goal_idx = snapped_g

        nx, ny, nz = voxel_grid.shape
        inflated = voxel_grid.inflated_grid

        gx, gy, gz = goal_idx
        w_h = self.heuristic_weight
        z_pen = self.altitude_change_penalty

        def h(ix: int, iy: int, iz: int) -> float:
            return w_h * math.sqrt((ix - gx) ** 2 + (iy - gy) ** 2 + (iz - gz) ** 2)

        open_heap: list[tuple[float, float, int, int, int]] = []
        heapq.heappush(open_heap, (h(*start_idx), 0.0, start_idx[0], start_idx[1], start_idx[2]))

        g_score: dict[tuple[int, int, int], float] = {start_idx: 0.0}
        came_from: dict[tuple[int, int, int], tuple[int, int, int]] = {}
        closed: set[tuple[int, int, int]] = set()
        nodes_expanded = 0

        found = False
        while open_heap:
            _, cur_g, cx, cy, cz = heapq.heappop(open_heap)
            cur = (cx, cy, cz)
            if cur in closed:
                continue
            if cur == goal_idx:
                found = True
                break
            closed.add(cur)
            nodes_expanded += 1
            if nodes_expanded >= self.max_expansions:
                break

            for dx, dy, dz, step_cost in self.moves:
                nx_i = cx + dx
                ny_i = cy + dy
                nz_i = cz + dz
                if not (0 <= nx_i < nx and 0 <= ny_i < ny and 0 <= nz_i < nz):
                    continue
                nb = (nx_i, ny_i, nz_i)
                if nb in closed or inflated[nx_i, ny_i, nz_i]:
                    continue

                # Prevent squeezing diagonally through two adjacent blocked axis neighbors
                if dx != 0 and dy != 0 and inflated[cx + dx, cy, cz] and inflated[cx, cy + dy, cz]:
                    continue

                move_cost = step_cost + (z_pen if dz != 0 else 0.0)
                tentative_g = cur_g + move_cost
                prev_best = g_score.get(nb)
                if prev_best is None or tentative_g < prev_best:
                    g_score[nb] = tentative_g
                    came_from[nb] = cur
                    f_val = tentative_g + h(nx_i, ny_i, nz_i)
                    heapq.heappush(open_heap, (f_val, tentative_g, nx_i, ny_i, nz_i))

        elapsed_ms = (time.perf_counter() - t0) * 1000.0
        if not found:
            return PlanResult(
                success=False,
                path=[],
                raw_path=[],
                nodes_expanded=nodes_expanded,
                planning_time_ms=elapsed_ms,
                path_length_m=0.0,
                message="No collision-free 3D path found.",
            )

        # Reconstruct voxel path
        idx_path: list[tuple[int, int, int]] = []
        node = goal_idx
        while node != start_idx:
            idx_path.append(node)
            node = came_from[node]
        idx_path.append(start_idx)
        idx_path.reverse()

        raw_world = [voxel_grid.grid_to_world(idx) for idx in idx_path]
        # Anchor start and goal nicely if collision-free
        if not voxel_grid.is_occupied_world(start_world, use_inflated=True):
            raw_world[0] = start_world
        if not voxel_grid.is_occupied_world(goal_world, use_inflated=True):
            raw_world[-1] = goal_world

        final_path = self._smooth_path(raw_world, voxel_grid) if smooth else list(raw_world)
        if subdivide_max_step_m > 0:
            final_path = self._subdivide_path(final_path, max_seg_m=subdivide_max_step_m)

        return PlanResult(
            success=True,
            path=final_path,
            raw_path=raw_world,
            nodes_expanded=nodes_expanded,
            planning_time_ms=(time.perf_counter() - t0) * 1000.0,
            path_length_m=compute_path_length(final_path),
        )

    @staticmethod
    def _nearest_free_voxel(
        origin: tuple[int, int, int],
        voxel_grid: VoxelGrid3D,
        max_radius: int = 4,
    ) -> tuple[int, int, int] | None:
        queue = deque([(origin, 0)])
        visited = {origin}
        while queue:
            cur, dist = queue.popleft()
            if not voxel_grid.is_occupied_idx(cur, use_inflated=True):
                return cur
            if dist >= max_radius:
                continue
            for dx, dy, dz, _ in _MOVES_6:
                nxt = (cur[0] + dx, cur[1] + dy, cur[2] + dz)
                if voxel_grid.in_bounds_idx(nxt) and nxt not in visited:
                    visited.add(nxt)
                    queue.append((nxt, dist + 1))
        return None

    @staticmethod
    def _smooth_path(
        path: list[tuple[float, float, float]],
        voxel_grid: VoxelGrid3D,
    ) -> list[tuple[float, float, float]]:
        if len(path) <= 2:
            return list(path)
        smoothed = [path[0]]
        anchor = 0
        while anchor < len(path) - 1:
            farthest = anchor + 1
            for cand in range(len(path) - 1, anchor + 1, -1):
                if voxel_grid.line_of_sight_world(path[anchor], path[cand], use_inflated=True):
                    farthest = cand
                    break
            smoothed.append(path[farthest])
            anchor = farthest
        return smoothed

    @staticmethod
    def _subdivide_path(
        path: list[tuple[float, float, float]],
        max_seg_m: float,
    ) -> list[tuple[float, float, float]]:
        if len(path) <= 1:
            return list(path)
        out = [path[0]]
        for i in range(len(path) - 1):
            a = np.asarray(path[i], dtype=np.float64)
            b = np.asarray(path[i + 1], dtype=np.float64)
            dist = float(np.linalg.norm(b - a))
            if dist > max_seg_m:
                steps = int(math.ceil(dist / max_seg_m))
                for s in range(1, steps + 1):
                    pt = a + (s / steps) * (b - a)
                    out.append((float(pt[0]), float(pt[1]), float(pt[2])))
            else:
                out.append(path[i + 1])
        return out
