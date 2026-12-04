"""Trajectory collision checking against the updated 3D occupancy voxel grid."""

from __future__ import annotations

from dataclasses import dataclass
import numpy as np

from src.environment.voxel_grid import VoxelGrid3D


@dataclass
class CollisionCheckResult:
    is_blocked: bool
    blocked_waypoint_idx: int | None
    blocked_point: tuple[float, float, float] | None
    reason: str
    lookahead_checked_m: float


class TrajectoryCollisionChecker:
    """Checks remaining waypoints & connecting segments for newly mapped collisions."""

    def __init__(self, lookahead_distance_m: float = 16.0) -> None:
        self.lookahead_distance_m = lookahead_distance_m

    def check_path(
        self,
        current_pos: tuple[float, float, float],
        remaining_path: list[tuple[float, float, float]],
        voxel_grid: VoxelGrid3D,
    ) -> CollisionCheckResult:
        if not remaining_path:
            return CollisionCheckResult(
                is_blocked=True,
                blocked_waypoint_idx=0,
                blocked_point=current_pos,
                reason="Empty active trajectory",
                lookahead_checked_m=0.0,
            )

        prev = current_pos
        accum_dist = 0.0
        for idx, wp in enumerate(remaining_path):
            seg_len = float(np.linalg.norm(np.asarray(wp) - np.asarray(prev)))
            # Check both waypoint occupancy and segment line-of-sight
            if voxel_grid.is_occupied_world(wp, use_inflated=True):
                return CollisionCheckResult(
                    is_blocked=True,
                    blocked_waypoint_idx=idx,
                    blocked_point=wp,
                    reason=f"Waypoint #{idx} ({wp[0]:.1f}, {wp[1]:.1f}, {wp[2]:.1f}) occupied in safety costmap",
                    lookahead_checked_m=accum_dist + seg_len,
                )
            if not voxel_grid.line_of_sight_world(prev, wp, use_inflated=True):
                return CollisionCheckResult(
                    is_blocked=True,
                    blocked_waypoint_idx=idx,
                    blocked_point=wp,
                    reason=f"Segment to waypoint #{idx} intersects newly mapped obstacle",
                    lookahead_checked_m=accum_dist + seg_len,
                )
            accum_dist += seg_len
            prev = wp
            if accum_dist >= self.lookahead_distance_m:
                break

        return CollisionCheckResult(
            is_blocked=False,
            blocked_waypoint_idx=None,
            blocked_point=None,
            reason="Path clear",
            lookahead_checked_m=accum_dist,
        )
