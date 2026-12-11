"""OpenCV-based RGB + Depth obstacle detection, HUD annotation, and 3D voxel mapping."""

from __future__ import annotations

from dataclasses import dataclass
import math
import cv2
import numpy as np

from src.environment.models import CameraFrame, DetectedObstacle
from src.environment.voxel_grid import VoxelGrid3D


@dataclass
class PerceptionOutput:
    detected_obstacles: list[DetectedObstacle]
    world_hit_points: np.ndarray  # N x 3 world coordinates of above-ground obstacles
    annotated_bgr: np.ndarray
    depth_colormap_bgr: np.ndarray
    obstacle_mask: np.ndarray
    new_voxels_marked: int
    cleared_voxels: int


class OpenCVObstacleMapper:
    """Processes forward camera RGB + Depth with OpenCV and updates VoxelGrid3D."""

    def __init__(
        self,
        ground_clearance_m: float = 0.55,
        critical_dist_m: float = 4.5,
        warning_dist_m: float = 9.0,
        min_contour_area_px: int = 24,
    ) -> None:
        self.ground_clearance_m = ground_clearance_m
        self.critical_dist_m = critical_dist_m
        self.warning_dist_m = warning_dist_m
        self.min_contour_area_px = min_contour_area_px

    def process_frame(
        self,
        frame: CameraFrame,
        voxel_grid: VoxelGrid3D,
        update_grid: bool = True,
    ) -> PerceptionOutput:
        depth = frame.depth
        H, W = depth.shape
        fov_rad = math.radians(frame.fov_deg)
        aspect = W / float(H)
        half_w = math.tan(fov_rad / 2.0)
        half_h = half_w / aspect

        u = np.linspace(-half_w, half_w, W)
        v = np.linspace(half_h, -half_h, H)
        uu, vv = np.meshgrid(u, v)

        # Camera-local ray direction components (forward=+X, left=+Y, up=+Z)
        # Note: depth from raycaster is Euclidean distance along ray; normalize ray first
        local_dirs = np.stack([np.ones_like(uu), -uu, vv], axis=-1)
        local_dirs /= np.linalg.norm(local_dirs, axis=-1, keepdims=True)

        if frame.rotation_world is not None:
            world_dirs = local_dirs @ frame.rotation_world.T
            wx_dir, wy_dir, wz_dir = (
                world_dirs[..., 0],
                world_dirs[..., 1],
                world_dirs[..., 2],
            )
        else:
            cy = math.cos(frame.yaw_rad)
            sy = math.sin(frame.yaw_rad)
            wx_dir = local_dirs[..., 0] * cy - local_dirs[..., 1] * sy
            wy_dir = local_dirs[..., 0] * sy + local_dirs[..., 1] * cy
            wz_dir = local_dirs[..., 2]

        origin = np.asarray(frame.position, dtype=np.float64)
        wx = origin[0] + depth * wx_dir
        wy = origin[1] + depth * wy_dir
        wz = origin[2] + depth * wz_dir

        # Valid obstacle hits: closer than 95% of max sensor range & above ground plane
        z_floor = float(voxel_grid.bounds_min[2]) + self.ground_clearance_m
        z_ceil = float(voxel_grid.bounds_max[2]) - 0.15
        hit_valid = (
            (depth > 0.15)
            & (depth < frame.max_range_m * 0.95)
            & (wz > z_floor)
            & (wz < z_ceil)
        )

        # OpenCV morphological cleanup on binary obstacle mask
        raw_mask = (hit_valid.astype(np.uint8)) * 255
        kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3))
        clean_mask = cv2.morphologyEx(raw_mask, cv2.MORPH_CLOSE, kernel)
        clean_mask = cv2.morphologyEx(clean_mask, cv2.MORPH_OPEN, kernel)

        contours, _ = cv2.findContours(clean_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        detected: list[DetectedObstacle] = []

        annotated = frame.rgb.copy()
        # Upscale for crisp HUD readability in UI while preserving pixel coords
        scale = 2 if W <= 200 else 1
        if scale > 1:
            annotated = cv2.resize(
                annotated, (W * scale, H * scale), interpolation=cv2.INTER_NEAREST
            )

        for cnt in contours:
            area = cv2.contourArea(cnt)
            if area < self.min_contour_area_px:
                continue
            x, y, bw, bh = cv2.boundingRect(cnt)
            roi_mask = clean_mask[y : y + bh, x : x + bw] > 0
            roi_depth = depth[y : y + bh, x : x + bw][roi_mask]
            if roi_depth.size == 0:
                continue

            min_d = float(np.min(roi_depth))
            mean_d = float(np.mean(roi_depth))
            cx_px = x + bw // 2
            cy_px = y + bh // 2

            # Estimate 3D world centroid of the detected blob
            roi_wx = wx[y : y + bh, x : x + bw][roi_mask]
            roi_wy = wy[y : y + bh, x : x + bw][roi_mask]
            roi_wz = wz[y : y + bh, x : x + bw][roi_mask]
            w_centroid = (
                float(np.mean(roi_wx)),
                float(np.mean(roi_wy)),
                float(np.mean(roi_wz)),
            )

            if min_d <= self.critical_dist_m:
                severity = "CRITICAL"
                color = (0, 0, 255)  # Red BGR
            elif min_d <= self.warning_dist_m:
                severity = "WARNING"
                color = (0, 165, 255)  # Orange BGR
            else:
                severity = "SAFE"
                color = (60, 220, 60)  # Green BGR

            detected.append(
                DetectedObstacle(
                    bbox=(x, y, bw, bh),
                    centroid_px=(cx_px, cy_px),
                    min_distance_m=min_d,
                    mean_distance_m=mean_d,
                    world_centroid=w_centroid,
                    severity=severity,
                )
            )

            sx, sy_px, sbw, sbh = x * scale, y * scale, bw * scale, bh * scale
            cv2.rectangle(annotated, (sx, sy_px), (sx + sbw, sy_px + sbh), color, 2)
            label = f"{severity[0]}: {min_d:.1f}m"
            cv2.putText(
                annotated,
                label,
                (sx, max(14, sy_px - 5)),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.42,
                color,
                1,
                cv2.LINE_AA,
            )

        # Draw HUD header overlay
        cv2.putText(
            annotated,
            f"t={frame.timestamp:.1f}s | Blobs:{len(detected)}",
            (8, 18),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.48,
            (255, 255, 255),
            1,
            cv2.LINE_AA,
        )

        # Build normalized depth colormap (near=warm/red, far=blue)
        norm_depth = np.clip(1.0 - (depth / frame.max_range_m), 0.0, 1.0)
        depth_u8 = (norm_depth * 255).astype(np.uint8)
        depth_color = cv2.applyColorMap(depth_u8, cv2.COLORMAP_TURBO)
        if scale > 1:
            depth_color = cv2.resize(
                depth_color, (W * scale, H * scale), interpolation=cv2.INTER_NEAREST
            )

        # Extract 3D hit points for voxel grid mapping
        world_hits = np.column_stack([wx[hit_valid], wy[hit_valid], wz[hit_valid]])

        cleared_count = 0
        marked_count = 0
        if update_grid:
            cleared_count = self._clear_visible_free_voxels(
                voxel_grid, frame, depth, half_w, half_h
            )
            if len(world_hits) > 0:
                marked_count = voxel_grid.mark_world_points(
                    world_hits, value=2, clear_previous_dynamic=False
                )
            elif cleared_count > 0:
                voxel_grid.rebuild_inflated()

        # Sort detected obstacles by nearest first
        detected.sort(key=lambda d: d.min_distance_m)

        return PerceptionOutput(
            detected_obstacles=detected,
            world_hit_points=world_hits,
            annotated_bgr=annotated,
            depth_colormap_bgr=depth_color,
            obstacle_mask=clean_mask,
            new_voxels_marked=marked_count,
            cleared_voxels=cleared_count,
        )

    @staticmethod
    def _clear_visible_free_voxels(
        voxel_grid: VoxelGrid3D,
        frame: CameraFrame,
        depth: np.ndarray,
        half_w: float,
        half_h: float,
    ) -> int:
        """Clear sensor-mapped (value==2) voxels that are visibly empty inside the camera frustum."""
        dyn_coords = np.argwhere(voxel_grid.raw_grid == 2)
        if len(dyn_coords) == 0:
            return 0

        centers = voxel_grid.bounds_min + (dyn_coords + 0.5) * voxel_grid.resolution
        origin = np.asarray(frame.position, dtype=np.float64)
        rel = centers - origin

        cy = math.cos(frame.yaw_rad)
        sy = math.sin(frame.yaw_rad)
        # World -> camera local (+X forward, +Y left, +Z up)
        cam_x = rel[:, 0] * cy + rel[:, 1] * sy
        cam_y = -rel[:, 0] * sy + rel[:, 1] * cy
        cam_z = rel[:, 2]

        dist = np.linalg.norm(rel, axis=1)
        in_front = (cam_x > 0.4) & (dist < frame.max_range_m * 0.92)
        if not np.any(in_front):
            return 0

        u_norm = -cam_y[in_front] / cam_x[in_front]
        v_norm = cam_z[in_front] / cam_x[in_front]
        in_fov = (np.abs(u_norm) <= half_w * 0.95) & (np.abs(v_norm) <= half_h * 0.95)
        if not np.any(in_fov):
            return 0

        H, W = depth.shape
        cand_indices = np.where(in_front)[0][in_fov]
        u_sub = u_norm[in_fov]
        v_sub = v_norm[in_fov]

        px = np.clip(np.round(((u_sub / half_w) * 0.5 + 0.5) * (W - 1)).astype(int), 0, W - 1)
        py = np.clip(np.round(((-v_sub / half_h) * 0.5 + 0.5) * (H - 1)).astype(int), 0, H - 1)

        measured_d = depth[py, px]
        # Clear voxel if the camera ray passes cleanly beyond this voxel
        margin = voxel_grid.resolution * 0.85
        clear_mask = dist[cand_indices] + margin < measured_d
        to_clear = dyn_coords[cand_indices[clear_mask]]
        if len(to_clear) == 0:
            return 0

        voxel_grid.raw_grid[to_clear[:, 0], to_clear[:, 1], to_clear[:, 2]] = 0
        return int(len(to_clear))
