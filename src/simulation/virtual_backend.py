"""Built-in 3D virtual drone environment with vectorized raycasted RGB & Depth camera."""

from __future__ import annotations

import copy
import math
import numpy as np

from src.environment.models import (
    CameraFrame,
    DroneState,
    Obstacle3D,
    ObstacleShape,
    WorldSpec,
)


def _hex_to_bgr(hex_color: str) -> tuple[int, int, int]:
    h = hex_color.lstrip("#")
    if len(h) != 6:
        return (80, 80, 220)
    r = int(h[0:2], 16)
    g = int(h[2:4], 16)
    b = int(h[4:6], 16)
    return (b, g, r)


class VirtualDroneBackend:
    """Self-contained 3D drone physics + depth/RGB sensor simulation."""

    def __init__(
        self,
        world: WorldSpec,
        cam_width: int = 160,
        cam_height: int = 120,
    ) -> None:
        self.world = copy.deepcopy(world)
        self.cam_width = cam_width
        self.cam_height = cam_height

        # Precompute camera ray directions in camera-local frame (+X forward, +Y left, +Z up)
        fov_rad = math.radians(self.world.sensor_fov_deg)
        aspect = cam_width / float(cam_height)
        half_w = math.tan(fov_rad / 2.0)
        half_h = half_w / aspect

        u = np.linspace(-half_w, half_w, cam_width)
        v = np.linspace(half_h, -half_h, cam_height)  # top to bottom
        uu, vv = np.meshgrid(u, v)

        # Camera local convention for ray direction:
        # forward = +X, right = -Y (so pixel left u<0 maps to +Y), up = +Z
        dx = np.ones_like(uu)
        dy = -uu
        dz = vv
        dirs = np.stack([dx, dy, dz], axis=-1)
        norms = np.linalg.norm(dirs, axis=-1, keepdims=True)
        self._local_ray_dirs = (dirs / norms).reshape(-1, 3)

        self.state = DroneState(position=self.world.start)
        self.reset()

    def reset(self) -> DroneState:
        dx = self.world.goal[0] - self.world.start[0]
        dy = self.world.goal[1] - self.world.start[1]
        yaw = math.atan2(dy, dx) if (abs(dx) + abs(dy)) > 1e-6 else 0.0
        self.state = DroneState(
            position=self.world.start,
            velocity=(0.0, 0.0, 0.0),
            yaw_rad=yaw,
            timestamp=0.0,
            collided=False,
            min_obstacle_clearance=float("inf"),
        )
        _, clearance = self.check_collision()
        self.state.min_obstacle_clearance = clearance
        return self.state

    def get_drone_state(self) -> DroneState:
        return self.state

    def add_dynamic_obstacle(self, obstacle: Obstacle3D) -> None:
        self.world.obstacles.append(obstacle)

    def get_active_obstacles(self) -> list[tuple[Obstacle3D, tuple[float, float, float]]]:
        t = self.state.timestamp
        active: list[tuple[Obstacle3D, tuple[float, float, float]]] = []
        for obs in self.world.obstacles:
            if obs.is_active(t):
                active.append((obs, obs.position_at(t)))
        return active

    def check_collision(self) -> tuple[bool, float]:
        t = self.state.timestamp
        pos = self.state.position
        bmin = self.world.bounds_min
        bmax = self.world.bounds_max

        # Boundary clearance
        boundary_clearances = [
            pos[0] - bmin[0],
            bmax[0] - pos[0],
            pos[1] - bmin[1],
            bmax[1] - pos[1],
            pos[2] - bmin[2],
            bmax[2] - pos[2],
        ]
        min_clearance = min(boundary_clearances) - self.world.drone_radius

        for obs in self.world.obstacles:
            dist = obs.distance_to_point(pos, t) - self.world.drone_radius
            if dist < min_clearance:
                min_clearance = dist

        return (min_clearance <= 0.0, float(min_clearance))

    def step_towards(self, target: tuple[float, float, float], dt: float) -> DroneState:
        """Advance drone kinematically towards target waypoint by dt seconds."""
        pos = np.asarray(self.state.position, dtype=np.float64)
        tgt = np.asarray(target, dtype=np.float64)
        delta = tgt - pos
        dist = float(np.linalg.norm(delta))

        max_step = self.world.cruise_speed_mps * dt
        if dist > 1e-6:
            direction = delta / dist
            move_dist = min(dist, max_step)
            new_pos = pos + direction * move_dist
            vel = direction * (move_dist / max(dt, 1e-6))
            horiz_norm = float(np.hypot(direction[0], direction[1]))
            if horiz_norm > 0.05:
                target_yaw = math.atan2(direction[1], direction[0])
                yaw = _lerp_angle(self.state.yaw_rad, target_yaw, min(1.0, dt * 6.0))
            else:
                yaw = self.state.yaw_rad
        else:
            new_pos = pos
            vel = np.zeros(3, dtype=np.float64)
            yaw = self.state.yaw_rad

        new_t = self.state.timestamp + dt
        self.state = DroneState(
            position=(float(new_pos[0]), float(new_pos[1]), float(new_pos[2])),
            velocity=(float(vel[0]), float(vel[1]), float(vel[2])),
            yaw_rad=yaw,
            timestamp=new_t,
            collided=self.state.collided,
            min_obstacle_clearance=self.state.min_obstacle_clearance,
        )

        # Sub-step collision check during motion
        collided, clearance = self.check_collision()
        if collided:
            self.state.collided = True
        self.state.min_obstacle_clearance = min(self.state.min_obstacle_clearance, clearance)
        return self.state

    def get_camera_frame(self) -> CameraFrame:
        """Render synthetic forward-facing BGR scene image and metric depth map via raycasting."""
        H, W = self.cam_height, self.cam_width
        N = H * W
        max_range = float(self.world.sensor_range_m)

        cy = math.cos(self.state.yaw_rad)
        sy = math.sin(self.state.yaw_rad)
        # Rotate camera local rays (+X forward, +Y left, +Z up) by yaw around Z
        rx = self._local_ray_dirs[:, 0] * cy - self._local_ray_dirs[:, 1] * sy
        ry = self._local_ray_dirs[:, 0] * sy + self._local_ray_dirs[:, 1] * cy
        rz = self._local_ray_dirs[:, 2]
        rays = np.stack([rx, ry, rz], axis=-1)  # (N, 3)

        origin = np.asarray(self.state.position, dtype=np.float64)

        best_t = np.full(N, max_range, dtype=np.float64)
        hit_color = np.zeros((N, 3), dtype=np.float64)
        hit_mask = np.zeros(N, dtype=bool)

        # Sky + ground background rendering
        sky_t = np.clip((rays[:, 2] + 0.15) / 0.65, 0.0, 1.0)
        # Sky gradient (BGR): horizon light blue-gray to upper deep slate-blue
        bg_b = (215 * (1.0 - sky_t) + 125 * sky_t)
        bg_g = (195 * (1.0 - sky_t) + 75 * sky_t)
        bg_r = (175 * (1.0 - sky_t) + 40 * sky_t)
        hit_color[:, 0] = bg_b
        hit_color[:, 1] = bg_g
        hit_color[:, 2] = bg_r

        # Ground plane intersection at z = bounds_min[2]
        z_ground = self.world.bounds_min[2]
        down_mask = rays[:, 2] < -1e-4
        if np.any(down_mask):
            t_ground = (z_ground - origin[2]) / rays[down_mask, 2]
            valid_g = (t_ground > 0.05) & (t_ground < max_range)
            g_indices = np.where(down_mask)[0][valid_g]
            tg = t_ground[valid_g]
            gx = origin[0] + tg * rays[g_indices, 0]
            gy = origin[1] + tg * rays[g_indices, 1]
            checker = ((np.floor(gx / 2.0) + np.floor(gy / 2.0)) % 2) == 0
            best_t[g_indices] = tg
            hit_mask[g_indices] = True
            # Subtle dark-slate / grid ground
            hit_color[g_indices, 0] = np.where(checker, 72, 58)
            hit_color[g_indices, 1] = np.where(checker, 66, 52)
            hit_color[g_indices, 2] = np.where(checker, 58, 46)

        # Raycast active obstacles
        t_now = self.state.timestamp
        for obs in self.world.obstacles:
            if not obs.is_active(t_now):
                continue
            center = np.asarray(obs.position_at(t_now), dtype=np.float64)
            hx, hy, hz = obs.half_extents()

            if obs.shape == ObstacleShape.SPHERE:
                r = max(hx, hy, hz)
                t_hit, shade = _intersect_sphere(origin, rays, center, r)
            elif obs.shape == ObstacleShape.CYLINDER:
                r = max(hx, hy)
                t_hit, shade = _intersect_cylinder(origin, rays, center, r, hz)
            else:
                bmin = center - np.array([hx, hy, hz])
                bmax = center + np.array([hx, hy, hz])
                t_hit, shade = _intersect_aabb(origin, rays, bmin, bmax)

            closer = (t_hit > 0.05) & (t_hit < best_t)
            if np.any(closer):
                best_t[closer] = t_hit[closer]
                hit_mask[closer] = True
                bgr = np.array(_hex_to_bgr(obs.color), dtype=np.float64)
                fog = np.clip(1.0 - (t_hit[closer] / (max_range * 1.4)), 0.35, 1.0)
                shaded = bgr * (shade[closer, None] * fog[:, None])
                hit_color[closer] = shaded

        depth_map = best_t.reshape(H, W).astype(np.float32)
        rgb_img = np.clip(hit_color.reshape(H, W, 3), 0, 255).astype(np.uint8)

        return CameraFrame(
            rgb=rgb_img,
            depth=depth_map,
            position=self.state.position,
            yaw_rad=self.state.yaw_rad,
            fov_deg=self.world.sensor_fov_deg,
            max_range_m=max_range,
            timestamp=t_now,
        )


def _lerp_angle(a: float, b: float, alpha: float) -> float:
    diff = (b - a + math.pi) % (2.0 * math.pi) - math.pi
    return a + alpha * diff


def _intersect_aabb(
    origin: np.ndarray,
    rays: np.ndarray,
    bmin: np.ndarray,
    bmax: np.ndarray,
) -> tuple[np.ndarray, np.ndarray]:
    inv_d = np.where(np.abs(rays) > 1e-8, 1.0 / np.where(np.abs(rays) > 1e-8, rays, 1e-8), 1e8)
    t1 = (bmin - origin) * inv_d
    t2 = (bmax - origin) * inv_d
    tmin = np.minimum(t1, t2)
    tmax = np.maximum(t1, t2)
    t_enter = np.max(tmin, axis=1)
    t_exit = np.min(tmax, axis=1)
    hit = (t_exit >= t_enter) & (t_exit > 0.0) & (t_enter > 0.0)
    t_out = np.where(hit, t_enter, np.inf)

    # Simple face normal shading based on which axis entered last
    axis = np.argmax(tmin, axis=1)
    shade = np.where(axis == 2, 0.98, np.where(axis == 0, 0.82, 0.70))
    return t_out, shade


def _intersect_sphere(
    origin: np.ndarray,
    rays: np.ndarray,
    center: np.ndarray,
    radius: float,
) -> tuple[np.ndarray, np.ndarray]:
    oc = origin - center
    b = np.sum(rays * oc, axis=1)
    c = float(np.dot(oc, oc)) - radius * radius
    disc = b * b - c
    valid = disc >= 0.0
    sqrt_d = np.sqrt(np.maximum(disc, 0.0))
    t = -b - sqrt_d
    hit = valid & (t > 0.0)
    t_out = np.where(hit, t, np.inf)

    hit_pts = origin + np.where(hit, t, 0.0)[:, None] * rays
    normals = (hit_pts - center) / max(radius, 1e-6)
    light_dir = np.array([0.4, 0.3, 0.86])
    shade = np.clip(0.45 + 0.55 * np.sum(normals * light_dir, axis=1), 0.35, 1.0)
    return t_out, shade


def _intersect_cylinder(
    origin: np.ndarray,
    rays: np.ndarray,
    center: np.ndarray,
    radius: float,
    hz: float,
) -> tuple[np.ndarray, np.ndarray]:
    ox = origin[0] - center[0]
    oy = origin[1] - center[1]
    dx = rays[:, 0]
    dy = rays[:, 1]

    a = dx * dx + dy * dy
    b = 2.0 * (ox * dx + oy * dy)
    c = ox * ox + oy * oy - radius * radius
    disc = b * b - 4.0 * a * c
    valid = (disc >= 0.0) & (a > 1e-8)
    sqrt_d = np.sqrt(np.maximum(disc, 0.0))
    denom = np.where(a > 1e-8, 2.0 * a, 1.0)
    t = (-b - sqrt_d) / denom
    z_at_t = origin[2] + t * rays[:, 2]
    hit = valid & (t > 0.0) & (np.abs(z_at_t - center[2]) <= hz)
    t_out = np.where(hit, t, np.inf)

    hit_x = ox + np.where(hit, t, 0.0) * dx
    hit_y = oy + np.where(hit, t, 0.0) * dy
    shade = np.clip(0.55 + 0.45 * (hit_x * 0.6 + hit_y * 0.4) / max(radius, 1e-6), 0.4, 1.0)
    return t_out, shade
