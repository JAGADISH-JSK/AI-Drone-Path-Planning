"""Microsoft AirSim adapter implementing SimulationBackend for live Unreal Engine runs."""

from __future__ import annotations

import math
import socket
import numpy as np

from src.environment.models import CameraFrame, DroneState, Obstacle3D, WorldSpec


def check_airsim_status(host: str = "127.0.0.1", port: int = 41451, timeout_s: float = 0.6) -> tuple[bool, str]:
    """Check whether the `airsim` Python package is installed and the UE AirSim server is reachable."""
    try:
        import airsim  # type: ignore # noqa: F401
    except ImportError:
        return (
            False,
            "Python `airsim` package is not installed in this environment (built-in 3D simulator is active).",
        )

    sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    sock.settimeout(timeout_s)
    try:
        sock.connect((host, port))
        return True, f"Connected to Microsoft AirSim RPC server at {host}:{port}."
    except OSError:
        return (
            False,
            f"`airsim` package found, but no AirSim Unreal server is listening on {host}:{port}.",
        )
    finally:
        sock.close()


class AirSimBackend:
    """Adapter around `airsim.MultirotorClient` using Z-up world coordinates."""

    def __init__(
        self,
        world: WorldSpec,
        host: str = "127.0.0.1",
        vehicle_name: str = "",
        camera_name: str = "0",
    ) -> None:
        try:
            import airsim  # type: ignore
        except ImportError as exc:
            raise RuntimeError(
                "Microsoft AirSim Python client is not installed. "
                "Start the AirSim Unreal binary and install `airsim` in a compatible Python env, "
                "or switch to the built-in 3D Virtual Backend."
            ) from exc

        self._airsim = airsim
        self.world = world
        self.vehicle_name = vehicle_name
        self.camera_name = camera_name
        self.client = airsim.MultirotorClient(ip=host)
        self.client.confirmConnection()
        self._sim_time = 0.0
        self._collided = False

    @staticmethod
    def _world_to_ned(pt: tuple[float, float, float]) -> tuple[float, float, float]:
        # World: +X North/East, +Y Left, +Z Up  ->  AirSim NED: +X, -Y, -Z
        return (float(pt[0]), float(-pt[1]), float(-pt[2]))

    @staticmethod
    def _ned_to_world(pt: tuple[float, float, float]) -> tuple[float, float, float]:
        return (float(pt[0]), float(-pt[1]), float(-pt[2]))

    def reset(self) -> DroneState:
        self.client.reset()
        self.client.enableApiControl(True, self.vehicle_name)
        self.client.armDisarm(True, self.vehicle_name)
        self.client.takeoffAsync(vehicle_name=self.vehicle_name).join()
        sx, sy, sz = self._world_to_ned(self.world.start)
        self.client.moveToPositionAsync(
            sx, sy, sz, self.world.cruise_speed_mps, vehicle_name=self.vehicle_name
        ).join()
        self._sim_time = 0.0
        self._collided = False
        return self.get_drone_state()

    def get_drone_state(self) -> DroneState:
        ms = self.client.getMultirotorState(vehicle_name=self.vehicle_name)
        pos_ned = ms.kinematics_estimated.position
        vel_ned = ms.kinematics_estimated.linear_velocity
        orient = ms.kinematics_estimated.orientation
        _, _, yaw_ned = self._airsim.to_eularian_angles(orient)
        pos_w = self._ned_to_world((pos_ned.x_val, pos_ned.y_val, pos_ned.z_val))
        vel_w = self._ned_to_world((vel_ned.x_val, vel_ned.y_val, vel_ned.z_val))
        collided, clearance = self.check_collision()
        return DroneState(
            position=pos_w,
            velocity=vel_w,
            yaw_rad=-float(yaw_ned),
            timestamp=self._sim_time,
            collided=collided,
            min_obstacle_clearance=clearance,
        )

    def get_camera_frame(self) -> CameraFrame:
        airsim = self._airsim
        requests = [
            airsim.ImageRequest(self.camera_name, airsim.ImageType.Scene, False, False),
            airsim.ImageRequest(self.camera_name, airsim.ImageType.DepthPerspective, True, False),
        ]
        responses = self.client.simGetImages(requests, vehicle_name=self.vehicle_name)
        scene_resp, depth_resp = responses[0], responses[1]

        rgb_1d = np.frombuffer(scene_resp.image_data_uint8, dtype=np.uint8)
        rgb = rgb_1d.reshape(scene_resp.height, scene_resp.width, 3)

        depth = airsim.list_to_2d_float_array(
            depth_resp.image_data_float, depth_resp.width, depth_resp.height
        ).astype(np.float32)
        depth = np.clip(depth, 0.05, self.world.sensor_range_m)

        state = self.get_drone_state()
        return CameraFrame(
            rgb=rgb,
            depth=depth,
            position=state.position,
            yaw_rad=state.yaw_rad,
            fov_deg=self.world.sensor_fov_deg,
            max_range_m=self.world.sensor_range_m,
            timestamp=self._sim_time,
        )

    def step_towards(self, target: tuple[float, float, float], dt: float) -> DroneState:
        tx, ty, tz = self._world_to_ned(target)
        self.client.moveToPositionAsync(
            tx,
            ty,
            tz,
            self.world.cruise_speed_mps,
            timeout_sec=max(0.2, dt * 2.0),
            vehicle_name=self.vehicle_name,
        ).join()
        self._sim_time += dt
        return self.get_drone_state()

    def check_collision(self) -> tuple[bool, float]:
        info = self.client.simGetCollisionInfo(vehicle_name=self.vehicle_name)
        has_collided = bool(info.has_collided)
        if has_collided:
            self._collided = True
        return (self._collided or has_collided, 0.0 if has_collided else math.inf)

    def get_active_obstacles(self) -> list[tuple[Obstacle3D, tuple[float, float, float]]]:
        return [(obs, obs.position_at(self._sim_time)) for obs in self.world.obstacles if obs.is_active(self._sim_time)]

    def add_dynamic_obstacle(self, obstacle: Obstacle3D) -> None:
        self.world.obstacles.append(obstacle)
