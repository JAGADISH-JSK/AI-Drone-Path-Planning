"""Microsoft AirSim adapter implementing SimulationBackend for live Unreal Engine runs."""

from __future__ import annotations

import math
import socket
import time
from threading import Event
import numpy as np

from src.environment.models import (
    CameraFrame,
    DroneState,
    Obstacle3D,
    ObstacleShape,
    WorldSpec,
)


def check_airsim_status(host: str = "127.0.0.1", port: int = 41451, timeout_s: float = 0.6) -> tuple[bool, str]:
    """Check whether the `airsim` Python package is installed and the UE AirSim server is reachable."""
    try:
        import airsim  # type: ignore # noqa: F401
    except ImportError:
        return (
            False,
            "Install the AirSim Python client in this environment.",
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


def scene_objects_to_obstacles(client) -> list[Obstacle3D]:
    """Approximate supported Blocks actors as obstacles using their pose and scale."""
    obstacle_prefixes = (
        "templatecube",
        "cone",
        "cylinder",
        "orangeball",
    )
    obstacles: list[Obstacle3D] = []
    for name in client.simListSceneObjects(".*"):
        normalized_name = name.lower()
        if not normalized_name.startswith(obstacle_prefixes):
            continue

        pose = client.simGetObjectPose(name)
        scale = client.simGetObjectScale(name)
        size = (
            abs(float(scale.x_val)),
            abs(float(scale.y_val)),
            abs(float(scale.z_val)),
        )
        if not all(math.isfinite(value) and 0.1 <= value <= 200.0 for value in size):
            continue

        position = pose.position
        center = AirSimBackend._ned_to_world(
            (position.x_val, position.y_val, position.z_val)
        )
        if normalized_name.startswith("templatecube"):
            shape = ObstacleShape.BOX
        elif normalized_name.startswith("orangeball"):
            shape = ObstacleShape.SPHERE
        else:
            shape = ObstacleShape.CYLINDER
        obstacles.append(
            Obstacle3D(
                obstacle_id=name,
                center=center,
                size=size,
                shape=shape,
                initially_known=True,
            )
        )

    if not obstacles:
        raise RuntimeError(
            "AirSim returned no supported Blocks obstacle actors "
            "(TemplateCube, Cone, Cylinder, or OrangeBall)."
        )
    return obstacles


def scene_map_bounds(
    obstacles: list[Obstacle3D],
    current_position: tuple[float, float, float],
    margin_m: float = 10.0,
) -> tuple[tuple[float, float, float], tuple[float, float, float]]:
    """Create selectable XY bounds around scene obstacles and the current drone."""
    if not obstacles:
        raise ValueError("Cannot calculate scene bounds without mapped obstacles.")
    if not math.isfinite(margin_m) or margin_m <= 0.0:
        raise ValueError("margin_m must be a finite positive distance.")

    positions = [np.asarray(current_position, dtype=np.float64)]
    lower_z = [float(current_position[2])]
    upper_z = [float(current_position[2])]
    for obstacle in obstacles:
        center = np.asarray(obstacle.center, dtype=np.float64)
        half_extents = np.asarray(obstacle.half_extents(), dtype=np.float64)
        positions.extend((center[:2] - half_extents[:2], center[:2] + half_extents[:2]))
        lower_z.append(float(center[2] - half_extents[2]))
        upper_z.append(float(center[2] + half_extents[2]))

    xy_positions = np.asarray([point[:2] for point in positions])
    lower_xy = np.min(xy_positions, axis=0) - margin_m
    upper_xy = np.max(xy_positions, axis=0) + margin_m
    lowest_z = min(lower_z)
    lower_z_value = min(lower_z) - 3.0 if lowest_z < 0.0 else 0.0
    bounds_min = (
        float(lower_xy[0]),
        float(lower_xy[1]),
        float(lower_z_value),
    )
    bounds_max = (
        float(upper_xy[0]),
        float(upper_xy[1]),
        max(12.0, max(upper_z) + 3.0),
    )
    return bounds_min, bounds_max


def get_airsim_scene_snapshot(
    host: str = "127.0.0.1",
) -> tuple[list[Obstacle3D], tuple[float, float, float]]:
    """Read supported obstacle actors and current drone position from AirSim."""
    try:
        import airsim  # type: ignore
    except ImportError as exc:
        raise RuntimeError("The AirSim Python client is not installed.") from exc

    client = airsim.MultirotorClient(ip=host, timeout_value=8)
    try:
        obstacles = scene_objects_to_obstacles(client)
        state = client.getMultirotorState()
    except Exception as exc:
        raise RuntimeError(f"Cannot read the AirSim scene: {exc}") from exc
    finally:
        client.client.close()
    position = state.kinematics_estimated.position
    current_position = AirSimBackend._ned_to_world(
        (position.x_val, position.y_val, position.z_val)
    )
    return obstacles, current_position


def get_airsim_scene_obstacles(host: str = "127.0.0.1") -> list[Obstacle3D]:
    """Read supported static obstacle actors from the connected AirSim scene."""
    obstacles, _ = get_airsim_scene_snapshot(host)
    return obstacles


class AirSimBackend:
    """Adapter around `airsim.MultirotorClient` using Z-up world coordinates."""

    MAX_FLIGHT_SPEED_MPS = 2.0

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
        self.speed_mps = min(max(world.cruise_speed_mps, 0.1), self.MAX_FLIGHT_SPEED_MPS)
        self.client = airsim.MultirotorClient(ip=host, timeout_value=12)
        self._sim_time = 0.0
        self._collided = False
        self.collision_object = ""
        self.collision_position = None
        self.stop_requested = Event()
        self.stop_reason = ""
        self._origin_ns = None
        self._collision_stamp = None
        self._min_clearance = math.inf

    @staticmethod
    def _world_to_ned(pt: tuple[float, float, float]) -> tuple[float, float, float]:
        # Dashboard: +X north, +Y west, +Z up. AirSim: north, east, down.
        return (float(pt[0]), float(-pt[1]), float(-pt[2]))

    @staticmethod
    def _ned_to_world(pt: tuple[float, float, float]) -> tuple[float, float, float]:
        return (float(pt[0]), float(-pt[1]), float(-pt[2]))

    def reset(self) -> DroneState:
        """Place SimpleFlight at the selected XY, launch vertically and verify before routing."""
        if self.client.simIsPause():
            raise RuntimeError("Resume AirSim before starting a flight.")
        if self.stop_requested.is_set():
            raise RuntimeError("Flight cancelled before launch.")
        airsim = self._airsim
        self.client.enableApiControl(True, self.vehicle_name)
        if not self.client.armDisarm(True, self.vehicle_name):
            raise RuntimeError("AirSim could not arm the simulated drone.")
        sx, sy, sz = self._world_to_ned(self.world.start)
        self._sim_time = 0.0
        self._origin_ns = None
        self._min_clearance = math.inf
        self._collided = False
        self.collision_object = ""
        self.collision_position = None
        self._collision_stamp = self.client.simGetCollisionInfo(self.vehicle_name).time_stamp
        # AirSim's takeoff climbs 1.5 m. Skip collision testing only for the
        # discontinuous pose change, never for takeoff or the route itself.
        pose = airsim.Pose(airsim.Vector3r(sx, sy, sz + 1.5), airsim.to_quaternion(0, 0, 0))
        self.client.simSetVehiclePose(pose, True, vehicle_name=self.vehicle_name)
        self.client.takeoffAsync(timeout_sec=8, vehicle_name=self.vehicle_name).get()
        state = self.get_drone_state()
        if state.collided or math.dist(state.position, self.world.start) > 0.5:
            raise RuntimeError("AirSim could not establish the selected start. Flight aborted.")
        if self.stop_requested.is_set():
            raise RuntimeError("Flight stopped at the start.")
        return state

    def resume_here(self) -> DroneState:
        """Continue from an airborne pickup without changing the simulated pose."""
        if self.client.simIsPause() or self.stop_requested.is_set():
            raise RuntimeError("Cannot continue while AirSim is paused or the flight is stopped.")
        ms = self.client.getMultirotorState(vehicle_name=self.vehicle_name)
        if ms.landed_state != self._airsim.LandedState.Flying:
            raise RuntimeError("The drone has landed. Start a new mission.")
        self.client.enableApiControl(True, self.vehicle_name)
        self._collision_stamp = self.client.simGetCollisionInfo(self.vehicle_name).time_stamp
        state = self.get_drone_state()
        if state.collided or math.dist(state.position, self.world.start) > 1.2:
            raise RuntimeError("Drone moved away from the source during planning.")
        return state

    def get_drone_state(self) -> DroneState:
        ms = self.client.getMultirotorState(vehicle_name=self.vehicle_name)
        if self._origin_ns is None:
            self._origin_ns = ms.timestamp
        self._sim_time = max(0.0, (ms.timestamp - self._origin_ns) / 1e9)
        pos_ned = ms.kinematics_estimated.position
        vel_ned = ms.kinematics_estimated.linear_velocity
        orient = ms.kinematics_estimated.orientation
        _, _, yaw_ned = self._airsim.to_eularian_angles(orient)
        pos_w = self._ned_to_world((pos_ned.x_val, pos_ned.y_val, pos_ned.z_val))
        vel_w = self._ned_to_world((vel_ned.x_val, vel_ned.y_val, vel_ned.z_val))
        collided, _ = self.check_collision()
        clearance = min(
            (o.distance_to_point(pos_w, self._sim_time) for o in self.world.obstacles),
            default=math.inf,
        ) - self.world.drone_radius
        self._min_clearance = min(self._min_clearance, clearance)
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
        camera_info = self.client.simGetCameraInfo(
            self.camera_name, vehicle_name=self.vehicle_name
        )

        rgb_1d = np.frombuffer(scene_resp.image_data_uint8, dtype=np.uint8)
        rgb = rgb_1d.reshape(scene_resp.height, scene_resp.width, 3)

        depth = airsim.list_to_2d_float_array(
            depth_resp.image_data_float, depth_resp.width, depth_resp.height
        ).astype(np.float32)
        depth = np.clip(depth, 0.05, self.world.sensor_range_m)

        camera_position = camera_info.pose.position
        camera_position_world = self._ned_to_world(
            (
                camera_position.x_val,
                camera_position.y_val,
                camera_position.z_val,
            )
        )
        camera_roll, camera_pitch, camera_yaw = self._airsim.to_eularian_angles(
            camera_info.pose.orientation
        )
        cr, sr = math.cos(camera_roll), math.sin(camera_roll)
        cp, sp = math.cos(camera_pitch), math.sin(camera_pitch)
        cy, sy = math.cos(camera_yaw), math.sin(camera_yaw)
        rotation_ned = np.array(
            [
                [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                [-sp, cp * sr, cp * cr],
            ],
            dtype=np.float64,
        )
        ned_to_world = np.diag([1.0, -1.0, -1.0])
        rotation_world = ned_to_world @ rotation_ned @ ned_to_world
        return CameraFrame(
            rgb=rgb,
            depth=depth,
            position=camera_position_world,
            yaw_rad=-float(camera_yaw),
            fov_deg=float(camera_info.fov),
            max_range_m=self.world.sensor_range_m,
            timestamp=self._sim_time,
            rotation_world=rotation_world,
        )

    def step_towards(self, target: tuple[float, float, float], dt: float) -> DroneState:
        if not math.isfinite(dt) or dt <= 0.0:
            raise ValueError("dt must be a finite positive duration")

        flight_altitude_m = max(2.0, self.world.start[2])
        target = (target[0], target[1], flight_altitude_m)
        current_state = self.get_drone_state()
        current_ned = np.asarray(self._world_to_ned(current_state.position))
        target_ned = np.asarray(self._world_to_ned(target))
        delta_ned = target_ned - current_ned
        distance_m = float(np.linalg.norm(delta_ned))
        if distance_m > 1e-6:
            direction_ned = delta_ned / distance_m
            yaw_deg = math.degrees(math.atan2(direction_ned[1], direction_ned[0]))
            timeout_s = max(3.0, distance_m / self.speed_mps * 4.0 + 2.0)
            self.client.moveToPositionAsync(
                float(target_ned[0]),
                float(target_ned[1]),
                float(target_ned[2]),
                self.speed_mps,
                timeout_sec=timeout_s,
                drivetrain=self._airsim.DrivetrainType.ForwardOnly,
                yaw_mode=self._airsim.YawMode(False, yaw_deg),
                vehicle_name=self.vehicle_name,
            ).join()
        else:
            self.client.hoverAsync(vehicle_name=self.vehicle_name).join()
        self._sim_time += dt
        return self.get_drone_state()

    def follow_path(
        self,
        path: list[tuple[float, float, float]],
        on_state=None,
    ) -> list[DroneState]:
        if not path or self.stop_requested.is_set():
            if self.stop_requested.is_set():
                self.stop_reason = "Flight stopped"
            state = self.get_drone_state()
            if on_state is not None:
                on_state(state)
            return [state]

        flight_altitude_m = max(2.0, self.world.start[2])
        points = [
            self._airsim.Vector3r(
                *self._world_to_ned((point[0], point[1], flight_altitude_m))
            )
            for point in path
        ]
        start = getattr(self, "_last_path_position", self.world.start)
        path_length_m = math.dist(start, path[0]) + sum(
            math.dist(path[index - 1], path[index])
            for index in range(1, len(path))
        )
        timeout_s = max(10.0, path_length_m / self.speed_mps * 4.0 + 5.0)
        future = self.client.moveOnPathAsync(
            points,
            self.speed_mps,
            timeout_sec=timeout_s,
            drivetrain=self._airsim.DrivetrainType.ForwardOnly,
            yaw_mode=self._airsim.YawMode(False, 0.0),
            lookahead=1.5,
            adaptive_lookahead=0,
            vehicle_name=self.vehicle_name,
        )
        # msgpack-rpc-python copies the session timeout to each future and
        # offers no public per-call setter. Extend only this long-running RPC.
        future._timeout = math.ceil(timeout_s + 5)
        # Polling state services the same msgpack RPC loop as moveOnPath.
        # Never run the client's Tornado loop from two threads.
        completed = Event()
        future.attach_callback(lambda _: completed.set())
        states: list[DroneState] = []
        deadline = time.monotonic() + timeout_s + 5
        while True:
            state = self.get_drone_state()
            states.append(state)
            if on_state is not None:
                on_state(state)
            if state.collided or self.stop_requested.is_set() or time.monotonic() > deadline:
                self.stop_reason = (
                    "Collision detected" if state.collided else
                    "Flight stopped" if self.stop_requested.is_set() else "Flight timed out"
                )
                self.client.cancelLastTask(self.vehicle_name)
                self.client.hoverAsync(vehicle_name=self.vehicle_name).get()
                break
            if completed.is_set():
                future.get()
                break
            time.sleep(0.12)
        self._last_path_position = states[-1].position
        return states

    def check_collision(self) -> tuple[bool, float]:
        info = self.client.simGetCollisionInfo(vehicle_name=self.vehicle_name)
        # A brief collision can be over between polls. AirSim retains its timestamp.
        if self._collision_stamp is not None and info.time_stamp != self._collision_stamp and not self._collided:
            self._collided = True
            self.collision_object = info.object_name
            p = info.position
            self.collision_position = self._ned_to_world((p.x_val, p.y_val, p.z_val))
        return self._collided, 0.0 if self._collided else self._min_clearance

    def get_active_obstacles(self) -> list[tuple[Obstacle3D, tuple[float, float, float]]]:
        return [(obs, obs.position_at(self._sim_time)) for obs in self.world.obstacles if obs.is_active(self._sim_time)]

    def add_dynamic_obstacle(self, obstacle: Obstacle3D) -> None:
        self.world.obstacles.append(obstacle)
