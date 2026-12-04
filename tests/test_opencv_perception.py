"""Tests for OpenCV depth/RGB obstacle detection and 3D frustum mapping."""

from src.environment.models import Obstacle3D, ObstacleShape, WorldSpec
from src.environment.voxel_grid import VoxelGrid3D
from src.perception.opencv_mapper import OpenCVObstacleMapper
from src.simulation.virtual_backend import VirtualDroneBackend


def test_opencv_mapper_detects_front_obstacle_and_maps_voxels():
    world = WorldSpec(
        name="SensorTest",
        description="Obstacle directly in front of drone",
        bounds_min=(0.0, 0.0, 0.0),
        bounds_max=(30.0, 30.0, 10.0),
        resolution=1.0,
        start=(5.0, 15.0, 5.0),
        goal=(25.0, 15.0, 5.0),
        obstacles=[
            Obstacle3D(
                "Target-Block", (12.0, 15.0, 5.0), (3.0, 4.0, 6.0),
                shape=ObstacleShape.BOX, initially_known=False,
            )
        ],
        sensor_range_m=15.0,
    )
    backend = VirtualDroneBackend(world)
    frame = backend.get_camera_frame()
    grid = VoxelGrid3D(world.bounds_min, world.bounds_max, resolution=1.0, inflation_radius_m=1.1)
    mapper = OpenCVObstacleMapper()
    out = mapper.process_frame(frame, grid, update_grid=True)

    assert len(out.detected_obstacles) >= 1
    nearest = out.detected_obstacles[0]
    assert 4.0 <= nearest.min_distance_m <= 7.0
    assert out.new_voxels_marked > 0
    assert grid.is_occupied_world((10.5, 15.0, 5.0), use_inflated=False)
