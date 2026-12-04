"""Preset 3D simulation scenarios covering static, unknown pop-up, and dynamic obstacles."""

from __future__ import annotations

import copy
from src.environment.models import Obstacle3D, ObstacleShape, WorldSpec


def get_scenario_catalog() -> dict[str, WorldSpec]:
    """Return dictionary of preset 3D autonomous drone navigation scenarios."""
    return {
        "Pop-Up Surprise": _popup_surprise(),
        "Urban Corridor": _urban_corridor(),
        "Dynamic Warehouse": _dynamic_warehouse(),
        "Forest Canopy Slalom": _forest_slalom(),
        "Multi-Threat Canyon": _multi_threat_canyon(),
    }


def clone_scenario(name: str) -> WorldSpec:
    catalog = get_scenario_catalog()
    if name not in catalog:
        raise KeyError(f"Unknown scenario '{name}'. Available: {list(catalog.keys())}")
    return copy.deepcopy(catalog[name])


def _popup_surprise() -> WorldSpec:
    """Initial path looks clear, then unexpected static & moving obstacles block the route."""
    obstacles = [
        Obstacle3D(
            "Building-A", (14.0, 10.0, 5.0), (4.0, 4.0, 10.0),
            shape=ObstacleShape.BOX, color="#3b82f6", initially_known=True,
        ),
        Obstacle3D(
            "Building-B", (10.0, 22.0, 5.0), (4.0, 4.0, 10.0),
            shape=ObstacleShape.BOX, color="#3b82f6", initially_known=True,
        ),
        Obstacle3D(
            "Tower-C", (26.0, 18.0, 6.0), (4.0, 4.0, 12.0),
            shape=ObstacleShape.BOX, color="#6366f1", initially_known=True,
        ),
        # Unknown barrier sitting directly on the naive diagonal path
        Obstacle3D(
            "Unmapped-Wall", (20.0, 20.0, 5.0), (3.0, 6.5, 9.0),
            shape=ObstacleShape.BOX, color="#f97316", initially_known=False,
        ),
        # Sudden pop-up obstacle appearing mid-flight near (28, 28, 5.5)
        Obstacle3D(
            "PopUp-Drone", (28.0, 28.0, 5.5), (3.2, 3.2, 4.5),
            shape=ObstacleShape.SPHERE, velocity=(-0.8, 0.6, 0.0),
            is_dynamic=True, appear_time=3.2, color="#ef4444",
            bounds=(23.0, 33.0, 23.0, 33.0), initially_known=False,
        ),
    ]
    return WorldSpec(
        name="Pop-Up Surprise",
        description=(
            "Demonstrates dynamic replanning when unmapped barriers and a sudden mid-flight "
            "pop-up obstacle block the initially computed A* trajectory."
        ),
        bounds_min=(0.0, 0.0, 0.0),
        bounds_max=(40.0, 40.0, 12.0),
        resolution=1.0,
        start=(3.0, 3.0, 5.0),
        goal=(36.0, 36.0, 6.0),
        obstacles=obstacles,
        drone_radius=0.65,
        cruise_speed_mps=4.5,
        sensor_range_m=15.0,
    )


def _urban_corridor() -> WorldSpec:
    """City blocks with a moving patrol drone crossing the main avenue."""
    obstacles = [
        Obstacle3D("Skyscraper-1", (11.0, 8.0, 6.0), (5.0, 5.0, 12.0), color="#475569"),
        Obstacle3D("Skyscraper-2", (11.0, 20.0, 6.0), (5.0, 6.0, 12.0), color="#475569"),
        Obstacle3D("Skyscraper-3", (22.0, 12.0, 6.0), (5.0, 5.0, 12.0), color="#64748b"),
        Obstacle3D("Skyscraper-4", (24.0, 28.0, 6.0), (5.0, 6.0, 12.0), color="#475569"),
        Obstacle3D("Skybridge", (17.0, 20.0, 7.5), (4.0, 8.0, 2.5), color="#0ea5e9"),
        Obstacle3D(
            "Patrol-UAV-1", (16.5, 29.0, 5.0), (2.6, 2.6, 2.6),
            shape=ObstacleShape.SPHERE, velocity=(0.0, -2.6, 0.0),
            is_dynamic=True, color="#ef4444", bounds=(13.0, 20.0, 7.0, 31.0),
            initially_known=False,
        ),
        Obstacle3D(
            "Patrol-UAV-2", (30.0, 22.0, 5.5), (2.8, 2.8, 2.8),
            shape=ObstacleShape.SPHERE, velocity=(-1.8, 1.5, 0.0),
            is_dynamic=True, color="#f43f5e", bounds=(25.0, 35.0, 16.0, 33.0),
            initially_known=False,
        ),
    ]
    return WorldSpec(
        name="Urban Corridor",
        description=(
            "Urban canyon with tall buildings, an elevated skybridge, and two crossing patrol UAVs "
            "requiring 3D elevation maneuvers and real-time collision avoidance."
        ),
        bounds_min=(0.0, 0.0, 0.0),
        bounds_max=(40.0, 40.0, 13.0),
        resolution=1.0,
        start=(3.0, 4.0, 5.0),
        goal=(36.0, 35.0, 5.5),
        obstacles=obstacles,
        drone_radius=0.65,
        cruise_speed_mps=4.5,
        sensor_range_m=15.0,
    )


def _dynamic_warehouse() -> WorldSpec:
    """Indoor shelving aisles with moving autonomous carts and unmapped pallets."""
    obstacles = [
        Obstacle3D("Rack-A1", (10.0, 12.0, 4.0), (2.5, 14.0, 8.0), color="#6366f1"),
        Obstacle3D("Rack-A2", (20.0, 26.0, 4.0), (2.5, 16.0, 8.0), color="#6366f1"),
        Obstacle3D("Rack-A3", (29.0, 14.0, 4.0), (2.5, 16.0, 8.0), color="#6366f1"),
        Obstacle3D("Unknown-Pallet", (15.0, 18.0, 3.0), (3.0, 3.0, 6.0), color="#f59e0b", initially_known=False),
        Obstacle3D(
            "AGV-1", (15.0, 8.0, 3.5), (2.6, 2.6, 4.5),
            shape=ObstacleShape.BOX, velocity=(0.0, 2.4, 0.0),
            is_dynamic=True, color="#ef4444", bounds=(13.0, 17.0, 5.0, 33.0),
            initially_known=False,
        ),
        Obstacle3D(
            "AGV-2", (25.0, 32.0, 3.5), (2.6, 2.6, 4.5),
            shape=ObstacleShape.BOX, velocity=(0.0, -2.5, 0.0),
            is_dynamic=True, color="#ef4444", bounds=(23.0, 27.0, 6.0, 34.0),
            initially_known=False,
        ),
    ]
    return WorldSpec(
        name="Dynamic Warehouse",
        description=(
            "Indoor warehouse racks with unmapped cargo pallets and moving AGVs patrolling aisles."
        ),
        bounds_min=(0.0, 0.0, 0.0),
        bounds_max=(40.0, 40.0, 10.0),
        resolution=1.0,
        start=(3.0, 20.0, 3.5),
        goal=(36.0, 20.0, 3.5),
        obstacles=obstacles,
        drone_radius=0.6,
        cruise_speed_mps=4.0,
        sensor_range_m=14.0,
    )


def _forest_slalom() -> WorldSpec:
    """Dense cylindrical tree trunks with foliage canopies and an unexpected falling branch/drone."""
    trunks = [
        (9.0, 9.0), (14.0, 17.0), (19.0, 10.0), (18.0, 26.0),
        (24.0, 19.0), (28.0, 29.0), (31.0, 15.0), (12.0, 29.0),
    ]
    obstacles: list[Obstacle3D] = []
    for i, (tx, ty) in enumerate(trunks):
        obstacles.append(
            Obstacle3D(
                f"Tree-{i+1}", (tx, ty, 5.0), (2.4, 2.4, 10.0),
                shape=ObstacleShape.CYLINDER, color="#15803d", initially_known=(i % 2 == 0),
            )
        )
        obstacles.append(
            Obstacle3D(
                f"Canopy-{i+1}", (tx, ty, 8.8), (4.6, 4.6, 3.2),
                shape=ObstacleShape.SPHERE, color="#22c55e", initially_known=(i % 2 == 0),
            )
        )
    obstacles.append(
        Obstacle3D(
            "Forest-Bird-Swarm", (22.0, 22.0, 4.5), (2.8, 2.8, 2.8),
            shape=ObstacleShape.SPHERE, velocity=(-1.5, 1.8, 0.0),
            is_dynamic=True, color="#ef4444", bounds=(15.0, 30.0, 14.0, 30.0),
            initially_known=False,
        )
    )
    return WorldSpec(
        name="Forest Canopy Slalom",
        description=(
            "3D forest slalom combining known and unmapped tree trunks, spherical canopies, "
            "and a moving aerial obstacle."
        ),
        bounds_min=(0.0, 0.0, 0.0),
        bounds_max=(40.0, 40.0, 12.0),
        resolution=1.0,
        start=(3.0, 3.0, 4.0),
        goal=(36.0, 36.0, 4.5),
        obstacles=obstacles,
        drone_radius=0.65,
        cruise_speed_mps=4.5,
        sensor_range_m=15.0,
    )


def _multi_threat_canyon() -> WorldSpec:
    """High-density benchmark scenario with static walls, unknown blocks, and 4 moving obstacles."""
    obstacles = [
        Obstacle3D("Canyon-Wall-1", (12.0, 14.0, 6.0), (3.5, 10.0, 12.0), color="#475569"),
        Obstacle3D("Canyon-Wall-2", (24.0, 25.0, 6.0), (3.5, 11.0, 12.0), color="#475569"),
        Obstacle3D("Hidden-Pillar-1", (18.0, 18.0, 5.0), (3.0, 3.0, 10.0), color="#f97316", initially_known=False),
        Obstacle3D("Hidden-Pillar-2", (30.0, 28.0, 5.0), (3.2, 3.2, 10.0), color="#f97316", initially_known=False),
        Obstacle3D(
            "Mover-1", (16.0, 8.0, 4.5), (2.4, 2.4, 2.4),
            shape=ObstacleShape.SPHERE, velocity=(0.0, 2.6, 0.0),
            is_dynamic=True, color="#ef4444", bounds=(14.0, 19.0, 6.0, 30.0),
            initially_known=False,
        ),
        Obstacle3D(
            "Mover-2", (21.0, 32.0, 5.0), (2.4, 2.4, 2.4),
            shape=ObstacleShape.SPHERE, velocity=(0.0, -2.5, 0.0),
            is_dynamic=True, color="#ef4444", bounds=(19.0, 23.0, 8.0, 34.0),
            initially_known=False,
        ),
        Obstacle3D(
            "Mover-3", (29.0, 15.0, 5.5), (2.6, 2.6, 2.6),
            shape=ObstacleShape.SPHERE, velocity=(-1.8, 2.0, 0.0),
            is_dynamic=True, color="#ec4899", bounds=(26.0, 34.0, 12.0, 32.0),
            initially_known=False,
        ),
        Obstacle3D(
            "PopUp-Block", (32.0, 32.0, 5.0), (3.0, 3.0, 7.0),
            shape=ObstacleShape.BOX, velocity=(0.0, 0.0, 0.0),
            is_dynamic=True, appear_time=4.5, color="#e11d48",
            initially_known=False,
        ),
    ]
    return WorldSpec(
        name="Multi-Threat Canyon",
        description=(
            "Stress-test corridor with canyon walls, unmapped pillars, 3 fast moving UAVs, "
            "and a late pop-up barrier near the goal."
        ),
        bounds_min=(0.0, 0.0, 0.0),
        bounds_max=(40.0, 40.0, 12.0),
        resolution=1.0,
        start=(3.0, 3.0, 4.5),
        goal=(36.0, 36.0, 5.5),
        obstacles=obstacles,
        drone_radius=0.65,
        cruise_speed_mps=4.5,
        sensor_range_m=15.0,
    )
