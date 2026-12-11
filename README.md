# AI-Based Drone Path Planning and Obstacle Avoidance

**Simulation-Based Autonomous Navigation** implementing 3D A* path planning, OpenCV depth/RGB obstacle mapping, lookahead collision checking, and dynamic replanning—with a built-in 3D virtual drone engine and a plug-and-play Microsoft AirSim backend.

## Architecture & Methodology Pipeline

1. **Simulation Environment** (`src/simulation/`)
   - `VirtualDroneBackend`: Built-in 3D kinematics, static/dynamic/pop-up obstacle simulation, and vectorized raycasted forward RGB + metric Depth camera.
   - `AirSimBackend`: Microsoft AirSim (`airsim.MultirotorClient`) adapter mapping AirSim NED coordinates and `Scene`/`DepthPerspective` camera streams to the same pipeline.
2. **Obstacle Mapping** (`src/perception/opencv_mapper.py`, `src/environment/voxel_grid.py`)
   - Segments above-ground obstacles using OpenCV morphological filtering & contour detection (`cv2.morphologyEx`, `cv2.findContours`), annotates a live HUD with `CRITICAL` / `WARNING` / `SAFE` proximity tags, projects depth pixels to 3D world coordinates, and updates a safety-inflated `VoxelGrid3D` using camera-frustum free-space ray clearing.
3. **A* Path Planning** (`src/planning/astar_3d.py`)
   - 26-connected 3D A* with diagonal corner-cut prevention and line-of-sight path smoothing.
4. **Collision Checking** (`src/planning/collision.py`)
   - Continuous lookahead segment & safety-costmap inspection along the active trajectory.
5. **Dynamic Replanning** (`src/planning/replanner.py`)
   - Re-plans collision-free 3D routes on the fly whenever unexpected or moving obstacles block the corridor, logging exact replanning latency (`ms`).

## Evaluation Metrics

- **Path Length**: Total 3D distance travelled (`m`)
- **Navigation Time**: Simulated flight time to reach destination (`s`)
- **Collision Count**: Number of collisions / safety-envelope breaches
- **Success Rate**: Percentage of collision-free arrivals across scenarios
- **Replanning Time**: Mean and max time to generate an alternate route (`ms`)

## Quick Start

### 1. Run the Interactive Streamlit Dashboard
```powershell
python -m streamlit run app.py
```
In the Mission simulator sidebar, choose an obstacle scenario and set the pickup/start position and destination as XYZ coordinates in meters (Z is altitude). On the area map, choose **Pickup / Start** or **Destination** and click any grid cell in the displayed map area. Review the green A* route before clicking **Run mission**. **Dynamic A* + OpenCV** can attempt to replan when the onboard camera detects an obstacle; **Static A* (Baseline)** does not replan. In Microsoft AirSim mode, the map area expands around the current drone and supported Blocks actors (TemplateCube, Cone, Cylinder, and OrangeBall), and the starting point defaults to the current drone position. Their sizes are approximated from actor scale, unsupported scene objects may be missing. AirSim uses the camera's reported pose when projecting depth into the map, follows longer A* waypoint segments with position control at a maximum of 2 m/s, and plans with extra obstacle clearance. Verify the scene map before flight; camera detection and replanning are best-effort rather than collision-proof.

### 2. Run CLI Missions & Benchmarks
```powershell
# Run full benchmark suite (Static A* vs Dynamic A* + OpenCV) and export plots/CSV
python cli.py benchmark

# Run a single scenario
python cli.py run --scenario "Pop-Up Surprise"

# Check if Microsoft AirSim Unreal server is available
python cli.py check-airsim
```

### 3. Run Automated Tests
```powershell
python -m pytest -v
```
