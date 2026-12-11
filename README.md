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

### 1. Run the React + FastAPI Application
```powershell
python -m uvicorn backend.main:app --host 127.0.0.1 --port 8000
```
Open `http://127.0.0.1:8000`. Choose a scenario, set the pickup and destination coordinates, and select **Plan route** to inspect the large pan-and-zoom map. The green route, blue pickup marker, amber destination marker, red obstacles, and live drone position remain visible at the full map scale. Select **Run mission** to animate the planned flight and dynamic replanning.

To use Microsoft AirSim:

1. Start the AirSim Unreal environment and confirm its RPC server is listening on `127.0.0.1:41451`.
2. Install the optional client in the project environment with `python -m pip install airsim`.
3. In the browser, select **Microsoft AirSim** as the backend.
4. The app reads the live supported Blocks actors (`TemplateCube`, `Cone`, `Cylinder`, and `OrangeBall`), current drone position, and scene-derived bounds. It does not mix those actors with preset scenario obstacles.
5. Review the live map and destination before selecting **Run mission**. AirSim missions use static A* planning only; dynamic replanning is disabled because the live scene actors are treated as static obstacles. Set the **Flight altitude** field in the browser; the planner and flight controller keep the drone at that single altitude and follow one continuous path at up to 2 m/s. The map polls the live drone position, keeps the route and destination visible, and does not stop between individual planned waypoints. Every new mission first returns from its current location to the entered pickup point; it does not reset the AirSim scene to the simulator origin. The live output panel shows route status, mapped object count, distance to the destination, and a clear **Destination reached** result after completion.

AirSim scene actors are approximations based on their pose and scale; unsupported scene objects are omitted.

For frontend development:
```powershell
cd frontend
npm install
npm run dev
```
The Vite development server proxies `/api` requests to FastAPI on port `8000`.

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

Build the production frontend after changing React or Tailwind code:
```powershell
cd frontend
npm run build
```
