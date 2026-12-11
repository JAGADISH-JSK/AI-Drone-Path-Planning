# AI Drone Path Planning and Obstacle Avoidance

A full-stack drone navigation project that combines a React dashboard, FastAPI backend, 3D A* path planning, obstacle mapping, and Microsoft AirSim flight control.

The application allows a user to:

- Select a virtual scenario or a live AirSim environment.
- Enter pickup and destination coordinates.
- Choose a safe flight altitude.
- View obstacles, the planned route, pickup point, and destination on a pan-and-zoom map.
- Run a mission and watch the drone move live.
- See route status, mapped objects, distance to the destination, and mission completion.

## Project Overview

This project demonstrates an autonomous drone navigation pipeline that combines perception, planning, collision checking, and flight execution.

The system is designed to:

- Build a 3D representation of the environment.
- Detect and map obstacles.
- Plan a collision-free route from a pickup point to a destination.
- Execute the route in a virtual environment or Microsoft AirSim.
- Display the live drone position and mission progress in a browser dashboard.

The project uses a modular architecture so that the planning and perception modules can be reused with different simulation backends.

## Methodology

The navigation workflow follows five connected stages:

### 1. Environment and Scene Acquisition

- The virtual backend generates a built-in 3D environment with static and dynamic obstacles.
- The AirSim backend reads supported scene actors and the current drone position from Microsoft AirSim.
- Supported actors include `TemplateCube`, `Cone`, `Cylinder`, and `OrangeBall`.
- Scene-derived boundaries keep the map aligned with the live environment.

### 2. Obstacle Detection and Mapping

- OpenCV processes RGB and depth data.
- Obstacles are converted into 3D world coordinates.
- A voxel occupancy grid records occupied and free space.
- Safety inflation expands obstacle boundaries to maintain a clearance margin around the drone.

### 3. 3D A* Path Planning

- A 26-connected 3D A* planner searches the voxel grid.
- The planner considers movement in X, Y, and Z directions.
- Diagonal corner-cut prevention avoids unsafe routes through adjacent obstacles.
- Line-of-sight smoothing reduces unnecessary waypoints.
- The route is subdivided into smaller segments for stable flight execution.

### 4. Collision Checking

- The system checks the active route against occupied voxels.
- The collision checker evaluates lookahead segments before movement.
- AirSim flight is restricted to a selected safe altitude.
- The route is validated before the mission begins.

### 5. Mission Execution and Monitoring

- The virtual backend moves the drone through the planned route.
- The AirSim backend executes the route with `moveOnPathAsync`.
- The frontend polls live drone position updates.
- The dashboard displays the route, obstacles, pickup, destination, and live drone marker.
- Mission output reports mapped objects, route status, remaining distance, and destination completion.

## System Architecture

```text
+------------------------------+
| React + TypeScript Dashboard |
| Tailwind CSS + Vite          |
|                              |
| - Scenario selection         |
| - Pickup and destination     |
| - Flight altitude            |
| - Pan and zoom map           |
| - Live drone telemetry       |
+--------------+---------------+
               |
               | HTTP / JSON
               v
+------------------------------+
| FastAPI Backend              |
|                              |
| - Scenario endpoints         |
| - Route planning endpoint    |
| - Mission execution endpoint |
| - AirSim scene endpoint      |
| - Live mission status        |
+--------------+---------------+
               |
               v
+------------------------------+
| Navigation and Planning      |
|                              |
| - Voxel occupancy grid       |
| - 3D A* planner              |
| - Collision checker          |
| - Mission pipeline           |
+--------------+---------------+
               |
       +-------+-------+
       |               |
       v               v
+-------------+  +----------------------+
| Virtual 3D  |  | Microsoft AirSim     |
| Simulator   |  | Unreal Engine        |
|             |  |                      |
| - Kinematics|  | - Scene actors       |
| - Sensors   |  | - Drone position     |
| - Obstacles |  | - Continuous flight  |
+-------------+  +----------------------+
```

## Technology Used

| Component | Technology | Purpose |
| --- | --- | --- |
| Frontend framework | React 19 | Interactive dashboard and mission controls |
| Programming language | TypeScript | Typed frontend development |
| Styling | Tailwind CSS | Responsive and consistent interface styling |
| Build tool | Vite | Fast development and production builds |
| Backend framework | FastAPI | REST API and mission orchestration |
| Server | Uvicorn | ASGI application server |
| Planning algorithm | 3D A* | Collision-free route generation |
| Environment model | NumPy voxel grid | Occupancy and safety-inflated obstacle map |
| Perception | OpenCV | RGB and depth obstacle processing |
| Visualization | SVG and React | Pan-and-zoom route and obstacle map |
| Simulation | Custom virtual backend | Self-contained drone simulation |
| Live simulation | Microsoft AirSim | Unreal Engine scene and drone control |
| Testing | Pytest | Backend, planning, and API validation |

## Key Features

- Large, responsive, pan-and-zoom mission map.
- Clearly visible pickup, destination, planned route, obstacles, and live drone marker.
- 26-connected 3D A* path planning.
- Safety-inflated voxel obstacle representation.
- Static route planning for live AirSim scenes.
- Continuous AirSim path execution instead of repeated waypoint stops.
- User-controlled flight altitude.
- Automatic repositioning to the entered pickup point on every mission.
- Live mission status and destination completion output.
- Separate virtual and live AirSim backend modes.
- Modular Python modules for perception, planning, simulation, and evaluation.

## AirSim Integration

Microsoft AirSim provides the live Unreal Engine environment and vehicle control interface.

The integration:

- Reads the current multirotor position.
- Maps supported scene objects into 3D obstacles.
- Converts AirSim NED coordinates into the project's Z-up world coordinates.
- Uses scene-derived bounds for the dashboard map.
- Plans a static route through the mapped scene.
- Sends one continuous `moveOnPathAsync` command.
- Polls drone position for live dashboard updates.

AirSim scene actors are approximated using their scene pose and scale. Unsupported objects are not included in the map.

## Technology Stack

| Layer | Technology |
| --- | --- |
| Frontend | React, TypeScript, Vite, Tailwind CSS |
| Backend | Python, FastAPI, Uvicorn |
| Path planning | 3D A* on a voxel occupancy grid |
| Obstacle mapping | OpenCV and depth/RGB camera data |
| Simulation | Built-in virtual drone backend |
| Live flight | Microsoft AirSim |

## How the System Works

1. The frontend sends mission settings to the FastAPI backend.
2. FastAPI creates a world from a preset scenario or the live AirSim scene.
3. Supported AirSim actors are converted into 3D obstacles.
4. The voxel grid marks obstacle areas and applies safety inflation.
5. The 3D A* planner calculates a collision-free route.
6. AirSim executes the route as one continuous path.
7. The frontend polls the live drone position and updates the map.
8. The dashboard reports the final destination result.

For AirSim missions, the live scene is treated as static. Dynamic replanning is disabled because the AirSim actors do not move in this project.

## Project Structure

```text
backend/
  main.py                 FastAPI application and API endpoints

frontend/
  src/
    App.tsx               Main dashboard
    api.ts                Backend API calls
    components/
      MissionMap.tsx      Interactive map and live drone marker
    types.ts              TypeScript interfaces

src/
  environment/            World models and voxel grid
  perception/             OpenCV obstacle mapping
  planning/               A*, collision checking, and mission pipeline
  simulation/             Virtual and AirSim backends

tests/                    Backend and planning tests
cli.py                    Command-line mission and benchmark tools
requirements.txt          Python dependencies
```

## Requirements

- Windows 10 or 11
- Python 3.10 or newer
- Node.js 20 or newer
- npm
- Microsoft AirSim only when using live flight

## Installation

### 1. Clone the repository

```powershell
git clone https://github.com/JAGADISH-JSK/AI-Drone-Path-Planning.git
cd AI-Drone-Path-Planning
```

### 2. Create and activate a Python environment

```powershell
py -3 -m venv .venv
.\.venv\Scripts\Activate.ps1
```

If PowerShell blocks activation, run:

```powershell
Set-ExecutionPolicy -Scope Process Bypass
.\.venv\Scripts\Activate.ps1
```

### 3. Install Python dependencies

```powershell
python -m pip install --upgrade pip
python -m pip install -r requirements.txt
```

### 4. Install frontend dependencies

```powershell
cd frontend
npm install
cd ..
```

## Run the Application

### Production-style local run

Build the frontend:

```powershell
cd frontend
npm run build
cd ..
```

Start FastAPI:

```powershell
python -m uvicorn backend.main:app --host 127.0.0.1 --port 8000
```

Open:

```text
http://127.0.0.1:8000
```

### Development run

Start the backend in one terminal:

```powershell
python -m uvicorn backend.main:app --host 127.0.0.1 --port 8000 --reload
```

Start the frontend in a second terminal:

```powershell
cd frontend
npm run dev
```

Open the URL printed by Vite, usually:

```text
http://localhost:5173
```

The Vite development server forwards `/api` requests to FastAPI on port `8000`.

## Using the Dashboard

1. Select **Virtual 3D** or **Microsoft AirSim**.
2. Choose a scenario when using the virtual backend.
3. Enter the pickup X, Y, and Z coordinates.
4. Enter the destination X and Y coordinates.
5. Set the **Flight altitude** for AirSim.
6. Select **Plan route**.
7. Review the route, obstacles, pickup, and destination on the map.
8. Select **Run mission**.
9. Watch the live drone marker and mission output.

The map supports:

- Pan by dragging.
- Zoom with the `+` and `-` controls.
- Reset the view with **Reset**.
- Live route and drone-position updates.

## Microsoft AirSim Setup

### 1. Start the AirSim environment

Start the AirSim Unreal environment and confirm the RPC server is available at:

```text
127.0.0.1:41451
```

### 2. Install the AirSim Python client

```powershell
python -m pip install airsim
```

### 3. Select AirSim in the dashboard

The application reads:

- The current drone position.
- Supported actors named `TemplateCube`, `Cone`, `Cylinder`, and `OrangeBall`.
- Actor positions and approximate sizes.
- Scene-derived map boundaries.

The dashboard does not combine live AirSim actors with preset scenario obstacles.

### AirSim behavior

- Routes are planned with static 3D A*.
- Dynamic replanning is disabled.
- The drone moves along one continuous path.
- The drone first returns to the entered pickup point.
- The drone follows the route at a maximum speed of 2 m/s.
- The selected flight altitude remains constant.
- Unsupported scene actors are omitted.
- Actor sizes are approximations based on their scene scale.

## Command-Line Tools

Run the complete benchmark suite:

```powershell
python cli.py benchmark
```

Run one scenario:

```powershell
python cli.py run --scenario "Pop-Up Surprise"
```

Check AirSim availability:

```powershell
python cli.py check-airsim
```

## Tests

Run all tests:

```powershell
python -m pytest -v
```

Run only API tests:

```powershell
python -m pytest tests/test_api.py -v
```

Check frontend code:

```powershell
cd frontend
npm run lint
npm run build
```

## API Endpoints

| Method | Endpoint | Purpose |
| --- | --- | --- |
| `GET` | `/api/health` | Check backend availability |
| `GET` | `/api/scenarios` | Get virtual scenarios |
| `GET` | `/api/airsim/status` | Check AirSim connection |
| `GET` | `/api/airsim/scene` | Read the live AirSim scene |
| `GET` | `/api/airsim/live-state` | Read live mission status |
| `POST` | `/api/plan` | Calculate a route |
| `POST` | `/api/missions` | Run a mission |

FastAPI documentation is available while the backend is running:

```text
http://127.0.0.1:8000/docs
```

## Troubleshooting

### The dashboard does not load

Confirm that FastAPI is running:

```powershell
python -m uvicorn backend.main:app --host 127.0.0.1 --port 8000
```

Then open `http://127.0.0.1:8000`.

### AirSim is not detected

Check that:

- The AirSim Unreal environment is running.
- Port `41451` is open.
- The `airsim` Python package is installed.
- The API is running from the project virtual environment.

### The frontend shows an API error

For development, make sure both servers are running:

- FastAPI on port `8000`
- Vite on port `5173`

For a production-style run, rebuild the frontend before starting FastAPI:

```powershell
cd frontend
npm run build
cd ..
```

### A route cannot be planned

Check that:

- The pickup and destination are inside the map bounds.
- The destination is not inside an obstacle.
- The selected flight altitude is between 2 m and 100 m.

## Safety Notice

This project is for simulation and research. AirSim scene mapping uses approximate actor dimensions and is not collision-proof. Always verify the route and environment before operating a real drone.
