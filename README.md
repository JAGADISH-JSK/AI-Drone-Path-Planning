<div align="center">

#  AI Drone Path Planning & Obstacle Avoidance

**Plan, fly and replay Microsoft AirSim missions from your browser.**

![Python](https://img.shields.io/badge/Python-3.10+-3776AB?style=for-the-badge&logo=python&logoColor=white)
![FastAPI](https://img.shields.io/badge/FastAPI-009688?style=for-the-badge&logo=fastapi&logoColor=white)
![React](https://img.shields.io/badge/React-19-61DAFB?style=for-the-badge&logo=react&logoColor=black)
![TypeScript](https://img.shields.io/badge/TypeScript-3178C6?style=for-the-badge&logo=typescript&logoColor=white)
![AirSim](https://img.shields.io/badge/Microsoft-AirSim-5E5E5E?style=for-the-badge)

[Features](#-features) • [Architecture](#-architecture) • [Quick Start](#-quick-start) • [AirSim](#-airsim-mode) • [API](#-api-reference) • [Troubleshooting](#-troubleshooting)

</div>

<!-- Add a demo GIF at docs/demo.gif, then uncomment:
<div align="center"><img src="docs/demo.gif" alt="Mission dashboard demo" width="850"></div>
-->

---

## ✨ Features

| | |
| --- | --- |
| 🗺️ **Interactive map** | Pan and zoom over obstacles, route, pickup, destination and live drone |
| 🧭 **3D A\* planner** | 26-connected search with corner-cut prevention and line-of-sight smoothing |
| 🛡️ **Safety margins** | Inflated voxel obstacles and lookahead collision checks |
| 🎮 **Two backends** | The dashboard uses AirSim only. The virtual simulator remains available for CLI and test workflows |
| 📡 **Live telemetry** | Mapped objects, route status, remaining distance and completion |
| ✈️ **Continuous flight** | One `moveOnPathAsync` command per leg at a user-selected altitude |

## 🧠 How It Works

```mermaid
flowchart LR
    A[Scene<br/>acquisition] --> B[Obstacle<br/>mapping]
    B --> C[3D A*<br/>planning]
    C --> D[Collision<br/>checking]
    D --> E[Continuous<br/>flight]
    E --> F[Live dashboard<br/>telemetry]
```

1. **Acquire the environment** from a virtual scenario or Microsoft AirSim.
2. **Map obstacles** into a safety-inflated 3D voxel grid.
3. **Plan a route** with 26-connected 3D A*.
4. **Check collision risk** before and during the mission.
5. **Execute one continuous path** in the selected backend.
6. **Monitor the live drone**, route, destination, and completion status.

## 🏗️ Architecture

```mermaid
flowchart TB
    UI[React + TypeScript + Tailwind Dashboard]
    API[FastAPI Backend]
    PLAN[3D A* and Collision Checking]
    MAP[Voxel Grid and OpenCV Mapping]
    VIRTUAL[Virtual 3D Simulator]
    AIRSIM[Microsoft AirSim / Unreal Engine]

    UI -->|HTTP JSON| API
    API --> MAP
    MAP --> PLAN
    PLAN --> VIRTUAL
    PLAN --> AIRSIM
    VIRTUAL -->|Drone state| API
    AIRSIM -->|Live scene and drone state| API
    API -->|Route and telemetry| UI
```

| Layer | Technology | Responsibility |
| --- | --- | --- |
| Frontend | React, TypeScript, Vite, Tailwind CSS | Mission controls, map, and live telemetry |
| Backend | Python, FastAPI, Uvicorn | APIs and mission orchestration |
| Planning | 3D A* | Collision-free route generation |
| Mapping | NumPy voxel grid, OpenCV | Obstacle occupancy and safety margins |
| Virtual backend | Custom simulator | Self-contained simulation and testing |
| Live backend | Microsoft AirSim | Unreal Engine scene and vehicle control |
| Tests | Pytest | Backend, planning, and API validation |

## 📁 Project Structure

```text
backend/
  main.py                 FastAPI application and API routes

frontend/
  src/
    App.tsx               Dashboard and mission controls
    api.ts                Backend API calls
    components/
      MissionMap.tsx      Interactive map and live drone
    types.ts              API and UI types

src/
  environment/            World models and voxel grid
  perception/             OpenCV obstacle mapping
  planning/               A*, collision checks, and mission pipeline
  simulation/             Virtual and AirSim backends

tests/                    Automated tests
requirements.txt          Python dependencies
```

## 🚀 Quick Start

### Requirements

- Windows 10 or 11
- Python 3.10+
- Node.js 20.19+
- npm
- Microsoft AirSim Blocks running in Multirotor mode with SimpleFlight and a compatible AirSim Python client for the dashboard

### 1. Create a Python environment

```powershell
py -3 -m venv .venv
.\.venv\Scripts\Activate.ps1
python -m pip install --upgrade pip
python -m pip install -r requirements.txt
```

### 2. Install frontend dependencies

```powershell
cd frontend
npm install
cd ..
```

### 3. Build and run

```powershell
cd frontend
npm run build
cd ..
python -m uvicorn backend.main:app --host 127.0.0.1 --port 8000
```

Open:

```text
http://127.0.0.1:8000
```

## 💻 Development Mode

Start the backend:

```powershell
python -m uvicorn backend.main:app --host 127.0.0.1 --port 8000 --reload
```

Start the frontend in another terminal:

```powershell
cd frontend
npm run dev
```

Open the Vite URL, usually:

```text
http://localhost:5173
```

## 🎮 Using the Dashboard

1. Open the AirSim Blocks scene in Multirotor mode. Click **Refresh scene** if you started AirSim after opening the dashboard.
2. Click or tap a location inside the dashed boundary on the scene map. Choose **Source**, **Pickup** or **Destination** in the popup. Set points in any order. Drag the map to pan.
3. The source and destination are required. Pickup is optional. Choose the same role at a new location to move it, the pencil to edit coordinates, or × to clear it. X increases north, Y west and Z up. AirSim NED coordinates are (X, −Y, −Z).
4. Set a flight altitude from 2 to 100 metres. Choose **Plan route** to validate all points and preview the dashed route. In Blocks, try source (8.9, −5.2), pickup (6.6, −34.2) and destination (44, −35) at 8 m.
5. Select **Start flight**. AirSim places the drone at the source and takes off vertically. With a pickup, it verifies arrival within 1.2 m before starting the second leg automatically. Pickup is a navigation stop only.
6. Watch the recorded path appear in green. **Stop flight** requests a hover. The first detected collision stops the route and appears as a red cross.
7. Use **Replay** or drag the timeline to review the flight. **Save map** downloads a standalone SVG. **Data · JSON** exports scene geometry, positions, timestamps and flight results.
8. Choose **Continue from C** after a three-point flight or **Continue from B** after a direct flight. The current source and altitude stay locked. Select a new destination and optional pickup on the map, plan, then fly. Choose **New mission** to start at a different source.
9. The latest flight stays in server memory until another run or server restart. Save it before choosing **New mission**.

For the live simulation, bring the Blocks window forward. Press B for the external follow view or T to toggle the purple trace. The on-screen flight console shows the active leg and position. **Replay** only reviews saved samples in the browser.

The map supports dragging, zooming, fitting the route and resetting to the full scene. The map and estimated clearance use static actor geometry. A drone already moving in AirSim should be stationary before starting a new flight.

## 🛩️ AirSim Mode

Start a Microsoft AirSim Unreal environment and confirm the RPC server is available at:

```text
127.0.0.1:41451
```

Install the Python client in the backend environment:

```powershell
python -m pip install airsim
```

AirSim mode:

- Reads the current drone position.
- Reads supported `TemplateCube`, `Cone`, `Cylinder`, and `OrangeBall` actors.
- Converts actor positions and scales into approximate 3D obstacles.
- Builds scene-derived map bounds.
- Uses static 3D A* planning.
- Executes one continuous `moveOnPathAsync` command per leg.
- Keeps the selected altitude constant.
- Places the simulated vehicle at the selected X and Y before vertical takeoff. This changes the simulated pose without resetting the world.
- Polls live position for dashboard updates.

Unsupported scene objects are omitted. Scene actor dimensions are approximations and are not collision-proof.

## 🧪 Tests

```powershell
python -m pytest -v
```

Frontend checks:

```powershell
cd frontend
npm run lint
npm run build
```

## 🔌 API Reference

| Method | Endpoint | Purpose |
| --- | --- | --- |
| `GET` | `/api/health` | Check backend health |
| `GET` | `/api/scenarios` | Get virtual scenarios |
| `GET` | `/api/airsim/status` | Check AirSim connection |
| `GET` | `/api/airsim/scene` | Read live scene data |
| `GET` | `/api/airsim/live-state` | Read live mission status |
| `POST` | `/api/plan` | Calculate a route |
| `POST` | `/api/missions` | Run a mission |
| `POST` | `/api/airsim/stop` | Stop the active AirSim route and request hover |

Interactive API documentation:

```text
http://127.0.0.1:8000/docs
```

## 🧯 Troubleshooting

### Dashboard does not load

Confirm FastAPI is running and open:

```text
http://127.0.0.1:8000
```

### AirSim is not detected

Check that:

- The AirSim Unreal environment is running.
- Port `41451` is available.
- The `airsim` package is installed.
- The project virtual environment is active.

### API errors in development

Run both:

- FastAPI on port `8000`
- Vite on port `5173`

### Route planning fails

Check that:

- Pickup and destination are inside the map bounds.
- Destination is not inside an obstacle.
- Flight altitude is between 2 m and 100 m.

## ⚠️ Safety Notice

This project is intended for simulation and research. AirSim scene mapping uses approximate actor sizes and is not collision-proof. Verify every route before operating a real drone.
