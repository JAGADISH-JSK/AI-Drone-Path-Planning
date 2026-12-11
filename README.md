<div align="center">

#  AI Drone Path Planning & Obstacle Avoidance

**Plan, fly and monitor drone missions from your browser, with 3D A\* on a voxel grid.**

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
| 🎮 **Two backends** | Built-in virtual simulator or live Microsoft AirSim |
| 📡 **Live telemetry** | Mapped objects, route status, remaining distance and completion |
| ✈️ **Continuous flight** | One `moveOnPathAsync` command at a user-selected altitude |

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
- Microsoft AirSim only for live flight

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

1. Select **Virtual 3D** or **Microsoft AirSim**.
2. Enter pickup X, Y, and Z coordinates.
3. Enter destination X and Y coordinates.
4. Set the AirSim flight altitude.
5. Select **Plan route**.
6. Review the route, obstacles, pickup, and destination.
7. Select **Run mission**.
8. Watch the live drone and mission output.

The map supports dragging, zooming, and resetting the view.

## 🛩️ AirSim Mode

Start a Microsoft AirSim Unreal environment and confirm the RPC server is available at:

```text
127.0.0.1:41451
```

Install the optional Python client:

```powershell
python -m pip install airsim
```

AirSim mode:

- Reads the current drone position.
- Reads supported `TemplateCube`, `Cone`, `Cylinder`, and `OrangeBall` actors.
- Converts actor positions and scales into approximate 3D obstacles.
- Builds scene-derived map bounds.
- Uses static 3D A* planning.
- Executes one continuous `moveOnPathAsync` route.
- Keeps the selected altitude constant.
- Repositions to the entered pickup before every mission.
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
