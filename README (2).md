<div align="center">

# 🚁 AI Drone Path Planning & Obstacle Avoidance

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
    D --> E[Execution &<br/>monitoring]
```

1. **Scene acquisition:** the virtual backend generates static and dynamic obstacles. AirSim mode reads scene actors and the drone position.
2. **Obstacle mapping:** obstacles become 3D world coordinates in an inflated voxel occupancy grid. OpenCV handles RGB and depth processing.
3. **Planning:** 3D A\* finds a route, smooths it and splits it into short segments.
4. **Collision checking:** the route is validated against occupied voxels before the mission begins.
5. **Execution:** the drone flies the route while the dashboard polls its position.

## 🏗 Architecture

```mermaid
flowchart TD
    UI[React + TypeScript Dashboard] <-->|HTTP / JSON| API[FastAPI Backend]
    API --> NAV[Voxel Grid · 3D A* · Collision Checker]
    NAV --> SIM[Virtual 3D Simulator]
    NAV --> AIR[Microsoft AirSim<br/>Unreal Engine]
```

## 🧰 Tech Stack

| Layer | Technology |
| --- | --- |
| Frontend | React 19, TypeScript, Vite, Tailwind CSS, SVG |
| Backend | Python, FastAPI, Uvicorn |
| Planning | 3D A\*, NumPy voxel grid |
| Perception | OpenCV (RGB and depth) |
| Simulation | Custom virtual backend, Microsoft AirSim |
| Testing | Pytest |

## 🚀 Quick Start

**Requirements:** Windows 10/11, Python 3.10+, Node.js 20+, npm. AirSim is only needed for live flight.

```powershell
git clone https://github.com/JAGADISH-JSK/AI-Drone-Path-Planning.git
cd AI-Drone-Path-Planning

py -3 -m venv .venv
.\.venv\Scripts\Activate.ps1
python -m pip install --upgrade pip
python -m pip install -r requirements.txt

cd frontend
npm install
npm run build
cd ..

python -m uvicorn backend.main:app --host 127.0.0.1 --port 8000
```

Open **http://127.0.0.1:8000** 🎉

> [!TIP]
> If PowerShell blocks activation, run `Set-ExecutionPolicy -Scope Process Bypass` and try again.

<details>
<summary><b>Development mode (hot reload)</b></summary>

Terminal 1:

```powershell
python -m uvicorn backend.main:app --host 127.0.0.1 --port 8000 --reload
```

Terminal 2:

```powershell
cd frontend
npm run dev
```

Open the Vite URL (usually `http://localhost:5173`). `/api` requests are forwarded to port `8000`.

</details>

## 🕹 Using the Dashboard

1. Select **Virtual 3D** or **Microsoft AirSim**.
2. Choose a scenario (virtual mode).
3. Enter pickup X, Y, Z and destination X, Y.
4. Set the **Flight altitude** (AirSim).
5. Click **Plan route** and review the map.
6. Click **Run mission** and watch it fly.

Drag to pan, use `+` / `-` to zoom, and **Reset** to restore the view.

## 🌐 AirSim Mode

Start the AirSim Unreal environment (RPC at `127.0.0.1:41451`), then install the client:

```powershell
python -m pip install airsim
```

| Behavior | Detail |
| --- | --- |
| Supported actors | `TemplateCube`, `Cone`, `Cylinder`, `OrangeBall` |
| Coordinates | AirSim NED converted to Z-up world coordinates |
| Map bounds | Derived from the live scene |
| Planning | Static 3D A\*, no dynamic replanning |
| Flight | Returns to pickup, then flies one continuous path |
| Speed and altitude | Max 2 m/s, constant selected altitude |

> [!NOTE]
> Actor sizes are approximated from pose and scale. Unsupported actors are **not mapped**, and preset scenario obstacles are not mixed into live scenes.

## 💻 CLI & Testing

```powershell
python cli.py benchmark                          # full benchmark suite
python cli.py run --scenario "Pop-Up Surprise"   # single scenario
python cli.py check-airsim                       # AirSim availability

python -m pytest -v                              # all tests
python -m pytest tests/test_api.py -v            # API tests only
```

Frontend checks: `cd frontend`, then `npm run lint` and `npm run build`.

## 🔌 API Reference

Interactive docs: `http://127.0.0.1:8000/docs`

| Method | Endpoint | Purpose |
| --- | --- | --- |
| `GET` | `/api/health` | Backend availability |
| `GET` | `/api/scenarios` | Virtual scenarios |
| `GET` | `/api/airsim/status` | AirSim connection |
| `GET` | `/api/airsim/scene` | Live scene |
| `GET` | `/api/airsim/live-state` | Live mission status |
| `POST` | `/api/plan` | Calculate a route |
| `POST` | `/api/missions` | Run a mission |

## 📁 Project Structure

```text
├── backend/main.py          # FastAPI app and endpoints
├── frontend/src/
│   ├── App.tsx              # Main dashboard
│   ├── api.ts               # Backend calls
│   ├── components/MissionMap.tsx
│   └── types.ts
├── src/
│   ├── environment/         # World models and voxel grid
│   ├── perception/          # OpenCV obstacle mapping
│   ├── planning/            # A*, collision checks, pipeline
│   └── simulation/          # Virtual and AirSim backends
├── tests/
├── cli.py
└── requirements.txt
```

## 🛠 Troubleshooting

<details>
<summary><b>Dashboard does not load</b></summary>

Confirm FastAPI is running, then open `http://127.0.0.1:8000`.
</details>

<details>
<summary><b>AirSim is not detected</b></summary>

Check that the Unreal environment is running, port `41451` is open, `airsim` is installed and the API runs from the project virtual environment.
</details>

<details>
<summary><b>Frontend shows an API error</b></summary>

In development, run both FastAPI (`8000`) and Vite (`5173`). For a production-style run, rebuild the frontend before starting FastAPI.
</details>

<details>
<summary><b>Route cannot be planned</b></summary>

Pickup and destination must be inside the map bounds, the destination must be outside obstacles and altitude must be 2–100 m.
</details>

---

> [!WARNING]
> For simulation and research only. AirSim mapping uses approximate dimensions and is **not collision-proof**. Always verify the route and environment before operating a real drone.
