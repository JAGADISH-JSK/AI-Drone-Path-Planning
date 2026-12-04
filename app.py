"""Streamlit entrypoint for AI-Based Drone Path Planning and Obstacle Avoidance."""

from __future__ import annotations

import streamlit as st

st.set_page_config(
    page_title="AI Drone Path Planning & Obstacle Avoidance",
    page_icon=":material/flight_takeoff:",
    layout="wide",
    initial_sidebar_state="expanded",
)

if "mission_cache" not in st.session_state:
    st.session_state.mission_cache = {}
if "last_mission_key" not in st.session_state:
    st.session_state.last_mission_key = None
if "benchmark_df" not in st.session_state:
    st.session_state.benchmark_df = None
if "benchmark_results" not in st.session_state:
    st.session_state.benchmark_results = None

pages = [
    st.Page(
        "app_pages/mission_simulator.py",
        title="Mission simulator",
        icon=":material/route:",
        default=True,
    ),
    st.Page(
        "app_pages/obstacle_perception.py",
        title="OpenCV perception & mapping",
        icon=":material/visibility:",
    ),
    st.Page(
        "app_pages/evaluation_benchmarks.py",
        title="Evaluation & benchmarks",
        icon=":material/analytics:",
    ),
]

nav = st.navigation(pages)

with st.sidebar:
    st.caption("Methodology pipeline")
    st.markdown(
        "1. Simulation environment\n"
        "2. Obstacle mapping (OpenCV)\n"
        "3. 3D A* path planning\n"
        "4. Lookahead collision checking\n"
        "5. Dynamic replanning"
    )

nav.run()
