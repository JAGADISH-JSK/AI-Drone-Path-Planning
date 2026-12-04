"""Evaluation metrics & multi-scenario benchmark comparison page."""

from __future__ import annotations

from pathlib import Path
import matplotlib.pyplot as plt
import pandas as pd
import streamlit as st

from src.evaluation.metrics import (
    ScenarioMetricsRow,
    run_benchmark_suite,
    summarize_benchmark,
)
from src.evaluation.plots import plot_benchmark_comparison
from src.simulation.scenarios import get_scenario_catalog

DEFAULT_CSV_PATH = Path("outputs/benchmark_metrics.csv")


@st.cache_data(show_spinner=False)
def _cached_benchmarks(selected_scenarios: tuple[str, ...], cache_buster: int) -> pd.DataFrame:
    _ = cache_buster
    df, _ = run_benchmark_suite(list(selected_scenarios), compare_baseline=True)
    return df


st.title("Evaluation metrics and benchmarks")
st.caption(
    "Quantifies Path Length, Navigation Time, Collision Count, Success Rate, and Replanning Time "
    "across all 3D simulation scenarios."
)

if "bench_runs" not in st.session_state:
    st.session_state.bench_runs = 0

all_scenarios = list(get_scenario_catalog().keys())
col_sel, col_btn = st.columns([4, 1], vertical_alignment="bottom")
with col_sel:
    selected = st.multiselect(
        "Benchmark scenarios",
        all_scenarios,
        default=all_scenarios,
    )
with col_btn:
    rerun_clicked = st.button(
        "Run benchmarks",
        type="primary",
        icon=":material/refresh:",
        width="stretch",
    )

if rerun_clicked:
    st.session_state.bench_runs += 1

if not selected:
    st.info("Select at least one scenario to run benchmarks.")
    st.stop()

if not rerun_clicked and st.session_state.bench_runs == 0 and DEFAULT_CSV_PATH.is_file():
    full_df = pd.read_csv(DEFAULT_CSV_PATH)
    df = full_df[full_df["scenario"].isin(selected)].copy()
    if set(selected) - set(df["scenario"].unique()):
        with st.spinner("Running 3D benchmark suite (Static A* vs Dynamic A* + OpenCV)..."):
            df = _cached_benchmarks(tuple(selected), st.session_state.bench_runs)
else:
    with st.spinner("Running 3D benchmark suite (Static A* vs Dynamic A* + OpenCV)..."):
        df = _cached_benchmarks(tuple(selected), st.session_state.bench_runs)
        DEFAULT_CSV_PATH.parent.mkdir(parents=True, exist_ok=True)
        df.to_csv(DEFAULT_CSV_PATH, index=False)

rows = [ScenarioMetricsRow(**rec) for rec in df.to_dict(orient="records")]
dyn_sum = summarize_benchmark(rows, "Dynamic A* + OpenCV")
base_sum = summarize_benchmark(rows, "Static A* (Baseline)")

st.subheader("Overall comparison summary")
with st.container(horizontal=True):
    st.metric(
        "Dynamic A* success rate",
        f"{dyn_sum.success_rate_pct:.1f}%",
        delta=f"{dyn_sum.success_rate_pct - base_sum.success_rate_pct:+.1f}% vs Static",
        border=True,
    )
    st.metric(
        "Dynamic collisions",
        str(dyn_sum.total_collisions),
        delta=f"{dyn_sum.total_collisions - base_sum.total_collisions:+d} vs Static",
        delta_color="inverse",
        border=True,
    )
    st.metric(
        "Avg path length",
        f"{dyn_sum.avg_path_length_m:.2f} m",
        border=True,
    )
    st.metric(
        "Avg navigation time",
        f"{dyn_sum.avg_navigation_time_s:.2f} s",
        border=True,
    )
    st.metric(
        "Mean replanning time",
        f"{dyn_sum.avg_replan_time_ms:.2f} ms",
        border=True,
    )

with st.container(border=True):
    st.subheader("Poster evaluation metrics comparison")
    fig = plot_benchmark_comparison(df)
    st.pyplot(
        fig,
        width="stretch",
        alt="Bar charts comparing collision count, path length, and dynamic replanning latency across scenarios",
    )
    plt.close(fig)

with st.container(border=True):
    st.subheader("Per-scenario benchmark table")
    st.dataframe(
        df,
        hide_index=True,
        width="stretch",
        alt="Detailed evaluation metrics table across scenarios and planner modes",
        column_config={
            "scenario": st.column_config.TextColumn("Scenario"),
            "mode": st.column_config.TextColumn("Planner mode"),
            "success": st.column_config.CheckboxColumn("Success"),
            "path_length_m": st.column_config.NumberColumn("Path length (m)", format="%.2f"),
            "straight_line_m": st.column_config.NumberColumn("Straight line (m)", format="%.2f"),
            "navigation_time_s": st.column_config.NumberColumn("Nav time (s)", format="%.2f"),
            "collision_count": st.column_config.NumberColumn("Collisions", format="%d"),
            "replan_count": st.column_config.NumberColumn("Replans", format="%d"),
            "mean_replan_time_ms": st.column_config.NumberColumn("Mean replan (ms)", format="%.2f"),
            "max_replan_time_ms": st.column_config.NumberColumn("Max replan (ms)", format="%.2f"),
            "min_clearance_m": st.column_config.NumberColumn("Min clearance (m)", format="%.2f"),
            "termination_reason": st.column_config.TextColumn("Outcome"),
        },
    )
    csv_bytes = df.to_csv(index=False).encode("utf-8")
    st.download_button(
        "Download benchmark CSV",
        data=csv_bytes,
        file_name="drone_navigation_benchmarks.csv",
        mime="text/csv",
        icon=":material/download:",
    )
