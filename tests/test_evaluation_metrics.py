"""Tests for evaluation metrics aggregation and Matplotlib plot generation."""

from pathlib import Path
import matplotlib.pyplot as plt

from src.evaluation.metrics import (
    mission_result_to_row,
    run_benchmark_suite,
    summarize_benchmark,
)
from src.evaluation.plots import plot_benchmark_comparison


def test_benchmark_suite_and_plot(tmp_path: Path):
    df, results = run_benchmark_suite(
        scenario_names=["Pop-Up Surprise", "Forest Canopy Slalom"],
        compare_baseline=True,
    )
    assert len(df) == 4
    rows = [mission_result_to_row(r) for r in results]
    dyn = summarize_benchmark(rows, "Dynamic A* + OpenCV")
    assert dyn.success_rate_pct == 100.0
    assert dyn.total_collisions == 0

    plot_file = tmp_path / "bench.png"
    fig = plot_benchmark_comparison(df, save_path=plot_file)
    plt.close(fig)
    assert plot_file.is_file()
