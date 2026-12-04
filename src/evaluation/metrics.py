"""Evaluation metrics and multi-scenario benchmark runner matching the poster metrics."""

from __future__ import annotations

from dataclasses import dataclass
import pandas as pd

from src.planning.replanner import MissionResult, NavigationPipeline
from src.simulation.scenarios import clone_scenario, get_scenario_catalog


@dataclass
class ScenarioMetricsRow:
    scenario: str
    mode: str
    success: bool
    path_length_m: float
    straight_line_m: float
    navigation_time_s: float
    collision_count: int
    replan_count: int
    mean_replan_time_ms: float
    max_replan_time_ms: float
    min_clearance_m: float
    termination_reason: str


@dataclass
class BenchmarkSummary:
    mode: str
    total_runs: int
    success_rate_pct: float
    avg_path_length_m: float
    avg_navigation_time_s: float
    total_collisions: int
    avg_replan_time_ms: float


def mission_result_to_row(result: MissionResult) -> ScenarioMetricsRow:
    return ScenarioMetricsRow(
        scenario=result.scenario_name,
        mode=result.mode_label,
        success=result.success,
        path_length_m=round(result.total_path_length_m, 2),
        straight_line_m=round(result.straight_line_distance_m, 2),
        navigation_time_s=round(result.navigation_time_s, 2),
        collision_count=result.collision_count,
        replan_count=len(result.replan_events),
        mean_replan_time_ms=round(result.mean_replan_time_ms, 2),
        max_replan_time_ms=round(result.max_replan_time_ms, 2),
        min_clearance_m=round(max(0.0, result.min_clearance_m), 2),
        termination_reason=result.termination_reason,
    )


def summarize_benchmark(rows: list[ScenarioMetricsRow], mode: str) -> BenchmarkSummary:
    subset = [r for r in rows if r.mode == mode]
    if not subset:
        return BenchmarkSummary(mode, 0, 0.0, 0.0, 0.0, 0, 0.0)
    n = len(subset)
    success_pct = 100.0 * sum(1 for r in subset if r.success) / n
    avg_len = sum(r.path_length_m for r in subset) / n
    avg_time = sum(r.navigation_time_s for r in subset) / n
    tot_col = sum(r.collision_count for r in subset)
    replan_rows = [r.mean_replan_time_ms for r in subset if r.replan_count > 0]
    avg_replan = (sum(replan_rows) / len(replan_rows)) if replan_rows else 0.0
    return BenchmarkSummary(
        mode=mode,
        total_runs=n,
        success_rate_pct=round(success_pct, 1),
        avg_path_length_m=round(avg_len, 2),
        avg_navigation_time_s=round(avg_time, 2),
        total_collisions=tot_col,
        avg_replan_time_ms=round(avg_replan, 2),
    )


def run_benchmark_suite(
    scenario_names: list[str] | None = None,
    compare_baseline: bool = True,
) -> tuple[pd.DataFrame, list[MissionResult]]:
    """Run all selected scenarios and return a metrics DataFrame + full MissionResults."""
    catalog = get_scenario_catalog()
    names = scenario_names or list(catalog.keys())
    modes = [False, True] if compare_baseline else [True]

    rows: list[ScenarioMetricsRow] = []
    results: list[MissionResult] = []
    for name in names:
        for enable_dyn in modes:
            world = clone_scenario(name)
            pipeline = NavigationPipeline(
                world=world,
                enable_dynamic_replanning=enable_dyn,
                capture_visuals=False,
            )
            res = pipeline.run_mission()
            results.append(res)
            rows.append(mission_result_to_row(res))

    df = pd.DataFrame([r.__dict__ for r in rows])
    return df, results
