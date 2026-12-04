"""CLI entrypoint for running missions, benchmarks, and AirSim checks headless."""

from __future__ import annotations

import argparse
from pathlib import Path
import matplotlib.pyplot as plt

from src.evaluation.metrics import run_benchmark_suite, summarize_benchmark
from src.evaluation.plots import plot_benchmark_comparison, plot_mission_overview_2d_3d
from src.planning.replanner import NavigationPipeline
from src.simulation.airsim_backend import AirSimBackend, check_airsim_status
from src.simulation.scenarios import clone_scenario, get_scenario_catalog


def main() -> None:
    parser = argparse.ArgumentParser(
        description="AI-Based Drone Path Planning and Obstacle Avoidance CLI"
    )
    sub = parser.add_subparsers(dest="command", required=True)

    run_p = sub.add_parser("run", help="Run a single 3D navigation mission")
    run_p.add_argument(
        "--scenario",
        default="Pop-Up Surprise",
        choices=list(get_scenario_catalog().keys()),
    )
    run_p.add_argument("--backend", default="virtual", choices=["virtual", "airsim"])
    run_p.add_argument("--no-replan", action="store_true", help="Disable dynamic replanning (baseline)")
    run_p.add_argument("--out-dir", default="outputs")

    bench_p = sub.add_parser("benchmark", help="Run full benchmark suite across all scenarios")
    bench_p.add_argument("--out-dir", default="outputs")

    sub.add_parser("check-airsim", help="Check Microsoft AirSim Python & Unreal server availability")

    args = parser.parse_args()

    if args.command == "check-airsim":
        ok, msg = check_airsim_status()
        print(f"[{'OK' if ok else 'INFO'}] {msg}")
        return

    if args.command == "run":
        world = clone_scenario(args.scenario)
        backend = None
        if args.backend == "airsim":
            backend = AirSimBackend(world)
        pipeline = NavigationPipeline(
            world=world,
            backend=backend,
            enable_dynamic_replanning=not args.no_replan,
        )
        res = pipeline.run_mission()
        out_dir = Path(args.out_dir)
        out_dir.mkdir(parents=True, exist_ok=True)
        fig_path = out_dir / f"{args.scenario.lower().replace(' ', '_')}.png"
        fig = plot_mission_overview_2d_3d(world, res, save_path=fig_path)
        plt.close(fig)

        print(f"Scenario        : {res.scenario_name} ({res.mode_label})")
        print(f"Success         : {res.success} ({res.termination_reason})")
        print(f"Path Length     : {res.total_path_length_m:.2f} m (straight: {res.straight_line_distance_m:.2f} m)")
        print(f"Navigation Time : {res.navigation_time_s:.2f} s")
        print(f"Collision Count : {res.collision_count}")
        print(f"Replan Events   : {len(res.replan_events)} (mean: {res.mean_replan_time_ms:.2f} ms)")
        print(f"Saved Plot      : {fig_path}")
        return

    if args.command == "benchmark":
        df, results = run_benchmark_suite(compare_baseline=True)
        out_dir = Path(args.out_dir)
        out_dir.mkdir(parents=True, exist_ok=True)
        csv_path = out_dir / "benchmark_metrics.csv"
        df.to_csv(csv_path, index=False)

        fig_path = out_dir / "benchmark_comparison.png"
        fig = plot_benchmark_comparison(df, save_path=fig_path)
        plt.close(fig)

        print("\n=== Benchmark Results ===")
        print(df.to_string(index=False))
        for mode in ("Static A* (Baseline)", "Dynamic A* + OpenCV"):
            s = summarize_benchmark(
                [
                    row
                    for row in [
                        __import__("src.evaluation.metrics", fromlist=["mission_result_to_row"]).mission_result_to_row(r)
                        for r in results
                    ]
                ],
                mode,
            )
            print(
                f"\n[{mode}] Success Rate: {s.success_rate_pct}% | "
                f"Avg Length: {s.avg_path_length_m}m | "
                f"Avg Time: {s.avg_navigation_time_s}s | "
                f"Total Collisions: {s.total_collisions} | "
                f"Avg Replan: {s.avg_replan_time_ms}ms"
            )
        print(f"\nSaved CSV  : {csv_path}")
        print(f"Saved Plot : {fig_path}")


if __name__ == "__main__":
    main()
