"""Run a scenario where the environment is fixed but allocator RNG varies.

Running this script multiple times (without providing --allocator-seed) will
produce different DSA1 behavior across runs while keeping the environment
identical (same stores, package arrivals deterministically seeded by env_seed).

Usage examples (PowerShell):

# run with time-derived allocator seed (different each time)
$env:PYTHONPATH = '.'; python .\scenario.py --env-seed 42 --output-prefix outputs/scenario_run

# run with explicit allocator seed (repeatable)
$env:PYTHONPATH = '.'; python .\scenario.py --env-seed 42 --allocator-seed 100 --output-prefix outputs/scenario_run

The script runs all four algorithms for the same environment seed but sets the
`allocator_seed` in the SimulationConfig to vary the TaskAllocator RNG.
"""
from __future__ import annotations

import argparse
import time
from pathlib import Path
import csv

from drone_sim.config import SimulationConfig, AlgorithmType
from drone_sim.simulation import Simulation


def run_all_algorithms(env_seed: int, allocator_seed: int | None, output_prefix: str) -> None:
    algorithms = [
        AlgorithmType.DSA1,
        AlgorithmType.DSA2,
        AlgorithmType.GREEDY_NEAREST_STORE,
        AlgorithmType.GREEDY_NEAREST_TOTAL,
    ]

    base = Path(output_prefix)
    base.parent.mkdir(parents=True, exist_ok=True)

    # Prepare summary CSV (one per output prefix directory)
    summary_path = base.parent / f"{base.name}_summary.csv"
    new_file = not summary_path.exists()
    summary_file = summary_path.open("a", newline="", encoding="utf-8")
    summary_writer = csv.writer(summary_file)
    if new_file:
        summary_writer.writerow(
            [
                "allocator_seed",
                "algorithm",
                "grid_size",
                "num_stores",
                "drones_per_region",
                "max_time",
                "package_arrival_prob",
                "total_delivered",
                "avg_delivery_time",
                "avg_waiting_to_client",
                "max_waiting_to_client",
                "last_delivery_time",
                "avg_drone_utilization",
                "avg_store_queue_length",
            ]
        )

    try:
        for algo in algorithms:
            cfg = SimulationConfig(
                grid_size=10,
                num_stores=4,
                drones_per_region=2,
                max_time=200,
                package_arrival_prob=0.3,
                algorithm=algo,
                allow_diagonal=True,
                random_seed=env_seed,
                allocator_seed=allocator_seed,
                dsa_change_probability=0.8,
                output_prefix=str(base.with_name(f"{base.name}_{algo.value}")),
            )

            sim = Simulation(cfg)
            metrics = sim.run()
            sim.export_csv()
            print(f"Ran {algo.value}: total_delivered={metrics.total_delivered}")

            # write summary row
            summary_writer.writerow(
                [
                    allocator_seed if allocator_seed is not None else "time-derived",
                    algo.value,
                    cfg.grid_size,
                    cfg.num_stores,
                    cfg.drones_per_region,
                    cfg.max_time,
                    cfg.package_arrival_prob,
                    metrics.total_delivered,
                    f"{metrics.avg_delivery_time:.4f}",
                    f"{metrics.avg_waiting_to_client:.4f}",
                    f"{metrics.max_waiting_to_client:.4f}",
                    f"{metrics.last_delivery_time:.1f}",
                    f"{metrics.avg_drone_utilization:.4f}",
                    f"{metrics.avg_store_queue_length:.4f}",
                ]
            )
    finally:
        summary_file.close()


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--env-seed', type=int, default=42, help='Seed for environment RNG (stores, arrivals)')
    parser.add_argument('--allocator-seed', type=int, default=None, help='Optional seed for allocator RNG (TaskAllocator). If omitted, derived from current time to vary across runs')
    parser.add_argument('--output-prefix', type=str, default='outputs/scenario', help='Prefix for output CSV files')
    args = parser.parse_args()

    allocator_seed = args.allocator_seed
    if allocator_seed is None:
        # derive a seed from the current time to ensure different runs are different
        allocator_seed = int(time.time()) & 0xFFFFFFFF

    print(f"env_seed={args.env_seed} allocator_seed={allocator_seed}")
    run_all_algorithms(args.env_seed, allocator_seed, args.output_prefix)
