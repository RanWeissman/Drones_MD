from __future__ import annotations

import csv
from pathlib import Path
from typing import List

from .config import SimulationConfig, AlgorithmType
from .simulation import Simulation


def run_all_algorithms_for_scenario(
    base_config: SimulationConfig,
    scenario_id: int,
    output_prefix: str,
) -> None:
    """Run the same scenario with all four algorithms and write a summary CSV.

    The environment (חנויות, זמני הגעה של חבילות, מיקומי לקוחות) נקבע על ידי
    random_seed בלבד ולא תלוי באלגוריתם, ולכן שימוש באותו seed עבור כל אלגוריתם
    מבטיח שהעולם הבסיסי זהה – ורק בחירת המשימות של הרחפנים משתנה.

    Parameters
    ----------
    base_config:
        Base configuration; its random_seed will be offset by scenario_id.
    scenario_id:
        Index of the scenario (מספר סימולציה) – יופיע בעמודת scenario_id בקובץ הסיכום.
    output_prefix:
        Prefix for the per-scenario summary CSV, e.g. "outputs/exp1" will produce
        outputs/exp1_summary.csv for the aggregated metrics, in addition to the
        מפורטים per-algorithm שמופקים ע"י Simulation.export_csv().
    """
    algorithms: List[AlgorithmType] = [
        AlgorithmType.DSA1,
        AlgorithmType.DSA2,
        AlgorithmType.GREEDY_NEAREST_STORE,
        AlgorithmType.GREEDY_NEAREST_TOTAL,
    ]

    base = Path(output_prefix)
    base_dir = base.parent
    base_stem = base.name
    base_dir.mkdir(parents=True, exist_ok=True)

    summary_path = base_dir / f"{base_stem}_summary.csv"
    new_file = not summary_path.exists()

    with summary_path.open("a", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        if new_file:
            writer.writerow(
                [
                    "scenario_id",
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

        for algo in algorithms:
            cfg = SimulationConfig(
                grid_size=base_config.grid_size,
                num_stores=base_config.num_stores,
                drones_per_region=base_config.drones_per_region,
                max_time=base_config.max_time,
                package_arrival_prob=base_config.package_arrival_prob,
                algorithm=algo,
                allow_diagonal=base_config.allow_diagonal,
                random_seed=base_config.random_seed + scenario_id,
                dsa_change_probability=base_config.dsa_change_probability,
                output_prefix=str(
                    base_dir / f"{base_stem}_scenario{scenario_id}_{algo.value}"
                ),
            )

            sim = Simulation(cfg)
            metrics = sim.run()
            sim.export_csv()

            writer.writerow(
                [
                    scenario_id,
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
