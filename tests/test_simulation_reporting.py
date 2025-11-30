from pathlib import Path

from drone_sim.config import SimulationConfig, AlgorithmType
from drone_sim.simulation import Simulation
from drone_sim.experiments import run_all_algorithms_for_scenario


def test_simulation_runs_and_exports_csv(tmp_path: Path):
    out_prefix = tmp_path / "sim_test"
    config = SimulationConfig(
        grid_size=6,
        num_stores=4,
        drones_per_region=1,
        max_time=20,
        package_arrival_prob=0.5,
        algorithm=AlgorithmType.GREEDY_NEAREST_TOTAL,
        allow_diagonal=True,
        random_seed=1,
        output_prefix=str(out_prefix),
    )

    sim = Simulation(config)
    metrics = sim.run()
    sim.export_csv()

    assert metrics.total_delivered >= 0
    assert metrics.avg_delivery_time >= 0.0
    assert metrics.avg_waiting_to_client >= 0.0
    assert metrics.max_waiting_to_client >= 0.0
    assert metrics.last_delivery_time >= 0.0
    assert 0.0 <= metrics.avg_drone_utilization <= 1.0
    assert metrics.avg_store_queue_length >= 0.0

    assert (out_prefix.parent / (out_prefix.name + "_drones.csv")).exists()
    assert (out_prefix.parent / (out_prefix.name + "_stores.csv")).exists()
    assert (out_prefix.parent / (out_prefix.name + "_packages.csv")).exists()


def test_run_all_algorithms_for_scenario(tmp_path: Path):
    out_prefix = tmp_path / "exp"
    base_cfg = SimulationConfig(
        grid_size=6,
        num_stores=4,
        drones_per_region=1,
        max_time=10,
        package_arrival_prob=0.4,
        algorithm=AlgorithmType.DSA1,
        allow_diagonal=True,
        random_seed=7,
        output_prefix=str(out_prefix),
    )

    run_all_algorithms_for_scenario(
        base_config=base_cfg,
        scenario_id=0,
        output_prefix=str(out_prefix),
    )

    summary = out_prefix.parent / (out_prefix.name + "_summary.csv")
    assert summary.exists()
    # At least header + 4 rows (one per algorithm)
    content = summary.read_text(encoding="utf-8").strip().splitlines()
    assert len(content) >= 5
