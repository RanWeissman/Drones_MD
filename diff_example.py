from __future__ import annotations

import copy
import csv
from pathlib import Path
import random

from drone_sim.config import SimulationConfig, AlgorithmType
from drone_sim.simulation import Simulation
from drone_sim.grid import Position


def make_sim_for_algorithm(algorithm: AlgorithmType, env_seed: int, allocator_seed: int, output_prefix: str) -> Simulation:
    # Create config with deterministic env_seed and zero arrival prob (we'll pre-populate packages)
    cfg = SimulationConfig(
        grid_size=10,
        num_stores=2,
        drones_per_region=1,  # will produce 4 drones; we'll remove one to have 3
        max_time=40,
        package_arrival_prob=0.0,  # disable stochastic arrivals
        algorithm=algorithm,
        allow_diagonal=True,
        random_seed=env_seed,
        allocator_seed=allocator_seed,
        dsa_change_probability=0.9,
        dsa_iterations_per_step=5,
        output_prefix=output_prefix,
    )
    sim = Simulation(cfg)

    # Force store positions to create asymmetry: store0 on left, store1 on right
    # Choose positions so nearest-store and nearest-total may disagree
    sim.stores[0].position = Position(2.0, 5.0)
    sim.stores[1].position = Position(7.0, 5.0)

    # Remove one drone to have exactly 3 drones (deterministically remove highest id)
    highest = max(sim.drones.keys())
    region = sim.drones[highest].region_id
    if highest in sim.regions[region].drone_ids:
        sim.regions[region].drone_ids.remove(highest)
    del sim.drones[highest]

    # Set drone start positions to make two drones closer to store0 and one to store1
    # Use existing drone ids (0,1,2)
    positions = {
        0: Position(1.0, 5.0),
        1: Position(2.0, 6.0),
        2: Position(9.0, 5.0),
    }
    # Assignable stores: allow all drones to consider both stores (so allocator can move them)
    for did, d in list(sim.drones.items()):
        if did in positions:
            d.start_position = positions[did]
            d.position = positions[did]
        d.assigned_store_ids = [0, 1]

    # Update region -> drone mapping to reflect removed drone and keep others
    for r in sim.regions.values():
        r.drone_ids = [did for did in r.drone_ids if did in sim.drones]

    # Recompute neighbors deterministically (sharing stores since all serve both stores)
    for d in sim.drones.values():
        d.neighbor_ids = []
    sim._compute_neighbors()

    # Pre-populate 5 packages across 2 stores: 3 in store 0 (clients far), 2 in store 1 (clients near)
    sim.next_package_id = 0
    sim.all_packages = []

    from drone_sim.entities import Package

    # 3 packages at store 0, their clients are far (towards the right)
    # Define distinct client positions for store 0 packages (spread around the far corner)
    store0_client_positions = [Position(9.0, 5.0), Position(9.0, 6.0), Position(8.0, 6.0)]
    for pos in store0_client_positions:
        client_pos = sim.grid.clamp(pos)
        p = Package(id=sim.next_package_id, store_id=0, client_position=client_pos, arrival_time=0.0)
        sim.next_package_id += 1
        sim.stores[0].enqueue(p)
        sim.all_packages.append(p)

    # 2 packages at store 1, their clients are nearby (to the right of store1)
    store1_client_positions = [Position(8.0, 5.0), Position(8.0, 6.0)]
    for pos in store1_client_positions:
        client_pos = sim.grid.clamp(pos)
        p2 = Package(id=sim.next_package_id, store_id=1, client_position=client_pos, arrival_time=0.0)
        sim.next_package_id += 1
        sim.stores[1].enqueue(p2)
        sim.all_packages.append(p2)

    # Ensure no additional arrivals
    sim.config.package_arrival_prob = 0.0

    return sim


def run_diff_example():
    env_seed = 12345
    allocator_seed = 999
    base_out = Path("outputs/diff_example")
    base_out.parent.mkdir(parents=True, exist_ok=True)

    algorithms = [
        AlgorithmType.DSA1,
        AlgorithmType.DSA2,
        AlgorithmType.GREEDY_NEAREST_STORE,
        AlgorithmType.GREEDY_NEAREST_TOTAL,
    ]

    results = []
    for algo in algorithms:
        out_prefix = str(base_out.with_name(f"{base_out.name}_{algo.value}"))
        sim = make_sim_for_algorithm(algo, env_seed=env_seed, allocator_seed=allocator_seed, output_prefix=out_prefix)

        metrics = sim.run()
        sim.export_csv()

        print(f"Algorithm={algo.value}: total_delivered={metrics.total_delivered}, avg_delivery_time={metrics.avg_delivery_time:.4f}, last_delivery_time={metrics.last_delivery_time:.4f}")
        results.append((algo.value, metrics))

    # Write a compact comparison CSV
    comp_path = base_out.parent / f"{base_out.name}_comparison.csv"
    with comp_path.open("w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow(["algorithm", "total_delivered", "avg_delivery_time", "last_delivery_time"])
        for name, m in results:
            writer.writerow([name, m.total_delivered, f"{m.avg_delivery_time:.4f}", f"{m.last_delivery_time:.4f}"])


if __name__ == "__main__":
    run_diff_example()

