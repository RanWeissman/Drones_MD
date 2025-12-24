"""Small example runner

Runs a short scenario with:
- 2 stores
- 3 drones (we remove one after Simulation init)
- 5 pre-generated packages (so the run stops when 5 deliveries are completed)

Produces the same CSV outputs as `main.py` / `Simulation.export_csv()` for each algorithm
and a small summary CSV next to the output files.
"""
from __future__ import annotations

from pathlib import Path
import csv

from drone_sim.config import SimulationConfig, AlgorithmType
from drone_sim.simulation import Simulation
from drone_sim.entities import Package
from drone_sim.grid import Position


def make_packages_for_sim(sim: Simulation, num_packages: int) -> None:
    # Distribute packages across stores deterministically (round-robin), with simple client positions
    for i in range(num_packages):
        store_id = i % len(sim.stores)
        client_pos = Position((i * 3) % sim.grid.size, (i * 5 + 1) % sim.grid.size)
        pkg = Package(
            id=sim.next_package_id,
            store_id=store_id,
            client_position=client_pos,
            arrival_time=sim.time,
        )
        sim.next_package_id += 1
        sim.stores[store_id].enqueue(pkg)
        sim.all_packages.append(pkg)


def remove_one_drone(sim: Simulation) -> None:
    # Remove the highest-id drone to get 3 drones total (Simulation created 4 with drones_per_region=1)
    if len(sim.drones) <= 3:
        return
    remove_id = max(sim.drones.keys())
    # Remove from region lists
    region = sim.regions.get(sim.drones[remove_id].region_id)
    if region and remove_id in region.drone_ids:
        region.drone_ids.remove(remove_id)
    # Remove from other drones' neighbor lists
    for d in sim.drones.values():
        if remove_id in d.neighbor_ids:
            d.neighbor_ids.remove(remove_id)
        # also delete any message_box entry
        if remove_id in d.message_box:
            del d.message_box[remove_id]
    # Finally remove from sim.drones
    del sim.drones[remove_id]


def set_drone_count(sim: Simulation, desired_count: int) -> None:
    """Remove highest-id drones until `len(sim.drones) == desired_count`.

    Keeps region lists, neighbor lists and message_box entries consistent.
    """
    if desired_count < 0:
        return

    # Keep the lowest-index drone IDs to be stable across runs
    current_ids = sorted(sim.drones.keys())
    if len(current_ids) <= desired_count:
        return
    keep_ids = current_ids[:desired_count]
    remove_ids = set(current_ids[desired_count:])

    # Remove drone entries
    for rid in remove_ids:
        if rid in sim.drones:
            del sim.drones[rid]

    # Rebuild region.drone_ids from remaining drones
    for region in sim.regions.values():
        region.drone_ids = []
    for d in sim.drones.values():
        region = sim.regions.get(d.region_id)
        if region is not None:
            region.drone_ids.append(d.id)

    # Clear and recompute neighbor lists and message boxes
    for d in sim.drones.values():
        d.neighbor_ids = []
        d.message_box = {}
    drones_list = list(sim.drones.values())
    for i in range(len(drones_list)):
        for j in range(i + 1, len(drones_list)):
            d1 = drones_list[i]
            d2 = drones_list[j]
            if set(d1.assigned_store_ids) & set(d2.assigned_store_ids):
                d1.neighbor_ids.append(d2.id)
                d2.neighbor_ids.append(d1.id)


def assign_all_stores_to_all_drones(sim: Simulation) -> None:
    """Assign every store to every drone and recompute neighbors."""
    store_ids = list(sim.stores.keys())
    # assign all stores
    for d in sim.drones.values():
        d.assigned_store_ids = list(store_ids)
        # clear existing neighbor and message_box info
        d.neighbor_ids = []
        d.message_box = {}

    # recompute neighbors: two drones are neighbors if they share at least one store
    drones_list = list(sim.drones.values())
    for i in range(len(drones_list)):
        for j in range(i + 1, len(drones_list)):
            d1 = drones_list[i]
            d2 = drones_list[j]
            if set(d1.assigned_store_ids) & set(d2.assigned_store_ids):
                d1.neighbor_ids.append(d2.id)
                d2.neighbor_ids.append(d1.id)


def run_for_algorithm(algo: AlgorithmType, env_seed: int, output_prefix: str, target_deliveries: int = 5):
    cfg = SimulationConfig(
        grid_size=10,
        num_stores=2,
        drones_per_region=1,  # initially creates 4 drones; we'll remove one to have 3
        max_time=500,
        package_arrival_prob=0.0,  # we'll pre-populate packages to control the run
        algorithm=algo,
        allow_diagonal=True,
        random_seed=env_seed,
        allocator_seed=env_seed,
        dsa_change_probability=0.8,
        dsa_iterations_per_step=3,
        output_prefix=output_prefix,
    )

    sim = Simulation(cfg)

    # Reduce drones to exactly 2
    set_drone_count(sim, 2)

    # Make sure all remaining drones serve all stores
    assign_all_stores_to_all_drones(sim)

    # Pre-populate packages deterministically so we get exactly num packages queued
    make_packages_for_sim(sim, target_deliveries)

    # Run until target deliveries are reached or max_time exceeded
    max_steps = cfg.max_time
    while sim.time < max_steps:
        sim.step()
        # count delivered
        all_delivered = [p for d in sim.drones.values() for p in d.delivered_packages]
        if len(all_delivered) >= target_deliveries:
            break

    sim.export_csv()
    # Return metrics summary info
    metrics = sim.run() if False else None  # don't run full run(), we already executed steps
    # Compute final delivered count and simple stats to return
    final_delivered = len([p for d in sim.drones.values() for p in d.delivered_packages])
    return {
        "algorithm": algo.value,
        "output_prefix": output_prefix,
        "delivered": final_delivered,
        "time_steps": sim.time,
    }


def main():
    base_seed = 123
    base_out = Path("outputs/small_example")
    base_out.parent.mkdir(parents=True, exist_ok=True)

    algorithms = [
        AlgorithmType.DSA1,
        AlgorithmType.DSA2,
        AlgorithmType.GREEDY_NEAREST_STORE,
        AlgorithmType.GREEDY_NEAREST_TOTAL,
    ]

    summary_path = base_out.parent / f"{base_out.name}_summary.csv"
    new_file = not summary_path.exists()
    with summary_path.open("a", newline="", encoding="utf-8") as sf:
        writer = csv.writer(sf)
        if new_file:
            writer.writerow(["algorithm", "output_prefix", "delivered", "time_steps"])

        for algo in algorithms:
            prefix = str(base_out.with_name(f"{base_out.name}_{algo.value}"))
            print("Running", algo.value)
            result = run_for_algorithm(algo, base_seed, prefix, target_deliveries=5)
            writer.writerow([result["algorithm"], result["output_prefix"], result["delivered"], result["time_steps"]])
            print(" done ->", result)

    print("All done. CSVs written to outputs/")


if __name__ == '__main__':
    main()
