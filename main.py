from __future__ import annotations

import argparse

from drone_sim.config import SimulationConfig, AlgorithmType
from drone_sim.simulation import Simulation
from drone_sim.experiments import run_all_algorithms_for_scenario


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Synchronous drone-delivery simulation with DSA / greedy allocation"
    )
    parser.add_argument("--grid-size", type=int, default=10, help="Grid size N (for N x N grid)")
    parser.add_argument("--num-stores", type=int, default=4, help="Number of stores")
    parser.add_argument(
        "--drones-per-region", type=int, default=2, help="Number of drones allocated to each region"
    )
    parser.add_argument("--max-time", type=int, default=200, help="Number of time-steps to simulate")
    parser.add_argument(
        "--arrival-prob",
        type=float,
        default=0.3,
        help="Per-store probability of a new package arrival each time-step",
    )
    parser.add_argument(
        "--algorithm",
        type=str,
        choices=[
            AlgorithmType.DSA1.value,
            AlgorithmType.DSA2.value,
            AlgorithmType.GREEDY_NEAREST_STORE.value,
            AlgorithmType.GREEDY_NEAREST_TOTAL.value,
            "all",
        ],
        default=AlgorithmType.DSA1.value,
        help="Task allocation algorithm to use, or 'all' to run all four on the same scenario",
    )
    parser.add_argument(
        "--dsa-iterations-per-step",
        type=int,
        default=5,
        help="Number of internal DSA iterations to run per simulation time step",
    )
    parser.add_argument(
        "--no-diagonal",
        action="store_true",
        help="If set, drones move only up/down/left/right (no diagonals)",
    )
    parser.add_argument(
        "--seed", type=int, default=42, help="Random seed for reproducibility (base seed)"
    )
    parser.add_argument(
        "--dsa-change-prob",
        type=float,
        default=0.8,
        help="Probability a drone adopts a better assignment in DSA (p)",
    )
    parser.add_argument(
        "--output-prefix",
        type=str,
        default="outputs/sim",
        help="Prefix for CSV outputs (e.g. 'out/run1')",
    )
    parser.add_argument(
        "--scenario-id",
        type=int,
        default=0,
        help="Scenario id (מספר סימולציה) when running all algorithms together",
    )
    return parser.parse_args()


def main() -> None:
    args = parse_args()

    if args.algorithm == "all":
        base_cfg = SimulationConfig(
            grid_size=args.grid_size,
            num_stores=args.num_stores,
            drones_per_region=args.drones_per_region,
            max_time=args.max_time,
            package_arrival_prob=args.arrival_prob,
            algorithm=AlgorithmType.DSA1,  # placeholder; overridden in experiments
            allow_diagonal=not args.no_diagonal,
            random_seed=args.seed,
            dsa_change_probability=args.dsa_change_prob,
            dsa_iterations_per_step=args.dsa_iterations_per_step,
            output_prefix=args.output_prefix,
        )
        run_all_algorithms_for_scenario(
            base_config=base_cfg,
            scenario_id=args.scenario_id,
            output_prefix=args.output_prefix,
        )
        print("Ran all algorithms for scenario", args.scenario_id)
        print("Summary CSV:", f"{args.output_prefix}_summary.csv")
        return

    # Single-algorithm run (as before)
    config = SimulationConfig(
        grid_size=args.grid_size,
        num_stores=args.num_stores,
        drones_per_region=args.drones_per_region,
        max_time=args.max_time,
        package_arrival_prob=args.arrival_prob,
        algorithm=AlgorithmType(args.algorithm),
        allow_diagonal=not args.no_diagonal,
        random_seed=args.seed,
        dsa_change_probability=args.dsa_change_prob,
    dsa_iterations_per_step=args.dsa_iterations_per_step,

        output_prefix=args.output_prefix,
    )

    sim = Simulation(config)
    metrics = sim.run()
    sim.export_csv()

    print("=== Simulation Configuration ===")
    print(f"Grid size: {config.grid_size} x {config.grid_size}")
    print(f"Number of stores: {config.num_stores}")
    print(f"Drones per region: {config.drones_per_region}")
    print(f"Algorithm: {config.algorithm.value}")
    print(f"Package arrival probability: {config.package_arrival_prob}")
    print(f"Max time-steps: {config.max_time}")
    print(f"Output prefix: {config.output_prefix}")
    print()

    print("=== Simulation Results ===")
    print(f"Total delivered packages: {metrics.total_delivered}")
    print(f"Average delivery time (arrival->client): {metrics.avg_delivery_time:.2f} time-steps")
    print(f"Average waiting to client: {metrics.avg_waiting_to_client:.2f} time-steps")
    print(f"Max waiting to client: {metrics.max_waiting_to_client:.2f} time-steps")
    print(f"Last delivery time: {metrics.last_delivery_time:.1f}")
    print(f"Average drone utilization: {metrics.avg_drone_utilization * 100:.1f}%")
    print(f"Average store queue length: {metrics.avg_store_queue_length:.2f}")
    print()
    print("CSV reports written to:")
    print(f"  {config.output_prefix}_drones.csv")
    print(f"  {config.output_prefix}_stores.csv")
    print(f"  {config.output_prefix}_packages.csv")


if __name__ == "__main__":
    main()
'''

python main.py --algorithm all --grid-size 10 --num-stores 4 --drones-per-region 2 --max-time 200 --arrival-prob 0.3 --seed 42 --scenario-id 0 --output-prefix outputs/exp1

python main.py --algorithm all --grid-size 10 --num-stores 4 --drones-per-region 2 --max-time 200 --arrival-prob 0.3 --seed 42 --scenario-id 0 --output-prefix outputs/exp1


'''
