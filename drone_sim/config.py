from __future__ import annotations

from dataclasses import dataclass
from enum import Enum


class AlgorithmType(str, Enum):
    """Task allocation algorithm type."""

    DSA1 = "dsa1"  # DSA with utility U1 (time to store)
    DSA2 = "dsa2"  # DSA with utility U2 (time to client)
    GREEDY_NEAREST_STORE = "greedy_nearest_store"
    GREEDY_NEAREST_TOTAL = "greedy_nearest_total"


@dataclass
class SimulationConfig:
    """Configuration parameters for the simulation.

    Attributes
    ----------
    grid_size:
        Size of the square grid (N x N).
    num_stores:
        Number of stores in the environment.
    drones_per_region:
        Number of drones allocated to each region (quadrant).
    max_time:
        Number of discrete time steps to simulate.
    package_arrival_prob:
        Per-store probability that a new package arrives at each time step.
    algorithm:
        Which task allocation algorithm to use (DSA1, DSA2, or greedy baselines).
    allow_diagonal:
        If True, drones can move diagonally; otherwise only 4-neighborhood.
    random_seed:
        Seed for pseudo-random number generation.
    dsa_change_probability:
        Probability a drone will adopt a better assignment in DSA (p in the paper).
    output_prefix:
        Prefix for CSV output files (e.g. "outputs/run1" will produce
        outputs/run1_drones.csv, outputs/run1_stores.csv, outputs/run1_packages.csv).
    """

    grid_size: int = 10
    num_stores: int = 4
    drones_per_region: int = 2
    max_time: int = 200
    package_arrival_prob: float = 0.3
    algorithm: AlgorithmType = AlgorithmType.DSA1
    allow_diagonal: bool = True
    random_seed: int = 42
    dsa_change_probability: float = 0.8
    dsa_iterations_per_step: int = 5
    output_prefix: str = "simulation_output"
    # Optional separate seed for allocation randomness (TaskAllocator). If None,
    # the main `random_seed` is used for both environment and allocator.
    allocator_seed: int | None = None
