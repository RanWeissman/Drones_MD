from drone_sim.config import SimulationConfig, AlgorithmType
from drone_sim.simulation import Simulation


def run_once(seed, algo):
    cfg = SimulationConfig(
        grid_size=10,
        num_stores=4,
        drones_per_region=2,
        max_time=100,
        package_arrival_prob=0.2,
        algorithm=algo,
        allow_diagonal=True,
        random_seed=seed,
        dsa_change_probability=0.8,
        dsa_iterations_per_step=3,
    )
    sim = Simulation(cfg)
    metrics = sim.run()
    return metrics


if __name__ == '__main__':
    m1 = run_once(42, AlgorithmType.DSA1)
    m2 = run_once(42, AlgorithmType.DSA2)
    m3 = run_once(43, AlgorithmType.DSA1)
    print('DSA1 seed42 total_delivered:', m1.total_delivered)
    print('DSA2 seed42 total_delivered:', m2.total_delivered)
    print('DSA1 seed43 total_delivered:', m3.total_delivered)
    print('DSA1 seed42 == DSA2 seed42?', m1.total_delivered == m2.total_delivered)
    print('DSA1 seed42 == DSA1 seed43?', m1.total_delivered == m3.total_delivered)
