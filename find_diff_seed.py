from diff_example import make_sim_for_algorithm
from drone_sim.config import AlgorithmType
import csv
from pathlib import Path

MAX_ENV = 200
summary_path = Path("outputs/find_diff_seed_summary.csv")
summary_path.parent.mkdir(parents=True, exist_ok=True)
# Overwrite the summary file on each run to avoid duplicate appended rows
summary_f = summary_path.open("w", newline="", encoding="utf-8")
writer = csv.writer(summary_f)
writer.writerow(["env_seed", "allocator_seed", "algorithm", "total_delivered", "avg_delivery_time", "last_delivery_time"])

for env_seed in range(1, MAX_ENV):
    allocator_seed = 999
    metrics_map = {}
    for algo in [AlgorithmType.DSA1, AlgorithmType.DSA2, AlgorithmType.GREEDY_NEAREST_STORE, AlgorithmType.GREEDY_NEAREST_TOTAL]:
        sim = make_sim_for_algorithm(algo, env_seed=env_seed, allocator_seed=allocator_seed, output_prefix=f"outputs/tmp_{env_seed}_{algo.value}")
        # keep max_time small
        sim.config.max_time = 20
        m = sim.run()
        metrics_map[algo.value] = (m.total_delivered, round(m.avg_delivery_time,6), round(m.last_delivery_time,6))
        # append row to summary CSV for this env_seed and algorithm
        writer.writerow([env_seed, allocator_seed, algo.value, m.total_delivered, f"{m.avg_delivery_time:.6f}", f"{m.last_delivery_time:.6f}"])
    # check if not all equal
    vals = set(metrics_map.values())
    if len(vals) > 1:
        print("Found env_seed:", env_seed)
        for k,v in metrics_map.items():
            print(k, v)
        summary_f.close()
        break
else:
    print("No differing seed found up to", MAX_ENV)
    summary_f.close()
