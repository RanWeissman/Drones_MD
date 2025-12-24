from __future__ import annotations

from pathlib import Path
from drone_sim.config import AlgorithmType
from diff_example import make_sim_for_algorithm

candidates = [6,8,10,12,14,16,18,20,22,24]

for max_t in candidates:
    results = {}
    for algo in [AlgorithmType.DSA1, AlgorithmType.DSA2, AlgorithmType.GREEDY_NEAREST_STORE, AlgorithmType.GREEDY_NEAREST_TOTAL]:
        sim = make_sim_for_algorithm(algo, env_seed=12345, allocator_seed=999, output_prefix=f"outputs/tmp_{algo.value}")
        sim.config.max_time = max_t
        metrics = sim.run()
        results[algo.value] = (metrics.total_delivered, round(metrics.avg_delivery_time,4), round(metrics.last_delivery_time,4))
    print(f"max_time={max_t}: ")
    for k,v in results.items():
        print(f"  {k}: delivered={v[0]}, avg_time={v[1]}, last={v[2]}")
    # check if not all equal
    vals = set(results.values())
    if len(vals) > 1:
        print("--> Found differing results at max_time=", max_t)
        break

