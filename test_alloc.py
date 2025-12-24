from drone_sim.config import SimulationConfig, AlgorithmType
from drone_sim.simulation import Simulation
from drone_sim.entities import Package
from drone_sim.grid import Position

cfg = SimulationConfig(
    grid_size=10,
    num_stores=2,
    drones_per_region=1,
    max_time=50,
    package_arrival_prob=0.0,
    algorithm=AlgorithmType.DSA1,
    allow_diagonal=True,
    random_seed=123,
    allocator_seed=123,
    dsa_change_probability=0.8,
    dsa_iterations_per_step=3,
    output_prefix='outputs/test_alloc'
)

sim = Simulation(cfg)
# assign all stores to all drones
store_ids = list(sim.stores.keys())
for d in sim.drones.values():
    d.assigned_store_ids = list(store_ids)
# prepopulate packages
for i in range(5):
    store_id = i % len(sim.stores)
    client_pos = Position((i * 3) % sim.grid.size, (i * 5 + 1) % sim.grid.size)
    pkg = Package(id=sim.next_package_id, store_id=store_id, client_position=client_pos, arrival_time=0.0)
    sim.next_package_id += 1
    sim.stores[store_id].enqueue(pkg)
    sim.all_packages.append(pkg)

print('store queues lengths:')
for sid, s in sim.stores.items():
    print(sid, len(s.queue))

# run allocator at time 0
sim.allocator.decision_log.clear()
sim.allocator.perform_step(sim.drones, sim.stores, 0.0)
print('decision_log length after perform_step:', len(sim.allocator.decision_log))
for rec in sim.allocator.decision_log[:20]:
    print(rec)

# check drones target positions
for d in sim.drones.values():
    print('drone', d.id, 'phase', d.phase, 'intended', d.intended_store_id, 'target', d.target_position)

