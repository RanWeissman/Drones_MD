from drone_sim.config import SimulationConfig, AlgorithmType
from drone_sim.dsa import TaskAllocator
from drone_sim.entities import Drone, Store, DronePhase, Package
from drone_sim.grid import Position


def create_simple_world():
    # One store with two packages and two drones
    store = Store(id=0, position=Position(5, 5))
    store.enqueue(Package(id=0, store_id=0, client_position=Position(9, 9), arrival_time=0))
    store.enqueue(Package(id=1, store_id=0, client_position=Position(8, 8), arrival_time=1))

    d1 = Drone(
        id=0,
        start_position=Position(0, 0),
        position=Position(0, 0),
        assigned_store_ids=[0],
        region_id=0,
    )
    d2 = Drone(
        id=1,
        start_position=Position(9, 0),
        position=Position(9, 0),
        assigned_store_ids=[0],
        region_id=0,
    )

    # both serve the same store so they are neighbors
    d1.neighbor_ids.append(1)
    d2.neighbor_ids.append(0)

    drones = {0: d1, 1: d2}
    stores = {0: store}
    return drones, stores


def test_dsa_selects_store_with_positive_utility():
    config = SimulationConfig(
        grid_size=10,
        num_stores=1,
        drones_per_region=1,
        max_time=10,
        package_arrival_prob=0.0,
        algorithm=AlgorithmType.DSA1,
        allow_diagonal=True,
        random_seed=123,
        dsa_change_probability=1.0,
    )
    allocator = TaskAllocator(config)
    drones, stores = create_simple_world()

    allocator.perform_step(drones, stores, current_time=5)

    assert drones[0].intended_store_id == 0 or drones[1].intended_store_id == 0


def test_greedy_nearest_store_assigns_store():
    config = SimulationConfig(
        grid_size=10,
        num_stores=1,
        drones_per_region=1,
        max_time=10,
        package_arrival_prob=0.0,
        algorithm=AlgorithmType.GREEDY_NEAREST_STORE,
        allow_diagonal=True,
        random_seed=123,
    )
    allocator = TaskAllocator(config)
    drones, stores = create_simple_world()

    allocator.perform_step(drones, stores, current_time=5)

    assert drones[0].intended_store_id == 0
    assert drones[1].intended_store_id == 0
