from __future__ import annotations

from typing import Dict, Optional, Tuple

import random

from .config import SimulationConfig, AlgorithmType
from .entities import Drone, Store, DronePhase
from .grid import Position


class TaskAllocator:
    """Task allocation controller.

    If `config.algorithm` is DSA1 or DSA2, performs a synchronous DSA update
    (following the sketch in Algorithm 1 of Zhang et al., 2005, adapted to a
    maximization utility setting). If `config.algorithm` is one of the greedy
    strategies, performs a deterministic greedy assignment for idle drones.
    """

    def __init__(self, config: SimulationConfig):
        self.config = config
        # Slightly different seed so allocation randomness is independent from the main RNG
        self.rng = random.Random(config.random_seed + 12345)

    # ---------------- Public API ----------------

    def perform_step(
        self,
        drones: Dict[int, Drone],
        stores: Dict[int, Store],
        current_time: int,
    ) -> None:
        if self.config.algorithm in (AlgorithmType.DSA1, AlgorithmType.DSA2):
            self._perform_dsa_step(drones, stores, current_time)
        elif self.config.algorithm == AlgorithmType.GREEDY_NEAREST_STORE:
            self._perform_greedy_nearest_store(drones, stores)
        elif self.config.algorithm == AlgorithmType.GREEDY_NEAREST_TOTAL:
            self._perform_greedy_nearest_total(drones, stores)

    # ---------------- DSA (Algorithm 1 style) ----------------

    def _perform_dsa_step(
        self,
        drones: Dict[int, Drone],
        stores: Dict[int, Store],
        current_time: int,
    ) -> None:
        """Run one synchronous DSA step over all *idle* drones.

        Sketch (adapted from Algorithm 1 in the paper):

            Randomly choose a value (done implicitly by initial None assignment).
            while no termination:
                if value changed: send to neighbors
                collect neighbors' values
                select and (stochastically) assign next value

        We adapt this to utilities:
        - Each drone is a variable; its value is the chosen store (or None = idle).
        - Local utility U(i, s) is defined by U1 or U2 (see specification).
        - A drone changes to the best store with probability p if it strictly improves
          its local utility (DSA-A style w.r.t. utility).
        """
        # Snapshot of current intentions: drone_id -> store_id
        intentions = {
            drone_id: d.intended_store_id
            for drone_id, d in drones.items()
        }

        # Update message boxes (neighbors' intentions)
        for d in drones.values():
            d.message_box = {nid: intentions.get(nid) for nid in d.neighbor_ids}

        # Decide for each idle drone whether to change assignment
        decisions: Dict[int, Optional[int]] = {}

        for drone_id, drone in drones.items():
            if drone.phase != DronePhase.IDLE:
                continue

            current_store_id = drone.intended_store_id
            current_utility = self._compute_store_utility(
                drone=drone,
                store_id=current_store_id,
                stores=stores,
                drones=drones,
                current_time=current_time,
            )
            best_store_id, best_utility = self._select_best_store(
                drone, stores, drones, current_time
            )

            if best_store_id is None or best_utility is None:
                # No useful store available
                continue

            delta = best_utility - current_utility

            # DSA-A style: change only if improvement is positive, with probability p
            if delta > 0 and self.rng.random() <= self.config.dsa_change_probability:
                decisions[drone_id] = best_store_id

        # Apply decisions synchronously
        for drone_id, store_id in decisions.items():
            drone = drones[drone_id]
            store = stores[store_id]
            drone.current_store_target_id = store_id
            drone.intended_store_id = store_id
            drone.target_position = Position(store.position.x, store.position.y)
            drone.phase = DronePhase.TO_STORE

    def _compute_store_utility(
        self,
        drone: Drone,
        store_id: Optional[int],
        stores: Dict[int, Store],
        drones: Dict[int, Drone],
        current_time: int,
    ) -> float:
        """Compute the local utility U(i, s) for a given drone and store.

        If store_id is None or the store has no packages, returns 0.
        """
        if store_id is None:
            return 0.0

        store = stores.get(store_id)
        if store is None or not store.queue:
            return 0.0

        W_s = store.total_waiting_time(current_time)

        # Number of drones that currently intend to go to this store (including this drone)
        D_s = sum(1 for d in drones.values() if d.intended_store_id == store_id)
        if D_s <= 0:
            D_s = 1

        time_to_store = drone.position.distance_to(store.position)

        if self.config.algorithm == AlgorithmType.DSA1:
            # U1 = W_s / D_s - T(drone -> store)
            return W_s / D_s - time_to_store

        # AlgorithmType.DSA2
        oldest_pkg = store.queue[0]
        time_to_client = time_to_store + store.position.distance_to(oldest_pkg.client_position)
        # U2 = W_s / D_s - T(drone -> client)
        return W_s / D_s - time_to_client

    def _select_best_store(
        self,
        drone: Drone,
        stores: Dict[int, Store],
        drones: Dict[int, Drone],
        current_time: int,
    ) -> Tuple[Optional[int], Optional[float]]:
        """Return (store_id, utility) for the best store for this drone, if any."""
        best_store_id: Optional[int] = None
        best_utility: Optional[float] = None

        for store_id in drone.assigned_store_ids:
            store = stores.get(store_id)
            if store is None or not store.queue:
                continue

            utility = self._compute_store_utility(
                drone=drone,
                store_id=store_id,
                stores=stores,
                drones=drones,
                current_time=current_time,
            )
            if best_utility is None or utility > best_utility:
                best_utility = utility
                best_store_id = store_id

        return best_store_id, best_utility

    # ---------------- Greedy baselines ----------------

    def _perform_greedy_nearest_store(
        self,
        drones: Dict[int, Drone],
        stores: Dict[int, Store],
    ) -> None:
        """Each idle drone goes to the nearest store (with waiting packages)."""
        for drone in drones.values():
            if drone.phase != DronePhase.IDLE:
                continue

            best_store_id: Optional[int] = None
            best_dist: Optional[float] = None

            for store_id in drone.assigned_store_ids:
                store = stores.get(store_id)
                if store is None or not store.queue:
                    continue
                dist = drone.position.distance_to(store.position)
                if best_dist is None or dist < best_dist:
                    best_dist = dist
                    best_store_id = store_id

            if best_store_id is None:
                continue

            store = stores[best_store_id]
            drone.current_store_target_id = best_store_id
            drone.intended_store_id = best_store_id
            drone.target_position = Position(store.position.x, store.position.y)
            drone.phase = DronePhase.TO_STORE

    def _perform_greedy_nearest_total(
        self,
        drones: Dict[int, Drone],
        stores: Dict[int, Store],
    ) -> None:
        """Each idle drone chooses store minimizing (drone→store + store→nearest-client)."""
        for drone in drones.values():
            if drone.phase != DronePhase.IDLE:
                continue

            best_store_id: Optional[int] = None
            best_cost: Optional[float] = None

            for store_id in drone.assigned_store_ids:
                store = stores.get(store_id)
                if store is None or not store.queue:
                    continue

                time_to_store = drone.position.distance_to(store.position)
                # distance to nearest client among queued packages
                nearest_client_dist = min(
                    store.position.distance_to(pkg.client_position)
                    for pkg in store.queue
                )
                cost = time_to_store + nearest_client_dist

                if best_cost is None or cost < best_cost:
                    best_cost = cost
                    best_store_id = store_id

            if best_store_id is None:
                continue

            store = stores[best_store_id]
            drone.current_store_target_id = best_store_id
            drone.intended_store_id = best_store_id
            drone.target_position = Position(store.position.x, store.position.y)
            drone.phase = DronePhase.TO_STORE
