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
        # Choose allocator RNG seed. If an explicit allocator_seed is provided in
        # the config, use it; otherwise derive it from the main random_seed.
        base_seed = config.allocator_seed if getattr(config, "allocator_seed", None) is not None else config.random_seed
        algo_offset = 0
        try:
            algo_offset = sum(ord(c) for c in getattr(config, "algorithm").value)
        except Exception:
            algo_offset = 0
        self.rng = random.Random(base_seed + 12345 + algo_offset)
        # Log of DSA decisions: list of records with keys:
        # {time, iteration, drone_id, store_id, utility, selected_store_id, changed, current_intended_store, eta}
        self.decision_log: list[dict] = []

    def _eta(self, a: Position, b: Position) -> float:
        """Continuous ETA (Euclidean distance) using Position.distance_to."""
        return a.distance_to(b)

    # ---------------- Public API ----------------

    def perform_step(
        self,
        drones: Dict[int, Drone],
        stores: Dict[int, Store],
        current_time: float,
    ) -> None:
        """Main entry point: choose next tasks for idle drones."""
        # Log that allocator was invoked at this time (useful to see ticks even when no decisions)
        try:
            num_idle = sum(1 for d in drones.values() if d.phase == DronePhase.IDLE)
        except Exception:
            num_idle = 0
        self.decision_log.append(
            {
                "time": float(current_time),
                "iteration": -1,
                "drone_id": None,
                "store_id": None,
                "utility": None,
                "selected_store_id": None,
                "changed": None,
                "current_intended_store": None,
                "eta": None,
                "event": "allocator_tick",
                "num_idle": num_idle,
            }
        )
        if self.config.algorithm in (AlgorithmType.DSA1, AlgorithmType.DSA2):
            self._run_dsa_multiple_iterations(drones, stores, current_time)
        elif self.config.algorithm == AlgorithmType.GREEDY_NEAREST_STORE:
            self._perform_greedy_nearest_store(drones, stores, current_time)
        elif self.config.algorithm == AlgorithmType.GREEDY_NEAREST_TOTAL:
            self._perform_greedy_nearest_total(drones, stores, current_time)

    # ---------------- DSA (multiple iterations per time-step) ----------------

    def _run_dsa_multiple_iterations(
        self,
        drones: Dict[int, Drone],
        stores: Dict[int, Store],
        current_time: float,
    ) -> None:
        """Run several internal DSA iterations in the same global time-step.

        - Each internal iteration:
          * updates neighbors' messages,
          * recomputes utilities,
          * lets idle drones probabilistically change their intended store.
        - After iterations finish, we commit the intentions to actual movement
          (only for idle drones).
        """
        # אם עוד לא הוספת לשדה בקונפיג – נשתמש ב־1 כברירת מחדל
        iters = getattr(self.config, "dsa_iterations_per_step", 1)
        max_iters = max(1, iters)

        # --- Pre-assignment & initial broadcast ---
        # Before running internal DSA iterations, ensure each idle drone has an
        # initial intended_store_id (if possible) so that neighbors have an
        # initial message to read. We pick the best store deterministically
        # here using the same utility function (no probabilistic switching).
        for drone in drones.values():
            if drone.phase != DronePhase.IDLE:
                continue
            if drone.intended_store_id is None:
                best_store_id, _ = self._select_best_store(drone, stores, drones, current_time)
                if best_store_id is not None:
                    drone.intended_store_id = best_store_id

        # Broadcast initial intentions to neighbors so the first DSA iteration
        # will see a consistent set of messages.
        self._broadcast_messages(drones, stores)

        for iter_idx in range(max_iters):
            changed = self._single_dsa_iteration(drones, stores, current_time, iter_idx)
            # After the iteration completes, publish the (possibly changed)
            # intentions to neighbors so the next iteration will observe them.
            self._broadcast_messages(drones, stores)

            # אפשר early stopping אם אף רחפן לא שינה יעדים
            if not changed:
                break

        # אחרי שה־DSA "התכנס": שולחים רחפנים idle לחנות שהם החליטו עליה
        self._apply_intentions_to_idle_drones(drones, stores)

    def _single_dsa_iteration(
        self,
        drones: Dict[int, Drone],
        stores: Dict[int, Store],
        current_time: float,
        iter_idx: int,
    ) -> bool:
        """One synchronous DSA iteration.

        - Build current intentions.
        - Update each drone's message_box from neighbors.
        - For each idle drone: compute utilities (U1/U2), maybe change intended store.
        Returns True if at least one drone changed its intended_store_id.
        """
        # 1) snapshot of intentions: drone_id -> (store_id, eta) OR None
        # We'll compute each drone's ETA to its intended store (if any) as a float
        # distance from drone.position to store.position. This is a simple proxy
        # for arrival time (in time steps); we keep it as float to allow tie-breaking.
        intentions: Dict[int, Optional[tuple]] = {}
        # helper to compute discrete ETA (number of steps) between two positions
        def step_eta(a: Position, b: Position, allow_diagonal: bool) -> int:
            dx = abs(a.x - b.x)
            dy = abs(a.y - b.y)
            if allow_diagonal:
                return max(dx, dy)
            return dx + dy

        for d_id, d in drones.items():
            # If the drone is not idle (moving to store or to client), it is
            # currently executing a mission and must not change its intention or
            # advertise an intention to neighbors. Treat it as 'None' for
            # neighbor messages so others don't consider it heading to a store.
            if d.phase != DronePhase.IDLE or d.intended_store_id is None:
                intentions[d_id] = None
            else:
                store = stores.get(d.intended_store_id)
                if store is None:
                    intentions[d_id] = None
                else:
                    eta = step_eta(d.position, store.position, self.config.allow_diagonal)
                    intentions[d_id] = (d.intended_store_id, float(eta))

        # 2) update message boxes from neighbors' intentions
        # Note: Do NOT write neighbor messages into `message_box` here. The
        # allocator must use the `message_box` that was published at the end of
        # the previous iteration (or the initial broadcast). This preserves the
        # snapshot semantics: messages are frozen during the decision phase of
        # this internal iteration.

        any_changed = False

        # 3) for each idle drone, evaluate possible stores and maybe change intended store
        # To introduce stochastic behavior, randomize the order in which drones
        # evaluate potential changes each iteration. This breaks deterministic
        # ordering effects and makes the DSA truly stochastic (while still
        # reproducible when a seed is provided).
        drone_order = list(drones.keys())
        self.rng.shuffle(drone_order)
        for drone_id in drone_order:
            drone = drones[drone_id]
            if drone.phase != DronePhase.IDLE:
                # רק רחפנים idle משתתפים בשיפור ה־DSA
                continue

            # Use the snapshot of intentions (taken at the start of this internal
            # DSA iteration) as the authoritative view of neighbors' and own
            # currently intended store. This guarantees that messages do not
            # change while drones make their decisions during the iteration.
            snap = intentions.get(drone_id)
            current_store_id = snap[0] if snap is not None else None

            # Compute utilities for all candidate stores (and keep records)
            utilities: dict[int, float] = {}
            for store_id in drone.assigned_store_ids:
                store = stores.get(store_id)
                if store is None or not store.queue:
                    continue
                util = self._compute_store_utility(
                    drone=drone,
                    store_id=store_id,
                    stores=stores,
                    drones=drones,
                    current_time=current_time,
                )
                utilities[store_id] = util

            # Select best store among candidates (respecting tie-breaking done in _select_best_store)
            best_store_id, best_utility = self._select_best_store(
                drone, stores, drones, current_time
            )

            if best_store_id is None or best_utility is None:
                # Still log evaluated utilities for transparency (no change)
                for sid, util in utilities.items():
                    eta = step_eta(drone.position, stores[sid].position, self.config.allow_diagonal)
                    self.decision_log.append(
                        {
                            "time": current_time,
                            "iteration": iter_idx,
                            "drone_id": drone.id,
                            "store_id": sid,
                            "utility": util,
                            "selected_store_id": None,
                            "changed": False,
                            "current_intended_store": current_store_id,
                            "eta": eta,
                        }
                    )
                continue

            # Use the snapshot-based current utility for delta computation so
            # the comparison is based on the frozen messages (not on changes
            # that may have occurred earlier in the same iteration).
            current_utility = 0.0
            if current_store_id is not None:
                current_utility = utilities.get(current_store_id, 0.0)
            delta = best_utility - current_utility

            changed_now = False
            # DSA-A behavior:
            # - If the drone currently has no intended store (fresh start) and a best_store exists,
            #   assign it immediately (probability 1.0) so idle drones get a task at the beginning.
            # - Otherwise, only switch when there is an improvement (delta > 0) and with configured probability.
            if current_store_id is None and best_store_id is not None:
                # fresh assignment
                drone.intended_store_id = best_store_id
                any_changed = True
                changed_now = True
            else:
                if delta > 0 and self.rng.random() <= self.config.dsa_change_probability:
                    drone.intended_store_id = best_store_id
                    any_changed = True
                    changed_now = True

            # Log utilities per candidate store and mark which was selected
            for sid, util in utilities.items():
                eta = self._eta(drone.position, stores[sid].position)
                self.decision_log.append(
                    {
                        "time": current_time,
                        "iteration": iter_idx,
                        "drone_id": drone.id,
                        "store_id": sid,
                        "utility": util,
                        "selected_store_id": best_store_id,
                        "changed": changed_now,
                        "current_intended_store": current_store_id,
                        "eta": eta,
                    }
                )

        return any_changed

    def _apply_intentions_to_idle_drones(
        self,
        drones: Dict[int, Drone],
        stores: Dict[int, Store],
    ) -> None:
        """Send idle drones towards the store they finally intend to serve."""
        for drone in drones.values():
            if drone.phase != DronePhase.IDLE:
                continue

            store_id = drone.intended_store_id
            if store_id is None:
                continue

            store = stores.get(store_id)
            if store is None or not store.queue:
                # אין חבילות ממתינות – אין טעם לצאת אל החנות
                continue

            drone.current_store_target_id = store_id
            drone.target_position = Position(store.position.x, store.position.y)
            drone.phase = DronePhase.TO_STORE

    def _compute_store_utility(
        self,
        drone: Drone,
        store_id: Optional[int],
        stores: Dict[int, Store],
        drones: Dict[int, Drone],
        current_time: float,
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

        # Number of drones that currently intend to go to this store (including this drone).
        # Use reported messages (store_id, eta) from neighbors to estimate who will
        # arrive to the store. Neighbors that report the same store count towards
        # D_s; if their ETA is substantially larger than this drone's ETA they are
        # discounted (assumed to arrive later and thus less likely to affect utility).
        # This keeps the DSA local and uses neighbor messages as requested.
        self_eta = None
        # ETA for this drone to the store (discrete step count)
        self_eta = self._eta(drone.position, store.position)

        D_s = 0.0
        # include self
        D_s += 1.0

        # window (in time-steps/distance units) within which neighbors are considered competing)
        TIME_WINDOW = getattr(self.config, "dsa_eta_time_window", 2.0)

        for nid in drone.neighbor_ids:
            msg = drone.message_box.get(nid)
            if msg is None:
                continue
            try:
                n_store_id, n_eta = msg
            except Exception:
                # message format unexpected; skip
                continue
            if n_store_id != store_id:
                continue
            # if neighbor arrives much later than self, discount their contribution
            if n_eta <= self_eta + TIME_WINDOW:
                D_s += 1.0
            else:
                D_s += 0.5  # partial contribution if arriving later
        if D_s <= 0:
            D_s = 1.0

        time_to_store = self._eta(drone.position, store.position)

        if self.config.algorithm == AlgorithmType.DSA1:
            # U1 = W_s / D_s - T(drone -> store)
            return W_s / D_s - time_to_store

        # AlgorithmType.DSA2
        oldest_pkg = store.queue[0]
        time_to_client = time_to_store + self._eta(store.position, oldest_pkg.client_position)
        # U2 = W_s / D_s - T(drone -> client)
        return W_s / D_s - time_to_client

    def _select_best_store(
        self,
        drone: Drone,
        stores: Dict[int, Store],
        drones: Dict[int, Drone],
        current_time: float,
    ) -> Tuple[Optional[int], Optional[float]]:
        """Return (store_id, utility) for the best store for this drone, if any."""
        best_store_id: Optional[int] = None
        best_utility: Optional[float] = None
        candidates: list[int] = []
        EPS = 1e-9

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
            if best_utility is None or utility > best_utility + EPS:
                best_utility = utility
                candidates = [store_id]
            elif abs(utility - best_utility) <= EPS:
                candidates.append(store_id)

        if not candidates:
            return None, None

        # Break ties randomly among equally-good stores to introduce stochasticity
        chosen = self.rng.choice(candidates)
        return chosen, best_utility

    # ---------------- Greedy baselines ----------------

    def _perform_greedy_nearest_store(
        self,
        drones: Dict[int, Drone],
        stores: Dict[int, Store],
        current_time: float,
    ) -> None:
        """Each idle drone goes to the nearest store (with waiting packages)."""
        # ensure message boxes reflect current intentions
        self._broadcast_messages(drones, stores)
        for drone in drones.values():
            if drone.phase != DronePhase.IDLE:
                continue

            best_store_id: Optional[int] = None
            best_dist: Optional[float] = None

            # compute utilities for logging
            utilities: dict[int, float] = {}
            for store_id in drone.assigned_store_ids:
                store = stores.get(store_id)
                if store is None or not store.queue:
                    continue
                dist = drone.position.distance_to(store.position)
                # compute utility for logging purposes using same utility function
                try:
                    util = self._compute_store_utility(drone=drone, store_id=store_id, stores=stores, drones=drones, current_time=current_time)
                except Exception:
                    util = 0.0
                utilities[store_id] = util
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

            # log evaluated utilities and selected store
            for sid, util in utilities.items():
                self.decision_log.append(
                    {
                        "time": float(current_time),
                        "iteration": -1,
                        "drone_id": drone.id,
                        "store_id": sid,
                        "utility": util,
                        "selected_store_id": best_store_id,
                        "changed": True,
                        "current_intended_store": None,
                        "eta": self._eta(drone.position, stores[sid].position),
                    }
                )

    def _perform_greedy_nearest_total(
        self,
        drones: Dict[int, Drone],
        stores: Dict[int, Store],
        current_time: float,
    ) -> None:
        """Each idle drone chooses store minimizing (drone→store + store→nearest-client)."""
        # ensure message boxes reflect current intentions
        self._broadcast_messages(drones, stores)
        for drone in drones.values():
            if drone.phase != DronePhase.IDLE:
                continue

            best_store_id: Optional[int] = None
            best_cost: Optional[float] = None

            utilities: dict[int, float] = {}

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

                # compute utility for logging using DSA utility (if applicable)
                try:
                    util = self._compute_store_utility(drone=drone, store_id=store_id, stores=stores, drones=drones, current_time=current_time)
                except Exception:
                    util = 0.0
                utilities[store_id] = util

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

            # log evaluated utilities and selected store
            for sid, util in utilities.items():
                self.decision_log.append(
                    {
                        "time": float(current_time),
                        "iteration": -1,
                        "drone_id": drone.id,
                        "store_id": sid,
                        "utility": util,
                        "selected_store_id": best_store_id,
                        "changed": True,
                        "current_intended_store": None,
                        "eta": self._eta(drone.position, stores[sid].position),
                    }
                )

    def _broadcast_messages(self, drones: Dict[int, Drone], stores: Dict[int, Store]) -> None:
        """Compute intentions for each drone and write neighbor messages.

        Messages take the form (store_id, eta) or None. ETA is computed as
        discrete step count (respecting allow_diagonal) and represented as float.
        """
        def step_eta(a: Position, b: Position, allow_diagonal: bool) -> int:
            dx = abs(a.x - b.x)
            dy = abs(a.y - b.y)
            if allow_diagonal:
                return max(dx, dy)
            return dx + dy

        intentions: Dict[int, Optional[tuple]] = {}
        for d_id, d in drones.items():
            # If the drone is not idle (moving to store or to client), it is
            # currently executing a mission and must not change its intention or
            # advertise an intention to neighbors. Treat it as 'None' for
            # neighbor messages so others don't consider it heading to a store.
            if d.phase != DronePhase.IDLE or d.intended_store_id is None:
                intentions[d_id] = None
            else:
                store = stores.get(d.intended_store_id)
                if store is None:
                    intentions[d_id] = None
                else:
                    eta = step_eta(d.position, store.position, self.config.allow_diagonal)
                    intentions[d_id] = (d.intended_store_id, float(eta))

        for d in drones.values():
            d.message_box = {nid: intentions.get(nid) for nid in d.neighbor_ids}
