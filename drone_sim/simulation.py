from __future__ import annotations

from dataclasses import dataclass
from typing import Dict, List

import random
import csv
from pathlib import Path

from .config import SimulationConfig, AlgorithmType
from .grid import Grid, Position
from .entities import Store, Drone, Region, DronePhase, Package
from .dsa import TaskAllocator


@dataclass
class SimulationMetrics:
    """Aggregate metrics collected from a simulation run."""

    total_delivered: int
    avg_delivery_time: float  # ממוצע זמן הגעה ללקוח (delivery - arrival)
    avg_waiting_to_client: float  # זהה ל־avg_delivery_time, לשימוש מפורש בניתוח
    max_waiting_to_client: float  # הזמן המקסימלי שמשלוח חיכה עד ההגעה ללקוח
    last_delivery_time: float  # זמן הסיום (time-step) של המשלוח האחרון שנמסר
    avg_drone_utilization: float
    avg_store_queue_length: float


class Simulation:
    """Main simulation class using an event-driven (continuous-time) loop.

    Drones move at speed 1.0 distance unit per time unit. `step()` advances
    simulation time to the next event (the next drone arrival to its target)
    and runs the allocator at that exact (possibly fractional) time.
    """

    def __init__(self, config: SimulationConfig):
        self.config = config
        self.rng = random.Random(config.random_seed)
        self.grid = Grid(config.grid_size)

        # simulation time is continuous now (float)
        self.time: float = 0.0
        self.next_package_id: int = 0

        self.stores: Dict[int, Store] = {}
        self.regions: Dict[int, Region] = {}
        self.drones: Dict[int, Drone] = {}
        self.all_packages: List[Package] = []

        # Metrics accumulation
        self._cum_queue_length: float = 0.0

        # Coordination (DSA + greedy baselines)
        self.allocator = TaskAllocator(config)

        self._init_regions()
        self._init_stores()
        self._init_drones()
        self._compute_neighbors()

    # ---------------- Initialization helpers ----------------

    def _init_regions(self) -> None:
        """Create 4 quadrants as regions (0..3)."""
        for region_id in range(4):
            self.regions[region_id] = Region(id=region_id)

    def _region_bounds(self, region_id: int) -> tuple[int, int, int, int]:
        """Return (x_start, x_end, y_start, y_end) for the given region (quadrant)."""
        size = self.config.grid_size
        mid = size // 2
        rx = region_id % 2
        ry = region_id // 2

        x_start = 0 if rx == 0 else mid
        x_end = mid - 1 if rx == 0 else size - 1
        y_start = 0 if ry == 0 else mid
        y_end = mid - 1 if ry == 0 else size - 1
        return x_start, x_end, y_start, y_end

    def _init_stores(self) -> None:
        """Place stores randomly, but ensure distribution across regions."""
        num_regions = len(self.regions)
        for store_id in range(self.config.num_stores):
            region_id = store_id % num_regions
            x_start, x_end, y_start, y_end = self._region_bounds(region_id)
            x = self.rng.randint(x_start, x_end)
            y = self.rng.randint(y_start, y_end)
            pos = Position(x, y)
            store = Store(id=store_id, position=pos)
            self.stores[store_id] = store
            self.regions[region_id].store_ids.append(store_id)

    def _init_drones(self) -> None:
        """Create drones for each region, positioned at the center of the region."""
        drone_id = 0
        for region_id, region in self.regions.items():
            x_start, x_end, y_start, y_end = self._region_bounds(region_id)
            center_pos = Position(
                (x_start + x_end) // 2,
                (y_start + y_end) // 2,
            )
            # Each region gets the same number of drones
            for _ in range(self.config.drones_per_region):
                assigned_store_ids = list(region.store_ids)
                # If a region has no stores (edge case), assign all stores
                if not assigned_store_ids:
                    assigned_store_ids = list(self.stores.keys())
                drone = Drone(
                    id=drone_id,
                    start_position=center_pos,
                    position=center_pos,
                    assigned_store_ids=assigned_store_ids,
                    region_id=region_id,
                )
                self.drones[drone_id] = drone
                region.drone_ids.append(drone_id)
                drone_id += 1

    def _compute_neighbors(self) -> None:
        """Compute neighborhood graph between drones.

        Two drones are neighbors if they share at least one store they serve.
        """
        drones_list: List[Drone] = list(self.drones.values())
        for i in range(len(drones_list)):
            for j in range(i + 1, len(drones_list)):
                d1 = drones_list[i]
                d2 = drones_list[j]
                if set(d1.assigned_store_ids) & set(d2.assigned_store_ids):
                    d1.neighbor_ids.append(d2.id)
                    d2.neighbor_ids.append(d1.id)

    # ---------------- Core simulation logic ----------------

    def _generate_new_packages_at_integer_time(self, t: int) -> None:
        """Generate package arrivals for integer time t (Bernoulli per store).

        We keep arrivals tied to integer time-steps to preserve original arrival model.
        """
        for store in self.stores.values():
            if self.rng.random() < self.config.package_arrival_prob:
                client_pos = Position(
                    self.rng.randrange(self.config.grid_size),
                    self.rng.randrange(self.config.grid_size),
                )
                pkg = Package(
                    id=self.next_package_id,
                    store_id=store.id,
                    client_position=client_pos,
                    arrival_time=float(t),
                )
                self.next_package_id += 1
                store.enqueue(pkg)
                self.all_packages.append(pkg)

    def _advance_time_to(self, next_time: float) -> None:
        """Advance all drones positions linearly to `next_time`.

        Drones move at speed 1.0 along straight line to their `target_position`.
        Update `time_active_steps` by adding moving duration.
        """
        if next_time <= self.time:
            return
        dt = next_time - self.time
        # Move each drone proportionally (distance = min(speed*dt, remaining_distance))
        for drone in self.drones.values():
            if drone.phase == DronePhase.IDLE or drone.target_position is None:
                continue
            # remaining distance
            rem = drone.position.distance_to(drone.target_position)
            move_dist = min(rem, dt)  # speed=1.0
            if move_dist <= 0:
                continue
            # direction vector
            tx = drone.target_position.x - drone.position.x
            ty = drone.target_position.y - drone.position.y
            norm = (tx * tx + ty * ty) ** 0.5
            if norm == 0:
                continue
            ux = tx / norm
            uy = ty / norm
            new_x = drone.position.x + ux * move_dist
            new_y = drone.position.y + uy * move_dist
            drone.position = self.grid.clamp(Position(new_x, new_y))
            # accumulate active time proportionally to the actual movement
            drone.time_active_steps += move_dist

    def step(self) -> None:
        """Advance simulation to the next event (next drone arrival or next integer time).

        Process package arrivals that occur at integer times crossed, then advance
        to the next event, handle pickups/deliveries, and run the allocator at the
        exact event time (which may be fractional).
        """
        # Keep previous time to compute durations (dt) correctly when
        # accumulating time-weighted metrics (e.g., queue length).
        prev_time = self.time

        # If this is the very first step (time==0), run allocator now so that
        # external code that pre-populated packages (e.g. `small_example.py`) will
        # see an initial DSA assignment.
        if self.time == 0.0:
            self.allocator.perform_step(self.drones, self.stores, self.time)

        # 1) Determine next integer time to process package arrivals
        next_int = int(self.time) + 1

        # 2) Determine next drone arrival time (current_time + distance to target)
        next_arrival_time = float('inf')
        for d in self.drones.values():
            if d.target_position is None or d.phase == DronePhase.IDLE:
                continue
            rem = d.position.distance_to(d.target_position)
            arrival_t = self.time + rem
            if arrival_t < next_arrival_time:
                next_arrival_time = arrival_t

        # 3) Decide next event time
        next_time = min(next_int, next_arrival_time)

        if next_time == float('inf'):
            # Nothing to advance; just advance to next integer
            next_time = next_int

        # 4) Generate package arrivals at integer times between self.time and next_time (exclusive of self.time)
        t_start = int(self.time)
        t_end = int(next_time)
        for t in range(t_start + 1, t_end + 1):
            self._generate_new_packages_at_integer_time(t)

        # 5) Advance drones positions to next_time
        self._advance_time_to(next_time)
        self.time = next_time

        # 6) After movement, process arrivals for drones that reached their targets at this time
        for drone in list(self.drones.values()):
            if drone.target_position is None:
                continue
            if abs(drone.position.distance_to(drone.target_position)) <= 1e-6:
                # drone arrived exactly at target
                if drone.phase == DronePhase.TO_STORE:
                    store = self.stores[drone.current_store_target_id]  # type: ignore[arg-type]
                    pkg = store.dequeue()
                    if pkg is not None:
                        pkg.pickup_time = float(self.time)
                        pkg.picked_up_by_drone_id = drone.id
                        drone.current_package = pkg
                        drone.phase = DronePhase.TO_CLIENT
                        drone.target_position = pkg.client_position
                        drone.intended_store_id = None
                    else:
                        drone.phase = DronePhase.IDLE
                        drone.current_store_target_id = None
                        drone.target_position = None
                        drone.intended_store_id = None
                elif drone.phase == DronePhase.TO_CLIENT and drone.current_package is not None:
                    pkg = drone.current_package
                    pkg.delivery_time = float(self.time)
                    pkg.delivered_by_drone_id = drone.id
                    drone.delivered_packages.append(pkg)
                    drone.current_package = None
                    drone.phase = DronePhase.IDLE
                    drone.current_store_target_id = None
                    drone.target_position = None
                    drone.intended_store_id = None
                    # mark that at least one delivery completed at this event time
                    any_delivery = True

        # 7) Update queue length metric (integral approximation: assume queue length constant during interval)
        total_queue_len = sum(len(store.queue) for store in self.stores.values())
        # weight by dt = time elapsed during this step
        dt = next_time - prev_time
        if dt < 0:
            dt = 0.0
        # approximate integral of queue length over time by adding (queue_len * dt)
        self._cum_queue_length += total_queue_len * dt

        # 8) Run task allocation only at simulation start (time==0) or when at least
        # one delivery completed during this event. This matches the requested
        # behavior: run DSA at beginning and when a drone finishes a delivery.
        if prev_time == 0.0:
            self.allocator.perform_step(self.drones, self.stores, next_time)
        else:
            if 'any_delivery' in locals() and any_delivery:
                self.allocator.perform_step(self.drones, self.stores, next_time)

    def run(self) -> SimulationMetrics:
        """Run the simulation for `max_time` steps and return metrics."""
        # Run until `max_time` (continuous). Use step() which advances to next event.
        while self.time < float(self.config.max_time):
            self.step()

        # Aggregate delivered packages
        all_delivered: List[Package] = [
            pkg for d in self.drones.values() for pkg in d.delivered_packages
        ]
        total_delivered = len(all_delivered)

        if total_delivered > 0:
            delivery_times = [
                (pkg.delivery_time - pkg.arrival_time)  # type: ignore[operator]
                for pkg in all_delivered
                if pkg.delivery_time is not None
            ]
            avg_delivery_time = sum(delivery_times) / len(delivery_times)
            avg_waiting_to_client = avg_delivery_time
            max_waiting_to_client = max(delivery_times)
            last_delivery_time = max(
                pkg.delivery_time for pkg in all_delivered if pkg.delivery_time is not None
            )
        else:
            avg_delivery_time = 0.0
            avg_waiting_to_client = 0.0
            max_waiting_to_client = 0.0
            last_delivery_time = 0.0

        if self.time > 0 and self.drones:
            avg_drone_utilization = sum(
                d.time_active_steps / self.time for d in self.drones.values()
            ) / len(self.drones)
        else:
            avg_drone_utilization = 0.0

        if self.time > 0:
            avg_store_queue_length = self._cum_queue_length / self.time
        else:
            avg_store_queue_length = 0.0

        return SimulationMetrics(
            total_delivered=total_delivered,
            avg_delivery_time=avg_delivery_time,
            avg_waiting_to_client=avg_waiting_to_client,
            max_waiting_to_client=max_waiting_to_client,
            last_delivery_time=float(last_delivery_time),
            avg_drone_utilization=avg_drone_utilization,
            avg_store_queue_length=avg_store_queue_length,
        )

    # ---------------- CSV reporting ----------------

    def export_csv(self) -> None:
        """Export detailed simulation data to CSV files.

        Produces three files (with prefix from `config.output_prefix`):
        - <prefix>_drones.csv   : one row per drone, including utilization, region, etc.
        - <prefix>_stores.csv   : one row per store, including region and package stats.
        - <prefix>_packages.csv : one row per package, with arrival/pickup/delivery times
                                  and the ID of the delivering drone (if any).
        """
        base = Path(self.config.output_prefix)
        base_dir = base.parent
        base_stem = base.name
        base_dir.mkdir(parents=True, exist_ok=True)

        # Mapping store -> region
        store_region: Dict[int, int] = {}
        for region_id, region in self.regions.items():
            for sid in region.store_ids:
                store_region[sid] = region_id

        # --- Drones ---
        drones_path = base_dir / f"{base_stem}_drones.csv"
        with drones_path.open("w", newline="", encoding="utf-8") as f:
            writer = csv.writer(f)
            writer.writerow(
                [
                    "drone_id",
                    "region_id",
                    "start_x",
                    "start_y",
                    "final_x",
                    "final_y",
                    "assigned_store_ids",
                    "neighbor_ids",
                    "time_active_steps",
                    "total_time_steps",
                    "utilization",
                    "num_delivered_packages",
                    "algorithm",
                ]
            )
            for d in self.drones.values():
                utilization = d.time_active_steps / self.time if self.time > 0 else 0.0
                writer.writerow(
                    [
                        d.id,
                        d.region_id,
                        d.start_position.x,
                        d.start_position.y,
                        d.position.x,
                        d.position.y,
                        ";".join(str(sid) for sid in d.assigned_store_ids),
                        ";".join(str(nid) for nid in d.neighbor_ids),
                        d.time_active_steps,
                        self.time,
                        f"{utilization:.4f}",
                        len(d.delivered_packages),
                        self.config.algorithm.value,
                    ]
                )

        # --- Stores ---
        stores_path = base_dir / f"{base_stem}_stores.csv"
        with stores_path.open("w", newline="", encoding="utf-8") as f:
            writer = csv.writer(f)
            writer.writerow(
                [
                    "store_id",
                    "region_id",
                    "x",
                    "y",
                    "num_generated_packages",
                    "num_delivered_packages",
                    "num_undelivered_packages",
                ]
            )
            for store in self.stores.values():
                region_id = store_region.get(store.id, -1)
                pkgs_for_store = [p for p in self.all_packages if p.store_id == store.id]
                num_generated = len(pkgs_for_store)
                delivered = [p for p in pkgs_for_store if p.delivery_time is not None]
                undelivered = [p for p in pkgs_for_store if p.delivery_time is None]
                writer.writerow(
                    [
                        store.id,
                        region_id,
                        store.position.x,
                        store.position.y,
                        num_generated,
                        len(delivered),
                        len(undelivered),
                    ]
                )

        # --- Packages ---
        packages_path = base_dir / f"{base_stem}_packages.csv"
        with packages_path.open("w", newline="", encoding="utf-8") as f:
            writer = csv.writer(f)
            writer.writerow(
                [
                    "package_id",
                    "store_id",
                    "store_x",
                    "store_y",
                    "client_x",
                    "client_y",
                    "arrival_time",
                    "pickup_time",
                    "picked_up_by_drone_id",
                    "delivery_time",
                    "delivered_by_drone_id",
                    "waiting_time_until_pickup",
                    "total_delivery_time",
                    "algorithm",
                ]
            )
            # Pre-compute store positions
            store_pos = {s.id: s.position for s in self.stores.values()}

            for p in self.all_packages:
                pos = store_pos.get(p.store_id)
                store_x = pos.x if pos is not None else -1
                store_y = pos.y if pos is not None else -1

                waiting_time = None
                if p.pickup_time is not None:
                    waiting_time = p.pickup_time - p.arrival_time

                total_time = None
                if p.delivery_time is not None:
                    total_time = p.delivery_time - p.arrival_time

                writer.writerow(
                    [
                        p.id,
                        p.store_id,
                        store_x,
                        store_y,
                        p.client_position.x,
                        p.client_position.y,
                        p.arrival_time,
                        p.pickup_time if p.pickup_time is not None else "",
                        p.picked_up_by_drone_id if p.picked_up_by_drone_id is not None else "",
                        p.delivery_time if p.delivery_time is not None else "",
                        p.delivered_by_drone_id if p.delivered_by_drone_id is not None else "",
                        waiting_time if waiting_time is not None else "",
                        total_time if total_time is not None else "",
                        self.config.algorithm.value,
                    ]
                )

        # --- Decisions log (all algorithms) ---
        decisions_path = base_dir / f"{base_stem}_decisions.csv"
        with decisions_path.open("w", newline="", encoding="utf-8") as f:
            writer = csv.writer(f)
            writer.writerow([
                "time",
                "iteration",
                "drone_id",
                "store_id",
                "utility",
                "selected_store_id",
                "changed",
                "current_intended_store",
                "eta",
            ])
            for rec in self.allocator.decision_log:
                writer.writerow([
                    rec.get("time"),
                    rec.get("iteration"),
                    rec.get("drone_id"),
                    rec.get("store_id"),
                    f"{rec.get('utility'):.6f}" if rec.get('utility') is not None else "",
                    rec.get("selected_store_id") if rec.get("selected_store_id") is not None else "",
                    rec.get("changed"),
                    rec.get("current_intended_store"),
                    f"{rec.get('eta'):.6f}" if rec.get('eta') is not None else "",
                ])

        # --- Summary (per-run) ---
        # Recompute aggregated metrics from current state (similar to run())
        all_delivered = [pkg for d in self.drones.values() for pkg in d.delivered_packages]
        total_delivered = len(all_delivered)
        if total_delivered > 0:
            delivery_times = [
                (pkg.delivery_time - pkg.arrival_time)
                for pkg in all_delivered
                if pkg.delivery_time is not None
            ]
            avg_delivery_time = sum(delivery_times) / len(delivery_times)
            avg_waiting_to_client = avg_delivery_time
            max_waiting_to_client = max(delivery_times)
            last_delivery_time = max(pkg.delivery_time for pkg in all_delivered if pkg.delivery_time is not None)
        else:
            avg_delivery_time = 0.0
            avg_waiting_to_client = 0.0
            max_waiting_to_client = 0.0
            last_delivery_time = 0.0

        if self.time > 0 and self.drones:
            avg_drone_utilization = sum(d.time_active_steps / self.time for d in self.drones.values()) / len(self.drones)
        else:
            avg_drone_utilization = 0.0

        if self.time > 0:
            avg_store_queue_length = self._cum_queue_length / self.time
        else:
            avg_store_queue_length = 0.0

        summary_path = base_dir / f"{base_stem}_summary.csv"
        with summary_path.open("w", newline="", encoding="utf-8") as f:
            writer = csv.writer(f)
            writer.writerow([
                "allocator_seed",
                "algorithm",
                "grid_size",
                "num_stores",
                "drones_per_region",
                "max_time",
                "package_arrival_prob",
                "total_delivered",
                "avg_delivery_time",
                "avg_waiting_to_client",
                "max_waiting_to_client",
                "last_delivery_time",
                "avg_drone_utilization",
                "avg_store_queue_length",
                "num_packages_generated",
            ])
            writer.writerow([
                getattr(self.config, "allocator_seed", ""),
                self.config.algorithm.value,
                self.config.grid_size,
                self.config.num_stores,
                self.config.drones_per_region,
                self.config.max_time,
                self.config.package_arrival_prob,
                total_delivered,
                f"{avg_delivery_time:.6f}",
                f"{avg_waiting_to_client:.6f}",
                f"{max_waiting_to_client:.6f}",
                f"{last_delivery_time:.6f}",
                f"{avg_drone_utilization:.6f}",
                f"{avg_store_queue_length:.6f}",
                len(self.all_packages),
            ])

