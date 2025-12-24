from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum
from typing import Dict, List, Optional

from .grid import Position


@dataclass
class Package:
    """Represents a single delivery package."""

    id: int
    store_id: int
    client_position: Position
    arrival_time: int
    pickup_time: Optional[int] = None
    delivery_time: Optional[int] = None
    delivered_by_drone_id: Optional[int] = None
    picked_up_by_drone_id: Optional[int] = None


@dataclass
class Store:
    """Store with a fixed position and a queue of packages."""

    id: int
    position: Position
    queue: List[Package] = field(default_factory=list)

    def enqueue(self, package: Package) -> None:
        self.queue.append(package)

    def dequeue(self) -> Optional[Package]:
        if not self.queue:
            return None
        return self.queue.pop(0)

    def total_waiting_time(self, current_time: int) -> float:
        """Sum of waiting times of all packages currently in the queue."""
        return sum(current_time - p.arrival_time for p in self.queue)


class DronePhase(str, Enum):
    IDLE = "idle"
    TO_STORE = "to_store"
    TO_CLIENT = "to_client"


@dataclass
class Drone:
    """Delivery drone (agent) participating in task allocation."""

    id: int
    start_position: Position
    position: Position
    assigned_store_ids: List[int]
    region_id: int

    neighbor_ids: List[int] = field(default_factory=list)

    phase: DronePhase = DronePhase.IDLE
    current_store_target_id: Optional[int] = None
    current_package: Optional[Package] = None
    target_position: Optional[Position] = None

    delivered_packages: List[Package] = field(default_factory=list)
    # neighbor_id -> Optional[(int store_id, float eta_to_store)]
    message_box: Dict[int, Optional[tuple]] = field(default_factory=dict)
    intended_store_id: Optional[int] = None

    time_active_steps: float = 0.0  # Allow fractional active time when simulation runs continuously


@dataclass
class Region:
    """Logical region (e.g. quadrant) of the grid."""

    id: int
    store_ids: List[int] = field(default_factory=list)
    drone_ids: List[int] = field(default_factory=list)
