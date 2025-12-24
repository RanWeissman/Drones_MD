from __future__ import annotations

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class Position:
    """Discrete or continuous position on an N x N grid."""

    x: float
    y: float

    def distance_to(self, other: "Position") -> float:
        """Euclidean distance to another position."""
        dx = self.x - other.x
        dy = self.y - other.y
        return math.hypot(dx, dy)

    def step_towards(self, target: "Position", allow_diagonal: bool = False) -> "Position":
        """Move one discrete step towards the target position.

        If allow_diagonal is False, move only horizontally or vertically.
        If allow_diagonal is True, allow moving in both axes at once.

        This function is kept for compatibility but works with float coordinates
        by moving at most 1 unit in each axis.
        """
        if self == target:
            return self

        dx = target.x - self.x
        dy = target.y - self.y

        step_x = 0.0
        step_y = 0.0

        if allow_diagonal:
            if dx > 0:
                step_x = 1.0
            elif dx < 0:
                step_x = -1.0
            if dy > 0:
                step_y = 1.0
            elif dy < 0:
                step_y = -1.0
        else:
            # 4-neighborhood: prefer axis with largest remaining distance
            if abs(dx) >= abs(dy):
                if dx > 0:
                    step_x = 1.0
                elif dx < 0:
                    step_x = -1.0
            else:
                if dy > 0:
                    step_y = 1.0
                elif dy < 0:
                    step_y = -1.0

        return Position(self.x + step_x, self.y + step_y)


class Grid:
    """N x N discrete grid for the simulation."""

    def __init__(self, size: int):
        self.size = size

    def clamp(self, pos: Position) -> Position:
        """Clamp a position to be inside the grid bounds."""
        x = max(0.0, min(self.size - 1.0, pos.x))
        y = max(0.0, min(self.size - 1.0, pos.y))
        return Position(x, y)
