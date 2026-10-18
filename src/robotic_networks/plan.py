"""Plans: what every robot does over time, and the paper's two costs.

A plan stores, for each robot, a piecewise-linear path in space-time
(waypoints ``(t, x, y)`` with non-decreasing ``t``; between waypoints the robot
moves at unit speed or waits). After its last waypoint a robot stays put.

* ``D`` is the total distance travelled, eq. (5) of the paper.
* ``T`` is the total completion time: the sum over robots of the time each
  reaches its target (Section III).
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from .instance import Instance


@dataclass(eq=False)  # compared by identity: a plan holds arrays and per-robot paths
class Plan:
    strategy: str
    instance: Instance
    perm: np.ndarray
    """Robot ``i`` ends on target ``perm[i]``."""
    paths: list
    """Per robot: list of ``(t, x, y)`` waypoints."""
    start: np.ndarray
    """Time robot ``i`` leaves for its target (it knows the target by then)."""
    relay_distance: np.ndarray
    """Distance robot ``i`` travels before its final leg (zero for most robots): its relay
    legs out and back, plus the whole route of the Section VI-C sweeper. So
    ``D = assignment_cost + relay_distance.sum()``."""
    meta: dict = field(default_factory=dict)

    @property
    def n(self) -> int:
        return self.instance.n

    @property
    def leg(self) -> np.ndarray:
        """Straight-line distance from each robot's start to its target."""
        d = self.instance.robots - self.instance.targets[self.perm]
        return np.hypot(d[:, 0], d[:, 1])

    @property
    def arrival(self) -> np.ndarray:
        return self.start + self.leg

    @property
    def distance(self) -> np.ndarray:
        """Distance travelled by each robot."""
        return np.array([_length(p) for p in self.paths])

    @property
    def D(self) -> float:
        return float(self.distance.sum())

    @property
    def T(self) -> float:
        return float(self.arrival.sum())

    @property
    def assignment_cost(self) -> float:
        """Distance of the final legs alone (robots driving straight from X^0)."""
        return float(self.leg.sum())

    @property
    def duration(self) -> float:
        """Time at which the last robot reaches its target."""
        return float(self.arrival.max()) if self.n else 0.0

    def positions(self, t: float) -> np.ndarray:
        """All robot positions at time ``t``."""
        out = np.empty((self.n, 2))
        for i, p in enumerate(self.paths):
            out[i] = position_on(p, t)
        return out


def _length(path: list) -> float:
    return float(sum(np.hypot(b[1] - a[1], b[2] - a[2]) for a, b in zip(path, path[1:])))


def position_on(path: list, t: float) -> tuple:
    if t <= path[0][0]:
        return path[0][1], path[0][2]
    for a, b in zip(path, path[1:]):
        if t <= b[0]:
            if b[0] <= a[0]:
                return b[1], b[2]
            u = (t - a[0]) / (b[0] - a[0])
            return a[1] + u * (b[1] - a[1]), a[2] + u * (b[2] - a[2])
    return path[-1][1], path[-1][2]


class PathBuilder:
    """Accumulates one robot's waypoints, merging repeated points."""

    def __init__(self, t: float, x: float, y: float) -> None:
        self.pts = [(float(t), float(x), float(y))]

    @property
    def here(self) -> tuple:
        return self.pts[-1][1], self.pts[-1][2]

    @property
    def now(self) -> float:
        return self.pts[-1][0]

    def wait_until(self, t: float) -> None:
        if t > self.now:
            x, y = self.here
            self.pts.append((float(t), x, y))

    def move_to(self, x: float, y: float) -> None:
        hx, hy = self.here
        d = float(np.hypot(x - hx, y - hy))
        if d > 0:
            self.pts.append((self.now + d, float(x), float(y)))
