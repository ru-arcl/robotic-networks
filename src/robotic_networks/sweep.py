"""Section VI-C: learning every target when r_sense < sqrt(2).

One robot sweeps the unit square along a boustrophedon path whose strips are
at most ``2 r_sense`` tall, so every target comes within ``r_sense`` of it. It
retraces that path, then broadcasts the target list along a second
boustrophedon path with strips at most ``2 r_comm`` tall, so every robot comes
within ``r_comm`` of it, and finally drives back to where it started. The paper
counts about ``2 ceil(1/(2 r_sense)) + ceil(1/(2 r_comm))`` for this; our paths
also include the turns between strips and the trips to and from the sweeper's
start. All strategies then start at the moment the sweeper is back, so they can
assume ``r_sense >= sqrt(2)``.

The paper uses a robot of the top-left square (or the first non-empty square
along the path, found by implicit timing); we use the robot nearest to the
path's start, which plays the same role.
"""

from __future__ import annotations

import math

import numpy as np

from .instance import as_points

MAX_STRIPS = 100_000
"""Most strips a boustrophedon may have; smaller radii are rejected (the route would not fit in memory)."""


def strip_count(r: float, name: str = "radius") -> int:
    """``ceil(1/(2r))``, the number of strips of a boustrophedon covering Q within ``r``."""
    if not r > 0:  # also rejects NaN
        raise ValueError(f"{name} must be positive, got {r}")
    k = max(1, math.ceil(1.0 / (2.0 * r)))
    if k > MAX_STRIPS:
        raise ValueError(f"{name} = {r:g} needs {k} sweep strips; we allow at most {MAX_STRIPS} "
                         f"({name} >= {1 / (2 * MAX_STRIPS):g})")
    return k


def boustrophedon(r: float, name: str = "radius") -> list:
    """Zig-zag through ``ceil(1/(2r))`` horizontal strips, from the top-left corner.

    Every point of the unit square is within ``r`` of the returned polyline.
    ``name`` names ``r`` in error messages.
    """
    k = strip_count(r, name)
    pts = []
    for i in range(k):
        y = 1.0 - (i + 0.5) / k
        xs = (0.0, 1.0) if i % 2 == 0 else (1.0, 0.0)
        pts.append((xs[0], y))
        pts.append((xs[1], y))
    return pts


def polyline_length(pts: list) -> float:
    return float(sum(math.dist(a, b) for a, b in zip(pts, pts[1:])))


def sweep_route(robots: np.ndarray, r_sense: float, r_comm: float) -> tuple:
    """``(sweeper, waypoints)``: the sweeper's route, starting and ending at its own position."""
    robots = as_points(robots, "robots")
    if len(robots) == 0:
        return -1, []
    sense = boustrophedon(r_sense, "r_sense")
    comm = boustrophedon(r_comm, "r_comm")
    start = np.array(sense[0])
    sweeper = int(np.argmin(np.hypot(*(robots - start).T)))
    home = (float(robots[sweeper][0]), float(robots[sweeper][1]))
    route = [home] + sense + sense[::-1] + comm + [home]
    return sweeper, route
