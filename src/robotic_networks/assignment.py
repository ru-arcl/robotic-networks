"""Euclidean assignment (minimum total distance perfect matching).

For points in general position the optimal assignment is unique, so any exact
solver returns the same permutation; we use SciPy's ``linear_sum_assignment``
(a shortest augmenting path method, O(n^3)) and keep a brute-force solver as an
independent check for tiny inputs.
"""

from __future__ import annotations

import itertools

import numpy as np
from scipy.optimize import linear_sum_assignment

from .instance import as_points


def distance_matrix(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    a = as_points(a)
    b = as_points(b)
    return np.hypot(a[:, None, 0] - b[None, :, 0], a[:, None, 1] - b[None, :, 1])


def optimal_assignment(robots: np.ndarray, targets: np.ndarray) -> tuple[np.ndarray, float]:
    """Optimal matching between robots and targets.

    Returns ``(perm, cost)``. With as many robots as targets, robot ``i`` goes to
    target ``perm[i]``. With unequal counts, the smaller side is matched
    completely: ``perm`` has one entry per robot, -1 for an unmatched robot.
    """
    robots, targets = as_points(robots, "robots"), as_points(targets, "targets")
    na, ng = len(robots), len(targets)
    perm = np.full(na, -1, dtype=np.int64)
    if na == 0 or ng == 0:
        return perm, 0.0
    d = distance_matrix(robots, targets)
    rows, cols = linear_sum_assignment(d)
    perm[rows] = cols
    return perm, float(d[rows, cols].sum())


def optimal_cost(robots: np.ndarray, targets: np.ndarray) -> float:
    """D*_n: the minimum total distance (eq. (6) of the paper)."""
    return optimal_assignment(robots, targets)[1]


def brute_force_assignment(robots: np.ndarray, targets: np.ndarray) -> tuple[np.ndarray, float]:
    """Exhaustive search over permutations; only for n <= 8 (tests)."""
    n = len(robots)
    if n != len(targets) or n > 8:
        raise ValueError("brute force needs equal counts and n <= 8")
    d = distance_matrix(robots, targets)
    best, best_cost = None, float("inf")
    for p in itertools.permutations(range(n)):
        c = float(sum(d[i, p[i]] for i in range(n)))
        if c < best_cost:
            best, best_cost = p, c
    return np.array(best if best is not None else [], dtype=np.int64), (best_cost if n else 0.0)
