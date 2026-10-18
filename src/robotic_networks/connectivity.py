"""Communication graph G(0) (Communication Model 1) and target observability."""

from __future__ import annotations

import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from scipy.spatial import cKDTree

from .instance import as_points


def _check_radius(r: float, name: str) -> None:
    if not r >= 0:  # also rejects NaN
        raise ValueError(f"{name} must be non-negative, got {r}")


def components(points: np.ndarray, r_comm: float) -> np.ndarray:
    """Component label of each robot in the disc graph with radius r_comm.

    Labels are 0, 1, ... in order of each component's smallest robot index. A
    negative or NaN radius raises ``ValueError`` (here and in the functions below).
    """
    _check_radius(r_comm, "r_comm")
    pts = as_points(points)
    n = len(pts)
    if n == 0:
        return np.zeros(0, dtype=np.int64)
    pairs = cKDTree(pts).query_pairs(r_comm, output_type="ndarray")
    g = coo_matrix((np.ones(len(pairs)), (pairs[:, 0], pairs[:, 1])), shape=(n, n))
    _, raw = connected_components(g, directed=False)
    # relabel by first occurrence so the labels do not depend on SciPy internals
    _, first = np.unique(raw, return_index=True)
    order = np.argsort(np.argsort(first))
    return order[raw]


def is_connected(points: np.ndarray, r_comm: float) -> bool:
    """Is G(0) connected? (condition (i) of Theorem 4)."""
    _check_radius(r_comm, "r_comm")
    pts = as_points(points)
    return len(pts) <= 1 or int(components(pts, r_comm).max()) == 0


def all_targets_observed(robots: np.ndarray, targets: np.ndarray, r_sense: float) -> bool:
    """Is every target within r_sense of some robot? (condition (ii) of Theorem 4)."""
    _check_radius(r_sense, "r_sense")
    t = as_points(targets, "targets")
    r = as_points(robots, "robots")
    if len(t) == 0:
        return True
    if len(r) == 0:
        return False
    d, _ = cKDTree(r).query(t)
    return bool(np.all(d <= r_sense))


def optimality_achievable(robots: np.ndarray, targets: np.ndarray, r_comm: float, r_sense: float) -> bool:
    """Theorem 4: D*_n is achievable (w.p. 1) iff G(0) is connected and every target is seen."""
    _check_radius(r_sense, "r_sense")
    return is_connected(robots, r_comm) and all_targets_observed(robots, targets, r_sense)
