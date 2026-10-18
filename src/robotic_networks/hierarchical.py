"""Strategy 2: hierarchical divide-and-conquer assignment (Section V).

The unit square is cut into nested partitions. ``levels`` lists the number of
squares per side from the coarsest (level 1, the whole square: ``1``) to the
finest, each dividing the next; the paper's m_i is ``levels[i-1] ** 2``.
Starting at the finest level, every square matches as many of its unmatched
robots and targets as it can; whatever is left is handed to the enclosing
square one level up. The whole square has equally many robots and targets, so
everything is matched at level 1.

``pick="first"`` follows Strategy 2 literally: when a square has more robots
than targets it matches the first ones by label (and vice versa), solving a
square assignment problem on those. ``pick="optimal"`` lets the assignment
choose the best subset instead (a rectangular assignment problem).
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from .assignment import optimal_assignment
from .grid import as_levels, check_nested, row_col
from .instance import as_points, check_unit_square


@dataclass
class HierarchicalResult:
    perm: np.ndarray
    """Robot ``i`` goes to target ``perm[i]``."""
    level: np.ndarray
    """1-based hierarchy level at which robot ``i`` was matched (1 = whole square)."""
    levels: tuple
    """Squares per side at each level, coarse to fine."""
    cost: float
    """Total distance D_n (robots drive straight to their targets)."""
    cost_by_level: list = field(default_factory=list)
    """Distance of the matches made at each level, indexed like ``levels``."""
    matched_by_level: list = field(default_factory=list)
    """Number of robots matched at each level, indexed like ``levels``."""


def match_in_groups(
    robots: np.ndarray,
    targets: np.ndarray,
    r_idx: np.ndarray,
    t_idx: np.ndarray,
    r_cell: np.ndarray,
    t_cell: np.ndarray,
    pick: str = "first",
) -> list[tuple[int, int]]:
    """Match robots ``r_idx`` to targets ``t_idx`` inside each cell.

    ``r_cell[k]`` is the cell of robot ``r_idx[k]``; the same for targets. Both
    index lists must be sorted ascending (labels). Returns (robot, target) pairs.
    """
    if pick not in ("first", "optimal"):
        raise ValueError(f"pick must be 'first' or 'optimal', got {pick!r}")
    pairs: list[tuple[int, int]] = []
    if len(r_idx) == 0 or len(t_idx) == 0:
        return pairs
    ro = np.lexsort((r_idx, r_cell))
    to = np.lexsort((t_idx, t_cell))
    rc, ri = r_cell[ro], r_idx[ro]
    tc, ti = t_cell[to], t_idx[to]
    r_cells, r_start = np.unique(rc, return_index=True)
    t_cells, t_start = np.unique(tc, return_index=True)
    r_end = np.append(r_start[1:], len(rc))
    t_end = np.append(t_start[1:], len(tc))
    t_pos = {int(c): (int(s), int(e)) for c, s, e in zip(t_cells, t_start, t_end)}
    for c, s, e in zip(r_cells, r_start, r_end):
        span = t_pos.get(int(c))
        if span is None:
            continue
        rs = ri[s:e]
        ts = ti[span[0]:span[1]]
        if pick == "first":
            k = min(len(rs), len(ts))
            rs, ts = rs[:k], ts[:k]
        perm, _ = optimal_assignment(robots[rs], targets[ts])
        pairs.extend((int(rs[a]), int(ts[p])) for a, p in enumerate(perm) if p >= 0)
    return pairs


def hierarchical_assignment(
    robots: np.ndarray,
    targets: np.ndarray,
    levels: list[int],
    pick: str = "first",
) -> HierarchicalResult:
    """Run Strategy 2 with the given nested levels (squares per side, coarse to fine).

    A leading ``1`` (the whole square) is added if missing, as the paper requires
    m_1 = 1. Every level must be a positive integer dividing the next one. All
    points must lie in the unit square [0, 1]^2, which the levels partition.
    """
    robots = as_points(robots, "robots")
    targets = as_points(targets, "targets")
    n = len(robots)
    if len(targets) != n:
        raise ValueError("need as many targets as robots")
    check_unit_square(robots, targets)
    levels = as_levels(levels)
    if not levels or levels[0] != 1:
        levels = [1] + levels
    levels = check_nested(levels)
    fine = levels[-1]
    rr, rc = row_col(robots, fine)
    tr, tc = row_col(targets, fine)

    perm = np.full(n, -1, dtype=np.int64)
    level = np.zeros(n, dtype=np.int64)
    t_used = np.zeros(n, dtype=bool)
    cost_by_level = [0.0] * len(levels)
    matched_by_level = [0] * len(levels)
    for li in range(len(levels) - 1, -1, -1):
        b = levels[li]
        k = fine // b
        r_idx = np.flatnonzero(perm < 0)
        t_idx = np.flatnonzero(~t_used)
        r_cell = (rr[r_idx] // k) * b + rc[r_idx] // k
        t_cell = (tr[t_idx] // k) * b + tc[t_idx] // k
        for i, j in match_in_groups(robots, targets, r_idx, t_idx, r_cell, t_cell, pick):
            perm[i] = j
            t_used[j] = True
            level[i] = li + 1
            cost_by_level[li] += float(np.hypot(*(robots[i] - targets[j])))
            matched_by_level[li] += 1
    assert (perm >= 0).all() or n == 0
    cost = float(np.hypot(*(robots - targets[perm]).T).sum()) if n else 0.0
    return HierarchicalResult(perm, level, tuple(levels), cost, cost_by_level, matched_by_level)


def quad_levels(h: int) -> list[int]:
    """The quad-tree hierarchy m_i = 4^(i-1), i = 1..h, as squares per side."""
    return [2 ** i for i in range(h)]
