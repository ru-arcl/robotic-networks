"""Square partitions of the unit square.

A partition into ``b x b`` equal squares is indexed by ``(row, col)``, both
0-based, with row 0 at the TOP (as in the paper's Fig. 7, where q_{1,1} is the
top-left square) and col 0 at the left. Cell ``(row, col)`` has the flat index
``row * b + col``.

Nested partitions are always derived from the finest one by integer division,
so a point's cell at a coarse level is guaranteed to contain its fine cell
(computing ``floor(x * b)`` separately per level can disagree in floating point).
"""

from __future__ import annotations

import math

import numpy as np

from .instance import as_points


def cells_per_side_comm(r_comm: float) -> int:
    """b = ceil(sqrt(2) / r_comm): the partition used by Strategies 3-5.

    Every square then has diagonal sqrt(2)/b <= r_comm, so all robots inside one
    square can talk to each other.
    """
    if not r_comm > 0:  # also rejects NaN
        raise ValueError(f"r_comm must be positive, got {r_comm}")
    return max(1, math.ceil(math.sqrt(2.0) / r_comm))


def row_col(points: np.ndarray, b: int) -> tuple[np.ndarray, np.ndarray]:
    """Row (from the top) and column of each point in the b x b partition."""
    pts = as_points(points)
    col = np.minimum(np.floor(pts[:, 0] * b).astype(np.int64), b - 1)
    row = np.minimum(np.floor((1.0 - pts[:, 1]) * b).astype(np.int64), b - 1)
    return np.maximum(row, 0), np.maximum(col, 0)


def coarsen(row: np.ndarray, col: np.ndarray, b_fine: int, b_coarse: int) -> tuple[np.ndarray, np.ndarray]:
    """Cells of a coarser partition that contain the given fine cells."""
    if b_fine % b_coarse:
        raise ValueError(f"{b_coarse} does not divide {b_fine}")
    k = b_fine // b_coarse
    return row // k, col // k


def cell_bounds(row: int, col: int, b: int) -> tuple[float, float, float, float]:
    """(x_min, x_max, y_min, y_max) of cell (row, col)."""
    s = 1.0 / b
    return col * s, (col + 1) * s, 1.0 - (row + 1) * s, 1.0 - row * s


def as_levels(levels) -> list[int]:
    """``levels`` as a list of ints; each must be a positive integer (``9`` or ``9.0``, not ``4.5``)."""
    out = []
    for b in levels:
        try:
            ok = int(b) == b and int(b) >= 1
        except (TypeError, ValueError, OverflowError):
            ok = False
        if not ok:
            raise ValueError(f"levels must be positive integers, got {list(levels)}")
        out.append(int(b))
    return out


def check_nested(levels: list[int]) -> list[int]:
    """Levels are cells per side from coarse to fine: positive integers, each dividing the next.

    Returns them as ints.
    """
    levels = as_levels(levels)
    if not levels:
        raise ValueError("need at least one level")
    for a, c in zip(levels, levels[1:]):
        if c % a:
            raise ValueError(f"levels must be nested (each divides the next), got {levels}")
    return levels
