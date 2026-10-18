"""Problem instances: n robots and n targets in the unit square Q = [0, 1]^2."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from .rng import Mulberry32


def as_points(points, what: str = "points") -> np.ndarray:
    """``points`` as a float array of shape ``(n, 2)``, one ``[x, y]`` row per point.

    An empty input gives shape ``(0, 2)``. Any other shape raises ``ValueError``
    instead of being reshaped (a ``(2, n)`` array of xs and ys is not n points).
    """
    a = np.asarray(points, dtype=float)
    if a.ndim == 1 and a.size == 0:
        return a.reshape(0, 2)
    if a.ndim != 2 or a.shape[1] != 2:
        raise ValueError(f"{what} must be an (n, 2) array of [x, y] points, got shape {a.shape}")
    return a


def check_unit_square(*arrays: np.ndarray) -> None:
    """Raise ``ValueError`` unless every point lies in the closed unit square (NaN fails too)."""
    if not all(np.all((a >= 0) & (a <= 1)) for a in arrays):
        raise ValueError("all points must lie in the unit square [0, 1]^2")


@dataclass(frozen=True, eq=False)
class Instance:
    """Initial robot locations X^0 and target locations Y^0, each an (n, 2) array.

    Robot ``i`` starts at ``robots[i]``; its label is ``i``. Coordinates are
    ``(x, y)`` with ``y`` pointing up. Both arrays are read-only copies of the inputs.
    Two instances are equal when their robots and targets are.
    """

    robots: np.ndarray
    targets: np.ndarray

    def __post_init__(self) -> None:
        # private copies, so later changes to the caller's arrays cannot reach the instance
        r = np.array(as_points(self.robots, "robots"), dtype=float, order="C")
        t = np.array(as_points(self.targets, "targets"), dtype=float, order="C")
        if len(r) != len(t):
            raise ValueError(f"need as many targets as robots, got {len(r)} and {len(t)}")
        check_unit_square(r, t)
        r.setflags(write=False)
        t.setflags(write=False)
        object.__setattr__(self, "robots", r)
        object.__setattr__(self, "targets", t)

    @property
    def n(self) -> int:
        return len(self.robots)

    def __eq__(self, other):
        if not isinstance(other, Instance):
            return NotImplemented
        return np.array_equal(self.robots, other.robots) and np.array_equal(self.targets, other.targets)

    def __hash__(self) -> int:
        # + 0.0 turns -0.0 into 0.0, which compares equal to it
        return hash(((self.robots + 0.0).tobytes(), (self.targets + 0.0).tobytes()))


def random_instance(n: int, seed: int = 0, *, generator: str = "portable") -> Instance:
    """n robots and n targets, i.i.d. uniform on the unit square.

    ``generator="portable"`` (default) uses :class:`Mulberry32` and draws
    x0, y0, x1, y1, ... for the robots, then the same for the targets, exactly
    like the browser demo. ``generator="numpy"`` uses ``numpy.random.default_rng(seed)``
    and is much faster for large batches.
    """
    n = int(n)
    if n < 0:
        raise ValueError("n must be non-negative")
    if generator == "portable":
        g = Mulberry32(seed)
        pts = np.array([g.random() for _ in range(4 * n)], dtype=float).reshape(2, n, 2)
        return Instance(pts[0], pts[1])
    if generator == "numpy":
        g = np.random.default_rng(seed)
        return Instance(g.random((n, 2)), g.random((n, 2)))
    raise ValueError(f"unknown generator {generator!r}")
