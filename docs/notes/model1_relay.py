"""Independent check: Strategy 3's relay under Communication Model 1, stepped in time.

This file belongs to the notes in ``docs/notes``. The package does not use it.
The package's relay (``src/robotic_networks/relay.py``) is event-driven, uses the
corrected timeouts only and is specified in ``docs/DESIGN.md``. This simulator
was written separately to test the box on p. 336 of our TAC paper as printed.

Model. Time advances in steps of ``s / dt_frac`` (``s`` is the side of a
square). At every step the robots in one connected component of the disc graph
G(t) share everything they know (Communication Model 1, p. 329). What a robot
knows is the set of initial positions it has heard of.

Strategy 3 (p. 336, Fig. 7). ``b = ceil(sqrt(2) / r_comm)`` squares per side.
Rows are counted from the top and columns from the left, both from 1, and
``c = ceil(b / 2)``. The representative of a square is its highest-labelled
robot (box line 1); labels are row indices of ``X``. Representatives above row
``c`` move down, those below move up, and those in row ``c`` move toward column
``c``. Each waits up to ``waitTime`` for a robot from the previous square, then
moves, and stops once it can talk to a robot further along (box line 7).

``wait`` chooses ``waitTime`` (box lines 4 and 6):

* ``"printed"``: ``|c - i| / b`` off the middle row, ``1/2 + |c - j| / b`` on it.
* ``"corrected"``: ``(i - 1) / b`` above the middle row and ``(b - i) / b`` below;
  ``1/2 + (j - 1) / b`` left of the center and ``1/2 + (b - j) / b`` right of it.

``handover`` chooses when a moving robot stops:

* ``"literal"``: at the first robot of any square further along, ``q_{i+k,j}``
  with any ``k >= 1`` (the prose on p. 336). Empty squares get no special
  treatment.
* ``"fixed"``: only at robots between its own square and the middle row (or,
  in row ``c``, the center). A vertical mover that enters an empty middle-row
  square stops there and represents it. A mover that enters an empty center
  square becomes the center.

Either way, a stop wakes the waiting representative of the nearest square
ahead that the mover can reach, if it is in the mover's component.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from scipy.spatial import cKDTree

IDLE, WAIT, MOVE, STOP = 0, 1, 2, 3


def grid(r_comm: float) -> tuple:
    """(b, c): squares per side and the middle row/column (1-based)."""
    b = math.ceil(math.sqrt(2.0) / r_comm)
    return b, math.ceil(b / 2)


def cell_of(P: np.ndarray, b: int) -> tuple:
    """1-based (row from the top, column from the left) of each point."""
    P = np.asarray(P, dtype=float).reshape(-1, 2)
    col = np.minimum((P[:, 0] * b).astype(int), b - 1) + 1
    row = np.minimum(((1.0 - P[:, 1]) * b).astype(int), b - 1) + 1
    return row, col


def wait_time(i: int, j: int, b: int, wait: str) -> float:
    """waitTime of square (i, j), 1-based, as printed or corrected."""
    c = math.ceil(b / 2)
    if i != c:
        if wait == "printed":
            return abs(c - i) / b
        return (i - 1) / b if i < c else (b - i) / b
    if wait == "printed":
        return 0.5 + abs(c - j) / b
    return 0.5 + ((j - 1) / b if j < c else (b - j) / b)


def sigma_deadline(b: int) -> float:
    """With corrected timeouts the center has heard from everyone by 1/2 + max(c - 1, b - c) / b."""
    c = math.ceil(b / 2)
    return 0.5 + max(c - 1, b - c) / b


@dataclass
class Result:
    b: int
    c: int
    n: int
    complete: bool
    """The center robot knows every initial position."""
    t_all: float
    """When it first did (nan if never)."""
    forward: float
    """Total distance moved by the relay robots before sigma is computed."""
    center_empty: bool
    """q_{c,c} held no robot at t = 0."""
    center: int
    """The robot that computes sigma (-1 if none)."""
    missing: list = field(default_factory=list)
    """Labels whose position the center never learned."""
    stops: dict = field(default_factory=dict)
    """Final position of every robot that moved."""


def _components(P: np.ndarray, r: float) -> tuple:
    n = len(P)
    pairs = cKDTree(P).query_pairs(r, output_type="ndarray")
    A = coo_matrix((np.ones(len(pairs)), (pairs[:, 0], pairs[:, 1])), shape=(n, n)).tocsr()
    A = A + A.T
    return A, connected_components(A, directed=False)[1]


def _share(K: np.ndarray, lab: np.ndarray) -> None:
    order = np.argsort(lab, kind="stable")
    starts = np.r_[0, np.flatnonzero(np.diff(lab[order])) + 1]
    K[:] = np.logical_or.reduceat(K[order], starts, axis=0)[lab]


def simulate(X, r_comm: float, wait: str = "corrected", handover: str = "fixed",
             dt_frac: int = 40, t_end: float = 3.0) -> Result:
    """Run the information-gathering half of Strategy 3 on robots ``X`` (an (n, 2) array)."""
    if wait not in ("printed", "corrected") or handover not in ("literal", "fixed"):
        raise ValueError("wait is 'printed' or 'corrected'; handover is 'literal' or 'fixed'")
    X = np.asarray(X, dtype=float).reshape(-1, 2)
    n = len(X)
    b, c = grid(r_comm)
    dt = 1.0 / b / dt_frac
    row, col = cell_of(X, b)
    P = X.copy()
    K = np.eye(n, dtype=bool)
    reps = {}
    for k in range(n):  # labels ascend, so the last robot seen in a square has the highest label
        reps[(int(row[k]), int(col[k]))] = k
    state = np.full(n, IDLE)
    deadline = np.full(n, np.inf)
    vdir = np.zeros((n, 2))
    phase = np.zeros(n, dtype=int)  # 1 vertical, 2 horizontal
    ri, rj = row.copy(), col.copy()  # the square a robot represents
    center = reps.get((c, c), -1)
    center_empty = center < 0
    mid_filled = {j for (i, j) in reps if i == c}

    def make_carrier(a, i, j, ph, t=0.0):
        state[a], phase[a], ri[a], rj[a] = WAIT, ph, i, j
        deadline[a] = max(wait_time(i, j, b, wait), t)
        if ph == 1:
            vdir[a] = (0.0, -1.0) if i < c else (0.0, 1.0)
        else:
            vdir[a] = (1.0, 0.0) if j < c else (-1.0, 0.0)

    for (i, j), a in reps.items():
        if i != c:
            make_carrier(a, i, j, 1)
        elif j != c:
            make_carrier(a, i, j, 2)

    def ahead(a, q):
        """Is robot q in a square further along a's direction (and, for 'fixed', not past the middle)?"""
        if phase[a] == 1:
            if rj[q] != rj[a] and col[q] != rj[a]:
                return False
            d, lim = ri[q] - ri[a], ri[q]
            down = vdir[a][1] < 0
        else:
            if ri[q] != c:
                return False
            d, lim = rj[q] - rj[a], rj[q]
            down = vdir[a][0] > 0
        if down:
            return d >= 1 and (handover == "literal" or lim <= c)
        return d <= -1 and (handover == "literal" or lim >= c)

    travel = np.zeros(n)
    t, t_all = 0.0, math.nan
    A, lab = _components(P, r_comm)
    _share(K, lab)
    while t <= t_end:
        if not (state == MOVE).any():
            waiting = state == WAIT
            if not waiting.any():
                break
            t = max(t, float(deadline[waiting].min()))  # nothing moves until the next timeout
        for a in np.flatnonzero(state == MOVE):
            hits = [int(q) for q in A.indices[A.indptr[a]:A.indptr[a + 1]] if ahead(a, q)]
            if not hits and handover == "fixed":
                i_now, j_now = (int(v[0]) for v in cell_of(P[a], b))
                if phase[a] == 1 and i_now == c and j_now == rj[a] and j_now not in mid_filled:
                    state[a] = STOP  # stand in for the empty middle-row square
                    mid_filled.add(j_now)
                    if j_now != c:
                        make_carrier(a, c, j_now, 2, t)
                    else:
                        ri[a], rj[a] = c, c
                        center = a if center < 0 else center
                    continue
                if phase[a] == 2 and i_now == c and j_now == c and center < 0:
                    state[a], ri[a], rj[a], center = STOP, c, c, a  # stand in for the empty center
                    continue
            if hits:
                state[a] = STOP
                gap = (lambda q: abs(ri[q] - ri[a])) if phase[a] == 1 else (lambda q: abs(rj[q] - rj[a]))
                q0 = min(hits, key=gap)
                for w in np.flatnonzero((lab == lab[a]) & (state == WAIT)):
                    if ((ri[w], rj[w]) == (ri[q0], rj[q0]) and phase[w] == phase[a]
                            and (vdir[w] == vdir[a]).all()):
                        state[w] = MOVE
        state[(state == WAIT) & (deadline <= t + 1e-12)] = MOVE
        if center >= 0 and math.isnan(t_all) and K[center].all():
            t_all = t
        mv = np.flatnonzero(state == MOVE)
        if len(mv) == 0:
            continue
        new = P[mv] + vdir[mv] * dt
        out = ((new < 0.0) | (new > 1.0)).any(axis=1)
        P[mv] = np.clip(new, 0.0, 1.0)
        travel[mv] += dt
        state[mv[out]] = STOP  # a mover that reaches the boundary of Q gives up
        t += dt
        A, lab = _components(P, r_comm)
        _share(K, lab)
    if center >= 0 and math.isnan(t_all) and K[center].all():
        t_all = t
    missing = [] if center < 0 else [int(k) for k in np.flatnonzero(~K[center])]
    complete = center >= 0 and not missing
    stops = {int(k): (float(P[k, 0]), float(P[k, 1])) for k in np.flatnonzero(travel > 0)}
    return Result(b, c, n, complete, t_all, float(travel.sum()), center_empty, int(center), missing, stops)


# ---------------------------------------------------------------- examples

#: One column, r_comm = 0.16 (b = 9, c = 5): A sits alone in row 1, the representative R1 of
#: row 2 shares its square with Z, row 3 is empty, R3 is in row 4, and the middle row is
#: connected to the center. Labels are list positions (R1 > Z, so R1 represents row 2).
COUNTEREXAMPLE = {
    "Z": (0.110, 0.875), "R1": (0.001, 0.780), "A": (0.001, 0.999), "R3": (0.001, 0.570),
    "M": (0.060, 0.500), "m2": (0.170, 0.500), "m3": (0.280, 0.500), "m4": (0.390, 0.500),
    "C": (0.500, 0.500),
}

#: r_comm = 0.16 (b = 9, c = 5). Column 3 has T in row 4 and B in row 6 and an empty
#: middle-row square between them; m4 and the center C sit in row 5.
EMPTY_MIDDLE = {"T": (0.225, 0.557), "B": (0.225, 0.443), "m4": (0.440, 0.500), "C": (0.500, 0.500)}


def run_example(points: dict, r_comm: float = 0.16, **kw) -> tuple:
    names = list(points)
    res = simulate(np.array([points[k] for k in names]), r_comm, dt_frac=200, **kw)
    return res, names


def random_run(n: int, r_comm: float, seed: int, wait: str, handover: str = "fixed", dt_frac: int = 20) -> Result:
    """Robots i.i.d. uniform on Q from ``numpy.random.default_rng(seed)``."""
    X = np.random.default_rng(seed).random((n, 2))
    return simulate(X, r_comm, wait=wait, handover=handover, dt_frac=dt_frac)
