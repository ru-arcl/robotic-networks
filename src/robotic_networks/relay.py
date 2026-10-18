"""One relay round of the rendezvous strategy (Strategy 3, Section VI-A).

A square region of side ``L`` is cut into ``g x g`` cells of side ``s = L/g``
with ``sqrt(2) s <= r_comm``, so robots in one cell always talk. Rows are
counted from the top. With ``c = ceil(g/2) - 1`` (0-based), row ``c`` is the
middle row and cell ``(c, c)`` the center. Each non-empty cell has an
*anchor* (its representative). The round has three parts:

1. **Vertical relays.** In every column the anchors of the rows above ``c``
   relay downward and those below relay upward, toward the middle row (Fig. 7).
2. **Horizontal relays.** From time ``t0 + L/2``, the middle row relays toward
   the center the same way.
3. **Delivery.** The center group knows everything at ``t_sigma`` and computes
   the assignment. Every relay robot then retraces its path, handing the
   assignment back along the chain ("the earlier communication process is then
   reversed", Strategy 3 line 8).

A *carrier* moves at unit speed toward the middle row (or the center). It
scans the cells ahead one at a time. When it can reach a waiting robot of the
cell it is scanning, it hands over and stops; that cell's anchor carries on.
If it reaches the cell's edge without contact, the cell is empty: every point
of a closed cell lies within its diagonal, ``sqrt(2) s <= r_comm``, of every
point of its edge. A carrier that finds the middle-row cell of its column
empty stops on that cell's edge and stands in for it; the highest-labelled
such carrier becomes the cell's acting anchor.

An anchor leaves when the carrier from the previous cell arrives, or at a
timeout after which no carrier can still be coming: ``t0 + i s`` for row ``i``
above the middle (``t0 + (g-1-i) s`` below) and ``t0 + L/2 + j s`` for
middle-row column ``j`` left of the center (``(g-1-j) s`` on the right). Rows 0
and g-1 therefore leave at ``t0``, as the paper's text says; the pseudocode's
``|ceil(b/2) - i| / b`` has the two ends swapped (see ``docs/notes``). Each hop
costs at most ``s`` per cell crossed, so a round's relay distance is below
``(g + 1) L`` and the retrace doubles it: ``2b + 2`` for the unit square.

Only waiting robots count as contacts; robots already driving to a target
inside their own cell are reached by the edge rule at the latest. Contact times
are therefore slightly conservative compared with Communication Model 1.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

_DIRS = {"down": (0.0, -1.0), "up": (0.0, 1.0), "right": (1.0, 0.0), "left": (-1.0, 0.0)}


@dataclass
class Leg:
    robot: int
    t_depart: float
    start: tuple
    end: tuple
    kind: str  # "down", "up", "right" or "left"
    from_cell: tuple  # the cell the robot represented when it set off
    to_cell: tuple  # the cell it handed over to

    @property
    def length(self) -> float:
        return math.hypot(self.end[0] - self.start[0], self.end[1] - self.start[1])

    @property
    def t_arrive(self) -> float:
        return self.t_depart + self.length


@dataclass
class RoundResult:
    t0: float
    region: tuple  # (x0, y0, L): lower-left corner and side
    g: int
    center: tuple
    t_sigma: float = 0.0
    leader: int = -1  # robot that computes the assignment (-1: nobody took part)
    legs: list = field(default_factory=list)
    cell_sigma: dict = field(default_factory=dict)  # cell -> time its waiting robots learn sigma
    robot_sigma: dict = field(default_factory=dict)  # relay robot -> time it learns sigma at its stop
    robot_back: dict = field(default_factory=dict)  # relay robot -> time it is back at its origin
    acting: dict = field(default_factory=dict)  # empty middle-row cell -> acting anchor

    @property
    def relay_distance(self) -> float:
        """Length of all relay legs, one way; retracing them for the delivery doubles it."""
        return float(sum(leg.length for leg in self.legs))

    @property
    def end(self) -> float:
        """Time by which every robot of the round knows sigma and relays are back."""
        return max([self.t_sigma, *self.cell_sigma.values(), *self.robot_back.values()])


def round_time_bound(L: float, g: int) -> float:
    """Latest possible ``t_sigma - t0`` (the center's timeout)."""
    if g <= 1:
        return 0.0
    c = math.ceil(g / 2) - 1
    return L / 2 + max(c, g - 1 - c) * (L / g)


def _contact(p, td, direction, t_scan, t_edge, pts, r2):
    """First time >= t_scan at which the carrier is within r of a point, or reaches the edge."""
    ux, uy = _DIRS[direction]
    best = t_edge
    for qx, qy in pts:
        dx, dy = qx - p[0], qy - p[1]
        ahead = dx * ux + dy * uy
        lateral = dx * uy - dy * ux
        if lateral * lateral > r2:
            continue
        h = math.sqrt(r2 - lateral * lateral)
        if ahead < -h:
            continue  # behind the carrier and out of range
        best = min(best, td + max(0.0, ahead - h))
    return max(t_scan, best)


def relay_round(
    pos: np.ndarray,
    region: tuple,
    g: int,
    waiting: dict,
    anchor: dict,
    r_comm: float,
    t0: float = 0.0,
) -> RoundResult:
    """Simulate one relay round.

    ``pos`` holds every robot's position at ``t0``; anchors and waiting robots
    stay there until they are told to move. ``waiting[cell]`` lists the waiting
    robots of ``cell = (row, col)`` (including its anchor); ``anchor[cell]`` is
    the cell's anchor. Cells without an anchor are empty.
    """
    x0, y0, L = (float(v) for v in region)
    s = L / g
    if math.sqrt(2.0) * s > r_comm * (1 + 1e-12):
        raise ValueError(f"cells of side {s} are too large for r_comm = {r_comm}")
    c = math.ceil(g / 2) - 1
    r2 = r_comm * r_comm
    center = (c, c)
    res = RoundResult(t0=t0, region=(x0, y0, L), g=g, center=center)

    def edge_of(cell, direction):
        """Coordinate of the edge through which a carrier moving ``direction`` enters ``cell``."""
        row, col = cell
        return {
            "down": y0 + L - row * s,
            "up": y0 + L - (row + 1) * s,
            "right": x0 + col * s,
            "left": x0 + (col + 1) * s,
        }[direction]

    def time_to_edge(p, td, direction, edge):
        coord = p[1] if direction in ("down", "up") else p[0]
        return td + abs(edge - coord)

    def at(p, td, direction, t):
        ux, uy = _DIRS[direction]
        return (p[0] + ux * (t - td), p[1] + uy * (t - td))

    stop_pos = {}  # relay robot -> where it stopped (it waits there)
    attached = {}  # cell -> relay robots that handed over to it

    def wait_pts(cell):
        return [(float(pos[w][0]), float(pos[w][1])) for w in waiting.get(cell, [])]

    def handover(carrier, cell, direction, t_scan, pts):
        rob, p, td, frm = carrier
        t_r = _contact(p, td, direction, t_scan, time_to_edge(p, td, direction, edge_of(cell, direction)), pts, r2)
        end = at(p, td, direction, t_r)
        res.legs.append(Leg(rob, td, p, end, direction, frm, cell))
        stop_pos[rob] = end
        attached.setdefault(cell, []).append(rob)
        return t_r

    def chain(cells, timeouts, direction, anchors, pts_of, final, final_pts, floor):
        """Relay through ``cells`` (outermost first) into ``final``; returns the arrival time or None."""
        carrier, t_scan = None, None
        for cell, t_out in zip(cells, timeouts):
            a = anchors.get(cell)
            if a is None:
                if carrier is not None:  # the carrier learns the cell is empty at its edge
                    rob, p, td, frm = carrier
                    t_scan = time_to_edge(p, td, direction, edge_of(cell, direction))
                continue
            if carrier is not None:
                depart = handover(carrier, cell, direction, t_scan, pts_of(cell))
            else:
                depart = max(t_out, floor)
            carrier = (a, stop_pos.get(a, (float(pos[a][0]), float(pos[a][1]))), depart, cell)
            t_scan = depart
        if carrier is None:
            return None
        return handover(carrier, final, direction, t_scan, final_pts)

    # 1. vertical relays toward the middle row
    vert = {}
    for j in range(g):
        mid = (c, j)
        above = [(i, j) for i in range(c)]
        below = [(i, j) for i in range(g - 1, c, -1)]
        t_a = chain(above, [t0 + i * s for i in range(c)], "down", anchor, wait_pts, mid, wait_pts(mid), t0)
        t_b = chain(below, [t0 + (g - 1 - i) * s for i in range(g - 1, c, -1)], "up", anchor, wait_pts, mid,
                    wait_pts(mid), t0)
        vert[j] = (t_a, t_b)
        if mid not in anchor and attached.get(mid):
            res.acting[mid] = max(attached[mid])

    # 2. horizontal relays along the middle row (vertical carriers are all in place by then)
    mid_anchor = dict(anchor)
    mid_anchor.update(res.acting)
    h0 = t0 + (L / 2 if g > 1 else 0.0)
    vertical_attached = {cell: list(rs) for cell, rs in attached.items()}

    def mid_pts(cell):
        return wait_pts(cell) + [stop_pos[w] for w in vertical_attached.get(cell, [])]

    left_cells = [(c, j) for j in range(c)]
    right_cells = [(c, j) for j in range(g - 1, c, -1)]
    cp = mid_pts(center)
    t_left = chain(left_cells, [h0 + j * s for j in range(c)], "right", mid_anchor, mid_pts, center, cp, h0)
    t_right = chain(right_cells, [h0 + (g - 1 - j) * s for j in range(g - 1, c, -1)], "left", mid_anchor,
                    mid_pts, center, cp, h0)

    # 3. the center knows everything at t_sigma (each side: arrival, or its timeout if nobody came)
    t_sigma = t0
    t_a, t_b = vert[c]
    sides = [
        (c > 0, t_a, t0 + c * s),
        (g - 1 - c > 0, t_b, t0 + (g - 1 - c) * s),
        (c > 0, t_left, h0 + c * s),
        (g - 1 - c > 0, t_right, h0 + (g - 1 - c) * s),
    ]
    for exists, t_arr, t_out in sides:
        if exists:
            t_sigma = max(t_sigma, t_arr if t_arr is not None else t_out)
    res.t_sigma = t_sigma
    group = list(waiting.get(center, [])) + list(attached.get(center, []))
    res.leader = max(group) if group else -1

    # 4. delivery: every relay retraces its legs, handing sigma back cell by cell
    legs_by_robot = {}
    for leg in res.legs:
        legs_by_robot.setdefault(leg.robot, []).append(leg)
    final_stop = {}  # cell -> relay robots whose last leg ended there
    for rob, legs in legs_by_robot.items():
        final_stop.setdefault(legs[-1].to_cell, []).append(rob)
    if group:
        res.cell_sigma[center] = t_sigma
        queue = [center]
        while queue:
            cell = queue.pop(0)
            t = res.cell_sigma[cell]
            for rob in sorted(final_stop.get(cell, [])):
                res.robot_sigma[rob] = t
                back = t
                for leg in reversed(legs_by_robot[rob]):
                    back += leg.length
                    if leg.from_cell not in res.cell_sigma:
                        res.cell_sigma[leg.from_cell] = back
                        queue.append(leg.from_cell)
                res.robot_back[rob] = back
    return res
