"""Strategies 1-5 of the paper, each producing a :class:`~robotic_networks.plan.Plan`.

=========  ==========================================  ==========================
Strategy   what it does                                needs
=========  ==========================================  ==========================
1          one global optimal assignment at t = 0      connected G(0), all targets seen
2          hierarchical divide-and-conquer (Sec. V)    region-based communication
3          rendezvous, then one global assignment      range-based, any r_comm
4          local assignment + rendezvous (2 levels)    range-based, any r_comm
5          local, middle, then global (3 levels)       range-based, sqrt(b) integer
=========  ==========================================  ==========================

Strategies 3-5 cut the unit square into ``b x b`` cells with
``b = ceil(sqrt(2) / r_comm)``; a relay round visits every cell, so we allow at
most :data:`MAX_CELLS` cells per side. Every non-empty cell has one *anchor*, the
robot that relays for it: the highest-labelled robot of the cell that still
needs an assignment, or else the highest-labelled robot of the cell (it then
postpones its own short trip until the relaying is over, so that cells with
no surplus are still reported). Strategy 4's assignment is that of Strategy 2
with levels ``[1, b]`` and Strategy 5's that of levels ``[1, sqrt(b), b]``;
the rendezvous adds the cost of moving the information.
"""

from __future__ import annotations

import math

import numpy as np

from .assignment import optimal_assignment
from .grid import cells_per_side_comm, row_col
from .hierarchical import hierarchical_assignment
from .instance import Instance
from .plan import PathBuilder, Plan
from .relay import RoundResult, relay_round, round_time_bound
from .sweep import polyline_length, strip_count, sweep_route

MAX_CELLS = 5_000
"""Most cells per side Strategies 3-5 may use (``r_comm >= sqrt(2) / MAX_CELLS``); a round costs O(b^2)."""


def _comm_cells(r_comm: float) -> int:
    """``b = ceil(sqrt(2) / r_comm)`` for Strategies 3-5; a smaller r_comm than we can simulate raises ``ValueError``."""
    b = cells_per_side_comm(r_comm)
    if b > MAX_CELLS:
        raise ValueError(f"r_comm = {r_comm:g} needs b = {b} cells per side; we allow at most {MAX_CELLS} "
                         f"(r_comm >= {math.sqrt(2.0) / MAX_CELLS:.3g})")
    return b


def _check_r_sense(r_sense) -> None:
    """``r_sense`` is None (all targets seen) or positive; below sqrt(2) its sweep must be feasible."""
    if r_sense is None:
        return
    if not r_sense > 0:  # also rejects NaN
        raise ValueError(f"r_sense must be positive, got {r_sense}")
    if r_sense < math.sqrt(2.0):
        strip_count(r_sense, "r_sense")


def _straight_plan(name: str, inst: Instance, perm: np.ndarray, meta: dict) -> Plan:
    paths = []
    for i in range(inst.n):
        pb = PathBuilder(0.0, *inst.robots[i])
        pb.move_to(*inst.targets[perm[i]])
        paths.append(pb.pts)
    return Plan(name, inst, perm, paths, np.zeros(inst.n), np.zeros(inst.n), meta)


def strategy1(inst: Instance) -> Plan:
    """Centralized assignment (Strategy 1): every robot drives straight to its optimal target.

    This is achievable exactly when Theorem 4's conditions hold; the plan
    itself does not check them (see :mod:`robotic_networks.connectivity`).
    """
    perm, cost = optimal_assignment(inst.robots, inst.targets)
    return _straight_plan("strategy1", inst, perm, {"optimal_cost": cost})


def strategy2(inst: Instance, levels: list, pick: str = "first") -> Plan:
    """Hierarchical divide-and-conquer (Strategy 2) under region-based communication."""
    h = hierarchical_assignment(inst.robots, inst.targets, levels, pick)
    meta = {"levels": h.levels, "level": h.level, "cost_by_level": h.cost_by_level,
            "matched_by_level": h.matched_by_level, "pick": pick}
    return _straight_plan("strategy2", inst, h.perm, meta)


def _cells(inst: Instance, b: int):
    row, col = row_col(inst.robots, b)
    cell_of = [(int(r), int(c)) for r, c in zip(row, col)]
    members = {}
    for i, cell in enumerate(cell_of):
        members.setdefault(cell, []).append(i)
    return cell_of, members


def _anchors(members: dict, needs: np.ndarray) -> dict:
    out = {}
    for cell, rs in members.items():
        want = [i for i in rs if needs[i]]
        out[cell] = max(want) if want else max(rs)
    return out


def _local(cell, origin):
    return (cell[0] - origin[0], cell[1] - origin[1])


class _Timeline:
    """Builds every robot's path from the relay rounds it takes part in."""

    def __init__(self, inst: Instance) -> None:
        self.inst = inst
        self.paths = [PathBuilder(0.0, *inst.robots[i]) for i in range(inst.n)]
        self.relay = np.zeros(inst.n)
        self.sweep = None

    def add_sweep(self, r_sense, r_comm) -> float:
        """Section VI-C prefix when r_sense < sqrt(2); returns the time everyone may start."""
        if r_sense is None or r_sense >= math.sqrt(2.0) or self.inst.n == 0:
            return 0.0
        sweeper, route = sweep_route(self.inst.robots, r_sense, r_comm)
        pb = self.paths[sweeper]
        for x, y in route[1:]:
            pb.move_to(x, y)
        self.relay[sweeper] += polyline_length(route)
        self.sweep = (sweeper, route)
        return pb.now

    def add_round(self, rr: RoundResult) -> None:
        by_robot = {}
        for leg in rr.legs:
            by_robot.setdefault(leg.robot, []).append(leg)
        for rob, legs in by_robot.items():
            pb = self.paths[rob]
            for leg in legs:
                pb.wait_until(leg.t_depart)
                pb.move_to(*leg.end)
            pb.wait_until(rr.robot_sigma[rob])
            for leg in reversed(legs):
                pb.move_to(*leg.start)
            assert abs(pb.now - rr.robot_back[rob]) < 1e-9, (pb.now, rr.robot_back[rob])
            self.relay[rob] += 2 * sum(leg.length for leg in legs)

    def finish(self, name: str, perm: np.ndarray, start: np.ndarray, meta: dict) -> Plan:
        for i, pb in enumerate(self.paths):
            assert start[i] >= pb.now - 1e-9, (i, start[i], pb.now)
            pb.wait_until(start[i])
            pb.move_to(*self.inst.targets[perm[i]])
        meta = dict(meta, sweep=self.sweep)
        return Plan(name, self.inst, perm, [pb.pts for pb in self.paths], start, self.relay, meta)


def _round_over(inst, region_cell0, g, region, cell_of, members, anchors, needs, r_comm, t0, select=None):
    """Run one relay round over the cells whose top-left cell is ``region_cell0``."""
    waiting, anchor = {}, {}
    for cell, rs in members.items():
        if select is not None and not select(cell):
            continue
        lc = _local(cell, region_cell0)
        a = anchors[cell]
        anchor[lc] = a
        waiting[lc] = sorted(set([i for i in rs if needs[i]] + [a]))
    return relay_round(inst.robots, region, g, waiting, anchor, r_comm, t0)




def _learned(rr: RoundResult, i: int, cell: tuple) -> float:
    """When robot ``i`` (waiting in ``cell``) may leave after round ``rr``: back home, or sigma reached its cell."""
    if i in rr.robot_back:
        return rr.robot_back[i]
    return rr.cell_sigma[_local(cell, (0, 0))]  # KeyError here would mean a cell was never served


def strategy3(inst: Instance, r_comm: float, r_sense: float = None) -> Plan:
    """Rendezvous (Strategy 3): relay all positions to the center, assign globally, relay back.

    With ``r_sense < sqrt(2)`` a boustrophedon sweep (Section VI-C) runs first.
    """
    _check_r_sense(r_sense)
    b = _comm_cells(r_comm)
    cell_of, members = _cells(inst, b)
    needs = np.ones(inst.n, dtype=bool)
    anchors = _anchors(members, needs)
    tl = _Timeline(inst)
    t_go = tl.add_sweep(r_sense, r_comm)
    rr = _round_over(inst, (0, 0), b, (0.0, 0.0, 1.0), cell_of, members, anchors, needs, r_comm, t_go)
    tl.add_round(rr)
    perm, cost = optimal_assignment(inst.robots, inst.targets)
    start = np.full(inst.n, t_go)
    for i in range(inst.n):
        start[i] = _learned(rr, i, cell_of[i])
    meta = {"b": b, "r_comm": r_comm, "rounds": [rr], "anchors": anchors, "optimal_cost": cost,
            "leader": rr.leader, "t_sigma": rr.t_sigma}
    return tl.finish("strategy3", perm, start, meta)


def strategy4(inst: Instance, r_comm: float, pick: str = "first", r_sense: float = None) -> Plan:
    """Two-level hierarchical rendezvous (Strategy 4)."""
    _check_r_sense(r_sense)
    b = _comm_cells(r_comm)
    cell_of, members = _cells(inst, b)
    h = hierarchical_assignment(inst.robots, inst.targets, [1, b], pick)
    needs = h.level < 2  # not matched inside its own cell
    anchors = _anchors(members, needs)
    tl = _Timeline(inst)
    t_go = tl.add_sweep(r_sense, r_comm)
    rr = _round_over(inst, (0, 0), b, (0.0, 0.0, 1.0), cell_of, members, anchors, needs, r_comm, t_go)
    tl.add_round(rr)
    anchor_set = set(anchors.values())
    start = np.full(inst.n, t_go)
    for i in range(inst.n):
        if needs[i] or i in anchor_set:
            start[i] = _learned(rr, i, cell_of[i])
    meta = {"b": b, "r_comm": r_comm, "rounds": [rr], "anchors": anchors, "level": h.level,
            "levels": h.levels, "pick": pick, "leader": rr.leader, "t_sigma": rr.t_sigma}
    return tl.finish("strategy4", h.perm, start, meta)


def strategy5(inst: Instance, r_comm: float, pick: str = "first", r_sense: float = None) -> Plan:
    """Three-level hierarchical rendezvous (Strategy 5): b cells, sqrt(b)^2 middle squares, Q."""
    _check_r_sense(r_sense)
    b = _comm_cells(r_comm)
    k = math.isqrt(b)
    if k * k != b:
        raise ValueError(f"Strategy 5 needs b = ceil(sqrt(2)/r_comm) to be a perfect square, got b = {b}")
    cell_of, members = _cells(inst, b)
    h = hierarchical_assignment(inst.robots, inst.targets, [1, k, b], pick)
    needs_a = h.level < 3  # not matched inside its own cell
    needs_b = h.level < 2  # not matched inside its middle square either
    anchors = _anchors(members, needs_a)
    anchor_set = set(anchors.values())
    tl = _Timeline(inst)
    t_go = tl.add_sweep(r_sense, r_comm)
    L = 1.0 / k
    rounds_a = {}
    for mr in range(k):
        for mc in range(k):
            origin = (mr * k, mc * k)
            region = (mc * L, 1.0 - (mr + 1) * L, L)
            rr = _round_over(inst, origin, k, region, cell_of, members, anchors, needs_a, r_comm, t_go,
                             select=lambda cell, mr=mr, mc=mc: cell[0] // k == mr and cell[1] // k == mc)
            rounds_a[(mr, mc)] = rr
            tl.add_round(rr)
    t0_b = t_go + 2 * round_time_bound(L, k)
    assert all(rr.end <= t0_b + 1e-9 for rr in rounds_a.values())
    rr_b = _round_over(inst, (0, 0), b, (0.0, 0.0, 1.0), cell_of, members, anchors, needs_b, r_comm, t0_b)
    tl.add_round(rr_b)
    start = np.full(inst.n, t_go)
    for i in range(inst.n):
        cell = cell_of[i]
        if needs_b[i] or i in anchor_set:
            start[i] = _learned(rr_b, i, cell)
        elif needs_a[i]:
            ra = rounds_a[(cell[0] // k, cell[1] // k)]
            start[i] = ra.cell_sigma[_local(cell, ((cell[0] // k) * k, (cell[1] // k) * k))]
    meta = {"b": b, "k": k, "r_comm": r_comm, "rounds": list(rounds_a.values()) + [rr_b], "anchors": anchors,
            "level": h.level, "levels": h.levels, "pick": pick, "t0_top": t0_b, "leader": rr_b.leader,
            "t_sigma": rr_b.t_sigma}
    return tl.finish("strategy5", h.perm, start, meta)


def solve(inst: Instance, strategy: int, *, r_comm: float = None, levels: list = None, pick: str = "first",
          r_sense: float = None) -> Plan:
    """Run Strategy 1-5 by number. ``r_sense < sqrt(2)`` adds the sweep of Section VI-C to Strategies 3-5."""
    if strategy not in (1, 2, 3, 4, 5):
        raise ValueError(f"unknown strategy {strategy!r}; use 1, 2, 3, 4 or 5")
    _check_r_sense(r_sense)
    if strategy == 1:
        return strategy1(inst)
    if strategy == 2:
        if levels is None:
            if r_comm is None:
                raise ValueError("Strategy 2 needs levels (or r_comm to derive [1, b])")
            levels = [1, cells_per_side_comm(r_comm)]
        return strategy2(inst, levels, pick)
    if r_comm is None:
        raise ValueError(f"Strategy {strategy} needs r_comm")
    if strategy == 3:
        return strategy3(inst, r_comm, r_sense)
    if strategy == 4:
        return strategy4(inst, r_comm, pick, r_sense)
    return strategy5(inst, r_comm, pick, r_sense)
