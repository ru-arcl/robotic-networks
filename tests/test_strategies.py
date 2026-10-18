import math

import numpy as np
import pytest

from robotic_networks.assignment import optimal_assignment
from robotic_networks.grid import row_col
from robotic_networks.hierarchical import hierarchical_assignment
from robotic_networks.instance import Instance, random_instance
from robotic_networks.relay import relay_round, round_time_bound
from robotic_networks import experiments
from robotic_networks.strategies import MAX_CELLS, _comm_cells, solve
from robotic_networks.sweep import MAX_STRIPS, boustrophedon, sweep_route

R_PAPER = (0.16, 0.09, 0.057, 0.04)  # b = 9, 16, 25, 36


def _check_paths(plan):
    """Paths start at X^0, end at the assigned target, and never exceed unit speed."""
    inst = plan.instance
    for i, p in enumerate(plan.paths):
        assert p[0][0] == 0 and np.allclose(p[0][1:], inst.robots[i])
        assert np.allclose(p[-1][1:], inst.targets[plan.perm[i]])
        for a, b in zip(p, p[1:]):
            assert b[0] >= a[0] - 1e-12
            assert math.hypot(b[1] - a[1], b[2] - a[2]) <= (b[0] - a[0]) + 1e-9
        assert math.isclose(p[-1][0], plan.arrival[i], abs_tol=1e-9)


@pytest.mark.parametrize("strategy", [1, 2, 3, 4, 5])
@pytest.mark.parametrize("n", [0, 1, 2, 37, 300])
def test_plans_are_valid(strategy, n):
    inst = random_instance(n, n + strategy)
    for r in R_PAPER[:2] if strategy >= 2 else (None,):
        plan = solve(inst, strategy, r_comm=r)
        assert sorted(plan.perm) == list(range(n))
        _check_paths(plan)
        assert math.isclose(plan.D, plan.assignment_cost + plan.relay_distance.sum(), abs_tol=1e-9)


@pytest.mark.parametrize("r", R_PAPER)
def test_rendezvous_overhead_within_paper_bound(r):
    for seed in range(5):
        inst = random_instance(150, seed)
        p3 = solve(inst, 3, r_comm=r)
        b = p3.meta["b"]
        # D_n < D*_n + 2b + 2 (Section VI-A)
        assert p3.D < p3.meta["optimal_cost"] + 2 * b + 2
        assert math.isclose(p3.assignment_cost, p3.meta["optimal_cost"], rel_tol=1e-12)
        p4 = solve(inst, 4, r_comm=r)
        assert p4.D - p4.assignment_cost < 2 * b + 2


def test_strategy4_and_5_use_strategy2_assignments():
    inst = random_instance(400, 5)
    for r in (0.16, 0.04):
        b = math.ceil(math.sqrt(2) / r)
        k = math.isqrt(b)
        p4 = solve(inst, 4, r_comm=r)
        h2 = hierarchical_assignment(inst.robots, inst.targets, [1, b])
        assert list(p4.perm) == list(h2.perm)
        p5 = solve(inst, 5, r_comm=r)
        h3 = hierarchical_assignment(inst.robots, inst.targets, [1, k, b])
        assert list(p5.perm) == list(h3.perm)


def test_strategy5_needs_square_b():
    with pytest.raises(ValueError):
        solve(random_instance(10), 5, r_comm=0.1)  # b = 15


# ------------------------------------------------- relay invariants, independent of relay.py


def _tracks(plan):
    """Every waypoint time of the plan and each robot's position then (motion is linear in between)."""
    times = np.unique(np.concatenate([[0.0]] + [[w[0] for w in p] for p in plan.paths]))
    times = np.append(times, times[-1] + 1.0)  # everyone is still from here on
    P = np.empty((len(times), plan.n, 2))
    for i, p in enumerate(plan.paths):
        tt = [w[0] for w in p]
        P[:, i, 0] = np.interp(times, tt, [w[1] for w in p])
        P[:, i, 1] = np.interp(times, tt, [w[2] for w in p])
    return times, P


def _spread(tracks, r, source, t_source, horizon, forward=True):
    """Communication Model 1 along the plan's paths: robots within r of each other exchange all they know.

    Forward: the earliest time each robot can know what ``source`` knows at ``t_source``.
    Backward: the latest time at which what a robot knows can still reach ``source`` by
    ``t_source``. Only times between ``t_source`` and ``horizon`` are explored.
    """
    times, P = tracks
    lo, hi = (t_source, horizon) if forward else (horizon, t_source)
    keep = (times[1:] >= lo) & (times[:-1] <= hi)
    ta, tb, Pa, Pb = times[:-1][keep], times[1:][keep], P[:-1][keep], P[1:][keep]
    r2 = (r * (1 + 1e-9)) ** 2
    none = math.inf if forward else -math.inf
    best = np.full(P.shape[1], none)
    best[source] = t_source
    done = np.zeros(P.shape[1], dtype=bool)
    while True:
        cand = np.where(done, none, best)
        i = int(np.argmin(cand) if forward else np.argmax(cand))
        if not math.isfinite(cand[i]) or (cand[i] > hi if forward else cand[i] < lo):
            return best
        done[i] = True
        rem = np.flatnonzero(~done)
        k = np.flatnonzero(tb >= best[i] if forward else ta <= best[i])  # intervals after (before) best[i]
        if not len(rem) or not len(k):
            continue
        A = Pa[k][:, rem] - Pa[k, i][:, None]  # relative positions A + B u over each interval, u in [0, 1]
        B = Pb[k][:, rem] - Pb[k, i][:, None] - A
        a, b, c = (B * B).sum(-1), (A * B).sum(-1), (A * A).sum(-1) - r2
        disc = b * b - a * c
        real = (a > 0) & (disc >= 0)
        with np.errstate(divide="ignore", invalid="ignore"):
            u1, u2 = (-b - np.sqrt(np.maximum(disc, 0))) / a, (-b + np.sqrt(np.maximum(disc, 0))) / a
        dt = (tb[k] - ta[k])[:, None]
        u_k = np.clip((best[i] - ta[k])[:, None] / dt, 0, 1)
        inside = a * u_k * u_k + 2 * b * u_k + c <= 0
        if forward:  # the first u >= u_k in range
            u = np.where(inside, u_k, np.where(real & (u1 >= u_k) & (u1 <= 1), u1, np.nan))
            t = np.nan_to_num(ta[k][:, None] + u * dt, nan=math.inf).min(axis=0)
            best[rem] = np.minimum(best[rem], t)
        else:  # the last u <= u_k in range
            u = np.where(inside, u_k, np.where(real & (u2 >= 0) & (u2 <= u_k), u2, np.nan))
            t = np.nan_to_num(ta[k][:, None] + u * dt, nan=-math.inf).max(axis=0)
            best[rem] = np.maximum(best[rem], t)


def _rounds(plan):
    """Each relay round with the robots that report to it and the robots that wait for its sigma.

    The sets follow the strategies' definitions: in Strategy 3 everyone reports and waits;
    in Strategy 4, robots not matched in their cell and every cell's anchor; Strategy 5's
    middle rounds serve the robots not matched in their cell, its top round those not
    matched in their middle square, each plus the anchors.
    """
    inst, b = plan.instance, plan.meta["b"]
    row, col = row_col(inst.robots, b)
    cells = {}
    for i in range(inst.n):
        cells.setdefault((int(row[i]), int(col[i])), []).append(i)
    anchors = plan.meta["anchors"]
    if plan.strategy == "strategy3":
        return [(plan.meta["rounds"][0], cells)]
    level = plan.meta["level"]

    def waiting(needs, origin=(0, 0), keep=lambda cell: True):
        return {(cell[0] - origin[0], cell[1] - origin[1]): sorted(set([i for i in rs if needs[i]] + [anchors[cell]]))
                for cell, rs in cells.items() if keep(cell)}

    if plan.strategy == "strategy4":
        return [(plan.meta["rounds"][0], waiting(level < 2))]
    k, out = plan.meta["k"], []
    for rr in plan.meta["rounds"][:-1]:
        x0, y0, L = rr.region
        mr, mc = round((1 - y0 - L) / L), round(x0 / L)
        out.append((rr, waiting(level < 3, (mr * k, mc * k), lambda cell: (cell[0] // k, cell[1] // k) == (mr, mc))))
    return out + [(plan.meta["rounds"][-1], waiting(level < 2))]


_DIR = {"down": (0, -1), "up": (0, 1), "right": (1, 0), "left": (-1, 0)}


def _first_contact(p, u, tau0, pts, r):
    """Least tau >= tau0 with |p + u tau - q| <= r for some q in pts (inf if none)."""
    best = math.inf
    for q in pts:
        dx, dy = p[0] - q[0], p[1] - q[1]
        beta = dx * u[0] + dy * u[1]
        disc = beta * beta - (dx * dx + dy * dy - r * r)
        if disc >= 0 and -beta + math.sqrt(disc) >= tau0:
            best = min(best, max(-beta - math.sqrt(disc), tau0))
    return best


def _check_round(rr, pos, waiting, r):
    """The relay rules of relay.py's docstring, checked leg by leg.

    Each carrier moves straight toward the middle row (or the center) across empty cells
    only; it hands over at its first contact with a waiting robot of the receiving cell
    (or a carrier attached there) after it has reached the entering edge of the last empty
    cell it crossed, or else at the receiving cell's edge. An anchor leaves when the
    previous carrier arrives, or at its timeout. t_sigma is the latest of the four
    arrivals at the center, or of the timeouts of sides nobody came from.
    """
    g, (x0, y0, L) = rr.g, rr.region
    s, c = L / g, math.ceil(g / 2) - 1
    h0 = rr.t0 + (L / 2 if g > 1 else 0)
    vert = [leg for leg in rr.legs if leg.kind in ("down", "up")]
    horiz = [leg for leg in rr.legs if leg.kind in ("right", "left")]
    attached = {}
    for leg in vert:
        attached.setdefault(leg.to_cell, []).append(leg.end)

    def timeout(cell):
        i, j = cell
        if i != c:
            return rr.t0 + (i if i < c else g - 1 - i) * s
        return h0 + (j if j < c else g - 1 - j) * s

    def entry(cell, kind):
        i, j = cell
        return {"down": y0 + L - i * s, "up": y0 + L - (i + 1) * s, "right": x0 + j * s, "left": x0 + (j + 1) * s}[kind]

    for legs, axis in ((vert, 1), (horiz, 0)):
        arrival = {leg.to_cell: leg.t_arrive for leg in legs}
        for leg in legs:
            u = _DIR[leg.kind]
            (i1, j1), (i2, j2) = leg.from_cell, leg.to_cell
            if axis == 1:  # vertical: same column, toward the middle row
                assert j1 == j2 and (i2 - i1) * -u[1] > 0 and (i2 == c or waiting.get(leg.to_cell))
                between = [(i, j1) for i in range(i1 - u[1], i2, -u[1])]
                W = [pos[w] for w in waiting.get(leg.to_cell, [])]
                assert not any(waiting.get(cell) for cell in between)
            else:  # horizontal: along the middle row, toward the center
                assert i1 == i2 == c and (j2 - j1) * u[0] > 0
                between = [(c, j) for j in range(j1 + u[0], j2, u[0])]
                W = [pos[w] for w in waiting.get(leg.to_cell, [])] + attached.get(leg.to_cell, [])
                assert leg.to_cell == (c, c) or W
                assert not any(waiting.get(cell) or attached.get(cell) for cell in between)
            assert math.isclose(leg.t_depart, arrival.get(leg.from_cell, timeout(leg.from_cell)), abs_tol=1e-9)
            tau_scan = max([0.0] + [abs(entry(cell, leg.kind) - leg.start[axis]) for cell in between])
            tau_edge = abs(entry(leg.to_cell, leg.kind) - leg.start[axis])
            want = min(tau_edge, _first_contact(leg.start, u, tau_scan, W, r))
            assert math.isclose(leg.length, want, abs_tol=1e-9), (leg, want)
            assert leg.end[1 - axis] == leg.start[1 - axis]
    t_sigma = rr.t0
    for exists, kind, t_out in ((c > 0, "down", rr.t0 + c * s), (g - 1 - c > 0, "up", rr.t0 + (g - 1 - c) * s),
                                (c > 0, "right", h0 + c * s), (g - 1 - c > 0, "left", h0 + (g - 1 - c) * s)):
        came = [leg.t_arrive for leg in rr.legs if leg.to_cell == (c, c) and leg.kind == kind]
        assert len(came) <= 1
        if exists:
            t_sigma = max(t_sigma, came[0] if came else t_out)
    assert math.isclose(rr.t_sigma, t_sigma, abs_tol=1e-12), (rr.t_sigma, t_sigma)


def _relay_cases():
    for seed in range(3):
        for n, r in ((200, 0.057), (150, 0.09), (40, 0.04), (15, 0.16), (60, 0.16)):
            yield random_instance(n, seed), r
    # robots on one side only: the center hears nothing from the other side and must wait for its timeout
    R = np.random.default_rng(1).random((40, 2)) * [0.4, 1] + [0.6, 0]
    for robots in (R, R[:, ::-1], 1 - R, 1 - R[:, ::-1]):
        yield Instance(robots, np.random.default_rng(2).random((40, 2))), 0.16


def _flow_cases():
    for seed in range(3):
        for n, r in ((40, 0.04), (15, 0.16), (60, 0.16)):
            yield random_instance(n, seed), r
    yield random_instance(120, 0), 0.057
    yield random_instance(100, 1), 0.09
    yield from list(_relay_cases())[-2:]


@pytest.mark.parametrize("strategy", (3, 4, 5))
def test_relay_rules_hold_leg_by_leg(strategy):
    for inst, r in _relay_cases():
        plan = solve(inst, strategy, r_comm=r)
        pos = [tuple(map(float, q)) for q in inst.robots]
        for rr, waiting in _rounds(plan):
            _check_round(rr, pos, waiting, r)


@pytest.mark.parametrize("strategy", (3, 4, 5))
def test_information_can_physically_flow_as_planned(strategy):
    """Simulating Communication Model 1 on the plan's own paths, every robot that reports to a
    round can get its position to the leader by t_sigma, and nobody leaves (or, for Strategy
    5's anchors, starts the next round) before sigma can have reached it."""
    for inst, r in _flow_cases():
        plan = solve(inst, strategy, r_comm=r)
        tracks = _tracks(plan)
        rounds = _rounds(plan)
        for a, (rr, waiting) in enumerate(rounds):
            if rr.leader < 0:
                continue
            serve = {i for rs in waiting.values() for i in rs}
            later = {i for _, w in rounds[a + 1:] for rs in w.values() for i in rs}
            leave, carry = sorted(serve - later), sorted(serve & later)
            t_next = rounds[-1][0].t0 if carry else rr.t_sigma
            know = _spread(tracks, r, rr.leader, rr.t_sigma, max([t_next, *plan.start[leave]]))
            assert np.all(plan.start[leave] >= know[leave] - 1e-9)
            assert np.all(know[carry] <= t_next + 1e-9)
            late = _spread(tracks, r, rr.leader, rr.t_sigma, rr.t0, forward=False)
            assert np.all(late[sorted(serve)] >= rr.t0 - 1e-9)


def test_robots_matched_locally_do_not_wait_for_higher_levels():
    inst = random_instance(300, 3)
    p4 = solve(inst, 4, r_comm=0.09)
    anchors4 = set(p4.meta["anchors"].values())
    local = [i for i in range(300) if p4.meta["level"][i] == 2 and i not in anchors4]
    assert local and np.all(p4.start[local] == 0)
    p5 = solve(inst, 5, r_comm=0.09)
    anchors5 = set(p5.meta["anchors"].values())
    lv = p5.meta["level"]
    own_cell = [i for i in range(300) if lv[i] == 3 and i not in anchors5]
    middle = [i for i in range(300) if lv[i] == 2 and i not in anchors5]
    assert own_cell and middle and np.all(p5.start[own_cell] == 0)
    assert np.all(p5.start[middle] > 0) and np.all(p5.start[middle] <= p5.meta["t0_top"] + 1e-9)
    assert np.all(p5.start[lv == 1] >= p5.meta["t_sigma"])


def test_everyone_learns_sigma_before_leaving_strategy3():
    inst = random_instance(200, 1)
    p = solve(inst, 3, r_comm=0.057)
    rr = p.meta["rounds"][0]
    assert np.all(p.start >= rr.t_sigma - 1e-12)
    # sigma travels back with the retracing relays: a cell learns it when its anchor is home again
    for leg in rr.legs:
        back = rr.robot_sigma[leg.robot] + sum(l2.length for l2 in rr.legs if l2.robot == leg.robot)
        assert rr.cell_sigma[leg.from_cell] <= back + 1e-9
        assert rr.cell_sigma[leg.from_cell] >= rr.robot_sigma[leg.robot] + leg.length - 1e-9
    # T_n of Strategy 3 is about 2n + T*_n (each robot waits up to ~2 time units)
    assert p.T < p.meta["optimal_cost"] + 2.2 * inst.n


def _timeouts(rr, cell):
    """The corrected waitTime of a cell (relative to the round start)."""
    g, L = rr.g, rr.region[2]
    s, c = L / g, math.ceil(g / 2) - 1
    i, j = cell
    if i < c:
        return i * s
    if i > c:
        return (g - 1 - i) * s
    h0 = L / 2 if g > 1 else 0
    return h0 + (j * s if j < c else (g - 1 - j) * s)


@pytest.mark.parametrize("r", R_PAPER)
def test_carriers_arrive_before_the_corrected_timeout(r):
    """Implicit timing is safe: a carrier always reaches the next cell before its anchor gives up."""
    for seed in range(8):
        for n in (30, 200):
            plan = solve(random_instance(n, 100 * seed + n), 3, r_comm=r)
            rr = plan.meta["rounds"][0]
            for leg in rr.legs:
                if leg.to_cell != rr.center:
                    assert leg.t_arrive <= rr.t0 + _timeouts(rr, leg.to_cell) + 1e-9


def test_printed_waittime_would_break_the_relay():
    """Strategy 3's printed waitTime |ceil(b/2) - i| / b has the two ends swapped.

    Row 1 (no predecessor) would leave at (ceil(b/2) - 1)/b, after row 2's anchor
    has already given up at (ceil(b/2) - 2)/b, so row 1's positions never reach
    row 2. The corrected timeouts start rows 1 and b at t = 0, as the text says.
    """
    for b in (9, 16, 25, 36):
        c1 = math.ceil(b / 2)
        printed = {i: abs(c1 - i) / b for i in range(1, c1)}
        assert printed[1] > printed[2]  # the outer row leaves after the next one gave up
        inst = Instance(np.array([[0.5 / b, 1 - 0.5 / b], [0.5 / b, 1 - 1.5 / b]]),
                        np.array([[0.5, 0.5], [0.6, 0.5]]))
        rr = solve(inst, 3, r_comm=math.sqrt(2) / b * (1 + 1e-9)).meta["rounds"][0]
        first = [leg for leg in rr.legs if leg.from_cell == (0, 0)][0]
        assert first.t_depart == 0.0  # corrected: row 1 leaves at once
        assert rr.leader in (0, 1) and len(rr.cell_sigma) >= 2  # both cells get sigma back


def test_contacts_are_within_comm_range():
    """Every handover happens within r_comm of a waiting robot of the receiving cell, or on its edge."""
    inst = random_instance(250, 9)
    r = 0.057
    plan = solve(inst, 3, r_comm=r)
    rr = plan.meta["rounds"][0]
    b = rr.g
    row, col = row_col(inst.robots, b)
    for leg in rr.legs:
        members = [k for k in range(inst.n) if (row[k], col[k]) == leg.to_cell]
        if members:
            d = min(math.dist(leg.end, inst.robots[k]) for k in members)
            ok = d <= r + 1e-9
            if not ok:  # carriers attached to the cell also count
                others = [l2.end for l2 in rr.legs if l2.to_cell == leg.to_cell and l2 is not leg]
                ok = any(math.dist(leg.end, e) <= r + 1e-9 for e in others)
            assert ok


def test_round_time_bound():
    assert round_time_bound(1.0, 1) == 0
    assert math.isclose(round_time_bound(1.0, 9), 0.5 + 4 / 9)


def test_cells_must_fit_in_comm_range():
    pos = np.array([[0.2, 0.2], [0.8, 0.8]])
    waiting, anchor = {(0, 0): [0], (1, 1): [1]}, {(0, 0): 0, (1, 1): 1}
    relay_round(pos, (0.0, 0.0, 1.0), 2, waiting, anchor, math.sqrt(2) / 2)  # diagonal == r_comm
    with pytest.raises(ValueError, match="too large"):
        relay_round(pos, (0.0, 0.0, 1.0), 2, waiting, anchor, 0.6)  # side 0.5 < r_comm < diagonal


def test_single_cell_round_is_instant():
    pos = np.array([[0.2, 0.2], [0.3, 0.3]])
    rr = relay_round(pos, (0.0, 0.0, 1.0), 1, {(0, 0): [0, 1]}, {(0, 0): 1}, 2.0, 0.0)
    assert rr.t_sigma == 0 and rr.leader == 1 and not rr.legs


def test_sweep_prefix_when_targets_are_not_all_visible():
    from robotic_networks.sweep import boustrophedon, polyline_length, sweep_route

    path = boustrophedon(0.1)  # 5 strips of height 0.2
    rng = np.random.default_rng(3)
    pts = rng.random((3000, 2))
    seg_d = []
    for (ax, ay), (bx, by) in zip(path, path[1:]):
        # distance from points to a horizontal or vertical segment
        if ay == by:
            dx = np.maximum(0, np.maximum(min(ax, bx) - pts[:, 0], pts[:, 0] - max(ax, bx)))
            seg_d.append(np.hypot(dx, pts[:, 1] - ay))
    assert np.max(np.min(seg_d, axis=0)) <= 0.1 + 1e-12
    inst = random_instance(120, 4)
    base = solve(inst, 4, r_comm=0.09)
    swept = solve(inst, 4, r_comm=0.09, r_sense=0.05)
    sweeper, route = swept.meta["sweep"]
    extra = polyline_length(route)
    assert math.isclose(swept.D, base.D + extra, rel_tol=1e-9)
    assert np.all(swept.start >= extra - 1e-9)  # nobody moves to a target before the sweep is over
    assert list(swept.perm) == list(base.perm)
    _check_paths(swept)
    # the paper's estimate 2 ceil(1/(2 r_s)) + ceil(1/(2 r_c)) is the strip count; turns come on top
    assert extra >= 2 * 10 + 6


def test_sweep_threshold_is_sqrt2():
    inst = random_instance(80, 2)
    for r_sense, sweeps in ((1.0, True), (1.2, True), (math.sqrt(2) * (1 - 1e-12), True), (math.sqrt(2), False),
                            (1.5, False), (None, False)):
        for s in (3, 4, 5):
            plan = solve(inst, s, r_comm=0.09, r_sense=r_sense)
            assert (plan.meta["sweep"] is not None) == sweeps, (r_sense, s)


@pytest.mark.parametrize("r_sense", (0.0, -1.0, -math.inf, math.nan))
def test_bad_r_sense_is_rejected_before_any_work(r_sense):
    inst = random_instance(20, 1)
    for s in (1, 2, 3, 4, 5):
        with pytest.raises(ValueError, match="r_sense must be positive"):
            solve(inst, s, r_comm=0.09, r_sense=r_sense)
    with pytest.raises(ValueError, match="radius must be positive"):
        boustrophedon(r_sense)


def test_tiny_r_sense_is_rejected_with_a_limit():
    inst = random_instance(10, 1)
    r_min = 1 / (2 * MAX_STRIPS)
    with pytest.raises(ValueError, match="sweep strips"):
        solve(inst, 4, r_comm=0.09, r_sense=r_min / 2)
    assert len(boustrophedon(r_min)) == 2 * MAX_STRIPS


@pytest.mark.parametrize("r_comm", (0.0, -0.1, math.nan))
def test_bad_r_comm_is_rejected(r_comm):
    inst = random_instance(20, 1)
    for s in (2, 3, 4, 5):
        with pytest.raises(ValueError, match="r_comm must be positive"):
            solve(inst, s, r_comm=r_comm)


def test_tiny_r_comm_is_rejected_with_a_limit():
    """A relay round visits all b^2 cells, so b is capped; the error names r_comm, also when r_sense sweeps."""
    inst = random_instance(2, 1)
    with pytest.raises(ValueError, match="cells per side"):
        _comm_cells(math.sqrt(2) / (MAX_CELLS + 1))  # fails fast; without the cap, solve below would hang
    for r_comm in (1e-6, math.sqrt(2) / (MAX_CELLS + 1)):
        for s in (3, 4, 5):
            for r_sense in (None, 1e-5):
                with pytest.raises(ValueError, match=r"r_comm = .* cells per side; we allow at most 5000"):
                    solve(inst, s, r_comm=r_comm, r_sense=r_sense)
        with pytest.raises(ValueError, match="r_comm"):
            experiments.strategy3_relay(inst, r_comm)
    assert _comm_cells(math.sqrt(2) / MAX_CELLS * (1 + 1e-12)) == MAX_CELLS
    assert _comm_cells(2.83e-4) <= MAX_CELLS  # the smallest r_comm the message suggests
    assert solve(inst, 2, r_comm=1e-6).meta["levels"] == (1, 1414214)  # Strategy 2 runs no relay round
    with pytest.raises(ValueError, match="r_comm = 1e-07 needs"):
        sweep_route(inst.robots, 0.1, 1e-7)


@pytest.mark.parametrize("strategy", ("3", 0, 6, 2.5, None))
def test_unknown_strategy_is_named(strategy):
    inst = random_instance(20, 1)
    for kw in ({"r_comm": 0.3}, {}):
        with pytest.raises(ValueError, match=f"unknown strategy {strategy!r}".replace(".", r"\.")):
            solve(inst, strategy, **kw)


@pytest.mark.parametrize("r", (0.16, 0.09, 0.057, 0.04))
def test_strategy5_overhead_bound(r):
    """Two rounds, each within the sharp count 2L(g - 1/g) out and back (DESIGN.md).

    Round A (one round per middle square) totals <= 2b - 2 and round B (whole grid)
    <= 2b - 2/b, so the overhead stays below 4 sqrt(m) - 2 - 2/sqrt(m) < eq. (22)'s 4 sqrt(m) + 2.
    """
    for seed in range(4):
        inst = random_instance(200, seed + 50)
        p = solve(inst, 5, r_comm=r)
        b = p.meta["b"]
        assert p.D - p.assignment_cost < 4 * b - 2 - 2 / b
        rounds = p.meta["rounds"]
        assert sum(2 * rr.relay_distance for rr in rounds[:-1]) < 2 * b - 2
        assert 2 * rounds[-1].relay_distance < 2 * b - 2 / b


def test_no_robot_is_lost_by_the_relay():
    """Every cell with waiting robots receives sigma, also with empty centers and middle rows."""
    for seed in range(20):
        for n, r in ((40, 0.04), (100, 0.057), (15, 0.16)):
            inst = random_instance(n, seed)
            for s in (3, 4, 5):
                p = solve(inst, s, r_comm=r)
                for rr in p.meta["rounds"]:
                    assert rr.leader >= 0 or not rr.cell_sigma
                assert np.all(np.isfinite(p.start))


@pytest.mark.slow
def test_stress_relay_bounds_on_many_random_plans():
    """16,200 plans: no cell is ever left without the assignment, and the overhead bounds hold."""
    count = 0
    for seed in range(150):
        for n in (1, 3, 10, 30, 90, 250):
            inst = random_instance(n, seed * 1000 + n)
            for r in (0.5, 0.3, 0.16, 0.09, 0.057, 0.04, 0.025):
                for s in (3, 4):
                    p = solve(inst, s, r_comm=r)
                    assert p.D - p.assignment_cost < 2 * p.meta["b"] + 2
                    count += 1
                b = math.ceil(math.sqrt(2) / r)
                if math.isqrt(b) ** 2 == b:
                    p = solve(inst, 5, r_comm=r)
                    assert p.D - p.assignment_cost < 4 * b - 2 - 2 / b
                    count += 1
    assert count == 16200
