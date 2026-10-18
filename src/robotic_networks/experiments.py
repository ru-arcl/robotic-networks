"""The simulations of Section VII of the paper, without plotting.

Every function returns plain dicts and lists that ``json.dump`` can write;
``scripts/reproduce.py`` runs them at paper scale and draws the comparison
plots. Each random draw comes from ``numpy.random.default_rng([seed, ...])``
keyed by the experiment's parameters, so results do not depend on the number
of worker processes.

==============  ===================  ===========================================
paper           function             what it measures
==============  ===================  ===========================================
Fig. 6          :func:`fig6`         D*_n / sqrt(n log n)
Fig. 9          :func:`fig9`         P(G(0) connected) for n = k (-log r) / r^2
Table I         :func:`table1`       P(G(0) connected) with n from eq. (4), eq. (7)
Figs. 10-17     :func:`strategies`   D_n / D*_n of Strategies 2-5, T_n ratios
Table II        :func:`table2`       wall-clock time of the assignment step
==============  ===================  ===========================================
"""

from __future__ import annotations

import math
import multiprocessing
import os
import threading
import time

import numpy as np
from scipy import ndimage

from . import bounds
from . import strategies as _strategies
from .assignment import optimal_assignment
from .connectivity import _check_radius, is_connected
from .grid import cells_per_side_comm
from .hierarchical import hierarchical_assignment
from .instance import Instance, as_points

R_CONNECT = (0.2, 0.1, 0.05, 0.02, 0.01)  # Fig. 9 and Table I
PROBS = (0.1, 0.5, 0.9, 0.99)  # Table I
R_STRATEGY = (0.16, 0.09, 0.057, 0.04)  # Figs. 10-17 and Table II: b = 9, 16, 25, 36
N_STRATEGY = (100, 200, 500, 1000, 2000, 5000, 10000)
N_FIG6 = (*range(5, 100, 5), *range(100, 1001, 25))  # the abscissae of Fig. 6
PICKS = ("first", "optimal")


# ---------------------------------------------------------------- utilities

def _default_mem_gb() -> float:
    try:
        return 0.5 * os.sysconf("SC_PAGE_SIZE") * os.sysconf("SC_PHYS_PAGES") / 1e9
    except (AttributeError, ValueError, OSError):
        return 8.0


def _pmap(fn, tasks, workers=None, mem=None, mem_gb=None) -> list:
    """``[fn(*t) for t in tasks]`` on a process pool, biggest tasks first.

    ``mem(task)`` estimates a task's peak memory in GB. A task starts only while
    the running ones fit in ``mem_gb`` (default: half the physical memory).
    Results come back in task order.
    """
    tasks = [tuple(t) for t in tasks]
    workers = (os.cpu_count() or 1) if workers is None else int(workers)
    if workers <= 1 or len(tasks) <= 1:
        return [fn(*t) for t in tasks]
    need = [float(mem(*t)) if mem else 0.0 for t in tasks]
    budget = _default_mem_gb() if mem_gb is None else float(mem_gb)
    queue = sorted(range(len(tasks)), key=lambda i: -need[i])
    out, running = [None] * len(tasks), {}
    wake = threading.Event()
    with multiprocessing.Pool(min(workers, len(tasks))) as pool:
        while queue or running:
            used = sum(need[i] for i in running)
            for i in list(queue):
                if len(running) >= workers:
                    break
                if running and used + need[i] > budget:
                    continue
                queue.remove(i)
                running[i] = pool.apply_async(fn, tasks[i], callback=lambda _: wake.set(),
                                              error_callback=lambda _: wake.set())
                used += need[i]
            wake.wait(1.0)
            wake.clear()
            for i in [i for i, res in running.items() if res.ready()]:
                out[i] = running.pop(i).get()
    return out


def _mean_std(values) -> tuple:
    v = np.asarray(values, dtype=float)
    return float(v.mean()), (float(v.std(ddof=1)) if len(v) > 1 else 0.0)


def _assignment_gb(n, *_) -> float:
    """Peak memory of an n x n optimal assignment: the distance matrix and two temporaries."""
    return 2.4e-8 * n * n + 0.15


def _points_gb(n, *_) -> float:
    """Peak memory of the full connectivity check (the pair list of a dense disc graph)."""
    return 5e-6 * n + 0.1


def instance(n: int, i: int, seed: int) -> Instance:
    """Instance ``i`` of size ``n``: robots, then targets, from ``default_rng([seed, n, i])``."""
    g = np.random.default_rng([seed, n, i])
    return Instance(g.random((n, 2)), g.random((n, 2)))


# ---------------------------------------------------------------- Fig. 6

def _dstar_ratio(n, run, seed) -> float:
    inst = instance(n, run, seed)
    return optimal_assignment(inst.robots, inst.targets)[1] / math.sqrt(n * math.log(n))


def fig6(ns=N_FIG6, runs: int = 25, seed: int = 6, workers=None, mem_gb=None) -> dict:
    """Fig. 6: D*_n / sqrt(n log n) (natural log), mean and sample std over ``runs`` instances."""
    tasks = [(n, j, seed) for n in ns for j in range(runs)]
    vals = _pmap(_dstar_ratio, tasks, workers, _assignment_gb, mem_gb)
    points = []
    for a, n in enumerate(ns):
        mean, std = _mean_std(vals[a * runs:(a + 1) * runs])
        points.append({"n": int(n), "runs": runs, "mean": mean, "std": std})
    return {"seed": seed, "runs": runs, "points": points}


# ---------------------------------------------------------------- Fig. 9, Table I

def connected(points: np.ndarray, r_comm: float) -> bool:
    """Is G(0) connected? Same answer as :func:`~robotic_networks.connectivity.is_connected`.

    Fast exit for dense inputs, after Lemma 5's argument: cut Q into squares of
    side below ``r_comm / sqrt(5)``. Robots in one square or in two
    side-adjacent squares are within ``r_comm`` of each other, so if the
    occupied squares form one side-connected region, G(0) is connected.
    We try this only when every robot lies in Q = [0, 1]^2 and there are at
    most about 4n squares (with fewer robots it cannot pay off). Otherwise,
    or if the test fails, we run the exact check.
    """
    _check_radius(r_comm, "r_comm")
    pts = as_points(points)
    n = len(pts)
    if n <= 1:
        return True
    side = bounds.SQRT5 / r_comm if r_comm > 0 else math.inf  # also catches NaN
    if side < 2 * math.sqrt(n) and bool(np.all((pts >= 0) & (pts <= 1))):
        b = math.floor(side) + 1
        ij = np.minimum((pts * b).astype(np.int64), b - 1)  # x = 1 joins the last square
        occupied = np.zeros((b, b), dtype=bool)
        occupied[ij[:, 0], ij[:, 1]] = True
        if ndimage.label(occupied)[1] == 1:  # default structure: side adjacency
            return True
    return is_connected(pts, r_comm)


def _count_connected(n, r_comm, seed, start, stop) -> int:
    tag = int(round(r_comm * 1e6))
    return sum(connected(np.random.default_rng([seed, tag, n, t]).random((n, 2)), r_comm)
               for t in range(start, stop))


def _connectivity_tasks(cases, trials, seed, work=2_000_000):
    """Split each ``(n, r_comm)`` case into chunks of about ``work`` random points."""
    tasks, owner = [], []
    for c, (n, r) in enumerate(cases):
        step = max(1, min(trials, work // max(n, 1)))
        for start in range(0, trials, step):
            tasks.append((n, r, seed, start, min(trials, start + step)))
            owner.append(c)
    return tasks, owner


def connectivity_rates(cases, trials: int, seed: int, workers=None, mem_gb=None) -> list:
    """Fraction of ``trials`` random placements with a connected G(0), per ``(n, r_comm)``."""
    cases = [(int(n), float(r)) for n, r in cases]
    tasks, owner = _connectivity_tasks(cases, trials, seed)
    hits = [0] * len(cases)
    for c, h in zip(owner, _pmap(_count_connected, tasks, workers, _points_gb, mem_gb)):
        hits[c] += h
    return [h / trials for h in hits]


def fig9_n(r_comm: float, k: int) -> int:
    """Fig. 9's abscissa: n = k (-log r_comm) / r_comm^2, rounded."""
    return int(round(k * -math.log(r_comm) / r_comm ** 2))


def fig9(r_values=R_CONNECT, ks=range(1, 7), trials: int = 1000, seed: int = 9, workers=None,
         mem_gb=None) -> dict:
    """Fig. 9: fraction of ``trials`` placements of n robots with a connected G(0)."""
    cases = [(fig9_n(r, k), r) for r in r_values for k in ks]
    rates = connectivity_rates(cases, trials, seed, workers, mem_gb)
    keys = [(r, k) for r in r_values for k in ks]
    points = [{"r_comm": r, "k": int(k), "n": n, "trials": trials, "connected": p}
              for (r, k), (n, _), p in zip(keys, cases, rates)]
    return {"seed": seed, "trials": trials, "points": points}


TABLE1_COLUMNS = {
    "eq4": "eq. (4) (Penrose), larger root, rounded up",
    "eq7": "eq. (7) with eps = 1 - prob, rounded up",
    "eq7_side_r": "ceil(1/r)^2 log(ceil(1/r)^2 / (1 - prob)), rounded up: eq. (7) with squares of side r",
}


def table1_n(prob: float, r_comm: float) -> dict:
    """Robot counts behind one entry of Table I (see :data:`TABLE1_COLUMNS`)."""
    m = math.ceil(1.0 / r_comm) ** 2
    return {"eq4": math.ceil(bounds.penrose_n(r_comm, prob)),
            "eq7": math.ceil(bounds.lemma5_n(r_comm, 1.0 - prob)),
            "eq7_side_r": math.ceil(m * math.log(m / (1.0 - prob)))}


def table1(probs=PROBS, r_values=R_CONNECT, trials: int = 1000, seed: int = 1, workers=None,
           mem_gb=None) -> dict:
    """Table I: the probability that G(0) is connected with n from eq. (4) and from eq. (7)."""
    counts = {(p, r): table1_n(p, r) for p in probs for r in r_values}
    cases = sorted({(n, r) for (p, r), c in counts.items() for n in c.values()})
    rate = dict(zip(cases, connectivity_rates(cases, trials, seed, workers, mem_gb)))
    rows = [{"prob": p, "r_comm": r,
             **{col: {"n": n, "connected": rate[(n, r)]} for col, n in counts[(p, r)].items()}}
            for p in probs for r in r_values]
    return {"seed": seed, "trials": trials, "columns": TABLE1_COLUMNS, "rows": rows}


# ---------------------------------------------------------------- Figs. 10-17

def strategy3_relay(inst: Instance, r_comm: float) -> tuple:
    """Strategy 3 apart from its assignment: (relay distance, start time of each robot).

    Strategy 3 assigns optimally, so ``D_n = D*_n + relay`` and
    ``T_n = sum(start) + D*_n``. This lets one optimal assignment serve every
    ``r_comm``; :func:`~robotic_networks.strategies.strategy3` gives the same plan.
    """
    s = _strategies
    b = s._comm_cells(r_comm)
    cell_of, members = s._cells(inst, b)
    needs = np.ones(inst.n, dtype=bool)
    anchors = s._anchors(members, needs)
    rr = s._round_over(inst, (0, 0), b, (0.0, 0.0, 1.0), cell_of, members, anchors, needs, r_comm, 0.0)
    start = np.array([s._learned(rr, i, cell_of[i]) for i in range(inst.n)], dtype=float)
    return 2.0 * rr.relay_distance, start


def strategy_case(n: int, i: int, seed: int, r_values=R_STRATEGY, picks=PICKS) -> dict:
    """Every strategy of Section VII-B on instance ``(n, i)``.

    ``D`` and ``T`` are keyed by ``s3``, ``s4_<pick>``, ``s5_<pick>``,
    ``s2two_<pick>`` (levels ``[1, b]``) and ``s2three_<pick>`` (levels
    ``[1, sqrt(b), b]``). Strategy 2 moves robots straight to their targets, so
    its ``D`` is the assignment cost of Strategy 4 or 5.
    """
    inst = instance(n, i, seed)
    d_star = optimal_assignment(inst.robots, inst.targets)[1]
    out = {"n": n, "instance": i, "D_star": d_star, "by_r": {}}
    for r in r_values:
        b = cells_per_side_comm(r)
        relay, start = strategy3_relay(inst, r)
        D = {"s3": d_star + relay}
        T = {"s3": float(start.sum()) + d_star}
        for pick in picks:
            p4 = _strategies.strategy4(inst, r, pick)
            D[f"s4_{pick}"], T[f"s4_{pick}"] = p4.D, p4.T
            D[f"s2two_{pick}"] = p4.assignment_cost
            if math.isqrt(b) ** 2 == b:
                p5 = _strategies.strategy5(inst, r, pick)
                D[f"s5_{pick}"], T[f"s5_{pick}"] = p5.D, p5.T
                D[f"s2three_{pick}"] = p5.assignment_cost
        out["by_r"][f"{r:g}"] = {"b": b, "D": D, "T": T}
    return out


def summarize(records: list) -> dict:
    """Mean and sample std over instances of D_n/D*_n and of T_n(i)/T_n(3), per r_comm and n."""
    ns = sorted({rec["n"] for rec in records})
    out = {}
    for rk in records[0]["by_r"]:
        D_keys = list(records[0]["by_r"][rk]["D"])
        T_keys = [k for k in records[0]["by_r"][rk]["T"] if k != "s3"]
        entry = {"b": records[0]["by_r"][rk]["b"], "D_ratio": {}, "T_ratio": {}}
        for kind, keys in (("D_ratio", D_keys), ("T_ratio", T_keys)):
            for key in keys:
                means, stds = [], []
                for n in ns:
                    rows = [rec for rec in records if rec["n"] == n]
                    if kind == "D_ratio":
                        v = [rec["by_r"][rk]["D"][key] / rec["D_star"] for rec in rows]
                    else:
                        v = [rec["by_r"][rk]["T"][key] / rec["by_r"][rk]["T"]["s3"] for rec in rows]
                    m, s = _mean_std(v)
                    means.append(m)
                    stds.append(s)
                entry[kind][key] = {"mean": means, "std": stds}
        out[rk] = entry
    return {"n": ns, "by_r": out}


def strategies(ns=N_STRATEGY, r_values=R_STRATEGY, instances: int = 10, seed: int = 10, picks=PICKS,
               workers=None, mem_gb=None) -> dict:
    """Figs. 10-17: Strategies 2-5 on ``instances`` instances per n, shared across strategies."""
    tasks = [(n, i, seed, tuple(r_values), tuple(picks)) for n in ns for i in range(instances)]
    records = _pmap(strategy_case, tasks, workers, _assignment_gb, mem_gb)
    return {"seed": seed, "instances": instances, "r_comm": list(r_values), "picks": list(picks),
            "summary": summarize(records), "records": records}


# ---------------------------------------------------------------- Table II

def _seconds(fn, *args, min_time: float = 0.2) -> float:
    """Fastest of repeated calls; short calls repeat until ``min_time`` has passed."""
    best, total = float("inf"), 0.0
    while total < min_time:
        t = time.perf_counter()
        fn(*args)
        dt = time.perf_counter() - t
        best, total = min(best, dt), total + dt
        if dt >= min_time:
            break
    return best


def table2(ns=N_STRATEGY, r_values=R_STRATEGY, instances: int = 3, seed: int = 10, pick: str = "first") -> dict:
    """Table II: seconds spent computing the assignment, one job at a time (no pool).

    Strategy 3 solves one n x n optimal assignment; Strategy 4 is the
    hierarchical assignment with levels ``[1, b]`` and Strategy 5 with
    ``[1, sqrt(b), b]``. The relay simulation is not timed. Each entry is the
    median over ``instances`` of the instances used by :func:`strategies`.
    """
    rows = []
    for n in ns:
        t3, t4, t5 = [], {f"{r:g}": [] for r in r_values}, {f"{r:g}": [] for r in r_values}
        for i in range(instances):
            inst = instance(n, i, seed)
            x, y = inst.robots, inst.targets
            t3.append(_seconds(optimal_assignment, x, y))
            for r in r_values:
                b = cells_per_side_comm(r)
                k = math.isqrt(b)
                t4[f"{r:g}"].append(_seconds(hierarchical_assignment, x, y, [1, b], pick))
                if k * k == b:
                    t5[f"{r:g}"].append(_seconds(hierarchical_assignment, x, y, [1, k, b], pick))
        rows.append({"n": n, "s3": float(np.median(t3)),
                     "s4": {rk: float(np.median(v)) for rk, v in t4.items() if v},
                     "s5": {rk: float(np.median(v)) for rk, v in t5.items() if v}})
    return {"seed": seed, "instances": instances, "pick": pick, "r_comm": list(r_values), "rows": rows}
