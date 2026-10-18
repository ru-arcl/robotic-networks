#!/usr/bin/env python3
"""Reproduce the items of docs/notes: where our three papers are wrong, ambiguous, or need a precise reading.

    python docs/notes/reproduce.py                 # every item, fast (25 s with 8 processes, 100 s with one)
    python docs/notes/reproduce.py waittime pnorm  # some items
    python docs/notes/reproduce.py --full          # more seeds and larger n (2-3 minutes with 8 processes)
    python docs/notes/reproduce.py --list          # item names and where they are discussed

Run it from a checkout, with the package installed (``pip install .``) or with
``PYTHONPATH=src``. Every item prints the paper's value next to ours. All random
draws are seeded, so the output does not change between runs.

Papers: J. Yu, S.-J. Chung, P. G. Voulgaris, IEEE TAC 60(2):327-341, 2015 (TAC),
and its conference versions at ICRA 2014 (pp. 1098-1105) and ISCCSP 2014
(pp. 491-496). Page numbers are those printed in the papers.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np
from scipy.optimize import linear_sum_assignment
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from scipy.spatial import cKDTree
from scipy.spatial.distance import cdist
from scipy.stats import beta as beta_dist
from scipy.stats import binom

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
try:
    import robotic_networks  # noqa: F401
except ImportError:  # a source checkout without an install
    sys.path.insert(0, str(ROOT / "src"))
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

import model1_relay as relay1  # noqa: E402
from robotic_networks import bounds, experiments  # noqa: E402
from robotic_networks.assignment import optimal_assignment  # noqa: E402
from robotic_networks.grid import row_col  # noqa: E402
from robotic_networks.hierarchical import hierarchical_assignment  # noqa: E402
from robotic_networks.strategies import strategy2, strategy3, strategy4, strategy5  # noqa: E402
from robotic_networks.sweep import polyline_length, sweep_route  # noqa: E402

RESULTS = ROOT / "docs" / "results"
PAPER = json.loads((RESULTS / "paper_values.json").read_text())
# Items that docs/results also reports use its instances: these are the seeds its JSON records.
SEED_STRATEGIES = json.loads((RESULTS / "strategies.json").read_text())["results"]["seed"]
SEED_FIG6 = json.loads((RESULTS / "fig6.json").read_text())["results"]["seed"]
R_STRATEGY = (0.16, 0.09, 0.057, 0.04)  # Sec. VII-B: b = 9, 16, 25, 36
R_CONNECT = (0.2, 0.1, 0.05, 0.02, 0.01)  # Sec. VII-A
PROBS = (0.1, 0.5, 0.9, 0.99)
FULL = False
WORKERS = max(1, min(8, os.cpu_count() or 1))

ITEMS: dict = {}


def item(name: str, note: str, title: str):
    def deco(fn):
        ITEMS[name] = (note, title, fn)
        return fn
    return deco


# ---------------------------------------------------------------- helpers

def show(header, rows) -> None:
    """Print a small aligned table."""
    rows = [[_fmt(v) for v in r] for r in rows]
    w = [max(len(str(h)), *(len(r[i]) for r in rows)) for i, h in enumerate(header)]
    print("  " + "  ".join(str(h).rjust(w[i]) for i, h in enumerate(header)))
    for r in rows:
        print("  " + "  ".join(v.rjust(w[i]) for i, v in enumerate(r)))


def _fmt(v) -> str:
    if isinstance(v, (bool, np.bool_)):
        return "yes" if v else "no"
    if isinstance(v, (float, np.floating)):
        if math.isnan(v):
            return "-"
        a = abs(v)
        if a != 0 and (a < 1e-3 or a >= 1e6):
            return f"{v:.3g}"
        return f"{v:.4f}" if a < 10 else f"{v:.1f}"
    return str(v)


def pmap(fn, tasks):
    if WORKERS <= 1 or len(tasks) < 4:
        return [fn(t) for t in tasks]
    with ProcessPoolExecutor(WORKERS) as ex:
        return list(ex.map(fn, tasks, chunksize=max(1, len(tasks) // (4 * WORKERS))))


def paper_series(fig: str, r: float) -> dict:
    """{n: value} of one series of a Section VII figure (docs/results/paper_values.json)."""
    d = PAPER[fig]
    return dict(zip(d["n"], d["mean"][str(r)]))


def b_of(r: float) -> int:
    return math.ceil(math.sqrt(2.0) / r)


def dstar(n: int, i: int, seed: int = 7) -> float:
    inst = experiments.instance(n, i, seed)
    return optimal_assignment(inst.robots, inst.targets)[1]


def _dstar_task(args):
    return dstar(*args)


def mean_dstar(n: int, runs: int, seed: int = 7) -> float:
    return float(np.mean(pmap(_dstar_task, [(n, i, seed) for i in range(runs)])))


def binom_pmf(n: int, p: float) -> np.ndarray:
    hi = min(n, int(n * p + 12 * math.sqrt(n * p * (1 - p)) + 20))
    return binom.pmf(np.arange(hi + 1), n, p)


def mean_abs_diff(n: int, p: float) -> float:
    """E|R - T| for independent R, T ~ Bin(n, p)."""
    f = binom_pmf(n, p)
    d = np.convolve(f, f[::-1])
    return float((np.abs(np.arange(-(len(f) - 1), len(f))) * d).sum())


def expected_unmatched(n: int, m: int) -> float:
    """Exact E[robots not matched inside m equal squares] = (m/2) E|R - T| (Lemma 14)."""
    return m / 2 * mean_abs_diff(n, 1.0 / m)


def mean_min_cubed(n: int, p: float) -> float:
    """E[min(R, T)^3] for independent R, T ~ Bin(n, p): the size^3 of one local assignment."""
    f = binom_pmf(n, p)
    k = np.arange(len(f))
    return float(f @ (np.minimum.outer(k, k) ** 3.0) @ f)


def cell_index(P: np.ndarray, b: int) -> np.ndarray:
    r, c = row_col(P, b)
    return r * b + c


def surplus(robots: np.ndarray, targets: np.ndarray, b: int) -> np.ndarray:
    """S_i = (#robots - #targets) in each of the b x b squares."""
    m = b * b
    return (np.bincount(cell_index(robots, b), minlength=m)
            - np.bincount(cell_index(targets, b), minlength=m))


def components(P: np.ndarray, r: float, torus: bool = False) -> int:
    n = len(P)
    tree = cKDTree(P, boxsize=1.0) if torus else cKDTree(P)
    pr = tree.query_pairs(r, output_type="ndarray")
    A = coo_matrix((np.ones(len(pr)), (pr[:, 0], pr[:, 1])), shape=(n, n))
    return connected_components(A, directed=False)[0]


def strategy2_variant(robots, targets, levels, strict=False, cost_p=1.0, pick="first"):
    """A compact Strategy 2 (TAC p. 334 box) with two switches the package does not offer.

    ``strict=True`` uses the ISCCSP tests ``n_a > n_g > 0`` / ``n_g > n_a > 0``.
    ``cost_p`` matches with cost ||x - y||^p (Sec. VIII); ``pick`` is "first" or "optimal".
    Returns (perm with -1 for unassigned robots, total cost sum ||x - y||^p).
    """
    n = len(robots)
    perm = np.full(n, -1)
    t_used = np.zeros(n, dtype=bool)
    fine = levels[-1]
    rr, rc = row_col(robots, fine)
    tr, tc = row_col(targets, fine)
    for b in reversed(levels):
        k = fine // b
        rcell = (rr // k) * b + rc // k
        tcell = (tr // k) * b + tc // k
        for cell in range(b * b):
            ri = np.flatnonzero((perm < 0) & (rcell == cell))
            ti = np.flatnonzero(~t_used & (tcell == cell))
            na, ng = len(ri), len(ti)
            go = (na > ng > 0 or ng > na > 0) if strict else (na > 0 and ng > 0)
            if not go:
                continue
            if pick == "first":
                q = min(na, ng)
                ri, ti = ri[:q], ti[:q]
            C = cdist(robots[ri], targets[ti]) ** cost_p
            a, g = linear_sum_assignment(C)
            perm[ri[a]] = ti[g]
            t_used[ti[g]] = True
    ok = perm >= 0
    cost = float((np.linalg.norm(robots[ok] - targets[perm[ok]], axis=1) ** cost_p).sum())
    return perm, cost


def optimal_cost_p(robots, targets, p) -> float:
    C = cdist(robots, targets) ** p
    a, g = linear_sum_assignment(C)
    return float(C[a, g].sum())


# ================================================================ 01 rendezvous protocol

def _relay_task(args):
    n, r, seed, wait, handover = args
    x = relay1.random_run(n, r, seed, wait, handover)
    return dict(n=n, r=r, wait=wait, handover=handover, complete=x.complete, empty=x.center_empty,
                t_all=x.t_all, forward=x.forward, b=x.b)


def relay_batch(configs, seeds, variants):
    tasks = [(n, r, s, w, h) for r, n in configs for (w, h) in variants for s in range(seeds)]
    return pmap(_relay_task, tasks)


@item("waittime", "01-rendezvous-protocol.md#1-strategy-3-waittime-is-inverted",
      "Strategy 3: waitTime is inverted")
def waittime():
    b = 9
    c = math.ceil(b / 2)
    print(f"b = {b} (r_comm = 0.16), middle row c = {c}; row 1 is the top row (Fig. 7: q_2,5 is row 2, column 5)")
    print("Timeouts of the representatives (units of time). Paper: |c - i|/b and 1/2 + |c - j|/b."
          " Ours: (i-1)/b, (b-i)/b and 1/2 + (j-1)/b, 1/2 + (b-j)/b.")
    show(["row i", "paper (printed)", "ours (corrected)"],
         [[i, relay1.wait_time(i, 1, b, "printed"), relay1.wait_time(i, 1, b, "corrected")]
          for i in range(1, b + 1) if i != c])
    show(["middle-row column j", "paper (printed)", "ours (corrected)"],
         [[j, relay1.wait_time(c, j, b, "printed"), relay1.wait_time(c, j, b, "corrected")]
          for j in range(1, b + 1) if j != c])
    print("\nOne-column counterexample (docs/notes/model1_relay.py COUNTEREXAMPLE, Communication Model 1):")
    rows = []
    for wait in ("printed", "corrected"):
        res, names = relay1.run_example(relay1.COUNTEREXAMPLE, wait=wait)
        rows.append([wait, res.complete, [names[k] for k in res.missing] or "-", res.t_all])
    show(["waitTime", "center learns all of X^0", "never learned", "at t"], rows)
    seeds = 100 if FULL else 20
    configs = ([(0.16, 40), (0.09, 100), (0.057, 200), (0.057, 400), (0.04, 500), (0.04, 1000)] if FULL
               else [(0.09, 100), (0.057, 200), (0.04, 500)])
    out = relay_batch(configs, seeds, [("printed", "fixed"), ("corrected", "fixed")])
    print(f"\nRandom robots, {seeds} seeds per row (handover rule 'fixed' for both, so only waitTime differs)."
          "\nPaper: correct by construction, outbound relay distance <= b + 1 (half of 2b + 2).")
    rows = []
    for r, n in configs:
        g = {w: [o for o in out if o["r"] == r and o["n"] == n and o["wait"] == w] for w in ("printed", "corrected")}
        b = g["printed"][0]["b"]
        rows.append([r, n, b, np.mean([o["complete"] for o in g["printed"]]),
                     np.mean([o["complete"] for o in g["corrected"]]),
                     np.mean([o["forward"] for o in g["printed"]]), np.mean([o["forward"] for o in g["corrected"]]),
                     b + 1, np.mean([o["forward"] > b + 1 for o in g["printed"]])])
    show(["r_comm", "n", "b", "P(all) printed", "P(all) corrected", "outbound printed", "outbound corrected",
          "b+1", "P(printed > b+1)"], rows)


@item("empty-squares", "01-rendezvous-protocol.md#2-empty-middle-row-and-center-squares",
      "Strategy 3: empty middle-row and center squares")
def empty_squares():
    ns = (100, 200, 500, 1000, 2000)
    print("P(q_c,c empty) = (1 - 1/m)^n on the paper's grid (Sec. VII-B). The box (line 8) needs a robot there.")
    show(["m \\ n", *ns], [[b_of(r) ** 2, *[(1 - 1 / b_of(r) ** 2) ** n for n in ns]] for r in R_STRATEGY])
    print("Expected number of empty middle-row squares, b (1 - 1/m)^n:")
    show(["b \\ n", *ns], [[b_of(r), *[b_of(r) * (1 - 1 / b_of(r) ** 2) ** n for n in ns]] for r in R_STRATEGY])
    print("Strategy 4 relays only unmatched robots; P(no unmatched robot in q_c,c) = (1 + P(R = T))/2 > 1/2:")
    rows = []
    for r in R_STRATEGY:
        m = b_of(r) ** 2
        rows.append([m, *[(1 + float((binom_pmf(n, 1 / m) ** 2).sum())) / 2 for n in ns]])
    show(["m \\ n", *ns], rows)
    print("\nEmpty middle-row square between two carriers (model1_relay.EMPTY_MIDDLE, corrected waitTime):")
    rows = []
    for ho in ("literal", "fixed"):
        res, names = relay1.run_example(relay1.EMPTY_MIDDLE, wait="corrected", handover=ho)
        rows.append([ho, res.complete, [names[k] for k in res.missing] or "-",
                     {names[k]: (round(p[0], 3), round(p[1], 3)) for k, p in res.stops.items() if names[k] in "TB"}])
    show(["handover", "center learns all", "never learned", "where T and B stop"], rows)
    seeds = 200 if FULL else 60
    configs = [(0.16, 40), (0.09, 100), (0.057, 200), (0.04, 500)] if FULL else [(0.09, 100), (0.04, 500)]
    out = relay_batch(configs, seeds, [("corrected", "literal"), ("corrected", "fixed")])
    print(f"\nRandom robots, corrected waitTime, {seeds} seeds per row:")
    rows = []
    for r, n in configs:
        lit = [o for o in out if o["r"] == r and o["n"] == n and o["handover"] == "literal"]
        fix = [o for o in out if o["r"] == r and o["n"] == n and o["handover"] == "fixed"]
        occ = [o for o in lit if not o["empty"]]
        rows.append([r, n, np.mean([o["empty"] for o in lit]), np.mean([o["complete"] for o in lit]),
                     np.mean([o["complete"] for o in occ]) if occ else math.nan,
                     np.mean([o["complete"] for o in fix])])
    show(["r_comm", "n", "P(center empty)", "literal: P(all)", "literal: P(all | center occupied)",
          "fixed: P(all)"], rows)


@item("sigma-time", "01-rendezvous-protocol.md#3-when-the-center-computes-sigma",
      "Strategy 3: when the center computes sigma")
def sigma_time():
    print("Paper: line 8 gives no time; the prose says the center assigns once it knows all of X^0.")
    print("Ours: with corrected timeouts every representative has left by 1/2 + max(c-1, b-c)/b:")
    show(["b", "deadline"], [[b, relay1.sigma_deadline(b)] for b in (9, 16, 25, 36)])
    seeds = 400 if FULL else 100
    out = relay_batch([(0.16, 40)], seeds, [("printed", "fixed"), ("corrected", "fixed")])
    dl = relay1.sigma_deadline(9)
    rows = []
    for w in ("printed", "corrected"):
        g = [o for o in out if o["wait"] == w]
        ok = [o["t_all"] for o in g if o["complete"]]
        rows.append([w, len(g), np.mean([o["complete"] for o in g]), max(ok),
                     np.mean([t > dl + 1e-9 for t in ok])])
    print(f"r_comm = 0.16, n = 40, {seeds} seeds (deadline {dl:.3f}):")
    show(["waitTime", "runs", "P(center learns all)", "latest t_all", "P(after deadline)"], rows)


def _relay3_task(args):
    n, i, r = args
    inst = experiments.instance(n, i, 31)
    return experiments.strategy3_relay(inst, r)[0]


@item("relay-bound", "01-rendezvous-protocol.md#4-the-2b--2-bound-holds-surely",
      "Strategy 3: D_n < D*_n + 2b + 2 holds surely, with 2b - 2/b")
def relay_bound():
    runs = 20 if FULL else 5
    ns = (100, 200, 500, 1000)
    tasks = [(n, i, r) for r in R_STRATEGY for n in ns for i in range(runs)]
    vals = pmap(_relay3_task, tasks)
    rows = []
    for r in R_STRATEGY:
        b = b_of(r)
        mine = [v for (n, i, rr), v in zip(tasks, vals) if rr == r]
        rows.append([r, b, 2 * b + 2, 2 * (b - 1 / b), max(mine), np.mean(mine)])
    print(f"Relay distance D_n - (assignment cost) of our Strategy 3 (package), n in {ns}, {runs} instances each.")
    print("Paper: 'in expectation, D_n < D*_n + 2b + 2'. Sharp bound for the corrected protocol: 2(b - 1/b), surely.")
    show(["r_comm", "b", "paper 2b+2", "sharp 2(b-1/b)", "ours max", "ours mean"], rows)
    print("With the printed waitTime the outbound distance alone exceeds b + 1 (see 'waittime').")


@item("deficit", "01-rendezvous-protocol.md#5-strategy-4-nobody-reports-the-deficit-squares",
      "Strategy 4: nobody reports the deficit squares")
def deficit():
    runs = 50 if FULL else 20
    rows = []
    for n, r in ((1000, 0.16), (1000, 0.04), (10000, 0.16)):
        b = b_of(r)
        stats = []
        for i in range(runs):
            inst = experiments.instance(n, i, 41)
            h = hierarchical_assignment(inst.robots, inst.targets, [1, b])
            un_r = cell_index(inst.robots[h.level < 2], b)
            open_t = cell_index(inst.targets[np.isin(np.arange(n), h.perm[h.level < 2])], b)
            has_r = np.bincount(cell_index(inst.robots, b), minlength=b * b) > 0
            open_cells = np.unique(open_t)
            stats.append([len(un_r), len(open_t), len(np.intersect1d(open_cells, un_r)),
                          int(has_r[open_cells].sum()), int((~has_r[open_cells]).sum())])
        s = np.mean(stats, axis=0)
        rows.append([n, b * b, s[0], s[1], s[2], s[3], s[4]])
    print("After local matching (levels [1, b], first-n_g rule), means over instances:")
    show(["n", "m", "unmatched robots", "open targets", "open-target squares with an unmatched robot",
          "open-target squares with robots", "open-target squares with no robot"], rows)
    print("Paper: 'The robots that are not matched to targets then carry out Strategy 3.' No robot of those squares relays.")
    extra = []
    for n, r in ((1000, 0.16), (1000, 0.04)):
        inst = experiments.instance(n, 0, 41)
        p = strategy4(inst, r)
        held = sum(1 for a in p.meta["anchors"].values() if p.meta["level"][a] == 2)
        extra.append([n, b_of(r) ** 2, held, int(np.isin(np.arange(n), p.perm).all())])
    print("Ours (package): one anchor per non-empty square, a matched robot if needed, which postpones its trip.")
    show(["n", "m", "matched robots held back as anchors", "every robot assigned"], extra)


def _s5_task(args):
    n, i, r = args
    inst = experiments.instance(n, i, 51)
    return float(strategy5(inst, r).relay_distance.sum())


@item("cor19", "01-rendezvous-protocol.md#6-corollary-19-the-overhead-term-is-not-derived",
      "Corollary 19: the overhead 4 sqrt(m) + 2 is not derived")
def cor19():
    runs = 10 if FULL else 3
    tasks = [(n, i, r) for r in R_STRATEGY for n in (100, 500, 2000) for i in range(runs)]
    vals = pmap(_s5_task, tasks)
    rows = []
    for r in R_STRATEGY:
        b = b_of(r)
        k = math.isqrt(b)
        mine = [v for (n, i, rr), v in zip(tasks, vals) if rr == r]
        rows.append([b * b, 4 * b + 2, 4 * b + 2 * k + 2, 4 * b - 2 - 2 / b, 2 * b + 4 * k + 2, max(mine)])
    print("Relay overhead of Strategy 5 (middle-level rounds, then one round on the fine grid).")
    print("Paper (22): 4 sqrt(m) + 2. Per-round 2g+2 (the paper's Strategy 3 count): 4 sqrt(m) + 2 m^(1/4) + 2.")
    print("Per-round 2L(g - 1/g) (sharp): 4 sqrt(m) - 2 - 2/sqrt(m). Top round on the middle grid instead:"
          " 2 sqrt(m) + 4 m^(1/4) + 2.")
    show(["m", "paper (22)", "2g+2 per round", "sharp per round", "top on middle grid", "ours max (package)"], rows)


@item("sweep", "01-rendezvous-protocol.md#7-the-sweep-for-a-small-sensing-radius",
      "Sec. VI-C: the sweep for small r_sense")
def sweep():
    rows = []
    for r in (0.25, 0.24, 0.2, 0.1, 0.05):
        k = math.ceil(1 / (2 * r))
        h = 1 / k
        rows.append([r, k, k - 1 / k, h / math.sqrt(2), h / math.sqrt(2) <= r, k + 1 - 1 / k, h / 2])
    print("One pass with k = ceil(1/(2r)) strips. Center-to-center path (x from h/2 to 1-h/2) vs edge-to-edge.")
    show(["r", "k", "center path length", "its corner gap", "covers?", "edge-to-edge length", "its gap"], rows)
    rs, rc = 0.05, 0.16
    ks, kc = math.ceil(1 / (2 * rs)), math.ceil(1 / (2 * rc))
    inst = experiments.instance(500, 0, 61)
    _, route = sweep_route(inst.robots, rs, rc)
    print(f"\nr_sense = {rs}, r_comm = {rc}: paper (TAC 'about', ICRA 'at most') 2k_s + k_c = {2 * ks + kc};"
          f" two center-path passes + one = {2 * (ks - 1 / ks) + kc - 1 / kc:.2f} (misses corners);"
          f" edge-to-edge {2 * (ks + 1 - 1 / ks) + kc + 1 - 1 / kc:.2f};"
          f" our route incl. trips to and from the sweeper {polyline_length(route):.2f}")
    rows = []
    for n in ((500, 1000, 2000, 4000) if FULL else (500, 1000, 2000)):
        inst = experiments.instance(n, 0, 61)
        p = strategy3(inst, 0.16, r_sense=rs)
        t_go = float(p.start.min())
        tstar = p.meta["optimal_cost"]
        rows.append([n, f"{t_go:.3f}", p.T, tstar, p.T / tstar, n * t_go / tstar])
    print("Strategy 3 with the sweep (package): nobody leaves before t_go, so T_n >= n t_go + T*_n.")
    print("Paper: 'we can then effectively assume r_sense >= sqrt(2)' (true for D_n, not for T_n).")
    show(["n", "t_go", "T_n", "T*_n = D*_n", "T_n / T*_n", "n t_go / T*_n"], rows)


# ================================================================ 02 published numbers

def _s3_ratios_task(args):
    """D_n/D*_n of our Strategy 3 at every r of Sec. VII-B, on instance (n, i) of docs/results."""
    n, i = args
    inst = experiments.instance(n, i, SEED_STRATEGIES)
    d = optimal_assignment(inst.robots, inst.targets)[1]
    return [1 + experiments.strategy3_relay(inst, r)[0] / d for r in R_STRATEGY]


@item("fig10-bound", "02-published-numbers.md#1-figs-10-11-and-13-break-our-own-overhead-bounds",
      "Figs. 10, 11, 13 vs the overhead bounds")
def fig10_bound():
    runs = 100 if FULL else 20
    ns = (100, 200, 500)
    ds = {n: mean_dstar(n, runs) for n in ns}
    print(f"E[D*_n] from {runs} exact assignments: " + ", ".join(f"n = {n}: {ds[n]:.2f}" for n in ns))
    inst_runs = 10 if FULL else 3
    tasks = [(n, i) for n in ns for i in range(inst_runs)]
    s3 = dict(zip(tasks, pmap(_s3_ratios_task, tasks)))
    rows = []
    for a, r in enumerate(R_STRATEGY):
        b = b_of(r)
        f = {fig: paper_series(fig, r) for fig in ("fig10", "fig11", "fig13", "fig14", "fig15")}
        for n in ns:
            ours = np.mean([s3[(n, i)][a] for i in range(inst_runs)])
            rows.append([b * b, n, f["fig10"][n], (f["fig10"][n] - 1) * ds[n], 2 * b + 2, ours,
                         (f["fig11"][n] - f["fig14"][n]) * ds[n], 2 * b + 2,
                         (f["fig13"][n] - f["fig15"][n]) * ds[n], 4 * b + 2])
    print("Implied overhead = (ratio - 1) E[D*_n]. Strategy 4: (Fig. 11 - Fig. 14) E[D*_n]; Strategy 5: (Fig. 13 - Fig. 15) E[D*_n].")
    print(f"Our S3 ratio: mean D_n/D*_n over the first {inst_runs} instances of docs/results/strategies.json"
          f" (seed {SEED_STRATEGIES}).")
    show(["m", "n", "Fig.10", "S3 implied", "2b+2", "our S3 ratio", "S4 implied", "2sqrt(m)+2",
          "S5 implied", "4sqrt(m)+2"], rows)
    seeds = 100 if FULL else 20
    out = relay_batch([(0.04, 100), (0.04, 200)], seeds, [("printed", "fixed")])
    print(f"Even the printed waitTime does not explain it. Model-1 simulator, printed timeouts, m = 1296, {seeds} seeds:"
          " round-trip relay 2 x outbound = " + ", ".join(
              f"{2 * np.mean([o['forward'] for o in out if o['n'] == n]):.1f} at n = {n}" for n in (100, 200))
          + " (Fig. 10 implies the values in the 'S3 implied' column).")


def _s245_task(args):
    n, i, r = args
    inst = experiments.instance(n, i, SEED_STRATEGIES)
    b = b_of(r)
    k = math.isqrt(b)
    d = optimal_assignment(inst.robots, inst.targets)[1]
    out = {}
    for pick in ("first", "optimal"):
        out[pick] = [strategy4(inst, r, pick).D / d, strategy2(inst, [1, b], pick).D / d,
                     strategy5(inst, r, pick).D / d if k * k == b else math.nan,
                     strategy2(inst, [1, k, b], pick).D / d if k * k == b else math.nan]
    return out


@item("s4-below-s2", "02-published-numbers.md#2-strategies-4-and-5-plot-below-strategy-2",
      "Strategies 4 and 5 plot below Strategy 2")
def s4_below_s2():
    rows = []
    for r in R_STRATEGY:
        for n in (1000, 2000, 5000, 10000):
            rows.append([b_of(r) ** 2, n, paper_series("fig11", r)[n], paper_series("fig14", r)[n],
                         paper_series("fig11", r)[n] - paper_series("fig14", r)[n],
                         paper_series("fig13", r)[n], paper_series("fig15", r)[n],
                         paper_series("fig13", r)[n] - paper_series("fig15", r)[n]])
    print("Paper (same 10 instances, same partitions): Fig. 11 (S4) - Fig. 14 (S2, two levels),"
          " Fig. 13 (S5) - Fig. 15 (S2, three levels). Negative is impossible.")
    show(["m", "n", "Fig.11", "Fig.14", "S4-S2", "Fig.13", "Fig.15", "S5-S2(3 levels)"], rows)
    runs = 5 if FULL else 2
    ns = (1000, 2000) if FULL else (1000,)
    tasks = [(n, i, r) for r in R_STRATEGY for n in ns for i in range(runs)]
    res = pmap(_s245_task, tasks)
    rows = []
    for pick in ("first", "optimal"):
        for r in R_STRATEGY:
            g = [o[pick] for (n, i, rr), o in zip(tasks, res) if rr == r]
            rows.append([pick, b_of(r) ** 2, min(x[0] - x[1] for x in g), min(x[2] - x[3] for x in g)])
    print(f"Ours, rerun on the first {runs} instances of docs/results at n in {ns}: smallest D_n/D*_n difference.")
    show(["pick", "m", "min S4 - S2", "min S5 - S2(3 levels)"], rows)
    res = json.loads((RESULTS / "strategies.json").read_text())["results"]
    rows = []
    for pick in ("first", "optimal"):
        for s, s2 in (("s4", "s2two"), ("s5", "s2three")):
            single = min((rec["by_r"][rk]["D"][f"{s}_{pick}"] - rec["by_r"][rk]["D"][f"{s2}_{pick}"]) / rec["D_star"]
                         for rec in res["records"] for rk in rec["by_r"] if f"{s}_{pick}" in rec["by_r"][rk]["D"])
            curves = min(a - c for v in res["summary"]["by_r"].values() if f"{s}_{pick}" in v["D_ratio"]
                         for a, c in zip(v["D_ratio"][f"{s}_{pick}"]["mean"], v["D_ratio"][f"{s2}_{pick}"]["mean"]))
            rows.append([pick, f"{s} - {s2}", single, curves])
    print(f"All of docs/results/strategies.json ({res['instances']} instances per point, n = {res['summary']['n'][0]}"
          f" to {res['summary']['n'][-1]}): smallest difference.")
    show(["pick", "strategies", "one instance", "mean curves"], rows)


@item("table1", "02-published-numbers.md#3-table-i-the-second-entry-is-not-eq-7",
      "Table I: the second entry is not eq. (7)")
def table1():
    rs = (0.2, 0.1, 0.05) if FULL else (0.2, 0.1)
    trials = 4000 if FULL else 1000
    counts = {(p, r): experiments.table1_n(p, r) for p in PROBS for r in rs}
    cases = sorted({(c[k], r) for (p, r), c in counts.items() for k in ("eq7", "eq7_side_r")})
    rate = dict(zip(cases, experiments.connectivity_rates(cases, trials, 11, workers=WORKERS)))
    rows = []
    for r in rs:
        for p in PROBS:
            c = counts[(p, r)]
            rows.append([r, p, PAPER["table1"]["cells"][str(p)][str(r)][1], c["eq7"], rate[(c["eq7"], r)],
                         c["eq7_side_r"], rate[(c["eq7_side_r"], r)]])
    print(f"P(G(0) connected), {trials} trials. Eq. (7): n = ceil(sqrt5/r)^2 log(ceil(sqrt5/r)^2/(1-p)).")
    print("Variant: ceil(1/r)^2 log(ceil(1/r)^2/(1-p)), i.e. squares of side r.")
    show(["r", "prob", "paper", "n (7)", "P with (7)", "n variant", "P with variant"], rows)


@item("table2", "02-published-numbers.md#4-table-ii-strategy-4-at-n--5000-m--81",
      "Table II: Strategy 4 at n = 5000, m = 81")
def table2():
    a = 2756.0 / 1e12  # seconds per k^3, from Strategy 3 at n = 10000
    rows = []
    for r in R_STRATEGY:
        m = b_of(r) ** 2
        for n in (1000, 2000, 5000, 10000):
            i = PAPER["table2"]["n"].index(n)
            model = a * (m * mean_min_cubed(n, 1 / m) + expected_unmatched(n, m) ** 3)
            pv = PAPER["table2"]["s4"][str(r)][i]
            rows.append([m, n, pv, model, pv / model])
    print("Strategy 4 running time (s). Model: a (m E[min(R,T)^3] + E[U]^3), a = 2756 s / (10^4)^3 from Strategy 3.")
    show(["m", "n", "paper", "cubic model", "paper / model"], rows)
    col = PAPER["table2"]["s4"]["0.16"]
    print("Paper's m = 81 column, n = " + ", ".join(map(str, PAPER["table2"]["n"])) + ": " + ", ".join(map(str, col)))
    print("Paper n = 5000, m = 81: Strategy 4 0.02 s < Strategy 5 0.069 s, although Strategy 4 does all of"
          " Strategy 5's 81 local assignments.")


@item("speedup", "02-published-numbers.md#5-the-1000-time-speedup",
      "The 1000-time speedup")
def speedup():
    n = 10000

    def s(m):
        return n ** 3 / (n ** 3 / m ** 2 + (m * n) ** 1.5)

    print("Paper (TAC p. 337, ICRA p. 1104): n = 10000, m = 10 gives a 1000-time speedup over O(n^3).")
    show(["m", "perfect square?", "n^3 / (n^3/m^2 + (mn)^1.5)"],
         [[m, math.isqrt(m) ** 2 == m, s(m)] for m in (10, 36, 49, 56, 64, 81, 100)])
    print(f"Parallel reading (n/m)^3 + (mn)^1.5 at m = 10: {n ** 3 / ((n / 10) ** 3 + (10 * n) ** 1.5):.0f}x."
          f" Table II measures {2756 / 0.83:.0f}x at n = 10000, m = 81.")


@item("min-ratio", "02-published-numbers.md#6-as-low-as-106",
      "'can go as low as 1.06'")
def min_ratio():
    pts = []
    for fig in ("fig14", "fig15"):
        for r in R_STRATEGY:
            for n, v in paper_series(fig, r).items():
                pts.append((v, fig, b_of(r) ** 2, n))
    pts.sort()
    print("Paper text (p. 339): ratios 'can go as low as 1.06'. Plotted values below 1.07:")
    show(["D_n/D*_n", "figure", "m", "n"], [list(p) for p in pts if p[0] < 1.07])


@item("fig6", "02-published-numbers.md#7-fig-6-covers-n-up-to-1000-only",
      "Fig. 6 covers n <= 1000 only")
def fig6():
    runs = 25 if FULL else 10
    ns = (200, 500, 1000, 2000, 5000) if FULL else (200, 500, 1000)
    pf = dict(zip(PAPER["fig6"]["n"], PAPER["fig6"]["mean"]))
    rows = []
    for n in ns:
        v = [x / math.sqrt(n * math.log(n)) for x in pmap(_dstar_task, [(n, i, SEED_FIG6) for i in range(runs)])]
        rows.append([n, pf.get(n, math.nan), np.mean(v), np.std(v, ddof=1), min(v)])
    print(f"Paper: 'for 200 <= n <= 10000, 0.4 sqrt(n log n) <= D*_n <= 0.5 sqrt(n log n) on average (see Fig. 6)';"
          f" Fig. 6 stops at n = {max(PAPER['fig6']['n'])}.")
    show(["n", "Fig. 6", f"ours ({runs} runs)", "sd", "smallest run"], rows)
    print(f"These are the first {runs} instances of docs/results/fig6.json (seed {SEED_FIG6}). For n = 10000, see"
          " docs/results/README.md (Fig. 6).")


@item("tn", "02-published-numbers.md#8-how-the-completion-time-is-counted",
      "How T_n is counted (Figs. 16-17)")
def tn():
    runs = 10 if FULL else 3
    small = (100, 200, 500, 1000, 2000)
    kappa = {n: mean_dstar(n, runs, seed=9) / math.sqrt(n * math.log(n)) for n in small}
    def ed(n):
        return kappa.get(n, kappa[2000]) * math.sqrt(n * math.log(n))
    rows = []
    for r in R_STRATEGY:
        m = b_of(r) ** 2
        for n in PAPER["fig16"]["n"]:
            d = ed(n)
            t3 = 2 * n + paper_series("fig10", r)[n] * d
            t4 = paper_series("fig11", r)[n] * d + 2 * expected_unmatched(n, m)
            rows.append([m, n, paper_series("fig16", r)[n], t4 / t3,
                         (paper_series("fig17", r)[n] - paper_series("fig16", r)[n]) * t3, 2 * math.sqrt(m)])
    print("A model that charges every waiting robot 2 time units: T_n(3) = 2n + D_n(3), T_n(4) = D_n(4) + 2 E[U] (U = robots not matched"
          " locally), D_n from Figs. 10-11 times E[D*_n] (exact for n <= 2000, scaled above).")
    print("Paper remark after Cor. 19: Strategy 5 increases T_n by 'approximately 2 sqrt(m)'.")
    show(["m", "n", "Fig. 16", "model T4/T3", "implied T5 - T4", "2 sqrt(m)"], rows)


@item("fig14-small-n", "02-published-numbers.md#9-fig-14-at-n--100",
      "Fig. 14 at n = 100")
def fig14_small_n():
    runs = 300 if FULL else 50
    rows = []
    for r in R_STRATEGY:
        b = b_of(r)
        vals = {"first": [], "optimal": []}
        loc = []
        for i in range(runs):
            inst = experiments.instance(100, i, 81)
            d = optimal_assignment(inst.robots, inst.targets)[1]
            for pick in vals:
                h = hierarchical_assignment(inst.robots, inst.targets, [1, b], pick)
                vals[pick].append(h.cost / d)
            loc.append(h.matched_by_level[-1] / 100)
        rows.append([b * b, paper_series("fig14", r)[100], np.mean(vals["first"]), max(vals["first"]),
                     np.mean(vals["optimal"]), np.mean(loc)])
    print(f"Two-level Strategy 2 at n = 100, {runs} instances:")
    show(["m", "Fig. 14", "ours first", "max first", "ours optimal", "share matched locally"], rows)


@item("sec7a", "02-published-numbers.md#10-fairly-tight-and-why-4-underestimates",
      "Sec. VII-A: 'fairly tight' and why (4) underestimates")
def sec7a():
    rows = []
    for r in R_CONNECT:
        base = -math.log(r) / r ** 2
        rows.append([r, bounds.lemma5_n(r, 0.1) / base, bounds.lemma7_n(r, -math.log(-math.log(0.9))) / base,
                     PAPER["fig9"]["percent_connected"][str(r)][1], PAPER["fig9"]["percent_connected"][str(r)][2]])
    print("Robots asked for by (7) (eps = 0.1) and by (9) (prob 0.9) in units of (-log r)/r^2, against Fig. 9:")
    show(["r", "(7) / base", "(9) / base", "Fig. 9 % at 2x", "Fig. 9 % at 3x"], rows)
    trials = 2000 if FULL else 300
    rows = []
    g = np.random.default_rng(12)
    for p in (0.5, 0.9, 0.99):
        n = math.ceil(bounds.penrose_n(0.1, p))
        sq = to = 0
        for _ in range(trials):
            P = g.random((n, 2))
            sq += components(P, 0.1) == 1
            to += components(P, 0.1, torus=True) == 1
        rows.append([p, n, PAPER["table1"]["cells"][str(p)]["0.1"][0], sq / trials, to / trials])
    print(f"r_comm = 0.1, n from (4), {trials} trials: unit square vs flat torus (no boundary).")
    show(["target prob", "n", "paper (square)", "ours square", "ours torus"], rows)


@item("perfect-square", "02-published-numbers.md#11-which-number-must-be-a-perfect-square",
      "'m = ceil(sqrt2/r_comm) is always a perfect square'")
def perfect_square():
    rows = []
    for r in (*R_STRATEGY, 0.1, 0.05):
        b = b_of(r)
        rows.append([r, b, math.isqrt(b) ** 2 == b, b * b])
    print("Paper (TAC p. 338, ICRA p. 1104): m = ceil(sqrt2/r_comm) is a perfect square; m = 81, 256, 625, 1296.")
    show(["r_comm", "b = ceil(sqrt2/r)", "b a perfect square?", "m = b^2"], rows)


@item("fig9-rounding", "README.md#checked-and-left-out",
      "Fig. 9: how n = k(-log r)/r^2 is rounded")
def fig9_rounding():
    rows = []
    for (r, k), trials in (((0.2, 1), 80000 if FULL else 10000),
                           *(((r, k), 20000 if FULL else 2000) for r, k in ((0.2, 2), (0.1, 1), (0.1, 2)))):
        x = k * -math.log(r) / r ** 2
        lo, hi = math.floor(x), math.ceil(x)
        p_lo, p_hi = experiments.connectivity_rates([(lo, r), (hi, r)], trials, 13, workers=WORKERS)
        se1000 = math.sqrt(p_lo * (1 - p_lo) / 1000)
        se = math.sqrt((p_lo * (1 - p_lo) + p_hi * (1 - p_hi)) / trials)
        rows.append([r, k, x, PAPER["fig9"]["percent_connected"][str(r)][k - 1], trials, lo, 100 * p_lo,
                     hi, 100 * p_hi, 100 * (p_hi - p_lo), 100 * se, (p_hi - p_lo) / se1000])
    print("P(G(0) connected) in %, for n rounded down and up. 'se(change)' is the standard error of our change"
          " (the difference of our two estimates); the last column is the change in standard errors of a"
          " 1000-trial estimate at the lower n (Fig. 9's 1000 trials).")
    show(["r", "k", "k(-log r)/r^2", "Fig. 9 %", "trials", "n lo", "% at lo", "n hi", "% at hi",
          "change", "se(change)", "change / se(1000)"], rows)


# ================================================================ 03 proofs

@item("thm10", "03-proofs.md#1-theorem-10-the-partition-goes-the-wrong-way",
      "Theorem 10: the partition goes the wrong way")
def thm10():
    rows = []
    for r in (0.1, 0.05, 0.02, 0.01, 0.001):
        bp, bf = math.floor(1.1 / r), math.floor(1 / (1.1 * r))
        rows.append([r, bp, 1 / bp / r, bf, 1 / bf / r])
    print("Paper: b = floor(1.1/r_comm) 'makes the side of the small square larger than r_comm'.")
    show(["r", "printed b", "side / r", "b = floor(1/(1.1 r))", "side / r"], rows)
    r, b = 0.1, 11
    A, B = np.array([0.18082, 0.13636]), np.array([0.27373, 0.13636])
    ca = (int(A[1] * b), int(A[0] * b))
    print(f"r = {r}, b = {b}: A = ({A[0]}, {A[1]}) is in square (row, col) = {ca} counted from the bottom left,"
          f" the center of the 3x3 block [0, 3/11]^2; B = ({B[0]}, {B[1]}) has x > 3/11 = {3 / 11:.5f};"
          f" |AB| = {np.linalg.norm(A - B):.4f} < r, so A is not isolated.")


@item("thm12", "03-proofs.md#2-theorem-12-wrong-equation-and-the-joint-event",
      "Theorem 12: wrong equation and the joint event")
def thm12():
    rows = []
    for rc, rs in ((0.3, 0.1), (0.1, 0.05), (0.2, 0.02), (0.1, 0.3), (0.05, 0.2)):
        th = min(math.sqrt(5) * rs, math.sqrt(2) * rc)
        k15, k14, k7 = math.ceil(math.sqrt(10) / th), math.ceil(math.sqrt(2) / rs), math.ceil(math.sqrt(5) / rc)
        s = 1 / k15
        case = 1 if th == math.sqrt(5) * rs else 2
        rows.append([rc, rs, case, k15, k14, k7, math.sqrt(5) * s <= rc + 1e-12, math.sqrt(2) * s <= rs + 1e-12])
    print("(15) uses ceil(sqrt10/theta); (14) ceil(sqrt2/r_s); (7) ceil(sqrt5/r_c). One grid of side s = 1/ceil(sqrt10/theta):")
    show(["r_comm", "r_sense", "case", "(15) b", "(14) b", "(7) b", "sqrt5 s <= r_comm", "sqrt2 s <= r_sense"], rows)
    b, eps = 23, 0.1
    print(f"(9) with c = log(1/eps) equals (7): b = {b}, eps = {eps}: (2 log b + c) b^2 = "
          f"{(2 * math.log(b) + math.log(1 / eps)) * b * b:.2f}, b^2 log(b^2/eps) = {b * b * math.log(b * b / eps):.2f}")
    trials = 1000 if FULL else 200
    g = np.random.default_rng(13)
    rows = []
    for rc, rs in ((0.3, 0.1), (0.1, 0.3)):
        n = math.ceil(bounds.theorem12_n(rc, rs, eps))
        both = 0
        for _ in range(trials):
            X, Y = g.random((n, 2)), g.random((n, 2))
            seen = cKDTree(X).query(Y)[0].max() <= rs
            both += bool(seen and experiments.connected(X, rc))
        rows.append([rc, rs, n, 1 - eps, both / trials])
    print(f"Monte Carlo of the joint event at n from (15), {trials} trials:")
    show(["r_comm", "r_sense", "n", "paper: at least", "ours P(connected and all seen)"], rows)


@item("eq1", "03-proofs.md#3-eq-1-the-factorial-is-in-the-wrong-place",
      "Eq. (1): the factorial is in the wrong place")
def eq1():
    k, c = 3, 1.0
    printed = math.exp(-math.exp(-c / math.factorial(k - 1)))
    classic = math.exp(-math.exp(-c) / math.factorial(k - 1))
    print(f"k = {k}, c = {c}: paper exp(-exp(-c/(k-1)!)) = {printed:.4f}; Erdos-Renyi exp(-exp(-c)/(k-1)!) = {classic:.4f}")
    print("k = 1, 2: both forms coincide since 0! = 1! = 1.")
    rows = []
    for e in (3, 4, 6, 10, 20, 40, 80):
        lam = e * math.log(10) + (k - 1) * math.log(e * math.log(10)) + c
        tail = sum(math.exp(-lam + j * math.log(lam) - math.lgamma(j + 1)) for j in range(k))
        rows.append([f"1e{e}", math.exp((10.0 ** e) * math.log1p(-tail)) if e <= 15 else math.exp(-(10.0 ** e) * tail)])
    print("Poissonised P(every bin has >= k balls) after m log m + (k-1) m log log m + c m balls:")
    show(["m", "P"], rows)
    m = 10000
    N = int(m * math.log(m) + (k - 1) * m * math.log(math.log(m)) + c * m)
    trials = 2000 if FULL else 300
    g = np.random.default_rng(14)
    hits = sum(np.bincount(g.integers(0, m, N), minlength=m).min() >= k for _ in range(trials))
    print(f"Direct simulation, m = {m}, {N} balls, {trials} trials: {hits / trials:.3f}"
          f" (Poissonised {rows[1][1]:.3f}); the limit is approached slowly, from below, toward {classic:.3f}.")


@item("eq4", "03-proofs.md#4-eq-4-is-a-limit-not-a-conditional-probability",
      "Eq. (4) is a limit, not a conditional probability")
def eq4():
    rs = (0.2, 0.1, 0.05) if FULL else (0.2, 0.1)
    trials = 2000 if FULL else 300
    rows, cases = [], []
    for r in rs:
        a = math.pi * r * r
        for p in PROBS:
            cc = -math.log(-math.log(p))
            n_hi = math.ceil(bounds.penrose_n(r, p))
            # small root: f(n) = a n - log n is decreasing on (0, 1/a)
            lo, hi = 1.0, 1 / a
            if a >= cc:  # f(1) = a >= c: a small root lies in [1, 1/a]
                for _ in range(200):
                    mid = (lo + hi) / 2
                    lo, hi = (mid, hi) if a * mid - math.log(mid) > cc else (lo, mid)
                n_lo = hi
            else:
                n_lo = math.nan
            rows.append([r, p, 1 + math.log(a), cc, n_lo, n_hi, PAPER["table1"]["cells"][str(p)][str(r)][0]])
            cases.append((n_hi, r))
    rate = dict(zip(cases, experiments.connectivity_rates(cases, trials, 15, workers=WORKERS)))
    for row, cs in zip(rows, cases):
        row.append(rate[cs])
    print("pi n r^2 - log n = c with exp(-exp(-c)) = prob. Its minimum is 1 + log(pi r^2) at n = 1/(pi r^2);"
          " the small root is >= 1 only when pi r^2 >= c.")
    show(["r", "prob", "min of f", "c", "small root (>=1)", "large root n", "paper", f"ours ({trials} trials)"], rows)


@item("lemma14", "03-proofs.md#5-lemma-14-the-half-of-the-regions-step",
      "Lemma 14: the 'half of the regions' step")
def lemma14():
    rows = []
    for n, m in ((1000, 81), (10000, 81), (10000, 256), (1000, 1296), (100, 1296)):
        eu = expected_unmatched(n, m)
        p_pos = float((np.convolve(binom_pmf(n, 1 / m), binom_pmf(n, 1 / m)[::-1])[len(binom_pmf(n, 1 / m)):]).sum())
        rows.append([n, m, eu, math.sqrt(n * (m - 1) / 2), eu / math.sqrt(n * (m - 1) / 2),
                     math.sqrt(n * (m - 1) / math.pi), m * p_pos * mean_abs_diff(n, 1 / m)])
    print("Exact E[U] = (m/2) E|R - T|; paper bound sqrt(n(m-1)/2); the product the proof's words describe,"
          " (#surplus regions) x E|S|, is m P(S > 0) E|S|.")
    show(["n", "m", "E[U] exact", "bound", "ratio", "sqrt(n(m-1)/pi)", "m P(S>0) E|S|"], rows)
    trials = 1000 if FULL else 200
    g = np.random.default_rng(16)
    bad, more_half = 0, 0
    for _ in range(trials):
        S = surplus(g.random((10000, 2)), g.random((10000, 2)), 3)
        bad += int(np.maximum(S, 0).sum() * 2 != np.abs(S).sum())
        more_half += int((S > 0).sum() > 4.5)
    print(f"{trials} random instances, n = 10000, m = 9: identity sum S+ = (1/2) sum |S| failed {bad} times;"
          f" more than half the regions in surplus in {more_half / trials:.2f} of them.")


@item("measure-factor2", "03-proofs.md#6-arbitrary-measures-the-factor-2-is-not-needed",
      "Arbitrary measures: the factor 2 is not needed")
def measure_factor2():
    trials = 1000 if FULL else 200
    g = np.random.default_rng(17)
    rows = []
    for name, draw, cdf in (("uniform", lambda k: g.random((k, 2)), lambda x: x),
                            ("beta(2,5) x beta(2,5)", lambda k: g.beta(2, 5, (k, 2)), lambda x: beta_dist.cdf(x, 2, 5))):
        for n, b in ((1000, 9), (10000, 9)):
            m = b * b
            e = np.diff(cdf(np.linspace(0, 1, b + 1)))
            p = np.outer(e, e).ravel()
            U = [np.maximum(surplus(draw(n), draw(n), b), 0).sum() for _ in range(trials)]
            rows.append([name, n, m, np.mean(U), 0.5 * np.sqrt(2 * n * p * (1 - p)).sum(),
                         math.sqrt(n * (m - 1) / 2), math.sqrt(2 * n * (m - 1))])
    print("Robots not matched locally. Paper (TAC p. 336, ISCCSP Lemma 7): sqrt(2n(m-1)), i.e. a factor 2 on (17).")
    show(["measure", "n", "m", "ours mean U", "(1/2) sum sqrt(2np(1-p))", "sqrt(n(m-1)/2)", "paper sqrt(2n(m-1))"], rows)


@item("lemma15", "03-proofs.md#7-lemma-15-the-per-square-bound-is-0-for-one-robot",
      "Lemma 15: the per-square bound is 0 for one robot")
def lemma15():
    g = np.random.default_rng(18)
    k = 2_000_000 if FULL else 200_000
    print(f"E||U - V|| for U, V uniform in the unit square ({k} pairs): "
          f"{np.linalg.norm(g.random((k, 2)) - g.random((k, 2)), axis=1).mean():.4f} (exact 0.5214);"
          " the per-square bound C sqrt(n_i log n_i / m) is 0 at n_i = 1.")
    rows = []
    for n, b in ((100, 36), (1000, 36), (100, 9)):
        one = tot = cost1 = cost = 0.0
        for i in range(20):
            inst = experiments.instance(n, i, 18)
            ri, ti = cell_index(inst.robots, b), cell_index(inst.targets, b)
            for cell in range(b * b):
                R, T = np.flatnonzero(ri == cell), np.flatnonzero(ti == cell)
                q = min(len(R), len(T))
                if q == 0:
                    continue
                C = cdist(inst.robots[R[:q]], inst.targets[T[:q]])
                a, gg = linear_sum_assignment(C)
                c = C[a, gg].sum()
                tot += 1
                cost += c
                if q == 1:
                    one += 1
                    cost1 += c
        rows.append([n, b * b, one / tot, cost1 / cost])
    print("Squares with a local matching: share with one pair, and that share of the local cost (20 instances):")
    show(["n", "m", "share of squares with one pair", "share of local cost"], rows)
    x = np.linspace(1, 1e4, 200001)
    f = np.sqrt(x * (1 + np.log(x)))
    print(f"Fix: sqrt(k(1 + log k)) is concave on [1, 1e4]: largest second difference {np.diff(f, 2).max():.2e} (< 0).")


@item("first-subset", "03-proofs.md#8-which-robots-a-square-keeps",
      "Strategy 2's 'first n_g' rule")
def first_subset():
    runs = 10 if FULL else 3
    rows = []
    for i in range(runs):
        inst = experiments.instance(1000, i, 19)
        d = optimal_assignment(inst.robots, inst.targets)[1]
        hf = hierarchical_assignment(inst.robots, inst.targets, [1, 9], "first")
        ho = hierarchical_assignment(inst.robots, inst.targets, [1, 9], "optimal")
        S = surplus(inst.robots, inst.targets, 9)
        swap = math.sqrt(2 / 81) * np.abs(S).sum()
        rows.append([i, hf.cost / d, ho.cost / d, hf.cost_by_level[-1] - ho.cost_by_level[-1], swap])
    print("n = 1000, levels [1, 9]. Bottom-level extra cost of 'first' over the optimal subset vs the swap bound"
          " sqrt(2/m) sum |S_i| (expectation < 2 sqrt(n) = 63.2):")
    show(["instance", "D/D* first", "D/D* optimal", "bottom extra", "swap bound"], rows)


@item("fig3-caption", "03-proofs.md#9-fig-3-caption-a-count-printed-as-a-length",
      "Fig. 3 caption: a count printed as a length")
def fig3_caption():
    rows = []
    for r in (0.5, 0.2, 0.1):
        b = math.ceil(math.sqrt(5) / r)
        rows.append([r, b, 1 / b, r / math.sqrt(5), math.sqrt(5) / b])
    print("Paper: 'a side length of ceil(sqrt5/r_comm) or smaller'. That number is b, the squares per side.")
    show(["r_comm", "ceil(sqrt5/r)", "side 1/b", "r/sqrt5", "farthest pair in adjacent squares"], rows)


@item("eq19", "03-proofs.md#10-eq-19-needs-rounding",
      "Eq. (19): m_2 = log n is not a square grid")
def eq19():
    rows = []
    for n in (1000, 10 ** 4, 10 ** 6, 10 ** 9):
        L = math.log(n)
        k = math.floor(math.sqrt(L))
        kc = math.ceil(math.sqrt(L))
        rows.append([n, L, k, k * k, 2 * math.sqrt(n) * k / math.sqrt(n * L),
                     kc, kc * kc, 2 * math.sqrt(n) * kc / math.sqrt(n * L)])
    print("Theorem 16 needs nested square grids: m_2 = k^2, m_3 = k^4. Sum term / sqrt(n log n) (paper: 2):")
    show(["n", "log n", "k = floor sqrt(log n)", "m_2 = k^2", "term / sqrt(n log n)",
          "k = ceil sqrt(log n)", "m_2 = k^2", "term / sqrt(n log n)"], rows)


@item("model2", "03-proofs.md#11-model-2-is-used-with-a-hierarchy-it-does-not-define",
      "Model 2 is used with a hierarchy it does not define")
def model2():
    inst = experiments.instance(1000, 0, 20)
    levels = [1, 3, 9]
    h = hierarchical_assignment(inst.robots, inst.targets, levels)
    rows = []
    for li, b in enumerate(levels):
        sel = h.level == li + 1
        cross = (cell_index(inst.robots[sel], 9) != cell_index(inst.targets[h.perm[sel]], 9)).sum()
        rows.append([li + 1, b * b, int(sel.sum()), int(cross)])
    print("Strategy 2, n = 1000, levels [1, 3, 9]. Model 2 with the finest partition (m = 81) forbids every pair"
          " whose robot and target lie in different level-3 squares:")
    show(["level", "regions", "robots matched", "pairs across level-3 squares"], rows)


@item("pnorm", "03-proofs.md#12-sec-viii-other-powers-p-do-not-readily-extend",
      "Sec. VIII: other powers p do not readily extend")
def pnorm():
    ns = (250, 1000, 4000) if FULL else (250, 1000)
    runs = 3
    g = np.random.default_rng(21)
    rows = []
    for p in (1, 2):
        for n in ns:
            vals = []
            for _ in range(runs if n < 4000 else 2):
                X, Y = g.random((n, 2)), g.random((n, 2))
                d = optimal_cost_p(X, Y, p)
                _, c = strategy2_variant(X, Y, [1, 9], cost_p=p, pick="optimal")
                vals.append(c / d)
            rows.append([p, n, np.mean(vals), n * (math.log(n) / n) ** (p / 2)])
    print("Two-level Strategy 2, m = 81, optimal local subsets, cost sum ||x - y||^p, against D*_n,p.")
    print("Paper: 'our results readily extend to other values of p' (TAC p. 340), i.e. D_n,p / D*_n,p = O(1).")
    show(["p", "n", "D_n,p / D*_n,p", "n (log n / n)^(p/2)"], rows)


@item("cor6", "03-proofs.md#13-fig-4-and-corollary-6-the-square-count",
      "Fig. 4 and Corollary 6: the count b^2/2 + b")
def cor6():
    def comb(b):
        cols = list(range(1, b, 2))  # 0-based shaded columns (2nd, 4th, ... from the left)
        sh = np.zeros((b, b), dtype=bool)
        sh[:, cols] = True
        sh[0, cols[0]:cols[-1] + 1] = True
        return sh

    def ok(sh):
        b = len(sh)
        ncomp = connected_components(_grid_adj(sh), directed=False)[0]
        dom = all(sh[i, j] or any(0 <= i + di < b and 0 <= j + dj < b and sh[i + di, j + dj]
                                  for di, dj in ((1, 0), (-1, 0), (0, 1), (0, -1)))
                  for i in range(b) for j in range(b))
        return ncomp == 1 and dom

    rows = []
    for b in (3, 4, 8, 9, 16, 25):
        f = b * b / 2 + b / 2 - 1 if b % 2 == 0 else (b * b - 3) / 2
        rows.append([b, int(comb(b).sum()), f, b * b / 2 + b, ok(comb(b))])
    print("Paper (Fig. 4 caption): 'only b^2/2 + b small squares need to have robots'. The comb drawn in Fig. 4"
          " (b = 8): every second column plus the top row between them.")
    show(["b", "comb squares", "b^2/2 + b/2 - 1 (even) or (b^2 - 3)/2 (odd)", "paper b^2/2 + b",
          "connected and dominating"], rows)


def _grid_adj(sh):
    b = len(sh)
    idx = -np.ones((b, b), dtype=int)
    pts = np.argwhere(sh)
    idx[sh] = np.arange(len(pts))
    e = []
    for i, j in pts:
        for di, dj in ((1, 0), (0, 1)):
            if i + di < b and j + dj < b and sh[i + di, j + dj]:
                e.append((idx[i, j], idx[i + di, j + dj]))
    e = np.array(e).reshape(-1, 2)
    return coo_matrix((np.ones(len(e)), (e[:, 0], e[:, 1])), shape=(len(pts), len(pts)))


@item("taylor", "03-proofs.md#14-small-typos",
      "Taylor remainders o(.) vs O(.)")
def taylor():
    x = 0.01
    f = math.log(1 - x) / x
    print(f"log(1-x)/x at x = {x}: f - (-1 - x/2 - x^2/3) = {f - (-1 - x / 2 - x * x / 3):.3e};"
          f" -x^3/4 = {-x ** 3 / 4:.3e}. Paper writes + o(x^3); the remainder is of order x^3.")
    x = 1e-3
    g = (1 / x - 1) * math.log(1 - x)
    print(f"(1/x - 1) log(1-x) at x = {x}: g - (-1 + x/2) = {g - (-1 + x / 2):.3e}; x^2/6 = {x * x / 6:.3e}."
          " Paper writes + o(x^2); the remainder is of order x^2.")


TYPOS = [
    ("TAC p. 330, Thm 4 proof", "This proves that that G(0)", "This proves that G(0)"),
    ("TAC p. 333, Thm 12 proof", "robots in a small square observes all targes", "observe all targets"),
    ("TAC p. 333, eq. (15)", "log((1/ϵ) ...) (lunate epsilon)", "ε, as in the statement"),
    ("TAC p. 339; ICRA p. 1105", "a Intel Core-i7 3970K", "an Intel Core i7 (no 3970K exists; 3970X or 3770K)"),
    ("ICRA p. 1099", "as far as as decision making", "as far as decision making"),
    ("ICRA p. 1100", "It straightforward to see", "It is straightforward to see"),
    ("ICRA p. 1100", "wheres robot a_2", "whereas robot a_2"),
    ("ICRA p. 1104", "is a always perfect square", "is always a perfect square"),
    ("ISCCSP p. 491", "We use log(.) to denotes", "to denote"),
    ("ISCCSP p. 491", "Sections III briefly review", "Section III briefly reviews"),
    ("ISCCSP p. 491", "In these work", "In these works"),
    ("ISCCSP p. 494, Lemma 7", "the expected number ... is no more than ... in expectation", "drop one of the two"),
    ("ISCCSP p. 494", "need not to run", "need not run"),
    ("ISCCSP p. 495", "we simulate Strategies 2 and evaluate its", "Strategy 2"),
    ("ISCCSP p. 496, Fig. 4", "region-base hierarchical strategy", "region-based"),
]


@item("typos", "03-proofs.md#14-small-typos", "Wording slips (all three papers)")
def typos():
    show(["where", "printed", "should read"], [list(t) for t in TYPOS])


# ================================================================ 04 conference versions

@item("isccsp-strict", "04-conference-versions.md#1-isccsp-strategy-2-strict-tests-leave-robots-unassigned",
      "ISCCSP Strategy 2: strict tests leave robots unassigned")
def isccsp_strict():
    trials = 200 if FULL else 50
    rows = []
    for levels in ([1, 9], [1, 3, 9]):
        for strict in (True, False):
            un = []
            for i in range(trials):
                inst = experiments.instance(200, i, 22)
                perm, _ = strategy2_variant(inst.robots, inst.targets, levels, strict=strict)
                un.append(int((perm < 0).sum()))
            rows.append([str(levels), "n_a > n_g > 0 (ISCCSP)" if strict else "n_a >= n_g > 0 (TAC)",
                         np.mean(un), min(un), max(un)])
    print(f"n = 200, {trials} instances: robots left without a target.")
    show(["levels", "tests", "mean unassigned", "min", "max"], rows)


@item("isccsp-lemma7", "04-conference-versions.md#2-isccsp-lemma-7-proof-typos",
      "ISCCSP Lemma 7: proof typos")
def isccsp_lemma7():
    rows = []
    for n, m in ((1000, 81), (10000, 9)):
        p = 1 / m
        rows.append([n, m, 1 / p, p, mean_abs_diff(n, p), math.sqrt(2 * p * (1 - p)), math.sqrt(2 * n * p * (1 - p))])
    print("One square with probability p: printed P(x in q_i) = 1/p_i, E|S_n| <= sqrt(2 p_i (1 - p_i)).")
    show(["n", "m", "printed 1/p", "should be p", "exact E|S_n|", "printed bound", "bound with n"], rows)


@item("isccsp-captions", "04-conference-versions.md#3-isccsp-figs-3-4-captions",
      "ISCCSP Figs. 3-4 captions")
def isccsp_captions():
    rows = []
    for r in R_STRATEGY:
        b = b_of(r)
        rows.append([r, math.sqrt(5) / r, math.ceil(math.sqrt(5) / r) ** 2, b * b, math.sqrt(math.sqrt(5) / r), b])
    print("Captions: bottom level 'sqrt5/r_comm' squares, middle level 'sqrt(sqrt5/r_comm)'. Legends: m = 81 ... 1296.")
    show(["r_comm", "sqrt5/r", "ceil(sqrt5/r)^2", "legend m = ceil(sqrt2/r)^2", "sqrt(sqrt5/r)", "middle = sqrt(m)"], rows)


@item("isccsp-conclusion", "04-conference-versions.md#4-isccsp-conclusion-on-arbitrary-distributions",
      "ISCCSP conclusion on arbitrary distributions")
def isccsp_conclusion():
    g = np.random.default_rng(23)
    runs = 200 if FULL else 50
    rows = []
    for n in (1000, 10 ** 4, 10 ** 5):
        d = np.mean([np.abs(np.sort(g.random(n)) - np.sort(g.random(n))).sum() for _ in range(runs)])
        rows.append([n, d / math.sqrt(n), d / math.sqrt(n * math.log(n))])  # optimal matching on a line: sorted
    print(f"Robots and targets uniform on a segment (a common measure on Q), mean of {runs} draws. E[D*_n] / sqrt(n)"
          f" -> sqrt(pi)/4 = {math.sqrt(math.pi) / 4:.4f}, so E[D*_n] / sqrt(n log n) -> 0:")
    show(["n", "E[D*_n] / sqrt(n)", "E[D*_n] / sqrt(n log n)"], rows)
    print("For the uniform square, D*_n / sqrt(n log n) stays near 0.42 (Fig. 6).")


@item("notation", "04-conference-versions.md#5-notation-in-icra-and-isccsp",
      "Notation in ICRA and ISCCSP")
def notation():
    print("Printed (ICRA p. 1099): ceil(x) is 'the smallest integer that is larger than x'. Read literally,"
          f" ceil(3) = {min(k for k in range(10) if k > 3)} (should be 3).")
    xs = [2 * math.pi * k + d for k in (10, 1000, 100000) for d in (math.pi / 2, 3 * math.pi / 2)]
    print("Printed: f = O(g) iff lim f/g < infinity. f = x (2 + sin x), g = x has no limit f/g, yet f = Theta(g):")
    show(["x", "f/g"], [[x, 2 + math.sin(x)] for x in xs])
    print("Printed (ICRA and ISCCSP): '... and not(f(x) = Theta(x))'; should be Theta(g(x)).")


@item("icra-lemma9", "04-conference-versions.md#6-icra-lemma-9-states-an-equality",
      "ICRA Lemma 9 states an equality")
def icra_lemma9():
    rows = [[n, m, expected_unmatched(n, m), math.sqrt(m * n / 2), math.sqrt(n * (m - 1) / 2)]
            for n, m in ((1000, 81), (10000, 256), (100, 1296), (1000, 1))]
    print("Paper (ICRA): 'The number of robots that are not matched locally is sqrt(mn/2) in expectation.'")
    show(["n", "m", "exact E[U]", "ICRA sqrt(mn/2)", "TAC bound sqrt(n(m-1)/2)"], rows)


@item("icra-thm11", "04-conference-versions.md#7-icra-theorem-11-proof-index-range",
      "ICRA Theorem 11 proof: index range")
def icra_thm11():
    inst = experiments.instance(1000, 0, 24)
    h = hierarchical_assignment(inst.robots, inst.targets, [1, 9])
    print("h = 2, m_2 = 81, n = 1000. (9) sums i = 1 .. h-1, so its only term is i = 1:"
          f" sqrt(n m_2 / m_1) = {math.sqrt(1000 * 81):.1f}. The proof's '2 <= i < h' leaves no term at all.")
    print(f"Robots actually matched at level i = 1 (the whole square): {h.matched_by_level[0]}"
          f" (exact expectation {expected_unmatched(1000, 81):.1f}).")


@item("icra-strategy2", "04-conference-versions.md#8-icra-strategy-2-assign-any",
      "ICRA Strategy 2: 'assign any'")
def icra_strategy2():
    rows = []
    for n in (1000, 4000, 16000) if FULL else (1000, 4000):
        inst = experiments.instance(n, 0, 25)
        b = 9
        ri, ti = cell_index(inst.robots, b), cell_index(inst.targets, b)
        any_c = opt_c = 0.0
        for cell in range(b * b):
            R, T = np.flatnonzero(ri == cell), np.flatnonzero(ti == cell)
            q = min(len(R), len(T))
            if q == 0:
                continue
            C = cdist(inst.robots[R[:q]], inst.targets[T[:q]])
            any_c += np.trace(C)  # pair by label order: an arbitrary matching
            a, g = linear_sum_assignment(C)
            opt_c += C[a, g].sum()
        s = math.sqrt(n * math.log(n))
        rows.append([n, any_c / s, opt_c / s, any_c / (0.5214 * n / b)])
    print("Local cost at the bottom level (m = 81), divided by sqrt(n log n). 'Assign any' = pair by labels.")
    show(["n", "arbitrary / sqrt(n log n)", "optimal / sqrt(n log n)", "arbitrary / (0.5214 n/sqrt m)"], rows)


@item("icra-thm1", "04-conference-versions.md#9-icra-theorem-1-one-configuration-is-not-enough",
      "ICRA Theorem 1: one configuration is not enough")
def icra_thm1():
    x1 = np.array([0.15, 0.15])
    y1, y2 = np.array([0.35, 0.60]), np.array([0.60, 0.35])  # mirror images across y = x
    x2, x2m = np.array([0.90, 0.45]), np.array([0.45, 0.90])
    rows = []
    for name, a2 in (("x2 (ICRA Fig. 1)", x2), ("x2' (mirror, TAC Fig. 2)", x2m)):
        R = np.array([x1, a2])
        perm, cost = optimal_assignment(R, np.array([y1, y2]))
        rule = np.linalg.norm(x1 - y1) + np.linalg.norm(a2 - y2)
        rows.append([name, f"a1->y{perm[0] + 1}, a2->y{perm[1] + 1}", cost, rule])
    print(f"a1 = ({x1[0]}, {x1[1]}) is equidistant from y1 = ({y1[0]}, {y1[1]}) and y2 = ({y2[0]}, {y2[1]})"
          " (mirror images across the diagonal y = x); a2 is out of a1's range.")
    show(["a2 at", "optimal", "D*", "cost of the fixed rule a1->y1"], rows)


@item("icra-cor12", "04-conference-versions.md#10-icra-corollaries-12-13-the-wrong-constant",
      "ICRA Corollaries 12-13: the wrong constant")
def icra_cor12():
    show(["where", "leading term", "constant from"],
         [["ICRA Thm 8, eq. (8)", "C_1 sqrt(n log n) <= D*_n <= C_2 sqrt(n log n)", "AKT, with high probability"],
          ["ICRA Lemma 10, Thm 11, eq. (9)", "C sqrt(n log n)", "Talagrand, in expectation"],
          ["ICRA Cor. 12-13, eqs. (10)-(11)", "C_2 sqrt(n log n)", "printed; follows from (9), so C"],
          ["TAC Cor. 18-19, eqs. (20), (22)", "C sqrt(n log n)", "as it should be"]])


# ================================================================ driver

def main(argv=None) -> int:
    global FULL, WORKERS
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("items", nargs="*", default=["all"], help="item names, or 'all' (default)")
    ap.add_argument("--full", action="store_true", help="heavier Monte Carlo")
    ap.add_argument("--list", action="store_true", help="list the items")
    ap.add_argument("--workers", type=int, default=WORKERS, help=f"processes (default {WORKERS})")
    a = ap.parse_args(argv)
    if a.list:
        for name, (note, title, _) in ITEMS.items():
            print(f"{name:18s} {title}  [{note}]")
        return 0
    FULL, WORKERS = a.full, max(1, a.workers)
    names = list(ITEMS) if a.items == ["all"] or "all" in a.items else a.items
    bad = [x for x in names if x not in ITEMS]
    if bad:
        ap.error(f"unknown item(s) {', '.join(bad)}; see --list")
    t_all = time.time()
    for name in names:
        note, title, fn = ITEMS[name]
        print(f"\n### {name}: {title}  (docs/notes/{note})")
        t = time.time()
        fn()
        print(f"  [{time.time() - t:.1f} s]")
    print(f"\n{len(names)} item(s) in {time.time() - t_all:.0f} s ({'full' if FULL else 'fast'} mode)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
