"""Command line: ``python -m robotic_networks {solve,bounds,connectivity} ...``."""

from __future__ import annotations

import argparse
import json
import math
import sys

import numpy as np

from . import bounds
from .assignment import optimal_cost
from .connectivity import is_connected, optimality_achievable
from .instance import random_instance
from .strategies import solve

DESCRIPTION = ("Run the strategies, robot counts and connectivity checks of our TAC 2015 paper. "
               "Each command prints one JSON object: the inputs it used, as given, and its results "
               "to 7 significant digits.")


def _number(text: str, kind=float):
    try:
        v = kind(text)
    except ValueError:
        raise argparse.ArgumentTypeError(f"not {'a number' if kind is float else 'an integer'}: {text!r}") from None
    if kind is float and not math.isfinite(v):
        raise argparse.ArgumentTypeError(f"must be finite, got {text}")
    return v


def _positive(text: str) -> float:
    v = _number(text)
    if not v > 0:
        raise argparse.ArgumentTypeError(f"must be positive, got {text}")
    return v


def _open_unit(text: str) -> float:
    v = _number(text)
    if not 0 < v < 1:
        raise argparse.ArgumentTypeError(f"must be in (0, 1), got {text}")
    return v


def _count(least: int):
    def parse(text: str) -> int:
        v = _number(text, int)
        if v < least:
            raise argparse.ArgumentTypeError(f"must be at least {least}, got {text}")
        return v
    return parse


def _levels(text: str) -> list:
    try:
        levels = [int(v) for v in text.split(",")]
    except ValueError:
        levels = []
    if not levels or min(levels) < 1:
        raise argparse.ArgumentTypeError(f"need positive integers such as 1,4,16, got {text!r}")
    return levels


def _solve(a) -> dict:
    inst = random_instance(a.n, a.seed)
    plan = solve(inst, a.strategy, r_comm=a.r_comm, levels=a.levels, pick=a.pick, r_sense=a.r_sense)
    d_star = optimal_cost(inst.robots, inst.targets)
    out = {"strategy": a.strategy, "n": a.n, "seed": a.seed}
    if a.strategy == 2:  # region-based: no radios, unless r_comm sets the levels [1, b]
        if a.levels is None:
            out["r_comm"] = a.r_comm
        out.update(levels=list(plan.meta["levels"]), pick=a.pick)
    else:
        out.update(r_comm=a.r_comm, r_sense=a.r_sense)
        if a.strategy in (4, 5):
            out["pick"] = a.pick
    out.update({
        "D": plan.D, "D_star": d_star, "ratio": plan.D / d_star if d_star else 1.0,
        "assignment_cost": plan.assignment_cost, "relay_distance": float(plan.relay_distance.sum()),
        "T": plan.T, "duration": plan.duration,
    })
    if a.strategy == 1:  # Theorem 4: D = D* needs G(0) connected and every target seen
        out["achievable"] = optimality_achievable(inst.robots, inst.targets, a.r_comm,
                                                  math.inf if a.r_sense is None else a.r_sense)
    if "b" in plan.meta:
        out["b"] = plan.meta["b"]
    return out


def _bounds(a) -> dict:
    out = {"r_comm": a.r_comm, "eps": a.eps,
           "lemma5_n": bounds.lemma5_n(a.r_comm, a.eps),
           "corollary6_n": bounds.corollary6_n(a.r_comm, a.eps),
           "penrose_n": bounds.penrose_n(a.r_comm, 1 - a.eps)}
    if a.r_sense is not None:
        out["r_sense"] = a.r_sense
        out["lemma11_n"] = bounds.lemma11_n(a.r_sense, a.eps)
        out["theorem12_n"] = bounds.theorem12_n(a.r_comm, a.r_sense, a.eps)
    return out


def _connectivity(a) -> dict:
    rng = np.random.default_rng(a.seed)
    hits = sum(is_connected(rng.random((a.n, 2)), a.r_comm) for _ in range(a.trials))
    return {"n": a.n, "r_comm": a.r_comm, "trials": a.trials, "connected": hits / a.trials}


def main(argv=None) -> int:
    p = argparse.ArgumentParser(prog="python -m robotic_networks", description=DESCRIPTION)
    sub = p.add_subparsers(dest="cmd", required=True)

    s = sub.add_parser("solve", help="run Strategy 1-5 on a random instance",
                       description="Run Strategy 1-5 on a random instance and print one JSON object. "
                                   "D = assignment_cost + relay_distance, where relay_distance counts the "
                                   "relay legs out and back (and the sweep, if any). For Strategy 1, "
                                   "achievable says whether Theorem 4 holds for r_comm and r_sense "
                                   "(G(0) connected, every target seen); r_sense null means every "
                                   "target is seen.")
    s.add_argument("--strategy", type=int, default=4, choices=[1, 2, 3, 4, 5])
    s.add_argument("--n", type=_count(0), default=200)
    s.add_argument("--seed", type=_count(0), default=1)
    s.add_argument("--r-comm", type=_positive, default=0.09)
    s.add_argument("--r-sense", type=_positive, default=None, help="below sqrt(2) adds the sweep (Strategies 3-5)")
    s.add_argument("--levels", type=_levels, default=None, help="Strategy 2: squares per side, e.g. 1,4,16")
    s.add_argument("--pick", default="first", choices=["first", "optimal"])
    s.set_defaults(fn=_solve, parser=s)

    b = sub.add_parser("bounds", help="robot counts of Lemma 5, Corollary 6, Lemma 11, Theorem 12, eq. (4)")
    b.add_argument("--r-comm", type=_positive, required=True)
    b.add_argument("--r-sense", type=_positive, default=None)
    b.add_argument("--eps", type=_open_unit, default=0.01)
    b.set_defaults(fn=_bounds, parser=b)

    c = sub.add_parser("connectivity", help="Monte Carlo estimate of P(G(0) connected)")
    c.add_argument("--n", type=_count(0), required=True)
    c.add_argument("--r-comm", type=_positive, required=True)
    c.add_argument("--trials", type=_count(1), default=200)
    c.add_argument("--seed", type=_count(0), default=0)
    c.set_defaults(fn=_connectivity, parser=c)

    a = p.parse_args(argv)
    try:
        out = a.fn(a)
    except ValueError as e:  # e.g. Strategy 5 with b not a perfect square
        a.parser.error(str(e))
    except (OverflowError, ZeroDivisionError) as e:
        a.parser.error(f"arguments out of range ({e})")
    inputs = vars(a)  # echoed exactly; results keep 7 significant digits
    print(json.dumps({k: v if k in inputs else _significant(v) for k, v in out.items()}))
    return 0


def _significant(v, digits: int = 7):
    return float(f"{v:.{digits}g}") if isinstance(v, float) and math.isfinite(v) else v


if __name__ == "__main__":
    sys.exit(main())
