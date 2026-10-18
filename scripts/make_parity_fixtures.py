"""Write tests/fixtures/parity.json: Python reference results for the JavaScript engine.

    python scripts/make_parity_fixtures.py

Each case is a portable (mulberry32) instance run through one strategy. The JS
tests (``npm test``) rerun every case with ``docs/js/engine.js`` and require
identical permutations, anchors, leg structure and leaders, and times and
distances equal to 1e-9.
"""

from __future__ import annotations

import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "src"))

from robotic_networks.connectivity import components  # noqa: E402
from robotic_networks.instance import random_instance  # noqa: E402
from robotic_networks.strategies import solve  # noqa: E402

OUT = os.path.join(HERE, "..", "tests", "fixtures", "parity.json")


def cases():
    out = []
    for n in (0, 1, 2, 5, 23, 80, 160):
        for seed in (1, 7):
            out.append(dict(n=n, seed=seed, strategy=1))
            out.append(dict(n=n, seed=seed, strategy=2, levels=[1, 3, 9], pick="first"))
            out.append(dict(n=n, seed=seed, strategy=2, levels=[1, 2, 4, 8], pick="optimal"))
            for r in (0.3, 0.16, 0.09, 0.04):
                out.append(dict(n=n, seed=seed, strategy=3, r_comm=r))
                out.append(dict(n=n, seed=seed, strategy=4, r_comm=r, pick="first"))
            for r in (0.16, 0.09):
                out.append(dict(n=n, seed=seed, strategy=5, r_comm=r, pick="first"))
    out.append(dict(n=120, seed=3, strategy=4, r_comm=0.057, pick="optimal"))
    out.append(dict(n=120, seed=3, strategy=5, r_comm=0.057, pick="optimal"))
    out.append(dict(n=60, seed=4, strategy=3, r_comm=0.12, r_sense=0.1))
    out.append(dict(n=60, seed=4, strategy=5, r_comm=0.16, r_sense=0.2))
    return out


def r9(x):
    return round(float(x), 12)


def record(case):
    inst = random_instance(case["n"], case["seed"])
    plan = solve(inst, case["strategy"], r_comm=case.get("r_comm"), levels=case.get("levels"),
                 pick=case.get("pick", "first"), r_sense=case.get("r_sense"))
    rec = dict(case)
    rec["perm"] = [int(v) for v in plan.perm]
    rec["start"] = [r9(v) for v in plan.start]
    rec["relay"] = [r9(v) for v in plan.relay_distance]
    rec["D"], rec["T"] = r9(plan.D), r9(plan.T)
    dur = plan.duration
    rec["times"] = [r9(dur * f) for f in (0.35, 0.7)]
    rec["positions"] = [[[r9(v) for v in p] for p in plan.positions(t)] for t in rec["times"]]
    if "level" in plan.meta:
        rec["level"] = [int(v) for v in plan.meta["level"]]
    if "anchors" in plan.meta:
        rec["anchors"] = sorted([int(c[0]), int(c[1]), int(a)] for c, a in plan.meta["anchors"].items())
    if plan.meta.get("sweep"):
        rec["sweeper"] = int(plan.meta["sweep"][0])
    rounds = []
    for rr in plan.meta.get("rounds", []):
        rounds.append(dict(
            t0=r9(rr.t0), g=rr.g, region=[r9(v) for v in rr.region], center=list(rr.center),
            t_sigma=r9(rr.t_sigma), leader=int(rr.leader),
            legs=[[l.robot, r9(l.t_depart), r9(l.start[0]), r9(l.start[1]), r9(l.end[0]), r9(l.end[1]), l.kind,
                   list(l.from_cell), list(l.to_cell)] for l in rr.legs],
            cell_sigma=sorted([c[0], c[1], r9(t)] for c, t in rr.cell_sigma.items()),
            acting=sorted([c[0], c[1], int(a)] for c, a in rr.acting.items()),
        ))
    rec["rounds"] = rounds
    if case.get("r_comm"):
        rec["components"] = [int(v) for v in components(inst.robots, case["r_comm"])]
    return rec


def main():
    data = {"generator": "scripts/make_parity_fixtures.py", "cases": [record(c) for c in cases()]}
    os.makedirs(os.path.dirname(OUT), exist_ok=True)
    with open(OUT, "w") as f:
        json.dump(data, f, separators=(",", ":"))
    print(f"wrote {len(data['cases'])} cases to {os.path.relpath(OUT)} ({os.path.getsize(OUT) // 1024} KiB)")


if __name__ == "__main__":
    main()
