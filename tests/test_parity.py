"""What the browser engine reproduces: the fixture npm test checks it against, and the tie-breaks it copies."""

import importlib.util
import json
import math
import os
import sys

import numpy as np

from robotic_networks.grid import row_col
from robotic_networks.instance import random_instance
from robotic_networks.relay import relay_round
from robotic_networks.strategies import solve
from robotic_networks.sweep import boustrophedon, sweep_route

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
TOL = 1e-9  # as in tests/js/parity.test.js


def _generator():
    """scripts/make_parity_fixtures.py as a module, without leaving its src/ entry on sys.path."""
    spec = importlib.util.spec_from_file_location("make_parity_fixtures",
                                                  os.path.join(ROOT, "scripts", "make_parity_fixtures.py"))
    mod = importlib.util.module_from_spec(spec)
    saved = list(sys.path)
    try:
        spec.loader.exec_module(mod)
    finally:
        sys.path[:] = saved
    return mod


def _mismatch(got, want, where="case"):
    """First place where two JSON values differ (numbers to TOL), or None."""
    if isinstance(got, float) or isinstance(want, float):
        if isinstance(got, (int, float)) and isinstance(want, (int, float)) and abs(got - want) <= TOL:
            return None
        return f"{where}: {got!r} != {want!r}"
    if isinstance(got, list) and isinstance(want, list):
        if len(got) != len(want):
            return f"{where}: length {len(got)} != {len(want)}"
        for k, (g, w) in enumerate(zip(got, want)):
            m = _mismatch(g, w, f"{where}[{k}]")
            if m:
                return m
        return None
    if isinstance(got, dict) and isinstance(want, dict):
        if got.keys() != want.keys():
            return f"{where}: keys {sorted(got)} != {sorted(want)}"
        for k in want:
            m = _mismatch(got[k], want[k], f"{where}.{k}")
            if m:
                return m
        return None
    return None if got == want else f"{where}: {got!r} != {want!r}"


def test_parity_fixture_matches_the_python_reference():
    """npm test holds the JS engine to tests/fixtures/parity.json, so the fixture must follow the Python code."""
    gen = _generator()
    with open(os.path.join(ROOT, "tests", "fixtures", "parity.json")) as f:
        fixture = json.load(f)["cases"]
    cases = gen.cases()
    assert len(fixture) == len(cases)
    bad = []
    for case, want in zip(cases, fixture):
        m = _mismatch(json.loads(json.dumps(gen.record(case))), want)
        if m:
            bad.append(m.replace("case", str(case), 1))
    assert not bad, (f"{len(bad)} of {len(cases)} cases differ from tests/fixtures/parity.json; run "
                     "scripts/make_parity_fixtures.py, then npm test:\n" + "\n".join(bad[:5]))


def test_anchor_is_the_highest_label_needing_a_target_else_the_highest_label():
    inst = random_instance(100, 11)
    members = {}
    for i, cell in enumerate(zip(*(v.tolist() for v in row_col(inst.robots, 9)))):
        members.setdefault(cell, []).append(i)
    for pick in ("first", "optimal"):
        plan = solve(inst, 4, r_comm=0.16, pick=pick)
        needs = plan.meta["level"] < 2
        assert plan.meta["anchors"] == {cell: max([i for i in rs if needs[i]] or rs) for cell, rs in members.items()}
    # with "optimal", both branches occur and neither follows from the cell's size or top label alone
    assert any(len(rs) > 1 and not needs[rs].any() for rs in members.values())
    assert any(needs[rs].any() and not needs[max(rs)] for rs in members.values())


def test_sweeper_is_the_robot_nearest_the_start_of_the_sweep():
    robots = np.array([[0.9, 0.1], [0.05, 0.85], [0.5, 0.5], [0.0, 0.0]])
    assert boustrophedon(0.1)[0] == (0.0, 0.9)
    sweeper, route = sweep_route(robots, 0.1, 0.3)
    assert sweeper == 1 and route[0] == route[-1] == (0.05, 0.85)
    inst = random_instance(60, 4)
    plan = solve(inst, 5, r_comm=0.16, r_sense=0.2)
    start = boustrophedon(0.2)[0]
    assert plan.meta["sweep"][0] == min(range(60), key=lambda i: math.dist(inst.robots[i], start))


def test_highest_labelled_carrier_stands_in_for_an_empty_middle_cell():
    # g = 3, middle row 1: column 0 has a robot above and one below, none in the middle
    pos = np.array([[0.15, 0.15], [0.15, 0.85], [0.5, 0.5]])
    waiting = {(2, 0): [0], (0, 0): [1], (1, 1): [2]}
    anchor = {cell: rs[0] for cell, rs in waiting.items()}
    rr = relay_round(pos, (0.0, 0.0, 1.0), 3, waiting, anchor, 0.48)
    assert sorted(leg.robot for leg in rr.legs if leg.to_cell == (1, 0)) == [0, 1]
    assert rr.acting == {(1, 0): 1}
    assert [(leg.robot, leg.from_cell, leg.to_cell) for leg in rr.legs if leg.kind == "right"] == [(1, (1, 0), (1, 1))]
    assert rr.leader == 2
