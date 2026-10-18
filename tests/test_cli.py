import json
import math

import numpy as np
import pytest

from robotic_networks import bounds, optimal_cost, random_instance, solve
from robotic_networks.__main__ import main
from robotic_networks.connectivity import components, optimality_achievable


def _run(capsys, *argv):
    assert main(list(argv)) == 0
    return json.loads(capsys.readouterr().out)


def _same(out, want):
    """Same keys; floats to the 7 significant digits the CLI prints, everything else exactly."""
    assert list(out) == list(want)
    for k, w in want.items():
        if isinstance(w, float):
            assert type(out[k]) is float and math.isclose(out[k], w, rel_tol=1e-6, abs_tol=1e-12), (k, out[k], w)
        else:
            assert out[k] == w and type(out[k]) is type(w), (k, out[k], w)


def _plan(strategy, n, seed, **kw):
    inst = random_instance(n, seed)
    plan = solve(inst, strategy, **kw)
    d_star = optimal_cost(inst.robots, inst.targets)
    costs = {"D": plan.D, "D_star": d_star, "ratio": plan.D / d_star, "assignment_cost": plan.assignment_cost,
             "relay_distance": float(plan.relay_distance.sum()), "T": plan.T, "duration": plan.duration}
    return inst, plan, costs


def test_solve_prints_every_field_of_the_plan(capsys):
    out = _run(capsys, "solve", "--strategy", "4", "--n", "120", "--seed", "3", "--r-comm", "0.09")
    _, plan, costs = _plan(4, 120, 3, r_comm=0.09)
    _same(out, {"strategy": 4, "n": 120, "seed": 3, "r_comm": 0.09, "r_sense": None, "pick": "first", **costs,
                "b": 16})
    assert math.isclose(out["D"], out["assignment_cost"] + out["relay_distance"], rel_tol=1e-6)
    assert out["T"] != out["D"] and out["duration"] < out["T"]

    out = _run(capsys, "solve", "--strategy", "5", "--n", "60", "--r-comm", "0.16", "--pick", "optimal")
    _same(out, {"strategy": 5, "n": 60, "seed": 1, "r_comm": 0.16, "r_sense": None, "pick": "optimal",
                **_plan(5, 60, 1, r_comm=0.16, pick="optimal")[2], "b": 9})

    out = _run(capsys, "solve", "--strategy", "3", "--n", "30", "--r-sense", "0.2")
    _same(out, {"strategy": 3, "n": 30, "seed": 1, "r_comm": 0.09, "r_sense": 0.2,
                **_plan(3, 30, 1, r_comm=0.09, r_sense=0.2)[2], "b": 16})
    assert out["relay_distance"] > 2 * 3 + 6  # the sweep comes on top of the relays


def test_solve_echoes_only_the_inputs_a_strategy_uses(capsys):
    # Strategy 2 is region-based: it prints the levels it used, and r_comm only when r_comm set them
    out = _run(capsys, "solve", "--strategy", "2", "--levels", "4,16", "--n", "50", "--r-comm", "0.5")
    _same(out, {"strategy": 2, "n": 50, "seed": 1, "levels": [1, 4, 16], "pick": "first",
                **_plan(2, 50, 1, levels=[4, 16])[2]})
    assert out["relay_distance"] == 0 and out["ratio"] >= 1
    out = _run(capsys, "solve", "--strategy", "2", "--n", "50")
    _same(out, {"strategy": 2, "n": 50, "seed": 1, "r_comm": 0.09, "levels": [1, 16], "pick": "first",
                **_plan(2, 50, 1, levels=[1, 16])[2]})


def test_strategy1_says_whether_theorem4_holds(capsys):
    inst, _, costs = _plan(1, 200, 1)
    assert components(inst.robots, 0.09).max() + 1 == 9  # the README's instance
    for extra, achievable in (([], False), (["--r-comm", "0.5"], True), (["--r-comm", "0.5", "--r-sense", "0.05"], False)):
        out = _run(capsys, "solve", "--strategy", "1", *extra)
        r_comm = float(extra[1]) if extra else 0.09
        r_sense = float(extra[3]) if len(extra) > 2 else None
        assert optimality_achievable(inst.robots, inst.targets, r_comm, r_sense or math.sqrt(2)) == achievable
        _same(out, {"strategy": 1, "n": 200, "seed": 1, "r_comm": r_comm, "r_sense": r_sense, **costs,
                    "achievable": achievable})
        assert out["ratio"] == 1.0


def test_bounds_prints_every_count(capsys):
    out = _run(capsys, "bounds", "--r-comm", "0.05", "--eps", "0.01")
    _same(out, {"r_comm": 0.05, "eps": 0.01, "lemma5_n": bounds.lemma5_n(0.05, 0.01),
                "corollary6_n": bounds.corollary6_n(0.05, 0.01), "penrose_n": bounds.penrose_n(0.05, 0.99)})
    out = _run(capsys, "bounds", "--r-comm", "0.05", "--eps", "0.01", "--r-sense", "0.1")
    _same(out, {"r_comm": 0.05, "eps": 0.01, "lemma5_n": bounds.lemma5_n(0.05, 0.01),
                "corollary6_n": bounds.corollary6_n(0.05, 0.01), "penrose_n": bounds.penrose_n(0.05, 0.99),
                "r_sense": 0.1, "lemma11_n": bounds.lemma11_n(0.1, 0.01),
                "theorem12_n": bounds.theorem12_n(0.05, 0.1, 0.01)})


def test_inputs_are_echoed_exactly_and_small_results_keep_their_digits(capsys):
    for eps in ("4e-7", "0.9999999", "0.123456789"):
        out = _run(capsys, "bounds", "--r-comm", "0.05", "--eps", eps)
        assert out["eps"] == float(eps)
    out = _run(capsys, "bounds", "--r-comm", "3", "--eps", "0.9999999")  # one square: n = log(1 / eps)
    assert math.isclose(out["lemma5_n"], bounds.lemma5_n(3, 0.9999999), rel_tol=1e-6) and out["lemma5_n"] < 1e-6
    out = _run(capsys, "connectivity", "--n", "50", "--r-comm", "0.0000004", "--trials", "2")
    assert out == {"n": 50, "r_comm": 4e-7, "trials": 2, "connected": 0.0}


def _connected(pts, r):
    """G(0) connected? Breadth-first search on all pairwise distances."""
    near = np.hypot(*(pts[:, None, :] - pts[None, :, :]).transpose(2, 0, 1)) <= r
    seen, todo = {0}, [0]
    while todo:
        new = set(np.flatnonzero(near[todo.pop()]).tolist()) - seen
        seen |= new
        todo += new
    return len(seen) == len(pts)


def test_connectivity_draws_a_fresh_placement_per_trial(capsys):
    out = _run(capsys, "connectivity", "--n", "40", "--r-comm", "0.2", "--trials", "300", "--seed", "5")
    rng = np.random.default_rng(5)
    hits = sum(_connected(rng.random((40, 2)), 0.2) for _ in range(300))
    assert 0 < hits < 300  # n = 40 is in the transition at r = 0.2 (Fig. 9: about 6 %)
    _same(out, {"n": 40, "r_comm": 0.2, "trials": 300, "connected": hits / 300})


@pytest.mark.parametrize("argv", [
    "solve --n -1", "solve --seed -1", "solve --r-comm nan", "solve --r-comm 0", "solve --r-sense 0",
    "solve --r-sense -1", "solve --r-sense 1e-7", "solve --strategy 2 --levels 0", "solve --strategy 2 --levels 1,-2",
    "solve --strategy 2 --levels 4.5", "solve --strategy 2 --levels 3,8", "solve --strategy 5 --r-comm 0.2",
    "solve --r-comm 1e-6", "solve --strategy 3 --n 2 --r-comm 1e-6", "solve --strategy 5 --r-comm 1e-6",
    "bounds --r-comm 0", "bounds --r-comm inf", "bounds --r-comm 0.1 --eps 1", "bounds --r-comm 0.05 --r-sense inf",
    "bounds --r-comm 1e-300", "connectivity --n 10 --r-comm 0.1 --trials 0",
    "connectivity --n 10 --r-comm 0.1 --trials -5", "connectivity --n 10 --r-comm 0.1 --seed -1",
    "connectivity --n -1 --r-comm 0.1", "connectivity --n 10 --r-comm -1",
])
def test_bad_arguments_give_a_usage_error(capsys, argv):
    with pytest.raises(SystemExit) as e:
        main(argv.split())
    assert e.value.code == 2
    err = capsys.readouterr().err
    assert "usage:" in err and "error:" in err and "Traceback" not in err


@pytest.mark.parametrize("argv, name", [
    ("solve --r-comm 1e-6", "r_comm = 1e-06"),
    ("solve --r-sense 1e-5 --r-comm 1e-6", "r_comm = 1e-06"),
    ("solve --r-sense 1e-7 --r-comm 0.09", "r_sense = 1e-07"),
])
def test_radius_errors_name_the_radius(capsys, argv, name):
    with pytest.raises(SystemExit):
        main(argv.split())
    assert name in capsys.readouterr().err


def test_help_is_plain_text(capsys):
    with pytest.raises(SystemExit):
        main(["--help"])
    out = capsys.readouterr().out
    assert "``" not in out and "TAC 2015" in out
