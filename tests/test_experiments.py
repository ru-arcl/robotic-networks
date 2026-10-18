import math
import time

import numpy as np
import pytest

from robotic_networks import experiments as E
from robotic_networks.connectivity import is_connected
from robotic_networks.strategies import solve, strategy2, strategy3


def _square(x, y):
    return 2 * x + 3 * y


def _timed(i, gb):
    start = time.time()
    time.sleep(0.1)
    return i, start, time.time()


def test_pmap_keeps_order_and_respects_a_tiny_memory_budget():
    tasks = [(i, i + 1) for i in range(7)]
    want = [_square(*t) for t in tasks]
    assert E._pmap(_square, tasks, workers=1) == want
    assert E._pmap(_square, tasks, workers=3, mem=lambda x, y: x, mem_gb=0.5) == want
    # Tasks overlap only while their estimates fit in 1 GB; the 1.5 GB one runs alone.
    gb = [0.6, 0.1, 0.6, 0.1, 0.6, 1.5, 0.1]
    out = E._pmap(_timed, list(enumerate(gb)), workers=3, mem=lambda i, g: g, mem_gb=1.0)
    assert [o[0] for o in out] == list(range(len(gb)))
    overlaps = {(i, j) for i, s, e in out for j, s2, e2 in out if i < j and s < e2 and s2 < e}
    assert all(gb[i] + gb[j] <= 1.0 for i, j in overlaps), overlaps
    assert overlaps  # the budget still lets small tasks share the pool


def test_connected_agrees_with_is_connected(monkeypatch):
    rng = np.random.default_rng(5)
    for _ in range(300):
        r = float(rng.choice([0.2, 0.1, 0.05]))
        n = int(rng.integers(2, 3 * E.fig9_n(r, 1)))
        pts = rng.random((n, 2))
        assert E.connected(pts, r) == is_connected(pts, r)
    assert E.connected(np.zeros((1, 2)), 0.1)
    assert not E.connected(np.array([[0.1, 0.1], [0.9, 0.9]]), 0.2)
    assert not E.connected(np.array([[0.95, 0.5], [3.0, 0.5]]), 0.2)  # outside Q: no shortcut
    assert not E.connected(np.random.default_rng(0).random((100, 2)), 1e-5)  # no 223607^2 grid
    # two clusters 0.2018 apart: squares of side just above r/sqrt(5) would call this connected
    two = np.r_[np.tile([0.001, 0.001], (20, 1)), np.tile([0.1817, 0.0908], (20, 1))]
    assert E.bounds.SQRT5 / 0.2 < 2 * math.sqrt(len(two))  # the shortcut is tried
    assert not is_connected(two, 0.2) and not E.connected(two, 0.2)
    for r in (-0.2, math.nan):
        with pytest.raises(ValueError):
            E.connected(two, r)
    dense = rng.random((3000, 2))
    assert is_connected(dense, 0.2)

    def fail(*_):
        raise AssertionError("the occupied-square test should decide this case")

    monkeypatch.setattr(E, "is_connected", fail)
    assert E.connected(dense, 0.2)


def test_fig9_counts_and_rates():
    assert [E.fig9_n(0.2, k) for k in range(1, 7)] == [40, 80, 121, 161, 201, 241]
    assert E.fig9_n(0.01, 1) == 46052 and E.fig9_n(0.01, 6) == 276310
    res = E.fig9((0.2,), (1, 2, 6), trials=40, workers=1)
    lo, mid, hi = (p["connected"] for p in res["points"])
    # rates strictly inside (0, 1) show that the trials are independent placements
    assert 0 < lo < 0.4 and 0.4 < mid < 0.9 and hi > 0.9 and res["points"][0]["n"] == 40
    assert res == E.fig9((0.2,), (1, 2, 6), trials=40, workers=2)  # independent of the pool


def test_fig9_and_table1_label_every_point_with_its_own_case():
    res = E.fig9((0.2, 0.1), (1, 2), trials=4, seed=3, workers=1)
    assert [(p["r_comm"], p["k"]) for p in res["points"]] == [(0.2, 1), (0.2, 2), (0.1, 1), (0.1, 2)]
    for p in res["points"]:
        assert p["n"] == E.fig9_n(p["r_comm"], p["k"])
        assert p["connected"] == E.connectivity_rates([(p["n"], p["r_comm"])], 4, 3, workers=1)[0]
    res = E.table1((0.5, 0.9), (0.2, 0.1), trials=3, seed=4, workers=1)
    assert [(row["prob"], row["r_comm"]) for row in res["rows"]] == [(0.5, 0.2), (0.5, 0.1), (0.9, 0.2), (0.9, 0.1)]
    for row in res["rows"]:
        want = E.table1_n(row["prob"], row["r_comm"])
        for col, n in want.items():
            assert row[col]["n"] == n
            assert row[col]["connected"] == E.connectivity_rates([(n, row["r_comm"])], 3, 4, workers=1)[0]


def test_connectivity_chunks_cover_each_trial_once():
    tasks, owner = E._connectivity_tasks([(100, 0.2), (50, 0.1)], 7, 0, work=300)
    for c, n in enumerate((100, 50)):
        mine = [t for t, o in zip(tasks, owner) if o == c]
        assert sorted(i for t in mine for i in range(t[3], t[4])) == list(range(7))


def test_table1_counts():
    # eq. (4) larger root, eq. (7) with eps = 1 - p, and the ceil(1/r) variant, all rounded up
    assert E.table1_n(0.9, 0.2) == {"eq4": 49, "eq7": 1048, "eq7_side_r": 139}
    assert E.table1_n(0.1, 0.2) == {"eq4": 15, "eq7": 731, "eq7_side_r": 84}
    assert E.table1_n(0.99, 0.2)["eq4"] == 71
    res = E.table1((0.5,), (0.2,), trials=30, workers=1)
    row = res["rows"][0]
    assert row["eq7"]["connected"] == 1.0 and row["eq4"]["connected"] < 0.2
    assert 0.6 < row["eq7_side_r"]["connected"] < 0.97  # strictly inside (0, 1): independent trials
    assert set(res["columns"]) == {"eq4", "eq7", "eq7_side_r"}


def test_instances_differ_by_index_and_seed():
    a, b, c = E.instance(50, 0, 1), E.instance(50, 1, 1), E.instance(50, 0, 2)
    assert not np.allclose(a.robots, b.robots) and not np.allclose(a.robots, c.robots)
    assert not np.allclose(a.robots, a.targets)
    assert np.array_equal(a.robots, E.instance(50, 0, 1).robots)  # but reproducible


def test_fig6_small():
    res = E.fig6((10, 60), runs=3, workers=1)
    assert [p["n"] for p in res["points"]] == [10, 60]
    for p in res["points"]:
        vals = [E._dstar_ratio(p["n"], j, res["seed"]) for j in range(3)]
        assert p["runs"] == 3 and 0.3 < p["mean"] < 0.8 and p["std"] > 0
        assert math.isclose(p["mean"], np.mean(vals)) and math.isclose(p["std"], np.std(vals, ddof=1))
    assert res == E.fig6((10, 60), runs=3, workers=2)


@pytest.mark.parametrize("r", (0.16, 0.057))
def test_strategy3_relay_reproduces_strategy3(r):
    for n in (0, 1, 40, 150):
        inst = E.instance(n, 1, 7)
        plan = strategy3(inst, r)
        relay, start = E.strategy3_relay(inst, r)
        d_star = plan.meta["optimal_cost"]
        assert math.isclose(plan.D, d_star + relay, rel_tol=1e-12, abs_tol=1e-12)
        assert math.isclose(plan.T, start.sum() + d_star, rel_tol=1e-12, abs_tol=1e-12)


def test_strategies_small():
    res = E.strategies((60, 120), (0.16, 0.09), instances=2, workers=1)
    assert len(res["records"]) == 4
    for rec in res["records"]:
        inst = E.instance(rec["n"], rec["instance"], res["seed"])
        for rk, row in rec["by_r"].items():
            D, T, b, r = row["D"], row["T"], row["b"], float(rk)
            assert D["s3"] >= rec["D_star"] - 1e-9
            assert D["s3"] < rec["D_star"] + 2 * b + 2  # Section VI-A bound
            # every entry is the plan it names, on the same instance
            p3 = strategy3(inst, r)
            assert math.isclose(D["s3"], p3.D) and math.isclose(T["s3"], p3.T)
            k = math.isqrt(b)
            for pick in E.PICKS:
                p4 = solve(inst, 4, r_comm=r, pick=pick)
                assert math.isclose(D[f"s4_{pick}"], p4.D) and math.isclose(T[f"s4_{pick}"], p4.T)
                assert math.isclose(D[f"s2two_{pick}"], strategy2(inst, [1, b], pick).D)
                if k * k == b:
                    p5 = solve(inst, 5, r_comm=r, pick=pick)
                    assert math.isclose(D[f"s5_{pick}"], p5.D) and math.isclose(T[f"s5_{pick}"], p5.T)
                    assert math.isclose(D[f"s2three_{pick}"], strategy2(inst, [1, k, b], pick).D)
                else:
                    assert f"s5_{pick}" not in D and f"s2three_{pick}" not in D
                assert D[f"s4_{pick}"] > D[f"s2two_{pick}"] >= rec["D_star"] - 1e-9
    s = res["summary"]
    assert s["n"] == [60, 120] and set(s["by_r"]) == {"0.16", "0.09"}
    for a, n in enumerate(s["n"]):
        recs = [rec for rec in res["records"] if rec["n"] == n]
        for rk, entry in s["by_r"].items():
            for key, v in entry["D_ratio"].items():
                want = [rec["by_r"][rk]["D"][key] / rec["D_star"] for rec in recs]
                assert math.isclose(v["mean"][a], np.mean(want)) and math.isclose(v["std"][a], np.std(want, ddof=1))
            for key, v in entry["T_ratio"].items():
                want = [rec["by_r"][rk]["T"][key] / rec["by_r"][rk]["T"]["s3"] for rec in recs]
                assert math.isclose(v["mean"][a], np.mean(want)) and math.isclose(v["std"][a], np.std(want, ddof=1))
    assert set(s["by_r"]["0.16"]["T_ratio"]) == {"s4_first", "s4_optimal", "s5_first", "s5_optimal"}


def test_table2_small(monkeypatch):
    timed = []
    hier, opt = E.hierarchical_assignment, E.optimal_assignment

    def spy_hier(x, y, levels, pick):
        timed.append(tuple(levels))
        return hier(x, y, levels, pick)

    def spy_opt(x, y):
        timed.append("s3")
        return opt(x, y)

    monkeypatch.setattr(E, "hierarchical_assignment", spy_hier)
    monkeypatch.setattr(E, "optimal_assignment", spy_opt)
    res = E.table2((50,), (0.16, 0.1), instances=1)
    row = res["rows"][0]
    assert row["s3"] > 0 and set(row["s4"]) == {"0.16", "0.1"}
    assert set(row["s5"]) == {"0.16"}  # b = 15 for r_comm = 0.1 is not a perfect square
    # Strategy 4 times levels [1, b], Strategy 5 [1, sqrt(b), b], Strategy 3 one optimal assignment
    assert set(timed) == {"s3", (1, 9), (1, 3, 9), (1, 15)}
