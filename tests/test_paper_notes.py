"""Facts that docs/notes relies on: where our TAC 2015 paper and its conference versions need a correction.

Each test pins one claim of the notes with a small, seeded computation. The
notes' full reproductions are ``python docs/notes/reproduce.py``.
"""

import math
import sys
from pathlib import Path

import numpy as np

from robotic_networks import experiments
from robotic_networks.hierarchical import hierarchical_assignment
from robotic_networks.strategies import strategy2, strategy4

NOTES = Path(__file__).resolve().parents[1] / "docs" / "notes"
if str(NOTES) not in sys.path:
    sys.path.insert(0, str(NOTES))

import model1_relay as relay1  # noqa: E402
import reproduce as rp  # noqa: E402


def test_printed_timeouts_are_inverted():
    b, c = 9, 5
    printed = [relay1.wait_time(i, 1, b, "printed") for i in range(1, c)]
    corrected = [relay1.wait_time(i, 1, b, "corrected") for i in range(1, c)]
    assert printed == sorted(printed, reverse=True) and printed[0] == 4 / 9  # row 1 waits longest
    assert corrected == sorted(corrected) and corrected[0] == 0  # row 1 leaves at t = 0, as the text says
    assert relay1.wait_time(c, 1, b, "printed") > relay1.wait_time(c, 4, b, "printed")


def test_counterexample_loses_a_robot_only_with_printed_timeouts():
    res, names = relay1.run_example(relay1.COUNTEREXAMPLE, wait="printed")
    assert not res.complete and [names[k] for k in res.missing] == ["A"]
    res, names = relay1.run_example(relay1.COUNTEREXAMPLE, wait="corrected")
    assert res.complete and res.t_all < 0.1


def test_empty_middle_square_stops_both_carriers_under_the_literal_rule():
    res, names = relay1.run_example(relay1.EMPTY_MIDDLE, wait="corrected", handover="literal")
    assert sorted(names[k] for k in res.missing) == ["B", "T"]
    res, _ = relay1.run_example(relay1.EMPTY_MIDDLE, wait="corrected", handover="fixed")
    assert res.complete


def test_printed_timeouts_lose_information_on_random_instances():
    runs = [relay1.random_run(200, 0.057, s, "printed") for s in range(6)]
    assert not all(r.complete for r in runs)
    assert all(relay1.random_run(200, 0.057, s, "corrected").complete for s in range(6))


def test_package_relay_stays_below_the_sharp_bound():
    for r in (0.09, 0.04):
        b = math.ceil(math.sqrt(2) / r)
        for n in (100, 400):
            relay, _ = experiments.strategy3_relay(experiments.instance(n, 0, 3), r)
            assert relay <= 2 * (b - 1 / b) < 2 * b + 2


def test_theorem10_printed_partition_admits_a_close_pair_across_the_block():
    r = 0.1
    b = math.floor(1.1 / r)
    assert b == 11 and 1 / b < r  # the side is smaller than r_comm, not larger
    A, B = (0.18082, 0.13636), (0.27373, 0.13636)
    assert int(A[0] * b) == 1 and int(A[1] * b) == 1  # center square of the block [0, 3/b]^2
    assert B[0] > 3 / b  # outside the block
    assert math.dist(A, B) < r
    assert 1 / math.floor(1 / (1.1 * r)) > r  # the intended partition


def test_speedup_for_m10_is_about_100_not_1000():
    n = 1e4

    def s(m):
        return n ** 3 / (n ** 3 / m ** 2 + (m * n) ** 1.5)

    assert 99 < s(10) < 101
    assert max(s(m) for m in range(2, 400)) < 1400


def test_table1_second_entry_matches_squares_of_side_r_not_eq7():
    counts = [experiments.table1_n(p, 0.2) for p in rp.PROBS]
    assert [c["eq7_side_r"] for c in counts] == [84, 98, 139, 196]
    assert [c["eq7"] for c in counts] == [731, 816, 1048, 1379]
    g = np.random.default_rng(5)
    p84 = np.mean([experiments.connected(g.random((84, 2)), 0.2) for _ in range(600)])
    assert abs(p84 - 0.82) < 0.06  # printed 0.82
    assert all(experiments.connected(g.random((731, 2)), 0.2) for _ in range(100))  # (7) as printed: ~1


def test_figure10_small_n_breaks_the_2b_plus_2_bound():
    ratio = rp.paper_series("fig10", 0.04)[100]  # 11.99 at m = 1296, n = 100
    d = np.mean([rp.dstar(100, i) for i in range(10)])
    assert (ratio - 1) * d > 2 * 36 + 2


def test_strategy4_never_beats_strategy2_on_shared_instances():
    assert rp.paper_series("fig11", 0.16)[10000] < rp.paper_series("fig14", 0.16)[10000]  # the paper's plot
    inst = experiments.instance(500, 0, 4)
    assert strategy4(inst, 0.16).D >= strategy2(inst, [1, 9]).D


def test_isccsp_strict_tests_leave_robots_unassigned():
    for i in range(5):
        inst = experiments.instance(200, i, 22)
        strict, _ = rp.strategy2_variant(inst.robots, inst.targets, [1, 9], strict=True)
        tac, _ = rp.strategy2_variant(inst.robots, inst.targets, [1, 9], strict=False)
        assert (strict < 0).sum() > 0 and (tac >= 0).all()


def test_lemma14_identity_and_exact_mean():
    g = np.random.default_rng(6)
    for b in (3, 9):
        for n in (10, 1000):
            S = rp.surplus(g.random((n, 2)), g.random((n, 2)), b)
            assert S.sum() == 0 and 2 * np.maximum(S, 0).sum() == np.abs(S).sum()
    eu = rp.expected_unmatched(1000, 81)
    assert abs(eu - 158.8) < 0.1 and eu < math.sqrt(1000 * 80 / 2) < math.sqrt(81 * 1000 / 2)
    inst = experiments.instance(1000, 0, 6)
    h = hierarchical_assignment(inst.robots, inst.targets, [1, 9])
    S = rp.surplus(inst.robots, inst.targets, 9)
    assert h.matched_by_level[0] == np.maximum(S, 0).sum()


def test_p2_ratio_grows_with_n_for_the_two_level_hierarchy():
    g = np.random.default_rng(7)
    ratio = {}
    for n in (200, 1600):
        vals = []
        for _ in range(2):
            X, Y = g.random((n, 2)), g.random((n, 2))
            _, c = rp.strategy2_variant(X, Y, [1, 9], cost_p=2, pick="optimal")
            vals.append(c / rp.optimal_cost_p(X, Y, 2))
        ratio[n] = np.mean(vals)
    assert ratio[200] > 1.5 and ratio[1600] > 1.4 * ratio[200]


def test_reproduce_script_runs_quick_items(capsys):
    assert rp.main(["speedup", "min-ratio", "thm10", "perfect-square"]) == 0
    out = capsys.readouterr().out
    assert "99.7" in out and "1.0274" in out and "0.0929" in out
