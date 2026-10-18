import math

import numpy as np
import pytest

from robotic_networks import bounds
from robotic_networks.assignment import brute_force_assignment, optimal_assignment
from robotic_networks.connectivity import all_targets_observed, components, is_connected, optimality_achievable
from robotic_networks.grid import cell_bounds, cells_per_side_comm, check_nested, coarsen, row_col
from robotic_networks.hierarchical import hierarchical_assignment, quad_levels
from robotic_networks.instance import Instance, random_instance
from robotic_networks.rng import Mulberry32
from robotic_networks.strategies import solve


def test_mulberry32_matches_javascript():
    # values printed by the JavaScript one-liner used in docs/js/engine.js
    expect = {0: [1144304738, 1416247, 958946056, 627933444], 42: [2581720956, 1925393290, 3661312704, 2876485805]}
    for seed, vals in expect.items():
        g = Mulberry32(seed)
        assert [g.next_u32() for _ in range(4)] == vals


def test_random_instance_shapes_and_bounds():
    for gen in ("portable", "numpy"):
        inst = random_instance(50, 7, generator=gen)
        assert inst.robots.shape == inst.targets.shape == (50, 2)
        assert inst.robots.min() >= 0 and inst.robots.max() < 1
    assert random_instance(0).n == 0
    with pytest.raises(ValueError):
        Instance(np.zeros((2, 2)), np.zeros((3, 2)))
    with pytest.raises(ValueError):
        Instance([[1.5, 0]], [[0, 0]])
    nan = float("nan")
    for bad in ([[nan, 0.5], [0.2, 0.2]], [[0.5, 0.5], [0.2, nan]]):
        with pytest.raises(ValueError, match="unit square"):
            Instance(bad, [[0.5, 0.5], [0.1, 0.1]])
        with pytest.raises(ValueError, match="unit square"):
            Instance([[0.5, 0.5], [0.1, 0.1]], bad)
    assert Instance([], []).robots.shape == (0, 2)


def test_the_unit_square_is_closed():
    """Q = [0, 1]^2 includes x = 1, y = 1 and the corners; row_col puts them in the last column and row 0."""
    inst = Instance([[1.0, 1.0], [0.5, 0.0]], [[0.0, 0.0], [1.0, 0.5]])
    r, c = row_col(inst.robots, 9)
    assert list(r) == [0, 8] and list(c) == [8, 4]
    for s in (1, 2, 3, 4, 5):
        plan = solve(inst, s, r_comm=0.16, levels=[1, 3, 9])
        assert np.allclose(plan.positions(plan.duration + 1), inst.targets[plan.perm])


def test_instances_compare_by_value_and_hash():
    a, b, c = random_instance(5, 1), random_instance(5, 1), random_instance(5, 2)
    assert a == b and not a != b and a != c and a in [b] and a != "a"
    assert hash(a) == hash(b) and len({a, b, c}) == 2
    assert Instance([], []) == random_instance(0, 1) and hash(Instance([], [])) == hash(random_instance(0, 1))
    zero = Instance([[0.0, 0.5]], [[0.5, 0.5]])
    assert zero == Instance([[-0.0, 0.5]], [[0.5, 0.5]]) and hash(zero) == hash(Instance([[-0.0, 0.5]], [[0.5, 0.5]]))
    assert Instance(a.robots, a.targets[::-1]) != a  # same points, other targets order
    p, q = solve(a, 1), solve(b, 1)
    assert p == p and p != q and len({p, q}) == 2  # plans compare by identity


def test_point_arrays_must_be_n_by_2():
    xs, ys = [0.1, 0.2, 0.3, 0.9], [0.5, 0.6, 0.7, 0.8]
    for bad in (np.array([xs, ys]), np.zeros((3, 3)), np.zeros((2, 2, 2)), [0.5, 0.5], np.zeros((0, 3))):
        with pytest.raises(ValueError, match=r"\(n, 2\)"):
            Instance(bad, bad)
        with pytest.raises(ValueError, match=r"\(n, 2\)"):
            components(bad, 0.15)
        with pytest.raises(ValueError, match=r"\(n, 2\)"):
            hierarchical_assignment(bad, bad, [1, 2])
        with pytest.raises(ValueError, match=r"\(n, 2\)"):
            optimal_assignment(bad, bad)
        with pytest.raises(ValueError, match=r"\(n, 2\)"):
            all_targets_observed(np.c_[xs, ys], bad, 0.2)
    with pytest.raises(ValueError, match=r"\(n, 2\)"):
        Instance(np.zeros((2, 3)), np.zeros((3, 2)))
    assert list(components(np.c_[xs, ys], 0.15)) == [0, 0, 0, 1]


def test_instance_owns_its_arrays():
    rng = np.random.default_rng(0)
    a, b = rng.random((50, 2)), rng.random((50, 2))
    keep_a, keep_b = a.copy(), b.copy()
    inst = Instance(a, b)
    cost = optimal_assignment(inst.robots, inst.targets)[1]
    a[:] = 5.0
    b[:] = 0.0
    assert not np.shares_memory(a, inst.robots) and not np.shares_memory(b, inst.targets)
    assert np.array_equal(inst.robots, keep_a) and np.array_equal(inst.targets, keep_b)
    assert optimal_assignment(inst.robots, inst.targets)[1] == cost
    with pytest.raises(ValueError):
        inst.robots[0, 0] = 0.5  # read-only


def test_assignment_matches_brute_force():
    for seed in range(30):
        inst = random_instance(7, seed)
        p, c = optimal_assignment(inst.robots, inst.targets)
        q, d = brute_force_assignment(inst.robots, inst.targets)
        assert list(p) == list(q) and math.isclose(c, d, rel_tol=1e-12)


def test_rectangular_assignment_matches_smaller_side():
    inst = random_instance(6, 3)
    p, c = optimal_assignment(inst.robots[:6], inst.targets[:3])
    assert sorted(x for x in p if x >= 0) == [0, 1, 2] and (p == -1).sum() == 3


def test_grid_rows_from_top_and_nesting():
    pts = np.array([[0.0, 0.999], [0.999, 0.0], [0.5, 0.5]])
    r, c = row_col(pts, 4)
    assert list(r) == [0, 3, 2] and list(c) == [0, 3, 2]
    rng = np.random.default_rng(0)
    p = rng.random((2000, 2))
    rf, cf = row_col(p, 36)
    rc, cc = coarsen(rf, cf, 36, 6)
    xs, ys = p[:, 0], p[:, 1]
    assert np.all((cc / 6 <= xs) & (xs <= (cc + 1) / 6))
    assert np.all((1 - (rc + 1) / 6 <= ys) & (ys <= 1 - rc / 6))
    assert cells_per_side_comm(0.16) == 9 and cells_per_side_comm(0.04) == 36
    assert cell_bounds(0, 0, 4) == (0.0, 0.25, 0.75, 1.0) and cell_bounds(3, 1, 4) == (0.25, 0.5, 0.0, 0.25)
    with pytest.raises(ValueError):
        coarsen(rf, cf, 36, 5)


def _components_bruteforce(pts, r):
    n = len(pts)
    parent = list(range(n))

    def find(a):
        while parent[a] != a:
            parent[a] = parent[parent[a]]
            a = parent[a]
        return a

    for i in range(n):
        for j in range(i + 1, n):
            if math.dist(pts[i], pts[j]) <= r:
                parent[find(i)] = find(j)
    return len({find(i) for i in range(n)})


def test_components_against_bruteforce():
    for seed in range(10):
        inst = random_instance(120, seed)
        for r in (0.05, 0.1, 0.2):
            lab = components(inst.robots, r)
            assert lab.max() + 1 == _components_bruteforce(inst.robots, r)
            assert lab[0] == 0
    assert is_connected(np.array([[0.1, 0.1], [0.2, 0.1]]), 0.11)
    assert not is_connected(np.array([[0.1, 0.1], [0.3, 0.1]]), 0.11)
    assert components(inst.robots, 0).max() + 1 == 120  # no edges, but a valid radius


@pytest.mark.parametrize("r", (-1.0, -0.3, -math.inf, math.nan))
def test_negative_or_nan_radius_is_an_error(r):
    inst = random_instance(40, 1)
    one = inst.robots[:1]
    for call in (lambda: components(inst.robots, r), lambda: is_connected(inst.robots, r),
                 lambda: is_connected(one, r),
                 lambda: optimality_achievable(inst.robots, inst.targets, r, 2.0),
                 lambda: optimality_achievable(inst.robots, inst.targets, 2.0, r),
                 lambda: all_targets_observed(inst.robots, inst.targets, r)):
        with pytest.raises(ValueError, match="must be non-negative"):
            call()
    with pytest.raises(ValueError, match="r_comm must be positive"):
        cells_per_side_comm(r)


def test_optimality_achievable():
    """Theorem 4: both G(0) connected and every target seen."""
    robots = np.array([[0.1, 0.1], [0.3, 0.1]])
    near = np.array([[0.1, 0.2], [0.3, 0.2]])
    far = np.array([[0.1, 0.2], [0.9, 0.9]])
    assert optimality_achievable(robots, near, 0.25, 0.15)  # connected, all seen
    assert not optimality_achievable(robots, near, 0.15, 0.15)  # disconnected, all seen
    assert not optimality_achievable(robots, far, 0.25, 0.15)  # connected, one target unseen
    assert not optimality_achievable(robots, far, 0.15, 0.15)  # neither
    spread = np.array([[0.1, 0.1], [0.9, 0.9]])
    assert not optimality_achievable(spread, spread.copy(), 0.2, 2.0)
    inst = random_instance(30, 1)
    assert optimality_achievable(inst.robots, inst.targets, 2, 2)
    assert not optimality_achievable(inst.robots, inst.targets, 0.01, 2)


def test_targets_observed():
    robots = np.array([[0.5, 0.5]])
    assert all_targets_observed(robots, np.array([[0.5, 0.6]]), 0.1 + 1e-12)
    assert not all_targets_observed(robots, np.array([[0.5, 0.7]]), 0.1)
    assert all_targets_observed(robots, np.array([[0.5, 0.75]]), 0.25)  # exactly at r_sense counts
    # every target must be seen, not every robot see a target
    robots = np.array([[0.1, 0.1], [0.1, 0.12]])
    targets = np.array([[0.1, 0.11], [0.9, 0.9]])
    assert not all_targets_observed(robots, targets, 0.1)
    assert not optimality_achievable(robots, targets, 0.5, 0.1)
    assert all_targets_observed(targets, robots, 0.1)  # swapped: both robots are near target 0
    assert not all_targets_observed(np.zeros((0, 2)), [[0.5, 0.5]], 0.1)  # no robots see nothing
    assert all_targets_observed(np.zeros((0, 2)), np.zeros((0, 2)), 0.1)


def test_targets_observed_against_bruteforce():
    rng = np.random.default_rng(3)
    seen = set()
    for _ in range(200):
        robots = rng.random((int(rng.integers(1, 30)), 2))
        targets = rng.random((int(rng.integers(1, 30)), 2))
        for r in (0.05, 0.08, 0.12, 0.2):
            want = all(min(math.dist(p, t) for p in robots) <= r for t in targets)
            assert all_targets_observed(robots, targets, r) == want
            seen.add(want)
    assert seen == {True, False}


def test_bound_formulas():
    # eq. (7): b = ceil(sqrt5/0.1) = 23, m = 529
    assert math.isclose(bounds.lemma5_n(0.1, 0.01), 529 * math.log(52900))
    assert math.isclose(bounds.corollary6_n(0.1, 0.01), 529 * math.log((529 / 2 + 23) / 0.01))  # eq. (8)
    assert bounds.corollary6_n(0.1, 0.01) < bounds.lemma5_n(0.1, 0.01)
    assert math.isclose(bounds.lemma7_n(0.1, 1), (2 * math.log(23) + 1) * 529)  # eq. (9)
    # eq. (14): m = ceil(sqrt2/0.1)^2 = 15^2; eq. (15): theta = sqrt5 0.05, m = ceil(sqrt10/theta)^2 = 29^2
    assert math.isclose(bounds.lemma11_n(0.1, 0.05), 225 * math.log(225 / 0.05))
    assert math.isclose(bounds.theorem12_n(0.1, 0.05, 0.01), 841 * math.log(84100))
    # eq. (15) reduces to eq. (7) when sqrt2 r_comm is the smaller side
    assert math.isclose(bounds.theorem12_n(0.1, 1.0, 0.05), bounds.lemma5_n(0.1, 0.05))
    assert math.isclose(bounds.theorem12_n(1.0, 0.1, 0.05), bounds.lemma11_n(0.1, 0.05))
    # Penrose: pi n r^2 - log n = c with exp(-exp(-c)) = p
    n = bounds.penrose_n(0.05, 0.9)
    c = -math.log(-math.log(0.9))
    assert math.isclose(math.pi * n * 0.05 ** 2 - math.log(n), c, abs_tol=1e-9)
    assert math.isclose(bounds.hierarchy_overhead(100, [1, 2, 4]), 2 * math.sqrt(4 * 100))
    assert bounds.rendezvous_overhead(9) == 20  # 2b + 2
    assert math.isclose(bounds.corollary18_extra(100, 81), 90 + 18 + 2)  # sqrt(mn) + 2 sqrt(m) + 2
    assert math.isclose(bounds.corollary19_extra(100, 81), 2 * math.sqrt(900) + 36 + 2)
    assert math.isclose(bounds.lemma14_unmatched(200, 5), 20)  # sqrt(n (m - 1) / 2)
    assert bounds.sweep_overhead(0.05, 0.09) == 26  # 2 ceil(10) + ceil(5.6)
    with pytest.raises(ValueError):
        bounds.lemma5_n(0, 0.1)
    with pytest.raises(ValueError):
        bounds.lemma11_n(0.1, 1)


def test_hierarchical_matches_everything_and_counts():
    assert quad_levels(4) == [1, 2, 4, 8] and quad_levels(1) == [1]  # m_i = 4^(i-1) squares
    inst = random_instance(500, 11, generator="numpy")
    for levels in ([9], [3, 9], quad_levels(4)):
        for pick in ("first", "optimal"):
            h = hierarchical_assignment(inst.robots, inst.targets, levels, pick)
            assert sorted(h.perm) == list(range(500))
            assert math.isclose(sum(h.cost_by_level), h.cost)
            assert sum(h.matched_by_level) == 500
            d = np.hypot(*(inst.robots - inst.targets[h.perm]).T)
            for li in range(len(h.levels)):
                at = h.level == li + 1
                assert h.matched_by_level[li] == at.sum()
                assert math.isclose(h.cost_by_level[li], d[at].sum(), abs_tol=1e-12)
    # a single level is the optimal assignment
    h = hierarchical_assignment(inst.robots, inst.targets, [1])
    assert math.isclose(h.cost, optimal_assignment(inst.robots, inst.targets)[1])


@pytest.mark.parametrize("levels", ([1, 0], [0], [1, -2], [-2], [3, 8], [1, 4.5], [2, math.nan], ["4"]))
def test_bad_levels_are_rejected(levels):
    inst = random_instance(50, 2)
    with pytest.raises(ValueError, match="levels must be"):
        hierarchical_assignment(inst.robots, inst.targets, levels)
    with pytest.raises(ValueError, match="levels must be"):
        check_nested(levels)


def test_integral_levels_of_any_type_are_accepted():
    inst = random_instance(50, 2)
    want = hierarchical_assignment(inst.robots, inst.targets, [1, 3, 9])
    for levels in ([3, 9], [1.0, 3.0, 9.0], np.array([1, 3, 9]), (np.int64(3), 9)):
        h = hierarchical_assignment(inst.robots, inst.targets, levels)
        assert h.levels == (1, 3, 9) and list(h.perm) == list(want.perm)
    with pytest.raises(ValueError, match="pick"):
        hierarchical_assignment(inst.robots, inst.targets, [2], "best")


def test_hierarchical_needs_points_in_the_unit_square():
    inst = random_instance(4, 2)
    for bad in ([1.5, 0.5], [0.5, -0.1], [math.nan, 0.5]):
        for robots, targets in ((np.r_[inst.robots[:3], [bad]], inst.targets),
                                (inst.robots, np.r_[inst.targets[:3], [bad]])):
            with pytest.raises(ValueError, match="unit square"):
                hierarchical_assignment(robots, targets, [1, 4])
    corners = [[0, 0], [1, 0], [0, 1], [1, 1]]
    h = hierarchical_assignment(corners, corners, [1, 2])
    assert list(h.perm) == [0, 1, 2, 3] and h.matched_by_level == [0, 4]


def test_hierarchical_first_picks_lowest_labels():
    # one cell with three robots and one target: robot 0 (lowest label) is matched locally
    robots = np.array([[0.1, 0.1], [0.12, 0.1], [0.11, 0.12], [0.9, 0.9]])
    targets = np.array([[0.4, 0.4], [0.6, 0.6], [0.7, 0.9], [0.95, 0.95]])
    h = hierarchical_assignment(robots, targets, [2], "first")
    assert h.level[0] == 2 and h.perm[0] == 0
    h2 = hierarchical_assignment(robots, targets, [2], "optimal")
    assert h2.level[2] == 2 and h2.perm[2] == 0  # robot 2 is the closest to target 0
