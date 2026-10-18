"""The explicit robot counts and distance bounds of the paper (TAC 2015).

All logarithms are natural. Equation numbers refer to the journal version.
"""

from __future__ import annotations

import math

SQRT2, SQRT5, SQRT10 = math.sqrt(2.0), math.sqrt(5.0), math.sqrt(10.0)


def _check(r: float, eps: float) -> None:
    if not r > 0:
        raise ValueError("radius must be positive")
    if not 0 < eps < 1:
        raise ValueError("eps must be in (0, 1)")


def lemma5_n(r_comm: float, eps: float) -> float:
    """Eq. (7): with n >= this many robots, G(0) is connected w.p. >= 1 - eps."""
    _check(r_comm, eps)
    m = math.ceil(SQRT5 / r_comm) ** 2
    return m * math.log(m / eps)


def corollary6_n(r_comm: float, eps: float) -> float:
    """Eq. (8): the comb of Fig. 4 needs only b^2/2 + b occupied squares."""
    _check(r_comm, eps)
    b = math.ceil(SQRT5 / r_comm)
    return b * b * math.log((b * b / 2 + b) / eps)


def lemma7_n(r_comm: float, c: float) -> float:
    """Eq. (9): asymptotically, G(0) is connected w.p. exp(-exp(-c))."""
    b = math.ceil(SQRT5 / r_comm)
    return (2 * math.log(b) + c) * b * b


def lemma11_n(r_sense: float, eps: float) -> float:
    """Eq. (14): every target is within r_sense of a robot w.p. >= 1 - eps."""
    _check(r_sense, eps)
    m = math.ceil(SQRT2 / r_sense) ** 2
    return m * math.log(m / eps)


def theorem12_n(r_comm: float, r_sense: float, eps: float) -> float:
    """Eq. (15): both conditions of Theorem 4 hold w.p. >= 1 - eps."""
    _check(min(r_comm, r_sense), eps)
    theta = min(SQRT5 * r_sense, SQRT2 * r_comm)
    m = math.ceil(SQRT10 / theta) ** 2
    return m * math.log(m / eps)


def penrose_n(r_comm: float, prob: float) -> float:
    """Number of robots from Penrose's asymptotic formula, eq. (4).

    Solves pi n r^2 - log n = c with exp(-exp(-c)) = prob for the larger root n.
    """
    if not 0 < prob < 1:
        raise ValueError("prob must be in (0, 1)")
    c = -math.log(-math.log(prob))
    a = math.pi * r_comm * r_comm
    # f(n) = a n - log n - c is convex with its minimum at n = 1/a; take the root above it
    lo, hi = 1.0 / a, 1.0 / a
    while a * hi - math.log(hi) - c < 0:
        hi *= 2
    for _ in range(200):
        mid = (lo + hi) / 2
        if a * mid - math.log(mid) - c < 0:
            lo = mid
        else:
            hi = mid
    return hi


def hierarchy_overhead(n: float, levels: list[int]) -> float:
    """The sum in eq. (17): sum_i sqrt(n m_{i+1} / m_i) with m_i = levels[i]^2."""
    ms = [b * b for b in levels]
    return sum(math.sqrt(n * ms[i + 1] / ms[i]) for i in range(len(ms) - 1))


def rendezvous_overhead(b: int) -> float:
    """Strategy 3: D_n < D*_n + 2b + 2 (Section VI-A)."""
    return 2.0 * b + 2.0


def corollary18_extra(n: float, m: int) -> float:
    """Eq. (20) minus its C sqrt(n log n) term: sqrt(mn) + 2 sqrt(m) + 2."""
    return math.sqrt(m * n) + 2 * math.sqrt(m) + 2


def corollary19_extra(n: float, m: int) -> float:
    """Eq. (22) minus its C sqrt(n log n) term: 2 sqrt(n sqrt(m)) + 4 sqrt(m) + 2."""
    return 2 * math.sqrt(n * math.sqrt(m)) + 4 * math.sqrt(m) + 2


def lemma14_unmatched(n: float, m: int) -> float:
    """Lemma 14: expected number of robots left unmatched in m regions is <= sqrt(n(m-1)/2)."""
    return math.sqrt(n * (m - 1) / 2)


def sweep_overhead(r_sense: float, r_comm: float) -> float:
    """Section VI-C: about 2 ceil(1/(2 r_sense)) + ceil(1/(2 r_comm)) to learn all targets."""
    return 2 * math.ceil(1 / (2 * r_sense)) + math.ceil(1 / (2 * r_comm))
