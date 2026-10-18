# Notes on our papers

These notes list where our three papers are wrong, ambiguous, or need a precise
reading:

* J. Yu, S.-J. Chung, P. G. Voulgaris, "Target Assignment in Robotic Networks:
  Distance Optimality Guarantees and Hierarchical Strategies", IEEE TAC
  60(2):327-341, 2015 (TAC);
* its conference versions at ICRA 2014 (pp. 1098-1105) and ISCCSP 2014
  (pp. 491-496).

Each item quotes what is printed, says what holds and why, and has a
reproduction. Page numbers are the journals' and proceedings' own. We checked the quotes
against the page images.

```bash
python docs/notes/reproduce.py              # all items, fast (25 s with 8 processes, 100 s with one)
python docs/notes/reproduce.py waittime     # one item
python docs/notes/reproduce.py --full       # more seeds and larger n (about 2-3 min)
python docs/notes/reproduce.py --list
PYTHONPATH=src python -m pytest -q tests/test_paper_notes.py
```

Run from the repository root with the package installed (`pip install .`) or
with `PYTHONPATH=src`. The numbers quoted in the notes are from `--full`
unless a note says otherwise. [model1_relay.py](model1_relay.py) is an
independent simulator of Strategy 3 under Communication Model 1, used only by
these notes.

## Index

Kinds: *error* (a statement or number is wrong), *gap* (a step or rule is
missing), *typo*, *clarification* (correct, but needs a precise reading).
*Main result?* is yes when a main theorem or a printed algorithm is wrong as it
stands (two algorithms are; no main theorem is).

| # | Where | What | Kind | Main result? | Note |
|---|---|---|---|---|---|
| 1.1 | TAC p. 336, Strategy 3, lines 4, 6; ICRA p. 1103 | waitTime runs the wrong way; the box can lose a robot | error | yes | [01 #1](01-rendezvous-protocol.md#1-strategy-3-waittime-is-inverted) |
| 1.2 | TAC p. 336, Strategy 3, lines 1, 8, and text | empty center or middle-row squares are not handled | gap | no | [01 #2](01-rendezvous-protocol.md#2-empty-middle-row-and-center-squares) |
| 1.3 | TAC p. 336, Strategy 3, line 8 | no rule for when $\sigma$ is computed | clarification | no | [01 #3](01-rendezvous-protocol.md#3-when-the-center-computes-sigma) |
| 1.4 | TAC p. 337 | $D_n < D_n^* + 2b + 2$ holds surely, as $2b - 2/b$ | clarification | no | [01 #4](01-rendezvous-protocol.md#4-the-2b--2-bound-holds-surely) |
| 1.5 | TAC p. 337, Strategy 4 | squares with open targets never report | gap | no | [01 #5](01-rendezvous-protocol.md#5-strategy-4-nobody-reports-the-deficit-squares) |
| 1.6 | TAC p. 337, Cor. 19, eq. (22) | the overhead $4\sqrt m + 2$ is not derived | gap | no | [01 #6](01-rendezvous-protocol.md#6-corollary-19-the-overhead-term-is-not-derived) |
| 1.7 | TAC p. 338, Sec. VI-C; ICRA p. 1102 | the sweep misses corners, and adds $\Theta(n)$ to $T_n$ | clarification | no | [01 #7](01-rendezvous-protocol.md#7-the-sweep-for-a-small-sensing-radius) |
| 2.1 | TAC Fig. 10, p. 338 (ICRA Fig. 5); Figs. 11, 13 | small-$n$ ratios exceed our own overhead bounds | error | no | [02 #1](02-published-numbers.md#1-figs-10-11-and-13-break-our-own-overhead-bounds) |
| 2.2 | TAC Figs. 11-15, pp. 338-339 | Strategies 4 and 5 plot below Strategy 2 | error | no | [02 #2](02-published-numbers.md#2-strategies-4-and-5-plot-below-strategy-2) |
| 2.3 | TAC Table I, p. 338 (ISCCSP Table I) | the second entry does not come from (7) | error | no | [02 #3](02-published-numbers.md#3-table-i-the-second-entry-is-not-eq-7) |
| 2.4 | TAC Table II, p. 339 (ICRA Table I) | 0.02 s at $n = 5000$, $m = 81$ is likely 0.2 s; the CPU | typo | no | [02 #4](02-published-numbers.md#4-table-ii-strategy-4-at-n--5000-m--81) |
| 2.5 | TAC p. 337; ICRA p. 1104 | "1000-time speedup" at $m = 10$ is 100 times | error | no | [02 #5](02-published-numbers.md#5-the-1000-time-speedup) |
| 2.6 | TAC p. 339 | "as low as 1.06": the plot reaches 1.03 | typo | no | [02 #6](02-published-numbers.md#6-as-low-as-106) |
| 2.7 | TAC p. 334, Fig. 6 | the band is claimed to $n = 10000$, the figure stops at 1000 | clarification | no | [02 #7](02-published-numbers.md#7-fig-6-covers-n-up-to-1000-only) |
| 2.8 | TAC p. 337; Figs. 16-17, p. 340 | how $T_n$ is counted; "increased by approximately $2\sqrt m$" | clarification | no | [02 #8](02-published-numbers.md#8-how-the-completion-time-is-counted) |
| 2.9 | TAC Fig. 14, p. 339 | $n = 100$ points lie above what the box gives | clarification | no | [02 #9](02-published-numbers.md#9-fig-14-at-n--100) |
| 2.10 | TAC p. 338, Sec. VII-A | "fairly tight"; why (4) underestimates | clarification | no | [02 #10](02-published-numbers.md#10-fairly-tight-and-why-4-underestimates) |
| 2.11 | TAC p. 338; ICRA p. 1104 | $\sqrt m$, not $m$, must be a perfect square | typo | no | [02 #11](02-published-numbers.md#11-which-number-must-be-a-perfect-square) |
| 3.1 | TAC p. 333, Thm 10 proof; ICRA p. 1101 | $\lfloor 1.1/r\rfloor$ makes the square smaller than $r$, not larger | error | no | [03 #1](03-proofs.md#1-theorem-10-the-partition-goes-the-wrong-way) |
| 3.2 | TAC p. 333, Thm 12 proof | cites (9) for (7); the joint event needs one more line | gap | no | [03 #2](03-proofs.md#2-theorem-12-wrong-equation-and-the-joint-event) |
| 3.3 | TAC p. 328, eq. (1) | $(k-1)!$ sits in the wrong exponent | typo | no | [03 #3](03-proofs.md#3-eq-1-the-factorial-is-in-the-wrong-place) |
| 3.4 | TAC p. 329, eq. (4); ISCCSP eq. (2) | Penrose's result is a limit, not a conditional probability | clarification | no | [03 #4](03-proofs.md#4-eq-4-is-a-limit-not-a-conditional-probability) |
| 3.5 | TAC p. 334, Lemma 14 proof | the "half of the regions" step; an exact identity | gap | no | [03 #5](03-proofs.md#5-lemma-14-the-half-of-the-regions-step) |
| 3.6 | TAC pp. 335-336; ISCCSP Lemma 7, eq. (9) | the factor 2 for arbitrary measures is not needed | clarification | no | [03 #6](03-proofs.md#6-arbitrary-measures-the-factor-2-is-not-needed) |
| 3.7 | TAC p. 335, Lemma 15 proof; ISCCSP Lemma 8 | the per-square bound is 0 for one robot | gap | no | [03 #7](03-proofs.md#7-lemma-15-the-per-square-bound-is-0-for-one-robot) |
| 3.8 | TAC p. 334, Strategy 2, lines 5, 7 | "first $n_g$" is not the cheapest subset; any rule works | clarification | no | [03 #8](03-proofs.md#8-which-robots-a-square-keeps) |
| 3.9 | TAC p. 331, Fig. 3; ICRA Fig. 2 | caption gives a count as a side length | typo | no | [03 #9](03-proofs.md#9-fig-3-caption-a-count-printed-as-a-length) |
| 3.10 | TAC p. 335, eq. (19); ISCCSP eq. (8) | $m_2 = \log n$ needs rounding to a square grid | clarification | no | [03 #10](03-proofs.md#10-eq-19-needs-rounding) |
| 3.11 | TAC p. 329 vs p. 334 | Model 2 is used with a hierarchy it does not define | gap | no | [03 #11](03-proofs.md#11-model-2-is-used-with-a-hierarchy-it-does-not-define) |
| 3.12 | TAC p. 340, Sec. VIII | "readily extend to other values of $p$" fails for $p > 1$ | error | no | [03 #12](03-proofs.md#12-sec-viii-other-powers-p-do-not-readily-extend) |
| 3.13 | TAC p. 332, Fig. 4; Cor. 6 | the comb has fewer squares than $b^2/2 + b$ | clarification | no | [03 #13](03-proofs.md#13-fig-4-and-corollary-6-the-square-count) |
| 3.14 | TAC pp. 330-333 | $o(\cdot)$ for $O(\cdot)$, and wording | typo | no | [03 #14](03-proofs.md#14-small-typos) |
| 4.1 | ISCCSP p. 493, Strategy 2, lines 4, 6 | strict tests leave robots without targets | error | yes | [04 #1](04-conference-versions.md#1-isccsp-strategy-2-strict-tests-leave-robots-unassigned) |
| 4.2 | ISCCSP p. 494, Lemma 7 proof | $1/p_i$ for $p_i$, a missing $n$, $=$ for $\le$, $q_i$ for $p_i$ | typo | no | [04 #2](04-conference-versions.md#2-isccsp-lemma-7-proof-typos) |
| 4.3 | ISCCSP p. 496, Figs. 3-4 | captions give the $\sqrt5$ partition, legends the $\sqrt2$ one | error | no | [04 #3](04-conference-versions.md#3-isccsp-figs-3-4-captions) |
| 4.4 | ISCCSP p. 495, Sec. VI | "the same optimality bound" for arbitrary measures | clarification | no | [04 #4](04-conference-versions.md#4-isccsp-conclusion-on-arbitrary-distributions) |
| 4.5 | ICRA p. 1099; ISCCSP p. 491 | ceiling, $O$ and $\Theta$ definitions | typo | no | [04 #5](04-conference-versions.md#5-notation-in-icra-and-isccsp) |
| 4.6 | ICRA p. 1102, Lemma 9 | an upper bound stated as an equality | error | no | [04 #6](04-conference-versions.md#6-icra-lemma-9-states-an-equality) |
| 4.7 | ICRA p. 1103, Thm 11 proof | $2 \le i < h$ should be $1 \le i < h$ | typo | no | [04 #7](04-conference-versions.md#7-icra-theorem-11-proof-index-range) |
| 4.8 | ICRA p. 1102, Strategy 2, line 3 | "assign any" needs an optimal local assignment | gap | no | [04 #8](04-conference-versions.md#8-icra-strategy-2-assign-any) |
| 4.9 | ICRA pp. 1099-1100, Thm 1 proof | one configuration does not show impossibility | gap | no | [04 #9](04-conference-versions.md#9-icra-theorem-1-one-configuration-is-not-enough) |
| 4.10 | ICRA pp. 1103-1104, eqs. (10)-(11) | $C_2$ where Theorem 11 gives $C$ | typo | no | [04 #10](04-conference-versions.md#10-icra-corollaries-12-13-the-wrong-constant) |
| 4.11 | ICRA, ISCCSP | wording slips | typo | no | [04 #11](04-conference-versions.md#11-wording-slips) |

## What this means

The main theorems stand: when distance optimality is possible (Theorem 4, in
the reading given under "Checked and left out"), how many robots make it likely
(Lemmas 5-11, Theorems 10 and 12), that the hierarchical strategies are within
a constant factor of optimal (Theorem 16, Corollary 17), and the bounds for the
rendezvous strategies (Corollaries 18 and 19). Repairing their proofs takes a
corrected constant (3.1), a corrected reference or one more sentence (3.2, 3.5,
3.7, and 4.9, which applies to Theorem 4 too), or a sharper count (1.4, 1.6).
Two printed algorithms are wrong as they stand. In TAC (and ICRA) it is the
timeouts of Strategy 3 (1.1), which Strategies 4 and 5 reuse; the text next to
the box already describes the right order. In ISCCSP it is the strict tests of
Strategy 2 (4.1), the algorithm that its Theorem 5 analyses; TAC's Strategy 2
(p. 334) has the right tests. No theorem changes once the two are fixed.
Note 2 concerns our original simulations, not the theory; our
rerun of Section VII is in [docs/results/README.md](../results/README.md).
[docs/DESIGN.md](../DESIGN.md) says how our code fills each gap: the
timeouts, empty squares, the time $\sigma$ is computed, deficit squares, the last
round of Strategy 5, and the sweep.

## Checked and left out

* "with probability at least 0.34/9 ≈ 0.04" (TAC p. 333, end of the proof of
  Theorem 10) is a correct rounding of the stated 0.34/9 = 0.038.
* "row b/2" for odd b (TAC p. 336): the page prints $\lceil b/2\rceil$ in the text
  and in the box; a text extraction had dropped the brackets.
* Fig. 9 (TAC p. 338) does not say how $n = k(-\log r)/r^2$ is rounded. One robot
  more or less matters most at $r = 0.2$, $k = 1$ ($n = 40.24$): $G(0)$ is
  connected in 6.0 % of 80000 trials at $n = 40$ and 7.1 % at $n = 41$. That is
  1.1 percentage points, about 1.4 standard errors of 1000 trials (0.75 points).
  At $r = 0.2$, $k = 2$ and at $r = 0.1$, $k = 1, 2$ the change is at most about
  one standard error (20000 trials each). The printed 5.7 % fits $n = 40$.
  docs/results rounds to the nearest integer. Reproduce:
  `python docs/notes/reproduce.py fig9-rounding`.
* We did not check in detail three remarks that look plausible: after
  Theorem 12 (the sensing bound is asymptotically tight), on p. 335 (regions
  of other shapes), and on p. 336 ("the uniform distribution is among the
  worst", which holds in order of magnitude). The overhead of the quad-merging
  strategy of Fig. 8 is not given; item 1.5 applies to it.
* Not checked in full: Theorem 4 (TAC p. 330) says distance optimality "can be
  achieved with probability one if and only if" its two conditions hold. For
  the first condition the proof, with the sentence that item 4.9 adds, shows
  "that there is a non-zero probability that an optimal assignment cannot be
  made at $t = 0$": optimality cannot be guaranteed. We read the theorem that
  way and have not worked out whether the proof covers every reading of "with
  probability one".
* For Sec. VIII (item 3.12) we checked only $p = 1$ and $p = 2$. We did not
  check $p < 1$, or $p \to \infty$, where the optimum is a bottleneck matching
  that scales differently from (24).
