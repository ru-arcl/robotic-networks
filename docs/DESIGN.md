# Design

This document says exactly what the code computes, and where the paper leaves a
choice open, which choice we made. Section and equation numbers refer to the
journal version (IEEE TAC 60(2), 2015). The Python package
(`src/robotic_networks/`) is the reference; the browser engine
(`docs/js/engine.js`) is a port that reproduces it case by case
(`tests/fixtures/parity.json`, checked by `npm test`).

## Instances

`n` robots and `n` targets, i.i.d. uniform on the unit square `Q`. Robot `i`
starts at `robots[i]`; labels are the indices. The default generator is
mulberry32 (`rng.py`), which the browser implements bit for bit:
`random_instance(n, seed)` draws `x, y` for robot 0, 1, ..., then for target
0, 1, .... The Section VII experiments (`experiments.py`) use NumPy instead:
instance `i` of size `n` is `experiments.instance(n, i, seed)`, that is,
`numpy.random.default_rng([seed, n, i])` draws the `(n, 2)` robots, then the
`(n, 2)` targets. Each `docs/results/*.json` records its `seed`, so any
instance there can be regenerated. The connectivity trials of Fig. 9 and
Table I draw only robots: trial `t` is `default_rng([seed, round(1e6 r_comm), n, t])`.

## Costs

* `D` (eq. 5) is the length of every robot's path, summed.
* `T` is the sum over robots of the time each reaches its target (Section III;
  robots move at unit speed, so `T = D` when nobody waits).
* `D*` (eq. 6) is the optimal assignment cost, computed exactly with
  `scipy.optimize.linear_sum_assignment`. For points in general position the
  optimal assignment is unique, so any exact solver returns the same permutation.

Every strategy ends with each robot driving straight from its start `X^0` to its
target. Robots that relay information first return to `X^0`, as the paper's
"the earlier communication process is then reversed" requires. Hence the exact
identity

    D = (assignment cost) + 2 x (outbound relay legs) + (sweep route, if any)

which is ICRA's `D_n = D_n^a + D_n^c`. `plan.relay_distance` (the demo's
"Relay distance", the CLI's `relay_distance`) is everything after the first
`+`: it already includes the factor 2 and the sweep, so
`D = plan.assignment_cost + plan.relay_distance.sum()`.

## Partitions

Cells are indexed `(row, col)` with row 0 at the top (q_{1,1} of Fig. 7 is the
top-left cell). Nested partitions are always derived from the finest one by
integer division, so a fine cell always lies in its coarse cell.
Strategies 3-5 use `b = ceil(sqrt(2) / r_comm)` cells per side. Every cell then
has diagonal at most `r_comm`, so all robots in one cell can talk.

## Strategy 1 (centralized)

One optimal assignment at `t = 0`. Theorem 4's conditions (connected `G(0)`,
every target within `r_sense` of a robot) are what make this possible;
`connectivity.optimality_achievable` checks them.

## Strategy 2 (hierarchical divide-and-conquer, Section V)

`levels` lists squares per side from coarse to fine, starting at 1 (the paper's
`m_i` is `levels[i-1]**2`). From the finest level up, every square matches
`min(n_a, n_g)` of its unmatched robots and targets with an optimal assignment.
`pick="first"` (default, the box on p. 334) takes the lowest labels from the
larger side; `pick="optimal"` lets a rectangular assignment choose the best
subset. All robots know their targets at `t = 0` (communication inside every
square of every level), so `T = D`.

## Strategy 3 (rendezvous, Section VI-A): one relay round

The prose of Section VI-A and the box on p. 336 leave four things open. We
settle them as follows (`relay.py`).

**Anchors.** Each non-empty cell has one anchor, its highest-labelled robot
(line 1 of the box), which relays for the cell. The other robots of the cell
wait.

**Carriers and handover.** Rows above the middle row `c = ceil(b/2) - 1`
(0-based) relay downward, rows below relay upward, toward row `c`. A carrier
moves straight at unit speed and scans the cells ahead one at a time. It hands
over and stops at the first moment it is within `r_comm` of a *waiting* robot
of the cell it is scanning. If it reaches that cell's entry edge first, the
cell is empty: every point of a closed cell is within the cell's diagonal
(`<= r_comm`) of every point of its edge. It then scans the next cell. A
carrier never hands over to a cell beyond the one it is scanning. This is what
keeps a non-empty cell from being skipped.

**Empty middle cells and the center.** A carrier that finds the middle-row cell
of its column empty stops on that cell's edge and stands in for it. If two
carriers do so (from above and below), the higher label becomes the cell's
*acting anchor*. The middle row then relays horizontally toward the center cell
`(c, c)` in the same way, starting at `t0 + L/2` (`L` is the region's side).
By then every vertical carrier has arrived, so horizontal scanning never meets
a cell that is still waiting for its acting anchor. The center group (its
waiting robots plus every carrier that stopped there) knows everything at
`t_sigma`. Its highest label computes the assignment.

**Timeouts (implicit timing).** An anchor leaves when the carrier from the
previous cell arrives. If no carrier is coming, which means every cell before
it is empty, it leaves at its timeout:

| cell | timeout (after `t0`) | the box on p. 336 prints |
| --- | --- | --- |
| row `i < c` | `i * s` | `abs(ceil(b/2) - i) / b` (1-based `i`) |
| row `i > c` | `(g - 1 - i) * s` | same |
| middle row, column `j < c` | `L/2 + j * s` | `1/2 + abs(ceil(b/2) - j) / b` |
| middle row, column `j > c` | `L/2 + (g - 1 - j) * s` | same |
| center | max over sides of (arrival, or that side's last timeout + `s`) | (not given) |

`s = L / g` is the cell side and `g` the cells per side. Rows 0 and `g - 1`
leave at once, as the text says ("At t = 0, the robots in the squares on row 1
and row b start moving"). The printed formula has the two ends swapped: the
row next to the middle would give up before the outer rows had even started,
and information would be lost (`docs/notes/`). Each hop costs at most `s` per
cell crossed, so a carrier always arrives before the corrected timeout. The
test suite checks this on every leg. The center cannot act at a side's last
timeout: a carrier that left then may still be on its way, for up to `s`. If
nobody comes from a side, the center waits until `t0 + c * s` (above),
`t0 + (g - 1 - c) * s` (below), `t0 + L/2 + c * s` (left) or
`t0 + L/2 + (g - 1 - c) * s` (right). The largest of these,
`t0 + round_time_bound(L, g)`, is the latest possible `t_sigma`.

**Delivery.** When the assignment reaches a carrier's stop, the carrier
retraces its legs, last leg first. As it passes each cell it represented, that
cell's group learns the assignment (`cell_sigma`). Back at its start, it
drives to its target. Waiting robots leave for their targets when their cell
learns the assignment.

**Bound.** Outward legs in one column are disjoint and fit inside it, so the
outbound legs of a round total below `(g + 1) L`. The retrace doubles that, so
the relay distance is below `2(g + 1) L`, which gives `D < D* + 2b + 2` for
Strategy 3, surely and not only in expectation.

**Contacts are conservative.** Only waiting robots count as contacts. Under
Communication Model 1, a carrier would also hear robots that are already
driving inside their own cell. Ignoring those can only make handovers later,
never earlier, and the edge rule still bounds them.

## Strategy 4 (two-level hierarchical rendezvous)

At `t = 0` every cell matches its robots to its own targets (level `b` of
Strategy 2). Matched robots drive off at once and stay inside their cell, which
is convex. One relay round as in Strategy 3 then gathers the unmatched robots
at the center. The anchor of a cell is its highest-labelled *unmatched* robot.
A cell with no unmatched robot still has an anchor, its highest-labelled robot,
which postpones its short trip. Without it, a cell with a deficit of robots
would never report which of its targets are still open. The analysis of
Corollary 18 already counts this relaying (`2 sqrt(m) + 2`). The final
assignment is exactly Strategy 2's with levels `[1, b]`.

## Strategy 5 (three levels)

`b` must be a perfect square, `b = k^2` (the paper picks `r_comm` = 0.16, 0.09,
0.057, 0.04, so that `b` = 9, 16, 25, 36). Levels are `[1, k, b]`: `k x k`
middle squares, each holding `k x k` cells.

1. `t = 0`: cell-level matching, as in Strategy 4.
2. Round A: every middle square runs its own relay round over its `k x k`
   cells, from `t = 0`. Its center computes the middle-level matching, and
   robots matched there leave when they learn it.
3. Round B starts at `t0 = 2 * round_time_bound(1/k, k)`. Implicit timing: no
   round A can still be running. Round B is a relay round over the whole
   `b x b` grid for the robots that are still unmatched.

Anchors are fixed per cell for both rounds: the highest label still unmatched
after the cell level, or else the highest label. Counted sharply, a round on a
`g x g` grid of side `L` costs at most `2L(g - 1/g)` out and back (its legs in
one column are disjoint and fit inside it). Round A costs at most `2b - 2` over
all middle squares and round B at most `2b - 2/b`, so the overhead is at most
`4 sqrt(m) - 2 - 2/sqrt(m)`, below Corollary 19's `4 sqrt(m) + 2`
(`docs/notes/`, item 1.6).

## Arbitrary sensing radius (Section VI-C)

With `r_sense < sqrt(2)`, Strategies 3-5 first run a sweep. The sensing path is
a boustrophedon with `k = ceil(1/(2 r_sense))` strips; it starts at
`(0, 1 - 1/(2k))`, the left end of its top strip. The robot nearest that start
follows it, retraces it, broadcasts along a path with `ceil(1/(2 r_comm))`
strips, and drives home (`sweep.py`). Every strategy step
then happens after the sweeper is back. The paper estimates the sweep at
`2 ceil(1/(2 r_sense)) + ceil(1/(2 r_comm))`; our path also counts the turns and
the trips to and from the path.
