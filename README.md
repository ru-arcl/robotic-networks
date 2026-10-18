# robotic-networks

**n robots with short-range radios must cover n targets. How close to the optimal total distance can they get on their own?**

[![Demo (Strategy 4): robots matched inside their cell drive off at once, relay robots carry the other positions to the center and the assignment back, then the remaining robots drive to their targets](docs/media/demo.gif)](https://ru-arcl.github.io/robotic-networks/)

[**Live demo**](https://ru-arcl.github.io/robotic-networks/) · [design](docs/DESIGN.md) · [notes on the papers](docs/notes/README.md) · [reproducing the simulations](docs/results/README.md)

## The idea

Place n robots and n targets at random in a unit square, and send every robot to a
different target so that the total distance is as small as possible. The optimum,
D\*<sub>n</sub> = Θ(√(n log n)), needs a single optimal assignment at the start. With
communication radius r<sub>comm</sub> and sensing radius r<sub>sense</sub>, that is
possible exactly when the communication graph is connected and every target is seen by
some robot. We give explicit counts for how many robots make this likely: with
n ≥ ⌈√5/r<sub>comm</sub>⌉² log(⌈√5/r<sub>comm</sub>⌉²/ε) robots, the graph is connected
with probability at least 1 − ε, for every r<sub>comm</sub> and not only in the limit.
The order Θ(r<sub>comm</sub><sup>−2</sup> log(1/r<sub>comm</sub>)) is also necessary.

When the number of robots is fixed instead, we match locally first. Squares at the finest
level match their own robots to their own targets and pass the leftovers to the enclosing
square, level by level. In expectation at most √(n(m−1)/2) robots are left over in m squares,
so the total stays within a constant factor of the optimum, and many small assignment problems replace
one large one. With range-limited radios, a few relay robots carry positions to the center
and the assignment back. This adds at most 2b + 2 to the distance (b = ⌈√2/r<sub>comm</sub>⌉),
however many robots there are. The hierarchical rendezvous strategies combine the two.

<picture>
  <source media="(max-width: 1011px)" srcset="docs/media/concepts-narrow.png">
  <img src="docs/media/concepts.png" alt="(a) a disconnected communication graph and the cells of Lemma 5; (b) Strategy 2 matches colored by the level at which they were made; (c) Strategy 4 relay legs toward the middle row and the center; (d) the ratio to the optimum falls as n grows">
</picture>

*Real outputs of this package ([`docs/media/make_concepts.py`](docs/media/make_concepts.py)).
(a) 40 robots with r<sub>comm</sub> = 0.2 form three groups, so no optimal plan can be
agreed on at t = 0. (b) Strategy 2 with 1, 4 and 16 squares: 119 of 150 robots are matched
inside their own small square. (c) Strategy 4: one robot per cell carries its cell's
leftovers toward the middle row and on to the leader at the center, then retraces its
path with the assignment. (d) The relay cost fades as n grows: D<sub>n</sub>/D\*<sub>n</sub>
for Strategies 3-5, with the same hierarchies without relays dashed.*

## What's here

| path | what |
|---|---|
| `src/robotic_networks/` | the five strategies of the paper, the robot counts and bounds, connectivity checks, the boustrophedon sweep, and the Section VII experiments |
| `docs/` | the browser demo (vanilla JS, also works from `file://`); `docs/js/engine.js` is a port held to exact parity with Python |
| `docs/DESIGN.md` | what the code computes, and how it fills the gaps the paper leaves open |
| `docs/notes/` | where the papers are wrong or ambiguous, each item with a reproduction |
| `docs/results/` | every simulation of Section VII rerun, next to the published values |
| `scripts/` | experiment runner, parity fixture generator, headless check of the demo |
| `tests/` | `pytest` suite (Python) and `npm test` (JavaScript parity) |

## Quick start

```bash
pip install .                     # numpy and scipy; ".[plot]" adds matplotlib
python -m pytest -q               # needs pytest
```

```python
from robotic_networks import components, optimal_cost, random_instance, solve

inst = random_instance(200, seed=1)  # the live demo's default instance
d_star = optimal_cost(inst.robots, inst.targets)
print('parts of G(0):', components(inst.robots, 0.09).max() + 1)
for s in (3, 4, 5):
    plan = solve(inst, s, r_comm=0.09)
    print(f'Strategy {s}: D/D* = {plan.D / d_star:.3f}, relay distance = {plan.relay_distance.sum():.2f}')
```

```
parts of G(0): 9
Strategy 3: D/D* = 1.832, relay distance = 12.45
Strategy 4: D/D* = 1.950, relay distance = 12.64
Strategy 5: D/D* = 2.601, relay distance = 17.29
```

More to try:

```bash
python -m robotic_networks solve --strategy 4 --n 500 --r-comm 0.09   # one plan's costs, as JSON
python -m robotic_networks bounds --r-comm 0.05 --eps 0.01            # robot counts of Section IV
pip install ".[plot]" && python scripts/reproduce.py --quick          # Section VII in under 2 minutes
python docs/notes/reproduce.py all                                    # the notes' reproductions
npm test                                                              # JS engine == Python (Node 18.1+)
```

The demo is a static page: open `docs/index.html` in a browser, or use the
[live demo](https://ru-arcl.github.io/robotic-networks/). A view can be shared by URL,
for example [`?s=3&n=1000&r=0.09`](https://ru-arcl.github.io/robotic-networks/?s=3&n=1000&r=0.09):
Strategy 3 with 1000 robots, within 3 % of the optimum.

**How we checked it.** By construction, robots move at unit speed and end on their targets,
and D = assignment + relay distance up to rounding (the relay distance counts every relay
leg out and back); the tests check all three on plans of every strategy. The relay distance
stays below our bound 2b + 2 in 12,600 random plans of Strategies 3 and 4, and below
4b − 2 − 2/b in 3,600 plans of Strategy 5 (`python -m pytest -m slow`). Every carrier
reaches the next cell before that cell's anchor would give up. The JavaScript engine
reproduces the Python reference case by case (186 fixture cases, plus a check that the
fixture is current). The rerun of Section VII ([`docs/results/`](docs/results/README.md))
matches Figs. 6 and 9 and the Penrose column of Table I within sampling error, and
Strategy 2 (Figs. 14-15) closely.

## Differences from the papers

There was no original code for these papers, so the published values are the only
reference. Every main theorem stands, though a few proofs need a small repair and
Theorem 4 a precise reading ([what this means](docs/notes/README.md#what-this-means)). Two
printed algorithms need a fix: the Strategy 3 timeouts (below) and the tests of ISCCSP's
Strategy 2, which TAC prints correctly. The following points differ from the papers.
[`docs/notes/`](docs/notes/README.md) reproduces each point about the papers,
[`docs/results/`](docs/results/README.md) the simulations, and
[`docs/DESIGN.md`](docs/DESIGN.md) gives the exact rules.

* **Rendezvous timing.** The wait times printed in Strategy 3 have the two ends swapped:
  as printed, the rows next to the middle give up before the outer rows start, and the
  center can miss robots. We use the times the text describes (rows 1 and b leave at
  t = 0).
* **Rules the papers leave open.** We fill them in: what a relay does when a middle-row or
  center cell is empty, when the center computes the assignment, how the assignment comes
  back (each relay retraces its path), and who reports a Strategy 4 cell that has more
  targets than robots (one robot of every non-empty cell relays).
* **Strategy 5.** The paper does not derive the overhead 4√m + 2 of eq. (22). With one
  relay round per middle square and a second over the whole grid, as we run it, the
  overhead is at most 4√m − 2 − 2/√m, so eq. (22) holds.
* **Local matching.** Strategy 2 takes the lowest labels from the larger side, as printed
  (`pick="first"`). `pick="optimal"` chooses the best subset instead, and lowers the ratio
  by up to 0.27.
* **Published simulations.** Our relays cost much less than the published Figs. 10, 11 and
  13 at small n. At n = 100 and m ≥ 256 those values exceed our own overhead bounds
  (2b + 2 for Figs. 10 and 11, eq. (22) for Fig. 13), so our original simulation must
  have moved its relays farther or counted differently. A few other published numbers
  also disagree with the bounds or with each other ([`docs/results/`](docs/results/README.md)).
* **Assignment solver.** We use SciPy's `linear_sum_assignment`. It solves n = 10,000 in
  about 14 s, against 2,756 s for the paper's Java Hungarian method, so our hierarchical
  speedups ([Table II](docs/results/README.md#table-ii-time-to-compute-the-assignment)) are
  smaller, with the same trends.

## Citation

```bibtex
@article{yu2015target,
  author  = {Jingjin Yu and Soon-Jo Chung and Petros G. Voulgaris},
  title   = {Target Assignment in Robotic Networks: Distance Optimality Guarantees and Hierarchical Strategies},
  journal = {IEEE Transactions on Automatic Control},
  volume  = {60},
  number  = {2},
  pages   = {327--341},
  year    = {2015},
  doi     = {10.1109/TAC.2014.2344291}
}

@inproceedings{yu2014distance,
  author    = {Jingjin Yu and Soon-Jo Chung and Petros G. Voulgaris},
  title     = {Distance Optimal Target Assignment in Robotic Networks under Communication and Sensing Constraints},
  booktitle = {IEEE International Conference on Robotics and Automation (ICRA)},
  pages     = {1098--1105},
  year      = {2014},
  doi       = {10.1109/ICRA.2014.6906991}
}

@inproceedings{yu2014traveled,
  author    = {Jingjin Yu and Soon-Jo Chung and Petros G. Voulgaris},
  title     = {Traveled Distance Minimization and Hierarchical Strategies for Robotic Networks},
  booktitle = {International Symposium on Communications, Control and Signal Processing (ISCCSP)},
  pages     = {491--496},
  year      = {2014},
  doi       = {10.1109/ISCCSP.2014.6877920}
}
```

BSD-3-Clause © Algorithmic Robotics and Control (ARC) Lab, Rutgers University.
