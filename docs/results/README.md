# Reproducing Section VII

We reran every simulation of Section VII of our TAC paper with this package and
put our numbers next to the published ones. In every plot the paper's values
are dashed with open markers (gray, except in Table II where color marks the
strategy), and ours are solid with filled markers. A single series of ours is
blue. Otherwise each legend names the colors: in Figs. 11-17 orange is the
second local matching rule (`pick="optimal"`, see Figs. 14-15), in Table I the
colors mark how n is chosen, and in Table II they mark Strategies 3, 4 and 5.

In short: Fig. 6, Fig. 9 and the eq. (4) column of Table I reproduce within
sampling error, and Strategy 2 (Figs. 14-15) comes close. The rest differ for
reasons we can name. Our original simulation must have moved the relay robots
farther than the protocol in the paper needs, or counted their distance
differently, and it charged more waiting time than our simulated plans spend.
Its local matching in Strategies 4 and 5 apparently differed from its
Strategy 2. Its Java Hungarian solver was far slower than SciPy's. In several
places our published values contradict our own bounds, or each other.

## Regenerate

```bash
pip install ".[plot]"                       # numpy, scipy, matplotlib
python scripts/reproduce.py --full          # paper scale: 8.5 min wall, 65 CPU-min
python scripts/reproduce.py --quick         # under 2 min; writes build/results-quick/
python scripts/reproduce.py --full --only fig9,table1
python scripts/reproduce.py --plot-only     # redraw the PNGs from the JSON
```

We timed the full run on a 24-core i9-14900KF that other jobs were also using.
An n = 10000 assignment needs 2.5 GB, and `--mem-gb` caps how much memory the
workers use in total. Each `<experiment>.json` holds `meta` (command, settings,
runtime, versions) and `results`. Each random draw is seeded by the
experiment's parameters (`numpy.random.default_rng([seed, ...])`), so the
results do not depend on the number of workers. The code is
`src/robotic_networks/experiments.py`, and `plot.py` draws the PNGs.

**The paper's values** are in `paper_values.json`, and it notes the source of
each one. The TAC figures are raster images. The conference versions print
Figs. 9-13 (ICRA 2014) and Figs. 9, 14 and 15 (ISCCSP 2014) as vector
graphics, so we read those values from the vector paths, to within
±0.0005-0.008. Figs. 6, 16 and 17 exist only as rasters, and we digitized them
to within ±0.0015-0.012. Tables I and II are transcribed.

## Fig. 6: D*_n / sqrt(n log n)

![Fig. 6](fig6.png)

This one matches. We use natural logs, 25 runs per n, and an exact assignment.
For 200 ≤ n ≤ 1000 our mean is 0.4375 and the paper's is 0.4355. Single runs
spread widely (std 0.05 at n = 1000), so a 25-run mean moves by about ±0.01.
The paper's curve is no noisier than that. Beyond the plotted range we get
0.415 (n = 2000), 0.418 (5000) and 0.396 (10000). The last is low by chance:
extending the same seed to 100 runs gives 0.409 ± 0.004 at n = 10000 (std
0.038 per run, so ±0.008 for a 25-run mean;
`experiments.fig6(ns=[10000], runs=100)`, about 35 CPU-minutes). So the text's
band, 0.4-0.5 "for 200 ≤ n ≤ 10000", holds for the mean.

## Fig. 9: probability that G(0) is connected

![Fig. 9](fig9.png)

This one matches too. We use n = round(k (−ln r)/r²) and 1000 trials at every
point, including n = 276,310 for r = 0.01. All 30 points are within 2.2
percentage points of the paper, and every difference is at most 1.5
standard errors of the difference of two 1000-trial estimates,
√(p₁(1−p₁)/1000 + p₂(1−p₂)/1000). For dense instances,
`experiments.connected` takes an exact shortcut: if the occupied squares of
side < r/√5 are side-connected, G(0) is connected (Lemma 5's argument).
Otherwise it runs the full check.

## Table I: n from eq. (4) and eq. (7)

![Table I](table1.png)

Each entry reads: paper (eq. (4), eq. (7)) / ours (eq. (4), eq. (7), eq. (7) with
⌈1/r⌉ squares per side). All n are rounded up, and every entry is over 1000
trials.

| prob. | r = 0.2 | r = 0.1 | r = 0.05 | r = 0.02 | r = 0.01 |
|---|---|---|---|---|---|
| 0.1 | 0.001, 0.82 / 0.000, 1.000, 0.837 | 0.001, 0.96 / 0.000, 1.000, 0.958 | 0.001, 0.99 / 0.000, 1.000, 0.989 | 0.001, 1 / 0.001, 1.000, 0.998 | 0.003, 1 / 0.001, 1.000, 1.000 |
| 0.5 | 0.007, 0.92 / 0.004, 1.000, 0.911 | 0.006, 0.98 / 0.007, 1.000, 0.978 | 0.027, 0.99 / 0.017, 1.000, 0.995 | 0.064, 1 / 0.063, 1.000, 0.999 | 0.081, 1 / 0.080, 1.000, 1.000 |
| 0.9 | 0.2, 0.99 / 0.208, 1.000, 0.987 | 0.31, 1 / 0.340, 1.000, 0.999 | 0.381, 1 / 0.416, 1.000, 0.999 | 0.477, 1 / 0.462, 1.000, 0.999 | 0.502, 1 / 0.508, 1.000, 1.000 |
| 0.99 | 0.702, 1 / 0.678, 1.000, 0.999 | 0.742, 1 / 0.756, 1.000, 1.000 | 0.794, 1 / 0.816, 1.000, 1.000 | 0.834, 1 / 0.812, 1.000, 1.000 | 0.855, 1 / 0.846, 1.000, 1.000 |

* **The eq. (4) column matches.** We take the larger root of
  πnr² − ln n = −ln(−ln p). The largest gap is 0.035.
* **Eq. (7) as printed gives 1.000 everywhere.** With ⌈√5/r⌉² squares it asks
  for 731 to 774,139 robots, far more than connectivity needs.
* **The printed second column matches ⌈1/r⌉² log(⌈1/r⌉²/(1−p)) instead,** within
  0.017 in every entry. That is eq. (7) with squares of side r. It is not a
  valid sufficient condition, because robots in adjacent squares of side r can
  be √5 r apart. The conclusion still stands: eq. (4) underestimates n and
  eq. (7) overestimates it.

## Figs. 10-13: rendezvous strategies

![Fig. 10](fig10.png)
![Fig. 11](fig11.png)
![Fig. 12](fig12.png)
![Fig. 13](fig13.png)

**Our relay costs much less than the paper's at small n.**
* Strategy 3 at n = 100: we get 1.30, 2.28, 3.28 and 3.97 for r_comm = 0.16,
  0.09, 0.057 and 0.04. The paper has 2.56, 5.22, 8.23 and 11.99.
* By n = 10000 we are at 1.000-1.001 and the paper at 0.999-1.103.
* Our published small-n values break our own bound D_n < D*_n + 2b + 2
  (Section VI-A). At r = 0.04, n = 100 they imply an overhead of 112 (with
  E[D*_n] from 100 instances, [notes 02 #1](../notes/02-published-numbers.md#1-figs-10-11-and-13-break-our-own-overhead-bounds)),
  while the bound is 74. Ours averages 29, and the tests check that ours never
  exceeds the bound.
* So our original simulation must have moved the relay robots more than the
  protocol requires, or counted differently; the paper does not say which. Our carriers hand over as soon as
  they are within r_comm of a waiting robot of the next square. In dense
  networks that happens almost at once.

**Strategies 4 and 5 (n = 10000).**
* Strategy 4: 1.39-1.47 with `pick="first"` and 1.26-1.32 with `"optimal"`. The
  paper has 1.32-1.43.
* Strategy 5: 1.66-1.77 and 1.46-1.51. The paper has 1.56-1.89.

**The paper's Strategies 4 and 5 sometimes beat its own Strategy 2 on the same
partitions.** The gaps:
* Fig. 11 vs Fig. 14: up to 0.045 below, at m = 81, n ≥ 1000.
* Fig. 13 vs Fig. 15: up to 0.12 below.

That cannot happen with shared instances and a shared local rule, because the
rendezvous only adds distance. Ours is never below: the smallest margin is
0.0025 on one instance (0.004 between the mean curves). Fig. 12's error bars
(std 0.12-0.20) are also 2-8 times ours with `pick="first"` (0.02-0.09) and
2-11 times ours with `"optimal"` (0.01-0.08).
Both point to a different, noisier local matching in our original Strategy
4/5 runs.

## Figs. 14-15: Strategy 2 without rendezvous

![Fig. 14](fig14.png)
![Fig. 15](fig15.png)

**The literal rule matches best.** Strategy 2 with `pick="first"` takes the
lowest labels from the larger side, as the box on p. 334 says. It follows the
paper closely:
* Three levels: within 0.1 everywhere. We are mostly 0.02-0.09 lower.
* Two levels: within 0.12 up to n = 2000.

**Where the two-level curves differ:**
* At n ≥ 5000 the paper's curves flatten while ours keep rising (n = 10000: ours
  1.37-1.46, paper 1.29-1.37). The paper's curves also jump by more than ten
  times our 10-instance standard error (≈ 0.01), for example 1.535 → 1.416 at
  m = 81 from n = 1000 to 2000. So the gap is not sampling noise.
* At n = 100 and m ≥ 625 the paper has 1.08. There almost nothing is matched
  inside a square (n ≪ m), so Strategy 2 is nearly Strategy 1, and we get
  1.004-1.018 over our 10 instances (1.004-1.013 over 300 in
  [notes 02 #9](../notes/02-published-numbers.md#9-fig-14-at-n--100)).

**The optimal-subset rule** (`pick="optimal"`) lies 0.00-0.27 below our
`"first"` curves. The text says the ratio goes "as low as 1.06", but the
published Fig. 14 reaches 1.027 (m = 1296, n = 200), and our rerun 1.004
(m = 1296, n = 100).

## Figs. 16-17: total completion time

![Fig. 16](fig16.png)
![Fig. 17](fig17.png)

**What we see:**
* Our T_n(4)/T_n(3) is 1.1-1.6 times the paper's at every point, with either
  pick (n = 10000: 0.086-0.311 against 0.058-0.209).
* T_n(5)/T_n(3) agrees within 0.09 for n ≥ 2000 with `pick="first"` (within
  0.11 with `"optimal"`). It is up to 1.6 times higher for n ≤ 500 (r = 0.16,
  n = 100: 1.29 with `"first"` against 0.80).

**Why: the paper charges more waiting time.** We take T_n from the simulated
plans.
* In ours, a robot of Strategy 3 waits 0.50-0.80 time units on average
  (depending on n and r_comm). By
  implicit timing the middle row starts at t = 1/2, and in dense networks
  everything else is nearly instant.
* The paper states T_n ≈ 2n + T*_n for Strategy 3 (p. 337), that is, about 2
  units per robot. A fit to the digitized Fig. 16 suggests that it charges
  each waiting robot about 2 units.
* Our Strategy 4 also keeps one anchor per square waiting, which that count
  leaves out.

## Table II: time to compute the assignment

![Table II](table2.png)

Each entry at n = 10000 reads ours / paper, in seconds. The speedups are
relative to Strategy 3:

| r_comm (m) | Strategy 3 | Strategy 4 | Strategy 5 | speedup 4 | speedup 5 |
|---|---|---|---|---|---|
| 0.16 (81) | 14.3 / 2756 | 0.10 / 0.83 | 0.062 / 0.43 | 142 / 3320 | 229 / 6409 |
| 0.09 (256) | 14.3 / 2756 | 0.12 / 2.32 | 0.036 / 0.11 | 115 / 1188 | 398 / 25055 |
| 0.057 (625) | 14.3 / 2756 | 0.27 / 8.35 | 0.042 / 0.11 | 52 / 330 | 339 / 25055 |
| 0.04 (1296) | 14.3 / 2756 | 0.73 / 24.4 | 0.047 / 0.14 | 20 / 113 | 303 / 19686 |

**Our solver is much faster.** SciPy's `linear_sum_assignment` solves n = 10000
in 14 s, against the paper's 2756 s with a Java Hungarian method.

**So our speedups are smaller, but the trend is the same:**
* The hierarchy pays off more as n grows.
* Strategy 5 beats Strategy 4 on fine partitions.
* At n ≤ 200 the hierarchy gains little: our speedups are 0.3-1.8×,
  and at n = 100 the hierarchical step is 1.3-3.2 times slower than one global
  assignment. It calls the solver once per non-empty square from Python, which
  adds up to about 1 ms at n = 100 for any m.

**How we timed it.** We ran one job at a time and took the median of 3
instances (best of repeated calls for short ones). We timed only the
assignment, not the relay simulation. With machine load, absolute times vary
by about 2×.

**A likely typo.** The paper's 0.02 s for Strategy 4 at n = 5000, m = 81 is
lower than its 0.05 s at n = 2000. Our scaling (0.029 s at 5000, 0.100 s at
10000) suggests about 0.2.
