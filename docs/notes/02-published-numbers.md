# Notes 2: published numbers (TAC Section VII and nearby remarks)

These items compare numbers printed in our papers with our own bounds, with
each other, or with simple arithmetic. The plotted values we quote come from
[docs/results/paper_values.json](../results/paper_values.json), which records
how each was read. Our full rerun of Section VII is in
[docs/results/README.md](../results/README.md).

## 1. Figs. 10, 11 and 13 break our own overhead bounds

**Where:** TAC p. 337 (the bound) and Fig. 10, p. 338; also (20) and (22),
p. 337, against Figs. 11 and 13. ICRA Fig. 5 plots the same data as Fig. 10.
**Kind:** error. **Affects a main result:** no.

Our TAC paper prints "Thus, in expectation, $D_n < D_n^* + 2b + 2$" for
Strategy 3, and Fig. 10 plots $D_n/D_n^*$ for $r_{\rm comm}$ = 0.16, 0.09,
0.057, 0.04 ($b$ = 9, 16, 25, 36).

**What holds.** The bound means $D_n/D_n^* \le 1 + (2b + 2)/D_n^*$. With exact
assignments on 100 instances, $\mathbf E[D_n^*]$ is 10.15, 14.78 and 24.40 at
$n$ = 100, 200, 500. The relay distance that Fig. 10 implies,
$(D_n/D_n^* - 1)\,\mathbf E[D_n^*]$, is then:

| $m$, bound $2b + 2$ | $n = 100$ | $n = 200$ | $n = 500$ |
|---|---|---|---|
| 81, 20 | 15.8 | 9.5 | 4.0 |
| 256, 34 | **42.8** | 34.1 | 20.6 |
| 625, 52 | **73.4** | **65.1** | 50.7 |
| 1296, 74 | **111.6** | **103.2** | **89.4** |

At $m = 1296$, $n = 100$ the bound would need $\mathbf E[D_n^*] \le 74/10.99 =
6.7$. Averaging ratios instead of distances changes the numbers by about 2 %,
which does not close the gap. The relay parts of Strategies 4 and 5 show the
same excess, if Figs. 14 and 15 are those strategies without the rendezvous, as
p. 339 says: (Fig. 11 − Fig. 14) $\mathbf E[D_n^*]$ is 112.6 at $m = 1296$,
$n = 100$ against $2\sqrt m + 2 = 74$, and (Fig. 13 − Fig. 15)
$\mathbf E[D_n^*]$ is 225.3 against $4\sqrt m + 2 = 146$.

So the plotted ratios imply more relay distance than the protocol of Sec. VI-A
allows. Our original simulation either moved the relay robots farther or
counted their distance in some other way; our papers do not say which. Even
the printed timeouts of note 1, item 1, which can break the bound, give only
40.9 at $m = 1296$, $n = 100$ in our Model-1 simulator. Our Strategy 3 gives
$D_n/D_n^*$ = 3.97 at $m = 1296$, $n = 100$ (the 10 instances of
[docs/results](../results/README.md)), against the printed 11.99.

Reproduce: `python docs/notes/reproduce.py fig10-bound`

## 2. Strategies 4 and 5 plot below Strategy 2

**Where:** TAC pp. 338-339, Figs. 11 and 12 against Fig. 14, Fig. 13 against
Fig. 15.
**Kind:** error. **Affects a main result:** no.

Our TAC paper prints "These problem instances are then used to test all
strategies. We test Strategy 2 using the same (two-hierarchy and
three-hierarchy) partitions that are used with Strategies 4 and 5" (p. 338) and
"If we remove the rendezvous part from Strategies 4 and 5, they become similar
to Strategy 2" (p. 339).

**What holds.** Strategy 4 makes Strategy 2's assignment with levels $1, m$ and
adds relay distance, so on shared instances and a shared local rule
$D_n(4) \ge D_n(2)$, and likewise Strategy 5 against three-level Strategy 2. The
plots break this. At $m = 81$, Fig. 11 is below Fig. 14 at every $n \ge 1000$,
by 0.032, 0.034, 0.019 and 0.045 at $n$ = 1000, 2000, 5000, 10000. Fig. 13 is
below Fig. 15 at $m = 81$ (by 0.097 and 0.111 at $n$ = 5000, 10000), at
$m = 256$ (0.043, 0.121) and at $m = 625$ (0.079 at $n = 10000$). So our original
runs of Strategies 4 and 5 used another local matching rule or other
instances. Ours never go below: over the 10 shared instances per point of our
rerun ([docs/results](../results/README.md), $n$ = 100 to 10000), the smallest
margin on one instance is 0.0025 for Strategy 4 and 0.0047 for Strategy 5.

Reproduce: `python docs/notes/reproduce.py s4-below-s2`

## 3. Table I: the second entry is not eq. (7)

**Where:** TAC p. 338, Table I, the second number of every cell. ISCCSP p. 495,
Table I, is the same table.
**Kind:** error. **Affects a main result:** no.

Our TAC paper prints "Each main entry of the table has two probability numbers
separated by a comma, obtained using (4) and (7), respectively", with (7)
(p. 331)

$$n \ge \left\lceil\frac{\sqrt5}{r_{\rm comm}}\right\rceil^2\log\left(\frac1\varepsilon\left\lceil\frac{\sqrt5}{r_{\rm comm}}\right\rceil^2\right), \quad (7)$$

and second entries 0.82, 0.92, 0.99, 1 at $r_{\rm comm} = 0.2$.

**What holds.** With $\varepsilon = 1 - {\rm prob}$, (7) asks for 731, 816, 1048
and 1379 robots at $r_{\rm comm} = 0.2$, 3374 to 5754 at 0.1, and 15631 to 24743
at 0.05. $G(0)$ is then connected in all of our 4000 trials per cell. The
printed numbers match (7) with squares of side $r$,
$n = \lceil 1/r\rceil^2\log(\lceil 1/r\rceil^2/\varepsilon)$, instead:

| $r_{\rm comm}$ | prob | printed | $n$ | ours (4000 trials) |
|---|---|---|---|---|
| 0.2 | 0.1, 0.5, 0.9, 0.99 | 0.82, 0.92, 0.99, 1 | 84, 98, 139, 196 | 0.839, 0.921, 0.986, 0.998 |
| 0.1 | 0.1, 0.5, 0.9, 0.99 | 0.96, 0.98, 1, 1 | 472, 530, 691, 922 | 0.960, 0.976, 0.997, 1.000 |
| 0.05 | 0.1, 0.5 | 0.99, 0.99 | 2439, 2674 | 0.989, 0.996 |

That variant is not a valid sufficient condition: robots in side-adjacent
squares of side $r$ can be $\sqrt5\,r$ apart. It happens to meet every target
here. The conclusion of Sec. VII-A, that "(7) provides overestimates that
guarantee the desired probability", holds, and more strongly. The first
entries, from (4), do reproduce (note 3, item 4).

Reproduce: `python docs/notes/reproduce.py table1`

## 4. Table II: Strategy 4 at n = 5000, m = 81

**Where:** TAC p. 339, Table II, row $n = 5000$, column 0.16 (81), second number.
ICRA Table I prints the same 0.02.
**Kind:** typo. **Affects a main result:** no.

Our TAC paper prints 345, 0.02 and 0.069 s for Strategies 3, 4 and 5 there. The
Strategy 4 column at $m = 81$ reads 0.015, 0.05, 0.02 and 0.83 s for $n$ = 1000,
2000, 5000, 10000.

**What holds.** The entry is below the one at $n = 2000$ and below Strategy 5's
0.069 s, although Strategy 4 solves the same 81 local problems as Strategy 5
plus a larger top-level one. A cubic cost model, with one constant taken from
Strategy 3 (2756 s at $n = 10^4$) and the exact expected sizes of the
subproblems (Lemma 14), gives every other Strategy 4 entry with $n \ge 1000$
within a factor 1.0 to 1.5 (printed over model). For this entry it gives
0.17 s, 8.4 times the printed value. The entry is probably 0.2 s; we flag it
and do not correct it.

Two more points on Table II. The text does not say whether an entry is one
instance, the mean or the total over the 10 instances; the model above fits
serial totals of the assignment calls. And the CPU, "a Intel Core-i7 3970K",
does not exist (the i7-3970X and i7-3770K do).

Reproduce: `python docs/notes/reproduce.py table2`

## 5. The 1000-time speedup

**Where:** TAC p. 337, Remark after Corollary 18; ICRA p. 1104.
**Kind:** error. **Affects a main result:** no.

Our TAC paper prints "Strategy 4 has a running time of $O(n^3/m^2 + (mn)^{3/2})$.
Taking $n = 10000$, $m = 10$, for example, we get a 1000-time speedup." ICRA
says "roughly 1000-time".

**What holds.** The formula gives $n^3/(n^3/m^2 + (mn)^{3/2}) = 99.7$ at
$m = 10$, and the local term alone caps the speedup at $m^2 = 100$. Also $m$ must
be $b^2$, and 10 is not. About 1000 times needs $m$ from 36 (1013 times) to 100
(909 times), with a peak of 1355 times near $m = 56$; $m = 81$ gives 1134 times.
Reading the $m$ local problems as solved in parallel gives 969 times, but that
contradicts the printed $m\,t(n/m)$. Table II measures 2756/0.83 = 3320 times at
$n = 10^4$, $m = 81$, so the point itself stands on measured data. Fix: "$m = 100$
($b = 10$), about 900 times", or "about 100 times" for $m = 10$.

Reproduce: `python docs/notes/reproduce.py speedup`

## 6. "As low as 1.06"

**Where:** TAC p. 339, the paragraph on Figs. 14 and 15.
**Kind:** typo. **Affects a main result:** no.

Our TAC paper prints "$D_n/D_n^*$ ratios of less than two are achieved and can
go as low as 1.06".

**What holds.** Fig. 14's lowest point is 1.0274 ($m = 1296$, $n = 200$), then
1.0498 ($m = 625$, $n = 200$) and 1.0543 ($m = 1296$, $n = 500$). The 1.06 is the
$m = 256$, $n = 100$ point (1.0635). These low points come where $n \ll m$, so
few robots are matched locally and Strategy 2 is close to Strategy 1 (item 9).
Fix: "as low as 1.03".

Reproduce: `python docs/notes/reproduce.py min-ratio`

## 7. Fig. 6 covers n up to 1000 only

**Where:** TAC p. 334, Remark after Theorem 13, and Fig. 6.
**Kind:** clarification. **Affects a main result:** no.

Our TAC paper prints "As an example, for $200 \le n \le 10000$,
$0.4\sqrt{n\log n} \le D_n^* \le 0.5\sqrt{n\log n}$ on average (see Fig. 6)."
Fig. 6's axis ends at $n = 1000$.

**What holds.** Fig. 6 supports the band for $200 \le n \le 1000$, where it plots
0.421 to 0.463. Our 25-run means ([docs/results](../results/README.md)) are
0.460, 0.434 and 0.439 at $n$ = 200, 500, 1000, and 0.415 and 0.418 at 2000 and
5000. At $n = 10000$, 100 runs give 0.409 ± 0.004, inside the band. Single runs
go down to 0.35, so the band holds only for the mean.
Fix: say that $n > 1000$ comes from runs not shown, or extend Fig. 6.

Reproduce: `python docs/notes/reproduce.py fig6` ($n \le 5000$; $n = 10000$ is in
[docs/results](../results/README.md))

## 8. How the completion time is counted

**Where:** TAC p. 337 (after Strategy 3, the proof of Corollary 18, the Remark
after Corollary 19) and Figs. 16-17, p. 340.
**Kind:** clarification. **Affects a main result:** no.

Our TAC paper prints "This yields a total task completion time of
$T_n \approx 2n + T_n^*$ in expectation"; for Strategy 4, the $\Theta(\sqrt{mn})$
unmatched robots "need to wait no more than two units of time each"; and for
Strategy 5, "Introducing more hierarchy levels extends the total completion
time $T_n$, which is increased by approximately $2\sqrt m$."

**What holds.**

* $2n$ is $n$ robots times at most 2 time units of waiting, about 1 to gather
  and 1 to deliver $\sigma$. It is an upper bound, $T_n \le T_n^* + 2n$, not an
  estimate. Waiting counts in $T_n$ only, not in $D_n$.
* Fig. 16 is consistent with charging every waiting robot exactly 2 time
  units. Our model is $T_n(3) = 2n + D_n(3)$ and
  $T_n(4) = D_n(4) + 2\,\mathbf E[U]$, with $U$ the robots not matched locally
  (exact mean, Lemma 14) and $D_n$ from Figs. 10-11. It is not the bound
  $T_n^* + 2n$ above: it also charges the relay distance, which Fig. 10 puts
  at about 112 at $m = 1296$, $n = 100$ (item 1). The ratio $T_n(4)/T_n(3)$ of
  the model is within 3.3 % of Fig. 16 at every $n \ge 500$ and within 5.5 % at
  $n$ = 100 and 200, for example 0.0590 against 0.0583 at $m = 81$,
  $n = 10^4$. So Fig. 16 most likely plots this charge, not simulated waits.
  Our simulated plans wait less ([docs/results](../results/README.md),
  Figs. 16-17).
* With $T_n(3)$ modelled this way, Figs. 16 and 17 put $T_n(5) - T_n(4)$ at 66 to
  3434, for example 709 at $m = 81$, $n = 10^4$, against "approximately $2\sqrt m$"
  = 18. The $2\sqrt m$ is the change of the distance overhead from (20) to (22),
  not a change of $T_n$. How Strategy 5's waiting was charged is not stated. That
  Strategy 5 also satisfies (21) is still right.

Reproduce: `python docs/notes/reproduce.py tn`

## 9. Fig. 14 at n = 100

**Where:** TAC p. 339, Fig. 14 (the same data as ISCCSP Fig. 3), points at
$n = 100$.
**Kind:** clarification. **Affects a main result:** no.

Our TAC paper plots 1.084 ($m = 625$) and 1.076 ($m = 1296$) at $n = 100$.

**What holds.** At $n = 100$ and $m \ge 625$ only 7-14 % of the robots are matched
inside their square, so two-level Strategy 2 is almost Strategy 1. The box on
p. 334 gives 1.013 (largest of 300 instances 1.034) at $m = 625$ and 1.004
(largest 1.013) at $m = 1296$. The printed points lie above every instance we
drew, so our original runs differed in some detail our papers do not state.
The rest of Figs. 14-15 against our rerun is in
[docs/results/README.md](../results/README.md): the literal "first $n_g$" rule
matches best, but several printed points lie well outside sampling error.

Reproduce: `python docs/notes/reproduce.py fig14-small-n`

## 10. "Fairly tight", and why (4) underestimates

**Where:** TAC p. 338, Sec. VII-A (ISCCSP p. 495, Sec. V.A).
**Kind:** clarification. **Affects a main result:** no.

Our TAC paper prints "The simulation suggests that the bounds on $n$ from
Theorem 10 are fairly tight" and "(4) gives underestimates (due to its
asymptotic nature)".

**What holds.** Fig. 9 shows $G(0)$ connected in 80-100 % of trials at
$n = 2(-\log r)/r^2$ and 97-100 % at three times that. Theorem 10 is a $\Theta$
statement, and Fig. 9 confirms its scaling. The explicit sufficient bounds ask
for far more: (7) with $\varepsilon = 0.1$ and (9) with probability 0.9 both
need 14 to 26 times $(-\log r)/r^2$. As for (4): at $r = 0.1$ the $n$ from (4)
gives 0.31 (target 0.9) and 0.76 (target 0.99) in the unit square, but 0.87 and
0.99 on a flat torus with the same $n$ (2000 trials). At high targets the
shortfall is mostly the boundary of $Q$. At target 0.5 the torus gives only 0.27,
so there the limit is simply not reached yet.

Reproduce: `python docs/notes/reproduce.py sec7a`

## 11. Which number must be a perfect square

**Where:** TAC p. 338, Sec. VII-B; ICRA p. 1104.
**Kind:** typo. **Affects a main result:** no.

Our TAC paper prints "Due to our choice of $k = \sqrt m$ in Strategy 5, we pick
specific $r_{\rm comm}$'s so that $m = \lceil\sqrt2/r_{\rm comm}\rceil$ is always a
perfect square." ICRA has "is a always perfect square".

**What holds.** $m = b^2$ with $b = \lceil\sqrt2/r_{\rm comm}\rceil$ is a square
for every $r_{\rm comm}$. Strategy 5 needs $b = \sqrt m$ itself to be a square,
so that the $b \times b$ grid splits into $\sqrt b \times \sqrt b$ middle squares:
$b$ = 9, 16, 25, 36 for $r_{\rm comm}$ = 0.16, 0.09, 0.057, 0.04, that is
$m = 3^4, \dots, 6^4$. Other values fail ($r_{\rm comm} = 0.1$ gives $b = 15$).
Fix: "so that $\sqrt m = \lceil\sqrt2/r_{\rm comm}\rceil$ is a perfect square".

Reproduce: `python docs/notes/reproduce.py perfect-square`
