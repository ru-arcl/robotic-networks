# Notes 4: the conference versions (ISCCSP 2014 and ICRA 2014)

Our TAC paper corrects most of these. We list them because the conference
papers are still read and cited. Items that the conference versions share with
TAC are in notes 1-3 and only cross-referenced here:

* Strategy 3's waitTime (ICRA p. 1103): [note 1, item 1](01-rendezvous-protocol.md#1-strategy-3-waittime-is-inverted).
* Empty squares in Strategy 3 (ICRA p. 1103): [note 1, item 2](01-rendezvous-protocol.md#2-empty-middle-row-and-center-squares).
* The sweep, "at most" (ICRA p. 1102): [note 1, item 7](01-rendezvous-protocol.md#7-the-sweep-for-a-small-sensing-radius).
* ICRA Fig. 5 against the $2b + 2$ bound: [note 2, item 1](02-published-numbers.md#1-figs-10-11-and-13-break-our-own-overhead-bounds).
* ICRA Table I (0.02 s; the CPU): [note 2, item 4](02-published-numbers.md#4-table-ii-strategy-4-at-n--5000-m--81).
* The 1000-time speedup (ICRA p. 1104): [note 2, item 5](02-published-numbers.md#5-the-1000-time-speedup).
* ISCCSP Table I: [note 2, item 3](02-published-numbers.md#3-table-i-the-second-entry-is-not-eq-7).
* ICRA Theorem 5's partition: [note 3, item 1](03-proofs.md#1-theorem-10-the-partition-goes-the-wrong-way).
* ISCCSP eq. (2) (Penrose): [note 3, item 4](03-proofs.md#4-eq-4-is-a-limit-not-a-conditional-probability).
* ISCCSP Lemma 7's factor 2 and eq. (9): [note 3, item 6](03-proofs.md#6-arbitrary-measures-the-factor-2-is-not-needed).
* ISCCSP Lemma 8 at $n_i = 1$: [note 3, item 7](03-proofs.md#7-lemma-15-the-per-square-bound-is-0-for-one-robot).
* ICRA Fig. 2 caption: [note 3, item 9](03-proofs.md#9-fig-3-caption-a-count-printed-as-a-length).

## 1. ISCCSP Strategy 2: strict tests leave robots unassigned

**Where:** ISCCSP p. 493, Strategy 2, lines 4 and 6.
**Kind:** error. **Affects a main result:** yes, ISCCSP's Strategy 2 as
printed, the algorithm that its Theorem 5, Lemmas 7 and 8 and eq. (9)
analyse. No theorem changes once it is fixed, and TAC prints the fix.

Our ISCCSP paper prints "4 **if** $n_a > n_g > 0$ **then** ... 6 **else if**
$n_g > n_a > 0$ **then** ... 8 **else** 9 continue", and on p. 494 "It is clear
that Strategy 2 is correct by construction because $|X^0| = |Y^0|$."

**What holds.** A region with $n_a = n_g > 0$ falls through to "continue". At
level 1 (all of $Q$) the counts are always equal, because $|X^0| = |Y^0|$, so
whatever reaches the top is never assigned, and the output is not a
permutation. At $n = 200$ (200 instances, `--full`) the strict tests leave on
average 101.7 robots without a target with levels 1 and 81 squares (87 to 120),
and 29.0 with 1, 9 and 81 squares; the tests $n_a \ge n_g > 0$ and
$n_g \ge n_a > 0$ that TAC prints (p. 334) leave none. ICRA's version matches
$\min(n_a, n_g)$ pairs, so its counts are right (but see item 8).

Reproduce: `python docs/notes/reproduce.py isccsp-strict`

## 2. ISCCSP Lemma 7: proof typos

**Where:** ISCCSP p. 494, proof of Lemma 7.
**Kind:** typo. **Affects a main result:** no.

Our ISCCSP paper prints "for $x_j^0 < X^0$ and $y_j^0 \in Y^0$,
$\mathbf P(x_j^0 \in q_i) = \mathbf P(y_j^0 \in q_i) = \frac1{p_i}$";
"$\mathbf E[S_n^2] = \dots = n\mathbf E[Z_j^2] = 2p_i(1-p_i)$";
"$\mathbf E[|S_n|] \le \sqrt{2p_i(1-p_i)}$. That is, for square $q_i$,
$\mathbf E[|S_n|] = \sqrt{2p_i(1-p_i)}$"; and "using the fact that
$\sum_{i=1}^m q_i = 1$".

**What holds.** $x_j^0 \in X^0$; the probability is $p_i$, not $1/p_i$ (which is
81 at $m = 81$); the factor $n$ is missing, $\mathbf E[S_n^2] = 2np_i(1-p_i)$ and
$\mathbf E|S_n| \le \sqrt{2np_i(1-p_i)}$ (at $n = 1000$, $p = 1/81$: exact 3.92,
printed bound 0.156, bound with $n$ 4.94); "$\le$", not "$=$"; and
$\sum_i p_i = 1$. The next display uses the right terms, so the lemma's
$\sqrt{2n(m-1)}$ stands (it is loose by a factor 2, note 3, item 6). TAC p. 334
and p. 336 have it right.

Reproduce: `python docs/notes/reproduce.py isccsp-lemma7`

## 3. ISCCSP Figs. 3-4 captions

**Where:** ISCCSP p. 496, captions of Figs. 3 and 4.
**Kind:** error. **Affects a main result:** no.

Our ISCCSP paper prints "At the bottom hierarchy, the unit square $Q$ is
divided into $\sqrt5/r_{\rm comm}$ equal-sized small squares" (Figs. 3 and 4)
and "at the middle hierarchy, the unit square $Q$ is divided into
$\sqrt{\sqrt5/r_{\rm comm}}$ equal-sized small squares" (Fig. 4, "a three-level
region-base hierarchical strategy").

**What holds.** The legends and Sec. V.B pair $r_{\rm comm}$ = 0.16, 0.09, 0.057,
0.04 with $m$ = 81, 256, 625, 1296, which is $\lceil\sqrt2/r_{\rm comm}\rceil^2$.
$\sqrt5/r_{\rm comm}$ is 14.0 to 55.9 (not even an integer), and
$\lceil\sqrt5/r_{\rm comm}\rceil^2$ is 196 to 3136. The middle level has
$\sqrt m = \lceil\sqrt2/r_{\rm comm}\rceil$ = 9 to 36 squares, not
$\sqrt{\sqrt5/r_{\rm comm}}$ = 3.7 to 7.5. The data are those of TAC Figs. 14-15.
Also "region-base" should be "region-based".

Reproduce: `python docs/notes/reproduce.py isccsp-captions`

## 4. ISCCSP conclusion on arbitrary distributions

**Where:** ISCCSP p. 495, Sec. VI.
**Kind:** clarification. **Affects a main result:** no.

Our ISCCSP paper prints "We then further show that essentially the same
optimality bound continues to hold when the robots and targets took the same
but arbitrary distributions."

**What holds.** For a common arbitrary measure ISCCSP proves the upper bound (9)
on $\mathbf E[D_n]$. The constant ratio of its Corollary 6 also needs
$D_n^* = \Omega(\sqrt{n\log n})$, which Ajtai, Komlós and Tusnády prove for the
uniform measure only. For other measures it can fail: with robots and targets
uniform on a segment, $\mathbf E[D_n^*]/\sqrt n$ tends to $\sqrt\pi/4 = 0.443$
(0.45 at $n = 10^4$), so $\mathbf E[D_n^*]/\sqrt{n\log n}$ tends to 0. TAC says
so (p. 336): "we do not have a parallel of Corollary 17 for arbitrary
probability measures." Read as the upper bound, the sentence is right; read as
near-optimality, it claims too much.

Reproduce: `python docs/notes/reproduce.py isccsp-conclusion`

## 5. Notation in ICRA and ISCCSP

**Where:** ICRA p. 1099 and ISCCSP p. 491, Sec. II.
**Kind:** typo. **Affects a main result:** no.

Our ICRA paper prints "the function $\lceil x\rceil$ (respectively,
$\lfloor x\rfloor$) denotes the smallest (respectively, largest) integer that is
larger (respectively, smaller) than $x$". Both papers print
"$f(x) = O(g(x))$ (resp. $\Omega(g(x))$) if $\lim_{x\to\infty} f(x)/g(x) < \infty$
(resp. $\lim_{x\to\infty} f(x)/g(x) \ge c > 0$)" and "... and
$\neg(f(x) = \Theta(x))$".

**What holds.** Read literally, $\lceil 3\rceil = 4$; TAC says "larger (resp.,
smaller) than or equal to". The limit need not exist: $f = x(2 + \sin x)$,
$g = x$ has $f/g$ swinging between 1 and 3, yet $f = \Theta(g)$; use lim sup and
lim inf, or TAC's form with constants $M$ and $x_0$. $\Theta(x)$ should be
$\Theta(g(x))$. TAC (p. 328) has all three right.

Reproduce: `python docs/notes/reproduce.py notation`

## 6. ICRA Lemma 9 states an equality

**Where:** ICRA p. 1102, Lemma 9.
**Kind:** error. **Affects a main result:** no.

Our ICRA paper prints "The number of robots that are not matched locally is
$\sqrt{mn/2}$ in expectation."

**What holds.** Its proof sketch derives a bound ("gives us the bound"), and only
the bound is used later. The exact mean is 158.8 against 201.2 at $n = 1000$,
$m = 81$; 899.5 against 1131.4 at $n = 10^4$, $m = 256$; 92.8 against 254.6 at
$n = 100$, $m = 1296$; and 0 against 22.4 at $m = 1$. TAC Lemma 14 (p. 334) reads
"no more than $\sqrt{n(m-1)/2}$ in expectation".

Reproduce: `python docs/notes/reproduce.py icra-lemma9`

## 7. ICRA Theorem 11 proof: index range

**Where:** ICRA p. 1103, proof of Theorem 11.
**Kind:** typo. **Affects a main result:** no.

Our ICRA paper prints "Then at each hierarchy $i$ with $2 \le i < h$, the number
of matched robots in total at this hierarchy is bounded by $\sqrt{m_{i+1}n/2}$."

**What holds.** The sum in (9) runs over $1 \le i \le h-1$, and level 1, the whole
square, matches robots too: 172 of 1000 at $m_2 = 81$. For $h = 2$, "$2 \le i < h$"
leaves no term, while (9) and Corollary 12 need $\sqrt{nm_2} = 284.6$. TAC
(p. 335) prints $1 \le i < h$.

Reproduce: `python docs/notes/reproduce.py icra-thm11`

## 8. ICRA Strategy 2: "assign any"

**Where:** ICRA p. 1102, Strategy 2, line 3.
**Kind:** gap. **Affects a main result:** no.

Our ICRA paper prints "let $n_a$ and $n_g$ be the number of unmatched robots and
targets in region $j$, respectively; assign any $n_a$ (or $n_g$ if $n_a > n_g$)
unmatched robots to any (equal number of) unmatched targets in the region".

**What holds.** Lemma 10's $C\sqrt{n\log n}$ bounds an optimal local matching
(Talagrand). An arbitrary pairing costs $\Theta(n/\sqrt m)$: pairing by labels at
$m = 81$ costs 0.61, 1.16 and 2.25 times $\sqrt{n\log n}$ at $n$ = 1000, 4000,
16000, while the optimal local matching stays at 0.28 to 0.33. TAC's box (p. 334)
runs "an assignment algorithm" on the chosen robots and targets.

Reproduce: `python docs/notes/reproduce.py icra-strategy2`

## 9. ICRA Theorem 1: one configuration is not enough

**Where:** ICRA pp. 1099-1100, proof of Theorem 1, Fig. 1.
**Kind:** gap. **Affects a main result:** no.

Our ICRA paper prints "Robot $a_1$ is of equal distance to $y_1$ and $y_2$
wheres robot $a_2$ is closer to $y_2$ than it is to $y_1$. An optimal assignment
must have $a_1$ go to $y_1$ and $a_2$ go to $y_2$. However, it is impossible for
$a_1$ to decide at $t = 0$ to go to $y_1$ or $y_2$ without knowing where $a_2$ is."

**What holds.** On this configuration the fixed rule "$a_1$ goes to $y_1$" is
optimal, so it shows no impossibility. TAC Theorem 4 (p. 330, Fig. 2) adds the
mirror image $x_2'$ of $x_2$ across a diagonal of $Q$: $a_1$ cannot tell the two
apart and they need opposite choices, so any rule that commits at $t = 0$ is
right at most half the time. In our example $D^* = 0.809$ in both
configurations, and the rule "$a_1 \to y_1$" costs 1.063 on the mirror. Both
versions also take for granted that the pairing is fixed at $t = 0$ ("the robots
must decide at $t = 0$ a pairing"). Waiting costs no distance, so the argument
should add that robots in different components learn nothing of each other
until one of them moves, and the first to move must guess.

Reproduce: `python docs/notes/reproduce.py icra-thm1`

## 10. ICRA Corollaries 12-13: the wrong constant

**Where:** ICRA p. 1103, Corollary 12, eq. (10), and p. 1104, Corollary 13, eq. (11).
**Kind:** typo. **Affects a main result:** no.

Our ICRA paper prints "$D_n \le C_2\sqrt{n\log n} + 2\lceil 1/(2r_{\rm sense})\rceil
+ \dots$" and "Proof. Simple application of Theorem 11."

**What holds.** Theorem 11's (9) has $C$, the expectation constant of Lemma 10
(Talagrand). $C_2$ is Theorem 8's with-high-probability constant for $D_n^*$
(Ajtai, Komlós and Tusnády). The leading constant should be $C$, as in TAC (20)
and (22).

Reproduce: `python docs/notes/reproduce.py icra-cor12`

## 11. Wording slips

**Where:** ICRA pp. 1099-1105, ISCCSP pp. 491-496.
**Kind:** typo. **Affects a main result:** no.

ICRA: "as far as as decision making" (p. 1099), "It straightforward to see" and
"wheres robot $a_2$" (p. 1100), "is a always perfect square" (p. 1104), "a Intel"
(p. 1105). ISCCSP: "to denotes", "Sections III briefly review", "In these work"
(p. 491); "the expected number ... in expectation" (Lemma 7) and "need not to
run" (p. 494); "Strategies 2 and evaluate its" (p. 495); "region-base"
(p. 496).

Reproduce: `python docs/notes/reproduce.py typos`
