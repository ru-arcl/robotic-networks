# Notes 3: statements and proofs (TAC Sections II-V and VIII)

None of these items changes a theorem. Most are a wrong reference, a step that
needs one more sentence, or a constant on the wrong side. Equation numbers are
those of our TAC paper.

## 1. Theorem 10: the partition goes the wrong way

**Where:** TAC p. 333, proof of Theorem 10, first paragraph; ICRA p. 1101,
proof sketch of Theorem 5.
**Kind:** error. **Affects a main result:** no.

Our TAC paper prints "we partition the unit square $Q$ into $m = b^2$
equal-sized small squares in which $b = \lfloor 1.1/r_{\rm comm}\rfloor$. The
factor of 1.1 in the expression makes the side of the small square larger than
$r_{\rm comm}$."

**What holds.** $\lfloor 1.1/r\rfloor \le 1.1/r$ gives a side $1/b \ge r/1.1$; for
$r \le 0.1$ the side is about $0.909\,r$, smaller than $r$. The proof needs the
side to be at least $r$: a lone robot in the center square of an empty
$3 \times 3$ block must not reach anyone outside the block. With $r = 0.1$,
$b = 11$: A = (0.18082, 0.13636) lies in the center square of the block
$[0, 3/11]^2$, B = (0.27373, 0.13636) lies outside it, and $|AB| = 0.0929 < r$.
The intended partition is $b = \lfloor 1/(1.1\,r_{\rm comm})\rfloor$, with a side
of at least $1.1\,r$. The count $(m/9)\log(m/9)$ is still
$\Theta(r^{-2}\log(1/r))$, so (13) stands. Fig. 5 is drawn the intended way, with
$r$ about 0.9 of the side.

Reproduce: `python docs/notes/reproduce.py thm10`

## 2. Theorem 12: wrong equation and the joint event

**Where:** TAC p. 333, proof of Theorem 12. ICRA omits the proof (Theorem 7,
"we omit the straightforward proof").
**Kind:** gap. **Affects a main result:** no.

Our TAC paper prints "When $\theta = \sqrt5 r_{\rm sense}$, (15) becomes (14),
which implies (9). Therefore, $G(0)$ is connected with probability
$1 - \varepsilon$. When $\theta = \sqrt2 r_{\rm comm}$, i.e.,
$r_{\rm sense} \ge \sqrt{10}r_{\rm comm}/5$, by Lemma 5, (9) implies that $G(0)$
is connected with probability $1 - \varepsilon$."

**What holds.**

* Both "(9)" should be "(7)". (9) is Lemma 7's asymptotic condition, with a
  free constant $c$ and probability $e^{-e^{-c}}$; a $1 - \varepsilon$ that holds
  for every $r_{\rm comm}$ needs Lemma 5's (7). In the second case (15) is
  exactly (7). In the first, $\lceil\sqrt2/r_{\rm sense}\rceil \ge
  \lceil\sqrt5/r_{\rm comm}\rceil$, so (14) implies (7). Since (7) is (9) with
  $c = \log(1/\varepsilon)$ (4535.42 both, at $b = 23$, $\varepsilon = 0.1$), this
  is a citation slip.
* In the first case the proof gets observability (Lemma 11) and connectivity
  (Lemma 5) as two events, each with probability at least $1 - \varepsilon$.
  Together that gives only $1 - 2\varepsilon$. The theorem's $1 - \varepsilon$
  still holds: there the squares of side $s = 1/\lceil\sqrt2/r_{\rm sense}\rceil$
  satisfy $\sqrt5\,s \le r_{\rm comm}$ and $\sqrt2\,s \le r_{\rm sense}$, so the
  single event "every square is occupied", which (14) makes at least
  $1 - \varepsilon$ likely, gives both. At $n$ from (15), $G(0)$ was connected
  and every target seen in all 1000 of our trials, in both cases.

Reproduce: `python docs/notes/reproduce.py thm12`

## 3. Eq. (1): the factorial is in the wrong place

**Where:** TAC p. 328, Theorem 1 (Erdős and Rényi).
**Kind:** typo. **Affects a main result:** no.

Our TAC paper prints

$$\lim_{m\to\infty}\mathbf P\left(T_k < m\log m + (k-1)m\log\log m + cm\right) = e^{-e^{-\frac{c}{(k-1)!}}}. \quad (1)$$

**What holds.** The limit is $e^{-e^{-c}/(k-1)!}$: the expected number of bins
with exactly $k - 1$ balls tends to $e^{-c}/(k-1)!$. The two forms agree for
$k = 1, 2$ and differ for $k \ge 3$: at $k = 3$, $c = 1$ the limit is 0.832, the
printed form 0.545. Finite $m$ come close only slowly (the Poisson
approximation gives 0.587 at $m = 10^4$, 0.712 at $10^{10}$, 0.811 at $10^{80}$;
direct simulation at $m = 10^4$ gives 0.597), so a simulation at feasible $m$
cannot tell the two apart; the counting argument can. Only $k = 1$ is used
(Corollary 2 and Lemma 7).

Reproduce: `python docs/notes/reproduce.py eq1`

## 4. Eq. (4) is a limit, not a conditional probability

**Where:** TAC p. 329, Theorem 3 (Penrose), eq. (4); ISCCSP p. 493, eq. (2).
**Kind:** clarification. **Affects a main result:** no.

Our TAC paper prints

$$\mathbf P\left(G\ is\ connected \mid \pi n r_{\rm comm}^2 - \log n \le c\right) = e^{-e^{-c}}. \quad (4)$$

**What holds.** $n$ and $r_{\rm comm}$ are numbers, so there is no event to
condition on. Read as "for all $n$, $r_{\rm comm}$ with
$\pi n r_{\rm comm}^2 - \log n \le c$" the equality is false: such pairs can be
connected with any probability below the limit. Penrose proves a limit: if
$\pi n r_n^2 - \log n \to c$, then $\mathbf P(G \text{ is connected}) \to e^{-e^{-c}}$
(equivalently, $\mathbf P(n\pi M_n^2 - \log n \le c) \to e^{-e^{-c}}$ for the
longest edge $M_n$ of the minimum spanning tree). Table I's first entries come
from solving $\pi n r^2 - \log n = -\log(-\log p)$ for its larger root and
rounding up. With that reading they reproduce: 15, 30, 49, 71 robots at
$r = 0.2$ give 0.000, 0.006, 0.202, 0.699 against the printed 0.001, 0.007,
0.2, 0.702, and all 12 cells we ran (r = 0.2, 0.1, 0.05; 2000 trials each) are
within 0.035. The function $\pi n r^2 - \log n$ has its minimum
$1 + \log(\pi r^2)$ at $n = 1/(\pi r^2)$, below every $c$ here, so there are
always two roots; the small one is at least 1 only when $\pi r^2 \ge c$
(probability 0.1: 3.6 at $r = 0.2$).

Reproduce: `python docs/notes/reproduce.py eq4`

## 5. Lemma 14: the "half of the regions" step

**Where:** TAC p. 334, proof of Lemma 14, last paragraph.
**Kind:** gap. **Affects a main result:** no.

Our TAC paper prints "Because, in expectation, an equal number of the $m$
regions have surpluses (more robots than targets) and deficits (fewer robots
than targets), and some of the $m$ regions may have neither, no more than half
of the $m$ regions should have a surplus of robots on average. The total number of unmatched robots in
expectation is then no more than $(m/2) * \mathbf E[|S_n|] \le \sqrt{n(m-1)/2}$."

**What holds.** The bound is right, but the step does not prove it: the number
of surplus regions times $\mathbf E|S_n|$ is not the expected surplus. The exact
reason is an identity. The surpluses $S_i$ of the $m$ regions sum to 0, since
$|X^0| = |Y^0|$, so the unmatched robots number
$U = \sum_i S_i^+ = \frac12\sum_i |S_i|$ in every placement, and
$\mathbf E[U] = (m/2)\,\mathbf E|S_n|$ with equality. The product the words
describe, $m\,\mathbf P(S > 0)\,\mathbf E|S|$, is smaller: 145.9 against
$\mathbf E[U] = 158.8$ at $n = 1000$, $m = 81$. The exact $\mathbf E[U]$ is 0.80 of
the bound when $n \gg m$ (it tends to $\sqrt{n(m-1)/\pi}$) and 0.36 at $n = 100$,
$m = 1296$. The bound exceeds $n$, and says nothing, when $m > 2n + 1$.

Reproduce: `python docs/notes/reproduce.py lemma14`

## 6. Arbitrary measures: the factor 2 is not needed

**Where:** TAC pp. 335-336, Remark on arbitrary probability measures; ISCCSP
p. 494, Lemma 7, and p. 495, eq. (9).
**Kind:** clarification. **Affects a main result:** no.

Our TAC paper prints
$\sum_{i=1}^m\sqrt{2np_i(1-p_i)} \le \dots = \sqrt{2n(m-1)}$ and "the inequality
(17) from Theorem 16 merely adds a multiplicative constant of 2 to its second
term on the RHS". ISCCSP Lemma 7 states the bound $\sqrt{2n(m-1)}$, and its (9)
has a 2 inside the sum.

**What holds.** Each step is valid, but $\sum_i \mathbf E|S_i|$ counts the
unmatched robots and the unmatched targets. The identity of item 5 holds for
any measure, so $\mathbf E[U] \le \frac12\sum_i\sqrt{2np_i(1-p_i)} \le
\sqrt{n(m-1)/2}$: Lemma 14 holds unchanged, and (17) needs no factor 2. The
printed bound is twice the sharp one. With robots and targets drawn from
Beta(2, 5) x Beta(2, 5), $n = 1000$, $m = 81$: mean $U$ = 110.3, the sharper sum
gives 141.3, $\sqrt{n(m-1)/2} = 200$, and the printed bound 400. For other
measures only the constant $C$ of the first term changes (Talagrand).

Reproduce: `python docs/notes/reproduce.py measure-factor2`

## 7. Lemma 15: the per-square bound is 0 for one robot

**Where:** TAC p. 335, proof of Lemma 15; ISCCSP pp. 494-495, proof of Lemma 8.
**Kind:** gap. **Affects a main result:** no.

Our TAC paper prints "If we let these $n_i$ robots match only with targets
inside $q_i$, then the total distance incurred locally will not exceed
$C\sqrt{n_i\log n_i/m}$ in expectation."

**What holds.** At $n_i = 1$ the right side is 0, but one robot and one target in
a square of side $1/\sqrt m$ are $0.5214/\sqrt m$ apart on average. Such squares
are common: in our 20 instances all local matchings at $n = 100$, $m = 1296$ have
one pair, 89 % at
$n = 1000$, $m = 1296$, and 77 % at $n = 100$, $m = 81$ (65 % of the local cost).
Also, a square matches only $\min$(robots, targets) pairs; the "first $n_g$"
choice (item 8) keeps those points i.i.d. uniform in the square. Fix: use
$\mathbf E D_k^* \le C\sqrt{k(1 + \log k)}$, valid for all $k \ge 1$. Since
$\sqrt{x(1 + \log x)}$ is concave on $[1, \infty)$, the same Jensen step gives
$C\sqrt{n(1 + \log n)} = O(\sqrt{n\log n})$. Lemma 15's conclusion, Theorem 16
and Corollary 17 stand.

Reproduce: `python docs/notes/reproduce.py lemma15`

## 8. Which robots a square keeps

**Where:** TAC p. 334, Strategy 2, lines 5 and 7 (ISCCSP p. 493 has the same).
**Kind:** clarification. **Affects a main result:** no.

Our TAC paper prints "pick the first $n_g$ robots from the $n_a$ unmatched
robots and run an assignment algorithm to match them with the $n_g$ unmatched
targets in region $j$".

**What holds.** "First" is by label, not the cheapest subset. Labels are
independent of positions (p. 329), so the chosen robots are a uniform random
subset, and the bounds hold. Any other rule works too: replacing one robot of
the best subset costs at most the square's diameter $\sqrt{2/m}$, so any subset
is within $\sqrt{2/m}\sum_i |S_i|$ of the best one, less than $2\sqrt n$ in
expectation, which (17) absorbs. In practice the best subset (a rectangular
assignment) is clearly better: $D_n/D_n^*$ is 1.37-1.51 with "first" and
1.23-1.29 with the best subset at $n = 1000$, $m = 81$. Our package offers both
(`pick="first"`, the default, and `pick="optimal"`).

Reproduce: `python docs/notes/reproduce.py first-subset`

## 9. Fig. 3 caption: a count printed as a length

**Where:** TAC p. 331, Fig. 3 caption; ICRA p. 1100, Fig. 2 caption.
**Kind:** typo. **Affects a main result:** no.

Our TAC paper prints "If the small squares have a side length of
$\lceil\sqrt5/r_{\rm comm}\rceil$ or smaller, then a robot in such a square
(e.g., the gray square) can communicate with any robot in the four neighboring
small squares".

**What holds.** $\lceil\sqrt5/r_{\rm comm}\rceil$ is $b$, the number of squares
per side in the proof of Lemma 5 (12 at $r = 0.2$). The side is
$1/b \le r_{\rm comm}/\sqrt5$, so robots in side-adjacent squares are at most
$\sqrt5/b$ apart (0.186 < 0.2). Fix: "a side length of $r_{\rm comm}/\sqrt5$ or
smaller", as the proof of Theorem 12 says.

Reproduce: `python docs/notes/reproduce.py fig3-caption`

## 10. Eq. (19) needs rounding

**Where:** TAC p. 335, eq. (19); ISCCSP p. 494, eq. (8).
**Kind:** clarification. **Affects a main result:** no.

Our TAC paper prints "letting $h = 3$, $m_2 = \log n$, and $m_3 = \log^2 n$, we
have $\mathbf E[D_n] \le C\sqrt{n\log n} + \sum_{i=1}^2\sqrt{n\log n} =
(C+2)\sqrt{n\log n}$" (19).

**What holds.** Theorem 16 uses nested grids of equal squares, so $m_2 = k^2$ and
$m_3 = k^4$ with $k$ an integer; $\log n$ is rarely a square (6.91 at
$n = 1000$). With $k = \lfloor\sqrt{\log n}\rfloor$ both terms are
$\sqrt n\,k \le \sqrt{n\log n}$, and (19) holds as printed. With the ceiling the
2 grows by a factor up to $1 + 1/\sqrt{\log n}$.

Reproduce: `python docs/notes/reproduce.py eq19`

## 11. Model 2 is used with a hierarchy it does not define

**Where:** TAC p. 329, Communication Model 2, against Strategy 2, p. 334.
**Kind:** gap. **Affects a main result:** no.

Our TAC paper prints "The unit square $Q$ is divided into $m = b^2$
equal-sized smaller squares (regions). Robots within each region can
communicate with one another but robots from different regions cannot exchange
information".

**What holds.** Strategy 2 runs one pass per level, up to the whole square
($m_1 \equiv 1$), and each pass needs the robots of one level-$i$ region to talk.
With a single partition into $m = m_h$ regions the passes above the bottom
cannot run: at $n = 1000$ with levels 1, 9, 81 squares, 153 of the 1000 pairs
(94 at level 2, 59 at level 1) join a robot and a target in different bottom
squares. What is meant is the abstract's "hierarchical communication model":
during the level-$i$ pass, robots in the same level-$i$ region communicate.
Footnote 5 ("The value of $m$ and $b$ may vary") points that way. The distance
bounds do not depend on this.

Reproduce: `python docs/notes/reproduce.py model2`

## 12. Sec. VIII: other powers p do not readily extend

**Where:** TAC p. 340, "Minimizing Over Other Powers of the 2-Norm".
**Kind:** error. **Affects a main result:** no (a remark in the conclusion).

Our TAC paper prints that for
$D_{n,p}^* := \min_\sigma\sum_{i=1}^n\|x_i^0 - y_{\sigma(i)}^0\|_2^p$ (23) "it holds
true that $D_{n,p}^* \sim n(\log n/n)^{\frac p2}$" (24), and "Although we
restrict our attention to $p = 1$ in this paper, our results readily extend to
other values of $p$ (i.e., other optimality criteria) with (24)."

**What holds.** Not for $p > 1$. Strategy 2 leaves $\Theta(\sqrt{nm})$ robots for
the top level (Lemma 14), and they pair across squares, typically at distances
of order $1/\sqrt m$ or more. Their cost is then of order $\sqrt{nm}\,m^{-p/2}$,
which grows like $\sqrt n$ for fixed $m$, while (24) grows like $n^{1-p/2}$ up to
logarithms. For $p > 1$ the leftovers win, and $D_{n,p}/D_{n,p}^*$ grows without
bound (roughly like $\sqrt n/\log n$ at $p = 2$). Two-level Strategy 2 with $m = 81$ and
the best local subsets:

| $n$ | 250 | 1000 | 4000 |
|---|---|---|---|
| $p = 1$ | 1.19 | 1.25 | 1.28 |
| $p = 2$ | 2.34 | 3.15 | 7.17 |

(three instances each, two at $n = 4000$, `--full`). We checked only $p = 1$ and
$p = 2$. Fix: drop the sentence, or restrict it to $p \le 1$ with a proof.

Reproduce: `python docs/notes/reproduce.py pnorm`

## 13. Fig. 4 and Corollary 6: the square count

**Where:** TAC p. 332, Fig. 4 caption, and the proof of Corollary 6, p. 331.
**Kind:** clarification. **Affects a main result:** no.

Our TAC paper prints "Therefore, only $b^2/2 + b$ small squares need to have
robots in them."

**What holds.** The comb drawn in Fig. 4 (every second column plus the top row
between them) has $b^2/2 + b/2 - 1$ squares for even $b$ (35 at $b = 8$) and
$(b^2 - 3)/2$ for odd $b$. Both are below $b^2/2 + b$, so (8) stays a valid
sufficient condition; "at most $b^2/2 + b$" says it right. The proof should
also say that the shaded squares are side-connected, so their robots form one
component, and that every white square shares a side with a shaded one. Both
hold for every $b$ we checked. (8) is below (7) exactly when $b \ge 3$, that is
$r_{\rm comm} < \sqrt5/2$, as stated.

Reproduce: `python docs/notes/reproduce.py cor6`

## 14. Small typos

**Where:** TAC pp. 330-333.
**Kind:** typo. **Affects a main result:** no.

* p. 331, proof of Lemma 5: "$-1 - x/2 - x^2/3 + o(x^3) < -1$". The next term
  is $-x^3/4$, so the remainder is $O(x^3)$, not $o(x^3)$.
* p. 332, proof of Lemma 8: "$-1 + x/2 + o(x^2) > -1$". The next term is
  $x^2/6$, so the remainder is $O(x^2)$. Both inequalities hold on all of
  $(0, 1)$.
* p. 330, proof of Theorem 4: "This proves that that $G(0)$".
* p. 333, proof of Theorem 12: "robots in a small square observes all targes".
* p. 333, eq. (15): $\epsilon$ where the statement has $\varepsilon$.

Reproduce: `python docs/notes/reproduce.py taylor` and `python docs/notes/reproduce.py typos`
