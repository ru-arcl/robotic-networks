# Notes 1: the rendezvous strategies (TAC Section VI)

Strategy 3 (TAC p. 336, ICRA p. 1103) moves one robot per square toward the
center of $Q$, so that one robot learns every position and computes the
assignment $\sigma$. Strategies 4 and 5 (TAC p. 337) reuse it. This note
collects what the box and the text leave wrong or open. How our code settles
each point is in [docs/DESIGN.md](../DESIGN.md).

Notation: $b = \lceil\sqrt2/r_{\rm comm}\rceil$ squares per side, $s = 1/b$,
$c = \lceil b/2\rceil$. Fig. 7 fixes the indexing: the label $q_{2,5}$ points at
the second row from the top and the fifth column from the left, so row 1 is
the top row. Every square off the middle row moves vertically toward row $c$,
the middle row moves toward column $c$, and the center square does not move.

Several items use an independent, time-stepped simulator of Communication
Model 1, [model1_relay.py](model1_relay.py). The package does not use it.

## 1. Strategy 3: waitTime is inverted

**Where:** TAC p. 336, Strategy 3, lines 4 and 6. ICRA p. 1103, Strategy 3,
lines 3 and 5, prints the same formulas.
**Kind:** error. **Affects a main result:** yes, Strategy 3 as printed (and
Strategies 4 and 5, which run it). No theorem changes once it is fixed.

Our TAC paper prints

> 4 $waitTime \leftarrow |\lceil b/2\rceil - i|/b$ ... 6 $waitTime \leftarrow 1/2 + |\lceil b/2\rceil - j|/b$
>
> 7 $a_{i,j}$ waits for up to *waitTime* units of time for information from a
> robot coming from the previous square. After the information is received or
> after *waitTime* passes, $a_{i,j}$ starts moving to the next squares ...

and, in the text above the box, "At $t = 0$, the robots in the squares on row 1
and row $b$ start moving".

**What holds.** The printed timeout is the distance to the middle row, so the
order is reversed. For $b = 9$, rows 1 and 9 wait 4/9 and the rows next to the
middle wait only 1/9. The robots next to the middle leave first, before
anything can reach them, and rows 1 and $b$, which have no predecessor, leave
last. On the middle row the outermost columns leave last, at 17/18.

A carrier moves at unit speed and hands over at the latest when it reaches the
next occupied square, so it needs at most $s$ per row it crosses; information
from rows $1, \dots, i-1$ can need until $(i-1)/b$ to reach row $i$. The timeouts must therefore be $(i-1)/b$ above the middle row and
$(b-i)/b$ below it, and $1/2 + (j-1)/b$ and $1/2 + (b-j)/b$ on the middle row.
Rows 1 and $b$ then leave at $t = 0$, as the text says.

A one-column counterexample ($r_{\rm comm} = 0.16$, $b = 9$,
`model1_relay.COUNTEREXAMPLE`): A = (0.001, 0.999) is alone in row 1. Row 2
holds its representative R1 = (0.001, 0.780) and a second robot Z = (0.110,
0.875). Row 3 is empty, R3 = (0.001, 0.570) is in row 4, and the middle row is
connected to the center. With the printed timeouts, R3 leaves at 1/9 and stops
at once. R1 leaves at 3/9 and stops at $y = 0.729$, next to R3 but now 0.18 from
Z. A leaves at 4/9 and stops beside Z, who has nobody left to pass to. The
center never learns A, so $\sigma$ cannot assign every robot. With the corrected
timeouts A leaves at 0 and reaches Z at $t = 0.007$; R1 is in the same group, so
it leaves then and reaches R3 at $t = 0.058$, when the center knows all of $X^0$.

On random instances (100 seeds per row, `--full`; both runs use the hand-over
rules of item 2, so only the timeouts differ), the center learns all of $X^0$
in this fraction of runs:

| $r_{\rm comm}$, $n$ | 0.16, 40 | 0.09, 100 | 0.057, 200 | 0.057, 400 | 0.04, 500 | 0.04, 1000 |
|---|---|---|---|---|---|---|
| printed timeouts | 1.00 | 0.77 | 0.33 | 0.74 | 0.27 | 0.91 |
| corrected timeouts | 1.00 | 1.00 | 1.00 | 1.00 | 1.00 | 1.00 |

The printed order also lengthens the trips. At $r_{\rm comm} = 0.04$, $n = 500$
the outbound relay distance is 40.5 with the printed timeouts against 18.0
with the corrected ones; it exceeds $b + 1 = 37$, half the bound $2b + 2$ of
item 4, in 97 % of runs.

TAC p. 337 says "The correctness of Strategy 3 as an algorithm is proven by
construction", and ICRA p. 1103 "Strategy 3 is correct by construction".
Neither holds for the box as printed. The fix is the one in the text and in
Fig. 7. With it the Strategy 3 bound and Corollaries 18 and 19 hold. Our
package uses the corrected timeouts (DESIGN.md, "Timeouts").

Reproduce: `python docs/notes/reproduce.py waittime`

## 2. Empty middle-row and center squares

**Where:** TAC p. 336, Strategy 3, lines 1 and 8, and the hand-over rule in the
text. ICRA p. 1103, Strategy 3, lines 1 and 6.
**Kind:** gap. **Affects a main result:** no.

Our TAC paper prints "Let the highest labeled robot within each $q_{i,j}$ be
$a_{i,j}$" (line 1), "robot $a_{\lceil b/2\rceil,\lceil b/2\rceil}$ computes
$\sigma$" (line 8), and in the text: a moving robot "keeps moving until it is
within the communication radius of a robot in a square with label $q_{i+k,j}$,
$k \ge 1$".

**What holds.** $a_{c,c}$ exists only if $q_{c,c}$ holds a robot. On the grids
of our Sec. VII-B it is empty with probability $(1 - 1/m)^n$: 0.29 at
$m = 81$, $n = 100$; 0.68 at $m = 256$, $n = 100$; 0.93 at $m = 1296$, $n = 100$;
and still 0.46 at $m = 1296$, $n = 1000$. At $m = 1296$, $n = 100$ on average 33.3
of the 36 middle-row squares are empty too. In Strategy 4 only unmatched robots
relay, so $q_{c,c}$ has a relay robot only when it has a surplus; it has none
with probability $(1 + P(R = T))/2 > 1/2$ ($R$, $T$ i.i.d. Bin$(n, 1/m)$), for
example 0.54 at $m = 81$, $n = 1000$.

The text's "any $k \ge 1$" fails at an empty middle-row square. The carrier from
row $c - 1$ and the one from row $c + 1$ are one empty square apart, at most
$\sqrt2\,s \le r_{\rm comm}$ once both reach its edges, and each counts the
other as "further along". Both stop outside row $c$, and nobody carries that
column along the middle row. In
`model1_relay.EMPTY_MIDDLE` the two carriers stop at $y = 0.556$ and $0.444$ and
the center never learns them. On random instances with corrected timeouts
(200 seeds, `--full`) the literal rule loses a robot in 6-14 % of the runs that
have an occupied center: the center learns everything in 0.94, 0.91, 0.86 and
0.89 of them at ($r_{\rm comm}$, $n$) = (0.16, 40), (0.09, 100), (0.057, 200),
(0.04, 500). With an empty center the box has nobody to compute $\sigma$.

The fix needs three rules, and our package uses them (DESIGN.md, "Carriers and
handover" and "Empty middle cells and the center"): a vertical carrier hands
over only to robots between its row and the middle row; a carrier that finds the
middle-row square of its column empty stops on its edge and stands in for it;
and if $q_{c,c}$ is empty, the carriers that stop there form the center group,
whose highest label computes $\sigma$. With these rules the simulator never
loses a robot (1.00 in every row above). The text's "until a robot in the
center of $Q$ knows the locations of all other robots" points to the third
rule; nothing in our papers covers the second. The rules keep every hop inside
its column's budget, so the bound of item 4 is unchanged.

Reproduce: `python docs/notes/reproduce.py empty-squares`

## 3. When the center computes sigma

**Where:** TAC p. 336, Strategy 3, line 8 (ICRA line 6).
**Kind:** clarification. **Affects a main result:** no.

Our TAC paper prints "robot $a_{\lceil b/2\rceil,\lceil b/2\rceil}$ computes
$\sigma$; the earlier communication process is then reversed to deliver
$\sigma$ to all the robots." The text says the center assigns once it "knows
the locations of all other robots".

**What holds.** The box gives no time. With $r_{\rm sense} \ge \sqrt2$ every robot
knows $n = |Y^0|$, so the center can count positions and assign at the $n$-th.
That works only if every position is sure to arrive, which needs the
corrected timeouts of item 1. With them there is also a fixed deadline: no
representative is still waiting after $1/2 + \max(c-1, b-c)/b \le 1$, which is
0.944, 1.000, 0.980 and 1.000 for $b$ = 9, 16, 25, 36. With the printed
timeouts there is neither a count nor a deadline to rely on: in the
counterexample of item 1 the count never reaches $n$, and at
$r_{\rm comm} = 0.16$, $n = 40$ (400 seeds, `--full`) the last position reaches
the center after 0.944 in 7.8 % of runs (latest 1.078) and never in 0.8 %.
With the corrected timeouts the latest arrival is 0.733. Our package computes
$\sigma$ when the last side has arrived or timed out (DESIGN.md).

Reproduce: `python docs/notes/reproduce.py sigma-time`

## 4. The 2b + 2 bound holds surely

**Where:** TAC p. 337, left column (ICRA p. 1103 has the same count plus the
sweep terms).
**Kind:** clarification. **Affects a main result:** no.

Our TAC paper prints "the robots in each column travel at most a total distance
of two. The middle row incurs an extra distance of at most two. Thus, in
expectation, $D_n < D_n^* + 2b + 2$."

**What holds.** "Two" per column is the trip out plus the trip back. With the
corrected timeouts and a carrier that scans one square at a time and hands over
only to the next non-empty one (DESIGN.md, "Carriers and handover"), the
outbound legs in one column do not overlap and stay between the top of row 1
and the edge of the middle row: at most $(b-1)/b$ per column, and the same for
the middle row. The relay distance is then at most $2(b+1)(b-1)/b = 2b - 2/b$,
for every placement, not only in expectation. Over 80 runs of our Strategy 3
per $b$ ($n$ from 100 to 1000, `--full`) the largest relay distance is 4.4,
14.0, 26.2 and 41.1 for $b$ = 9, 16, 25, 36, against $2b - 2/b$ = 17.8, 31.9,
49.9, 71.9. The bound does not hold
for the box as printed: item 1 shows outbound distances above $b + 1$.

Reproduce: `python docs/notes/reproduce.py relay-bound`

## 5. Strategy 4: nobody reports the deficit squares

**Where:** TAC p. 337, Strategy 4 and the proof of Corollary 18 (ICRA p. 1103
has the same wording). The same applies to Strategy 5 and to the
"quad-merging" strategy of Fig. 8.
**Kind:** gap. **Affects a main result:** no.

Our TAC paper prints "we let the robots in $q_{i,j}$ be assigned to targets
that belong to the same square ... The robots that are not matched to targets
then carry out Strategy 3."

**What holds.** After local matching no square has both an unmatched robot and
an open target. So every open target lies in a square with no unmatched robot,
and none of those squares sends anyone. The center knows $Y^0$ and receives the
unmatched robots, but it cannot tell which targets were taken locally. At
$n = 1000$, $m = 81$ (50 instances, `--full`) there are on average 162.8 open
targets in 37.2 squares, and none of these squares holds an unmatched robot. At
$m = 1296$ most squares with open targets (322.5 of 412.6) hold no robot at
all; the center can infer those only if every non-empty square reports.

The fix: every non-empty square sends one robot, its highest-labelled
unmatched robot or else its highest-labelled robot, who postpones its own
short trip. This is Strategy 3's one robot per square, so the relay distance
stays below $2b + 2$, and at most $m$ extra robots wait $O(1)$ each. As
$m \le \sqrt{mn}$ for $m \le n$, (20) and (21) are unchanged. Our package does
this (DESIGN.md, Strategy 4): at $n = 1000$ it holds back 42 matched robots
($m = 81$) and 285 ($m = 1296$), and every target is assigned.

Reproduce: `python docs/notes/reproduce.py deficit`

## 6. Corollary 19: the overhead term is not derived

**Where:** TAC p. 337, Corollary 19, eq. (22) (ICRA p. 1104, Corollary 13, eq. (11)).
**Kind:** gap. **Affects a main result:** no.

Our TAC paper prints "It is again straightforward to derive the following" and

$$\mathbf E[D_n] \le C\sqrt{n\log n} + 2\sqrt{n\sqrt m} + 4\sqrt m + 2. \quad (22)$$

**What holds.** The second term is Theorem 16 with levels $1, \sqrt m, m$. The
overhead $4\sqrt m + 2$ depends on the grid of the last rendezvous, which the
text does not name. Count it as our TAC paper counts Strategy 3, $2g + 2$ per round
on a $g \times g$ grid, scaled by the side $L$ of the region. The $\sqrt m$ middle
squares each have $k = m^{1/4}$ squares per side and $L = 1/k$, which gives
$\sqrt m\,(2k + 2)/k = 2\sqrt m + 2m^{1/4}$. A last round on the fine grid adds
$2\sqrt m + 2$. The total, $4\sqrt m + 2m^{1/4} + 2$, is above (22): 44 against
38 at $m = 81$, 158 against 146 at $m = 1296$. With the sharp count of item 4,
$2L(g - 1/g)$ per round, the total is $4\sqrt m - 2 - 2/\sqrt m$, below (22).
So (22) holds, but it needs the sharper count. A last round on the middle grid
instead would give $2\sqrt m + 4m^{1/4} + 2$. Our package runs the last round on
the fine grid (DESIGN.md, Strategy 5). Its relay distance stays far below the
sharp bound (largest 53.1 at $m = 1296$ in our runs, against 141.9).

Reproduce: `python docs/notes/reproduce.py cor19`

## 7. The sweep for a small sensing radius

**Where:** TAC p. 338, Sec. VI-C (ICRA p. 1102, start of Sec. IV).
**Kind:** clarification. **Affects a main result:** no.

Our TAC paper prints "we partition $Q$ into $\lceil 1/(2r_{\rm sense})\rceil^2$
small squares and let a robot in the top-left small square "zig-zag" through
$Q$ (i.e., following a Boustrophedon path [36]) until it covers the bottom side
of $Q$. If there is no robot in the top-left small square, then a robot in a
square along the Boustrophedon path is used; implicit timing can be used to
determine this. Once the end of the path is reached, the robot then reverses
its course until it gets back to the top-left small square. ... The total
distance cost of the procedure is about $2\lceil 1/(2r_{\rm sense})\rceil +
\lceil 1/(2r_{\rm comm})\rceil$. Taking this penalty, which does not depend on $n$
..., we can then effectively assume $r_{\rm sense} \ge \sqrt2$." ICRA says "at
most" where TAC says "about".

**What holds.**

* *Length.* A path through the centers of the $k \times k$ squares,
  $k = \lceil 1/(2r)\rceil$, has length $k - 1/k$. A corner of $Q$ is $h/\sqrt2$
  from it ($h = 1/k$), so the path misses the corners whenever $h/\sqrt2 > r$,
  that is $k < 1/(\sqrt2\,r)$. That is the case for every $r \le 0.207$ and
  whenever $1/(2r)$ is an integer: the gap is 0.141 at $r = 0.1$. For some
  larger $r$ the path does reach the corners: at $r = 0.24$, $k = 3$ and the
  gap is 0.236.
  A path that runs each strip from edge to edge covers $Q$ and has length
  $k + 1 - 1/k$. For $r_{\rm sense} = 0.05$ and $r_{\rm comm} = 0.16$ the three
  passes are 26.55 long against the printed 24 (27.45 with the trips to and
  from the sweeping robot in our package). TAC's "about" is fair; ICRA's "at
  most" is not.
* *Time.* Every robot waits for the sweep. With $r_{\rm sense} = 0.05$ nobody
  leaves before $t \approx 27.95$, so $T_n \ge 27.95\,n + T_n^*$, and
  $T_n/T_n^*$ is 678, 812, 1130 and 1310 at $n$ = 500, 1000, 2000, 4000. "We can then effectively assume
  $r_{\rm sense} \ge \sqrt2$" holds for $D_n$ only. Eq. (21) and the remarks
  that $T_n/T_n^* = O(1)$ need $r_{\rm sense} \ge \sqrt2$.
* *The return pass.* It matters in the fallback: a robot that starts further
  along the path has not seen the squares before its start, and sees them on
  the way back. When the top-left square is occupied, the robot could
  broadcast from the end of the first pass instead.

Our package runs the edge-to-edge path (DESIGN.md, "Arbitrary sensing radius").

Reproduce: `python docs/notes/reproduce.py sweep`
