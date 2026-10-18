// Independent checks of the browser engine (no Python fixtures involved).
'use strict';

const test = require('node:test');
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');
const RN = require('../../docs/js/engine.js');

const R_PAPER = [0.16, 0.09, 0.057, 0.04]; // b = 9, 16, 25, 36
const dist = (a, b) => Math.hypot(a[0] - b[0], a[1] - b[1]);

function permutations(n) {
  const out = [];
  const p = [];
  const used = new Array(n).fill(false);
  (function rec() {
    if (p.length === n) return void out.push(p.slice());
    for (let i = 0; i < n; i++) {
      if (used[i]) continue;
      used[i] = true;
      p.push(i);
      rec();
      p.pop();
      used[i] = false;
    }
  })();
  return out;
}

// minimum over all injections of the smaller side into the larger one
function bruteForceCost(cost) {
  const nr = cost.length;
  const nc = nr ? cost[0].length : 0;
  if (nr > nc) return bruteForceCost(cost[0].map((_, j) => cost.map((row) => row[j])));
  let best = nr ? Infinity : 0;
  (function rec(i, used, acc) {
    if (i === nr) return void (best = Math.min(best, acc));
    for (let j = 0; j < nc; j++) {
      if (used & (1 << j)) continue;
      rec(i + 1, used | (1 << j), acc + cost[i][j]);
    }
  })(0, 0, 0);
  return best;
}

// textbook O(n^3) Hungarian method (potentials), a second exact solver for larger n
function hungarianCost(a) {
  const n = a.length;
  const u = new Array(n + 1).fill(0);
  const v = new Array(n + 1).fill(0);
  const p = new Array(n + 1).fill(0);
  const way = new Array(n + 1).fill(0);
  for (let i = 1; i <= n; i++) {
    p[0] = i;
    let j0 = 0;
    const minv = new Array(n + 1).fill(Infinity);
    const used = new Array(n + 1).fill(false);
    do {
      used[j0] = true;
      const i0 = p[j0];
      let delta = Infinity;
      let j1 = 0;
      for (let j = 1; j <= n; j++) {
        if (used[j]) continue;
        const cur = a[i0 - 1][j - 1] - u[i0] - v[j];
        if (cur < minv[j]) {
          minv[j] = cur;
          way[j] = j0;
        }
        if (minv[j] < delta) {
          delta = minv[j];
          j1 = j;
        }
      }
      for (let j = 0; j <= n; j++) {
        if (used[j]) {
          u[p[j]] += delta;
          v[j] -= delta;
        } else minv[j] -= delta;
      }
      j0 = j1;
    } while (p[j0] !== 0);
    do {
      const j1 = way[j0];
      p[j0] = p[j1];
      j0 = j1;
    } while (j0);
  }
  let cost = 0;
  for (let j = 1; j <= n; j++) cost += a[p[j] - 1][j - 1];
  return cost;
}

function matrix(a, b) {
  return a.map((p) => b.map((q) => dist(p, q)));
}

function isPermutation(perm, n) {
  return perm.length === n && perm.slice().sort((x, y) => x - y).every((v, i) => v === i);
}

function checkPaths(plan) {
  const inst = plan.instance;
  plan.paths.forEach((p, i) => {
    assert.equal(p[0][0], 0, `robot ${i} starts at t = 0`);
    assert.deepEqual([p[0][1], p[0][2]], inst.robots[i], `robot ${i} starts at X^0`);
    const last = p[p.length - 1];
    assert.ok(dist([last[1], last[2]], inst.targets[plan.perm[i]]) < 1e-9, `robot ${i} ends on its target`);
    for (let q = 0; q + 1 < p.length; q++) {
      const a = p[q];
      const b = p[q + 1];
      assert.ok(b[0] >= a[0] - 1e-12, `robot ${i}: time runs forward`);
      assert.ok(Math.hypot(b[1] - a[1], b[2] - a[2]) <= b[0] - a[0] + 1e-9, `robot ${i}: unit speed`);
    }
    assert.ok(Math.abs(last[0] - plan.arrival[i]) < 1e-9, `robot ${i}: arrival time`);
  });
}

test('mulberry32 matches the JavaScript one-liner', () => {
  const expect = { 0: [1144304738, 1416247, 958946056, 627933444], 42: [2581720956, 1925393290, 3661312704, 2876485805] };
  for (const [seed, vals] of Object.entries(expect)) {
    const g = new RN.Mulberry32(Number(seed));
    assert.deepEqual([g.nextU32(), g.nextU32(), g.nextU32(), g.nextU32()], vals);
  }
  const a = new RN.Mulberry32(0);
  assert.equal(a.random(), 1144304738 / 4294967296);
  // seeds are taken modulo 2^32, like Python's int(seed) & 0xFFFFFFFF
  assert.equal(new RN.Mulberry32(-1).nextU32(), new RN.Mulberry32(4294967295).nextU32());
  assert.equal(new RN.Mulberry32(2 ** 32 + 5).nextU32(), new RN.Mulberry32(5).nextU32());
});

test('random instances: draw order, range and validation', () => {
  const inst = RN.randomInstance(50, 7);
  assert.equal(inst.n, 50);
  const g = new RN.Mulberry32(7);
  const v = Array.from({ length: 200 }, () => g.random());
  assert.deepEqual(inst.robots[3], [v[6], v[7]]);
  assert.deepEqual(inst.targets[0], [v[100], v[101]]);
  for (const p of inst.robots.concat(inst.targets)) assert.ok(p[0] >= 0 && p[0] < 1 && p[1] >= 0 && p[1] < 1);
  assert.equal(RN.randomInstance(0).n, 0);
  assert.deepEqual(RN.randomInstance(5).robots, RN.randomInstance(5, 0).robots);
  assert.throws(() => RN.randomInstance(-1));
  assert.throws(() => new RN.Instance([[0, 0], [1, 1]], [[0, 0]]));
  assert.throws(() => new RN.Instance([[1.5, 0]], [[0, 0]]));
  assert.ok(Object.isFrozen(inst.robots) && Object.isFrozen(inst.robots[0]));
});

test('assignment is optimal: brute force for n <= 7', () => {
  for (let n = 0; n <= 7; n++) {
    for (let seed = 0; seed < (n < 7 ? 12 : 30); seed++) {
      const inst = RN.randomInstance(n, 1000 * n + seed);
      const { perm, cost } = RN.optimalAssignment(inst.robots, inst.targets);
      assert.ok(isPermutation(perm, n));
      const total = perm.reduce((s, j, i) => s + dist(inst.robots[i], inst.targets[j]), 0);
      assert.ok(Math.abs(total - cost) < 1e-12);
      let best = Infinity;
      let bestPerm = null;
      for (const p of permutations(n)) {
        const c = p.reduce((s, j, i) => s + dist(inst.robots[i], inst.targets[j]), 0);
        if (c < best) [best, bestPerm] = [c, p];
      }
      assert.ok(Math.abs(cost - (n ? best : 0)) < 1e-12, `n=${n} seed=${seed}`);
      if (n) assert.deepEqual(perm, bestPerm, 'the optimum is unique in general position');
    }
  }
});

test('rectangular assignment matches the smaller side optimally', () => {
  for (const [na, ng] of [[6, 3], [3, 6], [7, 2], [1, 5], [5, 1]]) {
    for (let seed = 0; seed < 10; seed++) {
      const g = RN.randomInstance(Math.max(na, ng), seed);
      const robots = g.robots.slice(0, na);
      const targets = g.targets.slice(0, ng);
      const { perm, cost } = RN.optimalAssignment(robots, targets);
      const matched = perm.filter((j) => j >= 0);
      assert.equal(matched.length, Math.min(na, ng));
      assert.equal(new Set(matched).size, matched.length);
      assert.equal(perm.length, na);
      assert.ok(Math.abs(cost - bruteForceCost(matrix(robots, targets))) < 1e-12);
    }
  }
  assert.deepEqual(RN.optimalAssignment([], RN.randomInstance(3).targets), { perm: [], cost: 0 });
  assert.deepEqual(RN.optimalAssignment(RN.randomInstance(2).robots, []), { perm: [-1, -1], cost: 0 });
});

test('linearSumAssignment: ties, integer costs and SciPy conventions', () => {
  // the example of SciPy's documentation
  const r = RN.linearSumAssignment([[4, 1, 3], [2, 0, 5], [3, 2, 2]]);
  assert.deepEqual(r, { rows: [0, 1, 2], cols: [1, 0, 2] });
  // a constant matrix gives the identity, as in SciPy
  const flat = new Float64Array(16).fill(1);
  assert.deepEqual(RN.linearSumAssignment(flat, 4, 4).cols, [0, 1, 2, 3]);
  // small integer matrices have many ties; the cost must still be optimal
  const g = new RN.Mulberry32(99);
  for (let trial = 0; trial < 300; trial++) {
    const nr = 1 + (g.nextU32() % 6);
    const nc = 1 + (g.nextU32() % 6);
    const cost = Array.from({ length: nr }, () => Array.from({ length: nc }, () => g.nextU32() % 4));
    const { rows, cols } = RN.linearSumAssignment(cost);
    assert.equal(rows.length, Math.min(nr, nc));
    assert.equal(new Set(cols).size, cols.length);
    assert.deepEqual(rows, rows.slice().sort((a, b) => a - b), 'rows sorted');
    const total = rows.reduce((s, i, k) => s + cost[i][cols[k]], 0);
    assert.equal(total, bruteForceCost(cost), `trial ${trial}`);
  }
  assert.throws(() => RN.linearSumAssignment([[NaN]]));
  assert.throws(() => RN.linearSumAssignment([[Infinity, Infinity], [1, 2]]));
});

test('assignment agrees with a textbook Hungarian method for n = 60', () => {
  for (let seed = 0; seed < 5; seed++) {
    const inst = RN.randomInstance(60, seed);
    const { cost } = RN.optimalAssignment(inst.robots, inst.targets);
    assert.ok(Math.abs(cost - hungarianCost(matrix(inst.robots, inst.targets))) < 1e-9);
  }
});

test('assignment for n = 500 takes well under a second', () => {
  const inst = RN.randomInstance(500, 3);
  const t = process.hrtime.bigint();
  const { perm } = RN.optimalAssignment(inst.robots, inst.targets);
  const ms = Number(process.hrtime.bigint() - t) / 1e6;
  assert.ok(isPermutation(perm, 500));
  assert.ok(ms < 1000, `${ms.toFixed(0)} ms`);
});

test('grid: rows from the top, nesting, cell size', () => {
  const { row, col } = RN.rowCol([[0, 0.999], [0.999, 0], [0.5, 0.5], [1, 1], [0, 0]], 4);
  assert.deepEqual(row, [0, 3, 2, 0, 3]);
  assert.deepEqual(col, [0, 3, 2, 3, 0]);
  const pts = RN.randomInstance(1000, 5).robots;
  const fine = RN.rowCol(pts, 36);
  const coarse = RN.coarsen(fine.row, fine.col, 36, 6);
  pts.forEach((p, i) => {
    const [x0, x1, y0, y1] = RN.cellBounds(coarse.row[i], coarse.col[i], 6);
    assert.ok(x0 <= p[0] && p[0] <= x1 && y0 <= p[1] && p[1] <= y1);
  });
  assert.throws(() => RN.coarsen([0], [0], 9, 4), /does not divide/);
  for (const [bf, bc] of [[9, 0], [9, -3], [9, 1.5], [9, NaN], [9, '3'], [0, 3], [-9, 3], [4.5, 1.5]]) {
    assert.throws(() => RN.coarsen([0, 5], [3, 8], bf, bc), /positive integers/, `coarsen(..., ${bf}, ${bc})`);
  }
  assert.equal(RN.cellsPerSideComm(0.16), 9);
  assert.equal(RN.cellsPerSideComm(0.04), 36);
  assert.equal(RN.cellsPerSideComm(5), 1);
  assert.throws(() => RN.cellsPerSideComm(0));
  assert.throws(() => RN.checkNested([1, 3, 8]));
  RN.checkNested([1, 3, 9]);
});

function bruteComponents(pts, r) {
  const n = pts.length;
  const parent = Array.from({ length: n }, (_, i) => i);
  const find = (a) => (parent[a] === a ? a : (parent[a] = find(parent[a])));
  for (let i = 0; i < n; i++) for (let j = i + 1; j < n; j++) if (dist(pts[i], pts[j]) <= r) parent[find(i)] = find(j);
  return pts.map((_, i) => find(i));
}

test('components agree with brute force and are labelled by first occurrence', () => {
  for (let seed = 0; seed < 10; seed++) {
    const pts = RN.randomInstance(120, seed).robots;
    for (const r of [0.05, 0.1, 0.2, 2]) {
      const lab = RN.components(pts, r);
      const roots = bruteComponents(pts, r);
      for (let i = 0; i < pts.length; i++) {
        for (let j = i + 1; j < pts.length; j++) assert.equal(lab[i] === lab[j], roots[i] === roots[j]);
      }
      let next = 0;
      for (const l of lab) {
        assert.ok(l <= next);
        if (l === next) next++;
      }
    }
  }
  assert.deepEqual(RN.components([], 0.1), []);
  assert.deepEqual(RN.components([[0.1, 0.1], [0.2, 0.1]], -0.5), [0, 1], 'a negative radius has no edges');
  assert.ok(RN.isConnected([[0.1, 0.1], [0.2, 0.1]], 0.11));
  assert.ok(!RN.isConnected([[0.1, 0.1], [0.3, 0.1]], 0.11));
  assert.ok(RN.isConnected([[0.5, 0.5]], 0.01));
});

test('targets observed', () => {
  assert.ok(RN.allTargetsObserved([[0.5, 0.5]], [[0.5, 0.6]], 0.1 + 1e-12));
  assert.ok(!RN.allTargetsObserved([[0.5, 0.5]], [[0.5, 0.7]], 0.1));
  assert.ok(RN.allTargetsObserved([], [], 0.1));
  assert.ok(!RN.allTargetsObserved([], [[0.5, 0.5]], 0.1));
  for (let seed = 0; seed < 5; seed++) {
    const inst = RN.randomInstance(80, seed);
    for (const r of [0.05, 0.08, 0.12, 0.2]) {
      const brute = inst.targets.every((t) => inst.robots.some((p) => dist(p, t) <= r));
      assert.equal(RN.allTargetsObserved(inst.robots, inst.targets, r), brute);
    }
  }
  const inst = RN.randomInstance(30, 1);
  assert.equal(RN.optimalityAchievable(inst.robots, inst.targets, 2, 2), true);
  assert.equal(RN.optimalityAchievable(inst.robots, inst.targets, 0.01, 2), false);
});

test('bound formulas', () => {
  const B = RN.bounds;
  const near = (a, b) => Math.abs(a - b) <= 1e-12 * Math.max(1, Math.abs(b));
  assert.ok(near(B.lemma5N(0.1, 0.01), 529 * Math.log(52900))); // b = ceil(sqrt5 / 0.1) = 23
  assert.ok(B.corollary6N(0.1, 0.01) < B.lemma5N(0.1, 0.01));
  assert.ok(near(B.theorem12N(0.1, 1.0, 0.05), B.lemma5N(0.1, 0.05)));
  assert.ok(near(B.theorem12N(1.0, 0.1, 0.05), B.lemma11N(0.1, 0.05)));
  const n = B.penroseN(0.05, 0.9);
  assert.ok(Math.abs(Math.PI * n * 0.05 ** 2 - Math.log(n) + Math.log(-Math.log(0.9))) < 1e-9);
  assert.ok(near(B.hierarchyOverhead(100, [1, 2, 4]), 2 * Math.sqrt(400)));
  assert.equal(B.rendezvousOverhead(9), 20);
  assert.ok(near(B.corollary18Extra(100, 81), 90 + 18 + 2));
  assert.ok(near(B.corollary19Extra(100, 81), 2 * Math.sqrt(900) + 36 + 2));
  assert.ok(near(B.lemma14Unmatched(200, 5), 20));
  assert.equal(B.sweepOverhead(0.05, 0.09), 26);
  assert.throws(() => B.lemma5N(0, 0.1));
  assert.throws(() => B.lemma11N(0.1, 1));
});

test('hierarchical assignment matches everything and keeps its books', () => {
  const inst = RN.randomInstance(500, 11);
  for (const levels of [[9], [3, 9], RN.quadLevels(4)]) {
    for (const pick of ['first', 'optimal']) {
      const h = RN.hierarchicalAssignment(inst.robots, inst.targets, levels, pick);
      assert.ok(isPermutation(h.perm, 500));
      assert.equal(h.levels[0], 1);
      assert.ok(Math.abs(h.costByLevel.reduce((a, b) => a + b, 0) - h.cost) < 1e-9);
      assert.equal(h.matchedByLevel.reduce((a, b) => a + b, 0), 500);
      // per level: the robots matched there and the length of their legs (level li + 1 is entry li)
      h.levels.forEach((_, li) => {
        const at = h.level.map((l, i) => (l === li + 1 ? i : -1)).filter((i) => i >= 0);
        const cost = at.reduce((a, i) => a + dist(inst.robots[i], inst.targets[h.perm[i]]), 0);
        assert.equal(h.matchedByLevel[li], at.length, `matchedByLevel[${li}] for levels ${levels}`);
        assert.ok(Math.abs(h.costByLevel[li] - cost) < 1e-12, `costByLevel[${li}] for levels ${levels}`);
      });
      assert.ok(h.matchedByLevel[0] > 0 && h.matchedByLevel[h.levels.length - 1] > 0);
    }
  }
  const one = RN.hierarchicalAssignment(inst.robots, inst.targets, [1]);
  assert.ok(Math.abs(one.cost - RN.optimalCost(inst.robots, inst.targets)) < 1e-9);
  assert.deepEqual(RN.quadLevels(4), [1, 2, 4, 8]);
  assert.throws(() => RN.hierarchicalAssignment(inst.robots, inst.targets, [3, 8]), /nested/);
  assert.throws(() => RN.hierarchicalAssignment(inst.robots, inst.targets, [2], 'best'), /pick/);
  // as grid.as_levels: positive integer numbers only, never truncated, and the error shows the input
  for (const bad of [[1, 0], [0], [1, -2], [1, 4.5], [1, 2.9, 8.7], [2, NaN], [1, 1e-9], ['4'], [1, '3.5'], [1, null]]) {
    const shown = '[' + bad.map((b) => (typeof b === 'string' ? JSON.stringify(b) : String(b))).join(', ') + ']';
    for (const run of [() => RN.hierarchicalAssignment(inst.robots, inst.targets, bad), () => RN.checkNested(bad),
      () => RN.solve(inst, 2, { levels: bad })]) {
      assert.throws(run, (e) => e.message === 'levels must be positive integers, got ' + shown, JSON.stringify(bad));
    }
  }
  const want = RN.hierarchicalAssignment(inst.robots, inst.targets, [1, 3, 9]).perm;
  for (const good of [[3, 9], [1.0, 3.0, 9.0], Int32Array.from([1, 3, 9])]) {
    const h = RN.hierarchicalAssignment(inst.robots, inst.targets, good);
    assert.deepEqual(h.levels, [1, 3, 9]);
    assert.deepEqual(h.perm, want);
  }
});

test("pick 'first' takes the lowest labels, 'optimal' the best subset", () => {
  const robots = [[0.1, 0.1], [0.12, 0.1], [0.11, 0.12], [0.9, 0.9]];
  const targets = [[0.4, 0.4], [0.6, 0.6], [0.7, 0.9], [0.95, 0.95]];
  const h = RN.hierarchicalAssignment(robots, targets, [2], 'first');
  assert.equal(h.level[0], 2);
  assert.equal(h.perm[0], 0);
  const h2 = RN.hierarchicalAssignment(robots, targets, [2], 'optimal');
  assert.equal(h2.level[2], 2);
  assert.equal(h2.perm[2], 0); // robot 2 is the closest to target 0
});

for (const strategy of [1, 2, 3, 4, 5]) {
  test(`strategy ${strategy}: plans are valid and D = assignment + relay`, () => {
    for (const n of [0, 1, 2, 37, 300]) {
      const inst = RN.randomInstance(n, n + strategy);
      for (const r of strategy >= 2 ? R_PAPER.slice(0, 2) : [undefined]) {
        const plan = RN.solve(inst, strategy, { rComm: r });
        assert.ok(isPermutation(plan.perm, n));
        checkPaths(plan);
        const relay = plan.relayDistance.reduce((a, b) => a + b, 0);
        assert.ok(Math.abs(plan.D - (plan.assignmentCost + relay)) < 1e-9);
        assert.ok(plan.T >= plan.assignmentCost - 1e-9);
        assert.deepEqual(plan.positions(0), inst.robots.map((p) => [p[0], p[1]]));
        plan.positions(plan.duration + 1).forEach((p, i) => assert.ok(dist(p, inst.targets[plan.perm[i]]) < 1e-9));
        if (strategy <= 2) assert.ok(Math.abs(plan.T - plan.D) < 1e-9, 'nobody waits');
      }
    }
  });
}

test('strategy 3 relay overhead is below 2b + 2 (Section VI-A)', () => {
  for (const r of R_PAPER) {
    for (let seed = 0; seed < 5; seed++) {
      const inst = RN.randomInstance(150, seed);
      const p3 = RN.solve(inst, 3, { rComm: r });
      const b = p3.meta.b;
      assert.equal(b, RN.cellsPerSideComm(r));
      assert.ok(p3.D < p3.meta.optimalCost + 2 * b + 2);
      assert.ok(Math.abs(p3.assignmentCost - p3.meta.optimalCost) < 1e-9);
      assert.ok(p3.start.every((t) => t >= p3.meta.tSigma - 1e-12), 'nobody leaves before sigma exists');
      const p4 = RN.solve(inst, 4, { rComm: r });
      assert.ok(p4.D - p4.assignmentCost < 2 * b + 2);
    }
  }
});

test('strategy 5 overhead: 2b + 2k (round A) plus 2b + 2 (round B)', () => {
  for (const r of R_PAPER) {
    for (let seed = 0; seed < 4; seed++) {
      const p = RN.solve(RN.randomInstance(200, seed + 50), 5, { rComm: r });
      const { b, k, rounds } = p.meta;
      assert.equal(rounds.length, k * k + 1);
      assert.ok(p.D - p.assignmentCost < 4 * b + 2 * k + 2);
      assert.ok(rounds.slice(0, -1).reduce((s, rr) => s + 2 * rr.relayDistance, 0) < 2 * b + 2 * k);
      assert.ok(2 * rounds[rounds.length - 1].relayDistance < 2 * b + 2);
      for (const rr of rounds.slice(0, -1)) assert.ok(rr.end <= p.meta.t0Top + 1e-9);
    }
  }
});

// docs/notes/01, items 4 and 6: one relay round over g x g cells of side L/g moves its relays at
// most 2L(g - 1/g) out and back, for every placement; Strategy 5's rounds add up to 4b - 2 - 2/b.
test('relay rounds stay within the sharp count 2L(g - 1/g); Strategy 5 within 4b - 2 - 2/b', () => {
  for (const r of R_PAPER) {
    for (const [n, seed] of [[30, 1], [200, 2], [600, 3]]) {
      const inst = RN.randomInstance(n, seed);
      for (const s of [3, 4, 5]) {
        const p = RN.solve(inst, s, { rComm: r });
        const { b } = p.meta;
        let total = 0;
        for (const rr of p.meta.rounds) {
          const L = rr.region[2];
          assert.ok(2 * rr.relayDistance <= 2 * L * (rr.g - 1 / rr.g) + 1e-9, `S${s} b=${b} n=${n}: round over g=${rr.g}`);
          total += 2 * rr.relayDistance;
        }
        const bound = s === 5 ? 4 * b - 2 - 2 / b : 2 * b - 2 / b;
        assert.ok(total <= bound + 1e-9 && Math.abs(p.D - p.assignmentCost - total) < 1e-9, `S${s} b=${b} n=${n}: ${total} > ${bound}`);
        if (s === 5) assert.ok(bound < 4 * b + 2, 'below the 4 sqrt(m) + 2 of (22)');
      }
    }
  }
});

test('strategies 4 and 5 use the assignments of Strategy 2', () => {
  const inst = RN.randomInstance(400, 5);
  for (const r of [0.16, 0.04]) {
    const b = Math.ceil(Math.SQRT2 / r);
    const k = Math.round(Math.sqrt(b));
    assert.deepEqual(RN.solve(inst, 4, { rComm: r }).perm, RN.hierarchicalAssignment(inst.robots, inst.targets, [1, b]).perm);
    assert.deepEqual(RN.solve(inst, 5, { rComm: r }).perm,
      RN.hierarchicalAssignment(inst.robots, inst.targets, [1, k, b]).perm);
    assert.deepEqual(RN.solve(inst, 2, { rComm: r }).perm, RN.solve(inst, 4, { rComm: r }).perm);
  }
});

test('carriers arrive before the corrected timeout', () => {
  for (const r of R_PAPER) {
    for (let seed = 0; seed < 8; seed++) {
      for (const n of [30, 200]) {
        const rr = RN.solve(RN.randomInstance(n, 100 * seed + n), 3, { rComm: r }).meta.rounds[0];
        const g = rr.g;
        const L = rr.region[2];
        const s = L / g;
        const c = Math.ceil(g / 2) - 1;
        for (const leg of rr.legs) {
          const [i, j] = leg.toCell;
          if (i === c && j === c) continue;
          const timeout = i < c ? i * s : i > c ? (g - 1 - i) * s : L / 2 + (j < c ? j * s : (g - 1 - j) * s);
          assert.ok(leg.tArrive <= rr.t0 + timeout + 1e-9);
        }
      }
    }
  }
});

test('handovers happen within r_comm of the receiving cell', () => {
  const inst = RN.randomInstance(250, 9);
  const r = 0.057;
  const rr = RN.solve(inst, 3, { rComm: r }).meta.rounds[0];
  const { row, col } = RN.rowCol(inst.robots, rr.g);
  for (const leg of rr.legs) {
    const members = inst.robots.filter((_, k) => row[k] === leg.toCell[0] && col[k] === leg.toCell[1]);
    if (!members.length) continue;
    const ok = members.some((p) => dist(leg.end, p) <= r + 1e-9) ||
      rr.legs.some((l2) => l2 !== leg && l2.toCell.join() === leg.toCell.join() && dist(leg.end, l2.end) <= r + 1e-9);
    assert.ok(ok);
  }
});

test('no robot is lost by the relay', () => {
  for (let seed = 0; seed < 20; seed++) {
    for (const [n, r] of [[40, 0.04], [100, 0.057], [15, 0.16]]) {
      const inst = RN.randomInstance(n, seed);
      for (const s of [3, 4, 5]) {
        const p = RN.solve(inst, s, { rComm: r });
        for (const rr of p.meta.rounds) assert.ok(rr.leader >= 0 || rr.cellSigma.size === 0);
        assert.ok(p.start.every(Number.isFinite));
      }
    }
  }
});

test('relay round basics', () => {
  assert.equal(RN.roundTimeBound(1, 1), 0);
  assert.ok(Math.abs(RN.roundTimeBound(1, 9) - (0.5 + 4 / 9)) < 1e-15);
  const rr = RN.relayRound([[0.2, 0.2], [0.3, 0.3]], [0, 0, 1], 1, { '0,0': [0, 1] }, { '0,0': 1 }, 2, 0);
  assert.equal(rr.tSigma, 0);
  assert.equal(rr.leader, 1);
  assert.equal(rr.legs.length, 0);
  assert.throws(() => RN.relayRound([], [0, 0, 1], 9, {}, {}, 0.1));
  // two robots in the top-left column: row 0 leaves at once and both cells get sigma back
  const b = 9;
  const inst = new RN.Instance([[0.5 / b, 1 - 0.5 / b], [0.5 / b, 1 - 1.5 / b]], [[0.5, 0.5], [0.6, 0.5]]);
  const r2 = RN.solve(inst, 3, { rComm: Math.SQRT2 / b * (1 + 1e-9) }).meta.rounds[0];
  assert.equal(r2.legs.find((l) => l.fromCell.join() === '0,0').tDepart, 0);
  assert.ok([0, 1].includes(r2.leader) && r2.cellSigma.size >= 2);
});

test('sweep prefix when r_sense < sqrt(2)', () => {
  const route = RN.boustrophedon(0.1); // 5 strips of height 0.2
  assert.equal(route.length, 10);
  const pts = RN.randomInstance(3000, 3).robots;
  for (const p of pts) {
    let d = Infinity;
    for (let q = 0; q + 1 < route.length; q += 2) {
      const [a, b] = [route[q], route[q + 1]];
      const dx = Math.max(0, Math.min(a[0], b[0]) - p[0], p[0] - Math.max(a[0], b[0]));
      d = Math.min(d, Math.hypot(dx, p[1] - a[1]));
    }
    assert.ok(d <= 0.1 + 1e-12);
  }
  const inst = RN.randomInstance(120, 4);
  const base = RN.solve(inst, 4, { rComm: 0.09 });
  const swept = RN.solve(inst, 4, { rComm: 0.09, rSense: 0.05 });
  const { sweeper, route: r } = swept.meta.sweep;
  const extra = RN.polylineLength(r);
  assert.deepEqual(r[0], inst.robots[sweeper]);
  assert.ok(Math.abs(swept.D - (base.D + extra)) < 1e-9);
  assert.ok(swept.start.every((t) => t >= extra - 1e-9), 'nobody leaves before the sweep is over');
  assert.deepEqual(swept.perm, base.perm);
  checkPaths(swept);
  assert.ok(extra >= 2 * 10 + 6); // the paper's strip count; turns come on top
  assert.equal(RN.solve(inst, 4, { rComm: 0.09, rSense: 1.5 }).meta.sweep, null);
  assert.equal(RN.solve(inst, 3, { rComm: 0.09, rSense: 0.2 }).meta.sweep.sweeper, sweeper);
});

test('solve checks its arguments', () => {
  const inst = RN.randomInstance(10, 1);
  assert.throws(() => RN.solve(inst, 3), /needs rComm/);
  assert.throws(() => RN.solve(inst, 2), /needs levels/);
  assert.throws(() => RN.solve(inst, 5, { rComm: 0.1 }), /perfect square/); // b = 15
  assert.throws(() => RN.solve(inst, 6, { rComm: 0.1 }), /unknown strategy/);
  assert.throws(() => RN.solve(inst, 4, { rComm: 0.09, pick: 'best' }), /pick/);
  assert.deepEqual(RN.solve(inst, 2, { levels: [1, 4], pick: 'optimal' }).meta.levels, [1, 4]);
});

test('loads as a classic browser script and defines window.RoboticNetworks', () => {
  const src = fs.readFileSync(path.join(__dirname, '..', '..', 'docs', 'js', 'engine.js'), 'utf8');
  const sandbox = {};
  sandbox.window = sandbox;
  vm.createContext(sandbox);
  vm.runInContext(src, sandbox, { filename: 'engine.js' });
  assert.equal(typeof sandbox.window.RoboticNetworks, 'object');
  const plan = sandbox.window.RoboticNetworks.solve(sandbox.window.RoboticNetworks.randomInstance(20, 2), 4,
    { rComm: 0.16 });
  assert.equal(plan.perm.length, 20);
});
