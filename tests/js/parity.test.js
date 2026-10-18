// Rerun every case of tests/fixtures/parity.json (written by scripts/make_parity_fixtures.py
// from the Python reference) with the browser engine.
'use strict';

const test = require('node:test');
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const RN = require('../../docs/js/engine.js');

const TOL = 1e-9;
const fixture = JSON.parse(fs.readFileSync(path.join(__dirname, '..', 'fixtures', 'parity.json'), 'utf8'));

function close(actual, expected, what) {
  assert.ok(Number.isFinite(actual) && Math.abs(actual - expected) <= TOL,
    `${what}: got ${actual}, expected ${expected} (diff ${Math.abs(actual - expected)})`);
}

function allClose(actual, expected, what) {
  assert.equal(actual.length, expected.length, `${what}: length`);
  expected.forEach((e, i) => {
    if (Array.isArray(e)) allClose(actual[i], e, `${what}[${i}]`);
    else close(actual[i], e, `${what}[${i}]`);
  });
}

// Python stores cell maps as sorted [row, col, value] triples
function triples(map) {
  return Array.from(map, ([key, v]) => key.split(',').map(Number).concat([v]))
    .sort((a, b) => a[0] - b[0] || a[1] - b[1]);
}

function caseName(c) {
  const opts = ['r_comm', 'levels', 'pick', 'r_sense'].filter((k) => k in c).map((k) => `${k}=${c[k]}`);
  return `strategy ${c.strategy}, n=${c.n}, seed=${c.seed}${opts.length ? ', ' + opts.join(', ') : ''}`;
}

test('fixture covers every strategy', () => {
  assert.ok(fixture.cases.length >= 150);
  for (const s of [1, 2, 3, 4, 5]) assert.ok(fixture.cases.some((c) => c.strategy === s), `strategy ${s}`);
  assert.ok(fixture.cases.some((c) => c.r_sense !== undefined), 'a case with the sweep');
});

for (const c of fixture.cases) {
  test(caseName(c), () => {
    const inst = RN.randomInstance(c.n, c.seed);
    const plan = RN.solve(inst, c.strategy, { rComm: c.r_comm, levels: c.levels, pick: c.pick, rSense: c.r_sense });

    assert.deepEqual(plan.perm, c.perm, 'perm');
    allClose(plan.start, c.start, 'start');
    allClose(plan.relayDistance, c.relay, 'relay');
    close(plan.D, c.D, 'D');
    close(plan.T, c.T, 'T');
    close(plan.duration * 0.35, c.times[0], 'duration');
    c.times.forEach((t, k) => allClose(plan.positions(t), c.positions[k], `positions(${t})`));

    if (c.level !== undefined) assert.deepEqual(plan.meta.level, c.level, 'level');
    else assert.equal(plan.meta.level, undefined, 'level');
    if (c.anchors !== undefined) assert.deepEqual(triples(plan.meta.anchors), c.anchors, 'anchors');
    else assert.equal(plan.meta.anchors, undefined, 'anchors');
    if (c.sweeper !== undefined) assert.equal(plan.meta.sweep && plan.meta.sweep.sweeper, c.sweeper, 'sweeper');
    else assert.equal(plan.meta.sweep, null, 'sweep');

    const rounds = plan.meta.rounds || [];
    assert.equal(rounds.length, c.rounds.length, 'number of rounds');
    rounds.forEach((rr, k) => {
      const e = c.rounds[k];
      const at = `round ${k}`;
      close(rr.t0, e.t0, `${at} t0`);
      assert.equal(rr.g, e.g, `${at} g`);
      allClose(rr.region, e.region, `${at} region`);
      assert.deepEqual(rr.center, e.center, `${at} center`);
      close(rr.tSigma, e.t_sigma, `${at} t_sigma`);
      assert.equal(rr.leader, e.leader, `${at} leader`);
      assert.deepEqual(rr.legs.map((l) => [l.robot, l.kind, l.fromCell, l.toCell]),
        e.legs.map((l) => [l[0], l[6], l[7], l[8]]), `${at} leg structure`);
      rr.legs.forEach((l, q) => allClose([l.tDepart, l.start[0], l.start[1], l.end[0], l.end[1]],
        e.legs[q].slice(1, 6), `${at} leg ${q}`));
      const cs = triples(rr.cellSigma);
      assert.deepEqual(cs.map((x) => x.slice(0, 2)), e.cell_sigma.map((x) => x.slice(0, 2)), `${at} cells served`);
      allClose(cs.map((x) => x[2]), e.cell_sigma.map((x) => x[2]), `${at} cell_sigma`);
      assert.deepEqual(triples(rr.acting), e.acting, `${at} acting anchors`);
    });

    if (c.components !== undefined) assert.deepEqual(RN.components(inst.robots, c.r_comm), c.components, 'components');
  });
}
