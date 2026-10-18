/*
 * Target assignment in robotic networks: the interactive demo.
 *
 * Plans come from engine.js (window.RoboticNetworks), the port of our Python
 * package; this file draws them on a canvas and wires the controls. Classic
 * script, no dependencies, works from file:// and from GitHub Pages.
 *
 * URL parameters (all optional; the page keeps them current):
 *   s=1..5  n=10..1000  r=r_comm  seed  pick=first|optimal  lv=2|3|q3|q4|q5 (Strategy 2)
 *   rs=r_sense (absent: global sensing)  ov=grid,assign,legs,disc,g0  speed
 *   t=fraction of the plan's duration (shows that moment, paused)
 *   ui=stage (canvas only, for recordings)  theme=light|dark
 *
 * window.RoboticNetworksDemo = {state, plan, model, ready, whenReady(), setParams(obj),
 *   setTime(fraction), counts(), metrics()} is there for scripts/check_demo.mjs.
 */
(function () {
  'use strict';

  const RN = window.RoboticNetworks;
  const $ = (id) => document.getElementById(id);
  const PRESETS = [0.16, 0.09, 0.057, 0.04];
  const RATE = 0.2; // plan time per second at 1x: a robot crosses a fifth of the square per second
  const OVERLAYS = ['grid', 'assign', 'legs', 'disc', 'g0'];
  const OV_DEFAULT = { grid: true, assign: true, legs: true, disc: false, g0: false };
  const LEVEL_KEYS = ['2', '3', 'q3', 'q4', 'q5'];
  const SPEEDS = [0.25, 0.5, 1, 2, 4, 8, 16];
  const STAGE = document.documentElement.getAttribute('data-ui') === 'stage';
  const REDUCE = !!(window.matchMedia && window.matchMedia('(prefers-reduced-motion: reduce)').matches);
  const WAIT = 0, RELAY = 1, DRIVE = 2, ARRIVE = 3;

  const NAMES = {
    1: 'Strategy 1: centralized',
    2: 'Strategy 2: hierarchical',
    3: 'Strategy 3: rendezvous',
    4: 'Strategy 4: two-level rendezvous',
    5: 'Strategy 5: three-level rendezvous',
  };
  // Captions; `at` is "At t = 0" or, after a sweep, "Then". Fixed text only (they are set as innerHTML).
  const CAPTIONS = {
    1: () => 'Theorem 4: the robots can reach D*<sub>n</sub> exactly when G(0) is connected and every target is within ' +
      'r<sub>sense</sub> of some robot. Then every robot can learn where all robots and targets are, the highest-labelled ' +
      'robot (ringed) computes one optimal assignment &sigma; (robot i takes target &sigma;(i)), and everyone drives straight ' +
      'to its target at t = 0. The panel checks both conditions for this instance.',
    2: () => 'Robots that share a square of a level can talk (region-based communication). From the finest level up, ' +
      'every square matches as many of its leftover robots and targets as it can and passes the rest up one level. ' +
      'Lines are shaded by the level that made the match. Everyone knows its target at t = 0, so T<sub>n</sub> = D<sub>n</sub>.',
    3: () => 'We cut the square into b &times; b cells, small enough that robots in one cell can talk. One robot per cell ' +
      'carries what it knows along its column to the middle row, then along the middle row to the center cell. The ' +
      'highest-labelled robot in the center cell or relaying to it (ringed; a relay may stop just outside, within ' +
      'r<sub>comm</sub>) computes one optimal assignment &sigma;. The relays retrace their legs to hand &sigma; back, ' +
      'and each robot drives to its target as soon as &sigma; reaches its cell.',
    4: (at) => at + ' every cell matches its own robots to its own targets, and those robots leave at once. The leftovers ' +
      'wait while one robot per cell relays what its cell knows to the center, as in Strategy 3. A cell with no leftover ' +
      'robot holds back its highest-labelled robot for this, because the center must learn which of the cell’s targets ' +
      'are still open. The leader assigns the leftovers, the relays carry the answer back, and the rest drive off. ' +
      'The final assignment is that of Strategy 2 with levels 1 and b.',
    5: (at) => 'Three levels: cells, &radic;b &times; &radic;b middle squares of &radic;b &times; &radic;b cells each, and the ' +
      'whole square (our paper calls the number of middle squares k = &radic;m, with m = b&sup2; cells). ' +
      at + ' cells match locally, as in Strategy 4. Every middle square then runs its own relay round and matches ' +
      'its leftovers (round A). Once no round A can still be running, one round over the whole square matches what ' +
      'is left (round B).',
  };
  const SWEEP_SECONDS = 8; // at 1x, playback runs the sweep of Section VI-C in about this many seconds

  // ------------------------------------------------------------------ state

  const state = {
    s: 4, n: 200, r: 0.09, seed: 1, pick: 'first', lv: '2', rs: null, // rs null: global sensing
    ov: Object.assign({}, OV_DEFAULT), speed: 1, time: 0, playing: false,
  };
  let model = null; // the computed plan and everything derived from it
  let ready = false;
  let readyWaiters = [];
  let computeTimer = 0;
  let urlTimer = 0;
  let themeMode = 'auto';

  const num = (v) => (typeof v === 'number' ? v : (v === null || v === undefined || v === '' ? NaN : Number(v)));
  const clamp = (v, lo, hi, dflt) => {
    const x = num(v);
    return Number.isFinite(x) ? Math.min(hi, Math.max(lo, x)) : dflt;
  };
  const fmtR = (r) => String(+(+r).toFixed(3));
  const isqrt = (b) => {
    let k = Math.floor(Math.sqrt(b));
    while (k * k > b) k--;
    while ((k + 1) * (k + 1) <= b) k++;
    return k;
  };

  /** Merge user-facing parameters (URL strings or numbers) into state, clamped to the controls' ranges. */
  function applyParams(p) {
    if ('s' in p) state.s = Math.round(clamp(p.s, 1, 5, state.s));
    if ('n' in p) state.n = Math.round(clamp(p.n, 10, 1000, state.n));
    if ('r' in p) state.r = +clamp(p.r, 0.03, 0.5, state.r).toFixed(3);
    if ('seed' in p) state.seed = Math.floor(clamp(p.seed, 0, 4294967295, state.seed));
    if ('pick' in p) state.pick = p.pick === 'optimal' ? 'optimal' : 'first';
    if ('lv' in p && LEVEL_KEYS.includes(String(p.lv))) state.lv = String(p.lv);
    if ('rs' in p) {
      const v = p.rs;
      if (v === null || v === undefined || v === '' || v === 'global') state.rs = null;
      else {
        const x = num(v);
        state.rs = !Number.isFinite(x) || x >= Math.SQRT2 ? null : +clamp(x, 0.05, 1, 0.25).toFixed(2);
      }
    }
    if ('ov' in p) {
      if (typeof p.ov === 'string') {
        const set = p.ov.split(',').map((x) => x.trim());
        OVERLAYS.forEach((k) => { state.ov[k] = set.includes(k); });
      } else if (p.ov && typeof p.ov === 'object') {
        OVERLAYS.forEach((k) => { if (k in p.ov) state.ov[k] = !!p.ov[k]; });
      }
    }
    if ('speed' in p) {
      const x = num(p.speed);
      if (SPEEDS.includes(x)) state.speed = x;
    }
  }

  function readUrl() {
    const q = new URLSearchParams(location.search);
    const p = {};
    ['s', 'n', 'r', 'seed', 'pick', 'lv', 'rs', 'ov', 'speed'].forEach((k) => { if (q.has(k)) p[k] = q.get(k); });
    const t = q.has('t') ? clamp(q.get('t'), 0, 1, null) : null;
    const th = q.get('theme');
    themeMode = th === 'light' || th === 'dark' ? th : 'auto';
    return { p, t };
  }

  function writeUrl() {
    clearTimeout(urlTimer);
    urlTimer = 0;
    const q = new URLSearchParams(location.search);
    q.set('s', state.s);
    q.set('n', state.n);
    q.set('r', fmtR(state.r));
    q.set('seed', state.seed);
    q.set('pick', state.pick);
    if (state.s === 2) q.set('lv', state.lv); else q.delete('lv');
    if (state.rs !== null) q.set('rs', String(state.rs)); else q.delete('rs');
    const ov = OVERLAYS.filter((k) => state.ov[k]).join(',');
    if (ov !== OVERLAYS.filter((k) => OV_DEFAULT[k]).join(',')) q.set('ov', ov || 'none'); else q.delete('ov');
    if (state.speed !== 1) q.set('speed', String(state.speed)); else q.delete('speed');
    const d = model && model.duration;
    if (!state.playing && d && state.time > 0) q.set('t', String(+(state.time / d).toFixed(4))); else q.delete('t');
    if (themeMode === 'auto') q.delete('theme'); else q.set('theme', themeMode);
    const next = '?' + q.toString();
    if (next !== location.search) {
      try { history.replaceState(null, '', next); } catch (e) { /* some file:// setups refuse; the view still works */ }
    }
  }
  const writeUrlSoon = () => { clearTimeout(urlTimer); urlTimer = setTimeout(writeUrl, 250); };

  // ---------------------------------------------------------------- compute

  const cache = { inst: new Map(), opt: new Map(), plan: new Map(), comp: new Map() };
  function remember(map, key, make, limit) {
    if (map.has(key)) {
      const v = map.get(key);
      map.delete(key);
      map.set(key, v);
      return v;
    }
    const v = make();
    map.set(key, v);
    while (map.size > limit) map.delete(map.keys().next().value);
    return v;
  }

  function levelsFor(lv, b) {
    const k = isqrt(b);
    if (lv === '2') return [1, b];
    if (lv === '3') return k * k === b && k > 1 ? [1, k, b] : null;
    return RN.quadLevels(Number(lv.slice(1)));
  }

  function planKey(p) {
    return [p.s, p.n, p.seed, p.s === 1 ? '' : fmtR(p.r), p.pick, p.s === 2 ? p.lv : '', p.s >= 3 ? p.rs : ''].join('|');
  }

  /** Everything the drawing needs for the current parameters. */
  function buildModel(p) {
    const inst = remember(cache.inst, p.n + '|' + p.seed, () => RN.randomInstance(p.n, p.seed), 6);
    const b = RN.cellsPerSideComm(p.r);
    const kk = isqrt(b);
    const m = { p: Object.assign({}, p), inst, b, k: kk * kk === b ? kk : null, plan: null, error: null, levels: null };
    if (p.s === 2) {
      m.levels = levelsFor(p.lv, b);
      if (!m.levels) m.error = 'levels';
    }
    if (p.s === 5 && !m.k) m.error = 's5';
    if (m.error) {
      m.duration = 0;
      return m;
    }
    const plan = remember(cache.plan, planKey(p), () => RN.solve(inst, p.s, {
      rComm: p.r, pick: p.pick, levels: m.levels || undefined, rSense: p.rs === null ? undefined : p.rs,
    }), 8);
    m.plan = plan;
    const okey = p.n + '|' + p.seed;
    if (plan.meta.optimalCost !== undefined && !cache.opt.has(okey)) cache.opt.set(okey, { perm: plan.perm, cost: plan.meta.optimalCost });
    m.opt = remember(cache.opt, okey, () => RN.optimalAssignment(inst.robots, inst.targets), 6);
    m.duration = plan.duration;
    m.start = plan.start;
    m.arrival = plan.arrival;
    m.levels = plan.meta.levels || m.levels;
    m.level = plan.meta.level || null;

    // relay legs of every round, with the times their robot turns back (sigma) and is back home;
    // m.rounds: per round, its start, t_sigma, end (everyone knows sigma, relays home) and legs
    m.legs = [];
    m.leaders = [];
    m.rounds = [];
    const rounds = plan.meta.rounds || [];
    rounds.forEach((rr, ri) => {
      const top = ri === rounds.length - 1;
      const legs = [];
      let vertEnd = -Infinity; // the last vertical handover (zero-length legs included)
      let sigmaArrives = false; // t_sigma is a carrier reaching the center, not a side's timeout
      for (const leg of rr.legs) {
        const flat = leg.kind === 'left' || leg.kind === 'right';
        if (!flat) vertEnd = Math.max(vertEnd, leg.tArrive);
        if (leg.toCell[0] === rr.center[0] && leg.toCell[1] === rr.center[1] && Math.abs(leg.tArrive - rr.tSigma) < 1e-9) sigmaArrives = true;
        if (!(leg.length > 1e-12)) continue;
        legs.push({ x0: leg.start[0], y0: leg.start[1], x1: leg.end[0], y1: leg.end[1], t0: leg.tDepart, flat,
          len: leg.length, sigma: rr.robotSigma.get(leg.robot), back: rr.robotBack.get(leg.robot), robot: leg.robot });
      }
      m.legs.push(...legs);
      m.rounds.push({ t0: rr.t0, tSigma: rr.tSigma, end: rr.end, top, legs, vertEnd, sigmaTimeout: !sigmaArrives });
      if (rr.leader >= 0) m.leaders.push({ robot: rr.leader, t: rr.tSigma, top });
    });
    if (p.s === 1 && p.n > 0) m.leaders.push({ robot: p.n - 1, t: 0, top: true });
    m.tSigma = plan.meta.tSigma;
    m.t0Top = plan.meta.t0Top;
    m.tKnown = Math.max(0, ...plan.start);

    // the sweep of Section VI-C, with its phase times
    m.sweep = null;
    m.tGo = 0;
    if (plan.meta.sweep) {
      const { sweeper, route } = plan.meta.sweep;
      const times = [0];
      for (let q = 1; q < route.length; q++) {
        times.push(times[q - 1] + Math.hypot(route[q][0] - route[q - 1][0], route[q][1] - route[q - 1][1]));
      }
      const ks = RN.boustrophedon(p.rs).length / 2;
      m.sweep = { sweeper, route, times, length: times[times.length - 1], tSensed: times[2 * ks], tComm: times[4 * ks] };
      m.tGo = m.sweep.length;
      // playback runs the sweep faster, so that the relays come within reach at 1x
      m.sweep.boost = Math.max(1, Math.round(m.tGo / (RATE * SWEEP_SECONDS)));
    }
    // Strategies 4-5: robots in the largest assignment problem (Strategy 3 assigns all n at once). A square
    // with R robots and T targets left solves min(R, T) x min(R, T) with pick 'first', R x T with 'optimal'
    if (p.s >= 4 && plan.meta.level) {
      const lv = plan.meta.level;
      const h = plan.meta.levels.length;
      const rc = RN.rowCol(inst.robots, b);
      const tc = RN.rowCol(inst.targets, b);
      const R = new Map();
      const T = new Map();
      const bump = (map, key) => map.set(key, (map.get(key) || 0) + 1);
      let top = 0;
      lv.forEach((l, i) => {
        const j = plan.perm[i];
        bump(R, 'c' + rc.row[i] + ',' + rc.col[i]); // cells: all robots and targets
        bump(T, 'c' + tc.row[j] + ',' + tc.col[j]);
        if (l === 1) top++;
        if (h === 3 && l < 3) { // round A: what the cells leave over, per middle square
          bump(R, 'm' + Math.floor(rc.row[i] / kk) + ',' + Math.floor(rc.col[i] / kk));
          bump(T, 'm' + Math.floor(tc.row[j] / kk) + ',' + Math.floor(tc.col[j] / kk));
        }
      });
      m.leftovers = top;
      m.largest = top;
      for (const [key, r] of R) {
        const t = T.get(key) || 0;
        if (t) m.largest = Math.max(m.largest, p.pick === 'first' ? Math.min(r, t) : r);
      }
      // matched in their own cell: those that leave as soon as the targets are known, and the anchors kept back
      m.local = lv.filter((l) => l === h).length;
      m.localNow = lv.filter((l, i) => l === h && plan.start[i] <= (m.tGo || 0) + 1e-12).length;
    }
    m.relay = plan.relayDistance.reduce((a, v) => a + v, 0);
    m.relayLegs = rounds.reduce((a, rr) => a + 2 * rr.relayDistance, 0);
    return m;
  }

  /** G(0)'s components: {label, count, giant}, cached per instance and radius. */
  function g0Components(m) {
    const key = m.p.n + '|' + m.p.seed + '|' + fmtR(m.p.r);
    return remember(cache.comp, key, () => {
      const label = RN.components(m.inst.robots, m.p.r);
      const size = [];
      label.forEach((l) => { size[l] = (size[l] || 0) + 1; });
      let giant = 0;
      size.forEach((v, l) => { if (v > size[giant]) giant = l; });
      return { label, count: size.length, giant };
    }, 6);
  }

  /** Index pairs of robots within r of each other at t = 0. */
  function g0Edges(m) {
    if (m.edges) return m.edges;
    const pts = m.inst.robots;
    const r = m.p.r;
    const r2 = r * r;
    const nb = Math.ceil(1 / r) + 3; // cells -1 .. ceil(1/r) + 1 per axis, so keys never collide
    const cells = new Map();
    const out = [];
    for (let i = 0; i < pts.length; i++) {
      const cx = Math.floor(pts[i][0] / r) + 1;
      const cy = Math.floor(pts[i][1] / r) + 1;
      for (let dx = -1; dx <= 1; dx++) {
        for (let dy = -1; dy <= 1; dy++) {
          const list = cells.get((cx + dx) * nb + (cy + dy));
          if (!list) continue;
          for (const j of list) {
            const ex = pts[j][0] - pts[i][0];
            const ey = pts[j][1] - pts[i][1];
            if (ex * ex + ey * ey <= r2) out.push(i, j);
          }
        }
      }
      const key = cx * nb + cy;
      if (cells.has(key)) cells.get(key).push(i); else cells.set(key, [i]);
    }
    m.edges = out;
    return out;
  }

  // ----------------------------------------------------------------- drawing

  const canvas = $('stage');
  const ctx = canvas.getContext('2d');
  const layer = document.createElement('canvas');
  const lctx = layer.getContext('2d');
  let geo = { css: 0, dpr: 1, pad: 0, w: 0, base: 1 }; // base: CSS px per 1/600 of the canvas, for marks
  let colors = {};
  let staticDirty = true;

  function readColors() {
    const cs = getComputedStyle(document.documentElement);
    const names = ['canvas', 'text', 'muted', 'grid', 'grid-strong', 'frame', 'mid', 'center', 'edge-g0', 'apart', 'wait', 'relay',
      'drive', 'arrive', 'target', 'assign', 'leg', 'leg-done', 'sweep', 'disc', 'disc-edge', 'disc-relay',
      'disc-relay-edge', 'leader', 'lv1', 'lv2', 'lv3', 'lv4', 'lv5'];
    colors = {};
    for (const k of names) colors[k] = cs.getPropertyValue('--' + k).trim();
    staticDirty = true;
  }

  function resize() {
    const rect = canvas.getBoundingClientRect();
    const css = Math.max(120, Math.round(rect.width));
    const dpr = Math.min(3, window.devicePixelRatio || 1);
    if (css === geo.css && dpr === geo.dpr) return;
    const pad = Math.max(6, Math.round(css * 0.016));
    geo = { css, dpr, pad, w: css - 2 * pad, base: Math.max(0.7, css / 600) };
    canvas.width = layer.width = Math.round(css * dpr);
    canvas.height = layer.height = Math.round(css * dpr);
    staticDirty = true;
  }

  const X = (x) => geo.pad + x * geo.w;
  const Y = (y) => geo.pad + (1 - y) * geo.w;

  function dotRadius(n) {
    return Math.max(2.3, geo.base * Math.min(6.5, Math.max(2.3, 4.4 * Math.pow(200 / n, 0.3))));
  }

  function gridLines(c, cells, color, width, x0, y0, side) {
    x0 = x0 || 0;
    y0 = y0 || 0;
    side = side || 1;
    c.strokeStyle = color;
    c.lineWidth = width;
    c.beginPath();
    for (let i = 1; i < cells; i++) {
      const u = i / cells * side;
      c.moveTo(X(x0 + u), Y(y0));
      c.lineTo(X(x0 + u), Y(y0 + side));
      c.moveTo(X(x0), Y(y0 + u));
      c.lineTo(X(x0 + side), Y(y0 + u));
    }
    c.stroke();
  }

  function fillCell(c, row, col, b, color) {
    const s = geo.w / b;
    c.fillStyle = color;
    c.fillRect(geo.pad + col * s, geo.pad + row * s, s, s);
  }

  function drawStatic() {
    const c = lctx;
    const m = model;
    c.setTransform(geo.dpr, 0, 0, geo.dpr, 0, 0);
    c.fillStyle = colors.canvas;
    c.fillRect(0, 0, geo.css, geo.css);
    const hair = geo.dpr >= 2 ? 0.75 : 1;
    if (m && state.ov.grid) {
      const s = m.p.s;
      if (s === 1) {
        // Lemma 5's cells: side <= r_comm / sqrt(5), so robots in side-adjacent cells can talk
        const b5 = Math.ceil(Math.sqrt(5) / m.p.r);
        const rc = RN.rowCol(m.inst.robots, b5);
        const seen = new Set();
        rc.row.forEach((row, i) => seen.add(row * b5 + rc.col[i]));
        for (const key of seen) fillCell(c, Math.floor(key / b5), key % b5, b5, colors.mid);
        gridLines(c, b5, colors.grid, hair);
      } else if (s === 2 && m.levels) {
        const lv = m.levels;
        for (let i = lv.length - 1; i >= 1; i--) {
          const strong = i < lv.length - 1;
          gridLines(c, lv[i], strong ? colors['grid-strong'] : colors.grid, strong ? 1.6 * geo.base + 0.4 : hair);
        }
      } else if (s >= 3) {
        const b = m.b;
        const cc = Math.ceil(b / 2) - 1;
        for (let j = 0; j < b; j++) fillCell(c, cc, j, b, colors.mid);
        if (s === 5 && m.k) {
          const k = m.k;
          const ca = Math.ceil(k / 2) - 1;
          c.globalAlpha = 0.75;
          for (let mr = 0; mr < k; mr++) for (let mc = 0; mc < k; mc++) fillCell(c, mr * k + ca, mc * k + ca, b, colors.center);
          c.globalAlpha = 1;
        }
        fillCell(c, cc, cc, b, colors.center);
        gridLines(c, b, colors.grid, hair);
        if (s === 5 && m.k) gridLines(c, m.k, colors['grid-strong'], 1.6 * geo.base + 0.4);
      }
    }
    if (m && state.ov.g0) {
      // edges of the largest component in grey, of the other components in red
      const e = g0Edges(m);
      const R = m.inst.robots;
      const comp = g0Components(m);
      c.lineWidth = Math.max(0.8, 0.9 * geo.base);
      c.globalAlpha = e.length > 40000 ? 0.35 : 1;
      for (const giant of [true, false]) {
        c.strokeStyle = giant ? colors['edge-g0'] : colors.apart;
        c.beginPath();
        for (let q = 0; q < e.length; q += 2) {
          if ((comp.label[e[q]] === comp.giant) !== giant) continue;
          c.moveTo(X(R[e[q]][0]), Y(R[e[q]][1]));
          c.lineTo(X(R[e[q + 1]][0]), Y(R[e[q + 1]][1]));
        }
        c.stroke();
      }
      c.globalAlpha = 1;
    }
    c.strokeStyle = colors.frame;
    c.lineWidth = 1.5;
    c.strokeRect(geo.pad, geo.pad, geo.w, geo.w);
    staticDirty = false;
  }

  /** A leg from (x0, y0) to (x1, y1) with its arrowhead halfway (the end is under the robot's dot). */
  function arrow(c, x0, y0, x1, y1, head) {
    const dx = x1 - x0;
    const dy = y1 - y0;
    const len = Math.hypot(dx, dy);
    if (len < 0.5) return;
    c.moveTo(x0, y0);
    c.lineTo(x1, y1);
    if (len < 2.5 * head) return;
    const ux = dx / len;
    const uy = dy / len;
    const mx = x0 + dx / 2 + ux * head / 2;
    const my = y0 + dy / 2 + uy * head / 2;
    c.moveTo(mx, my);
    c.lineTo(mx - ux * head - uy * head * 0.5, my - uy * head + ux * head * 0.5);
    c.lineTo(mx - ux * head + uy * head * 0.5, my - uy * head - ux * head * 0.5);
    c.closePath();
  }

  /** Robot states at time t (WAIT, RELAY, DRIVE, ARRIVE) and positions. */
  function snapshot(m, t) {
    const n = m.p.n;
    const pos = new Array(n);
    const st = new Uint8Array(n);
    const R = m.inst.robots;
    for (let i = 0; i < n; i++) {
      const p = m.plan ? RN.positionOn(m.plan.paths[i], t) : R[i];
      pos[i] = p;
      if (!m.plan) st[i] = WAIT;
      else if (t >= m.arrival[i]) st[i] = ARRIVE;
      else if (t >= m.start[i]) st[i] = DRIVE;
      else if (Math.abs(p[0] - R[i][0]) > 1e-9 || Math.abs(p[1] - R[i][1]) > 1e-9) st[i] = RELAY;
      else st[i] = WAIT;
    }
    return { pos, st };
  }

  let lastSnap = null;

  function drawFrame() {
    if (!geo.css) return;
    if (staticDirty) drawStatic();
    const c = ctx;
    const m = model;
    c.setTransform(1, 0, 0, 1, 0, 0);
    c.drawImage(layer, 0, 0);
    c.setTransform(geo.dpr, 0, 0, geo.dpr, 0, 0);
    if (!m) return;
    const t = state.time;
    const snap = snapshot(m, t);
    lastSnap = snap;
    const { pos, st } = snap;
    const n = m.p.n;
    const R = m.inst.robots;
    const G = m.inst.targets;
    const base = geo.base;
    const dot = dotRadius(n);
    c.lineCap = 'round';
    c.lineJoin = 'round';

    // assignment lines from X^0 to the target, once a robot knows it
    if (m.plan && state.ov.assign) {
      const perm = m.plan.perm;
      const byColor = new Map();
      const h = m.levels ? m.levels.length : 1;
      for (let i = 0; i < n; i++) {
        if (t < m.start[i]) continue;
        let key = 'assign';
        if (m.p.s === 2 && m.level) {
          const idx = h > 1 ? Math.round((m.level[i] - 1) * 4 / (h - 1)) : 4;
          key = 'lv' + (idx + 1);
        }
        if (!byColor.has(key)) byColor.set(key, []);
        byColor.get(key).push(i);
      }
      for (const [key, list] of byColor) {
        c.strokeStyle = colors[key];
        const coarse = m.p.s === 2 && key !== 'lv5';
        c.lineWidth = (coarse ? 1.7 : 1.1) * base;
        c.beginPath();
        for (const i of list) {
          c.moveTo(X(R[i][0]), Y(R[i][1]));
          c.lineTo(X(G[perm[i]][0]), Y(G[perm[i]][1]));
        }
        c.stroke();
      }
    }

    // the sweep path (Section VI-C)
    if (m.sweep && state.ov.legs) {
      const route = m.sweep.route;
      const sw = m.sweep;
      c.strokeStyle = colors.sweep;
      c.lineWidth = 1.3 * base;
      c.setLineDash([5 * base, 4 * base]);
      c.globalAlpha = t < m.tGo ? 0.5 : 0.28;
      c.beginPath();
      route.forEach((p, q) => (q ? c.lineTo(X(p[0]), Y(p[1])) : c.moveTo(X(p[0]), Y(p[1]))));
      c.stroke();
      c.setLineDash([]);
      c.globalAlpha = 1;
      if (t > 0 && t < m.tGo) {
        c.lineWidth = 2 * base;
        c.beginPath();
        c.moveTo(X(route[0][0]), Y(route[0][1]));
        for (let q = 1; q < route.length && sw.times[q - 1] < t; q++) {
          if (sw.times[q] <= t) c.lineTo(X(route[q][0]), Y(route[q][1]));
          else {
            const u = (t - sw.times[q - 1]) / (sw.times[q] - sw.times[q - 1]);
            c.lineTo(X(route[q - 1][0] + u * (route[q][0] - route[q - 1][0])), Y(route[q - 1][1] + u * (route[q][1] - route[q - 1][1])));
          }
        }
        c.stroke();
      }
    }

    // relay legs: strong while their robot is out, faint once it is back
    if (m.legs && m.legs.length && state.ov.legs) {
      const head = Math.max(4.5, 6 * base);
      const active = [];
      const done = [];
      for (const leg of m.legs) {
        if (t < leg.t0) continue;
        (t < leg.back ? active : done).push(leg);
      }
      for (const [list, color, w] of [[done, colors['leg-done'], 1.3], [active, colors.leg, 1.7]]) {
        if (!list.length) continue;
        c.strokeStyle = color;
        c.fillStyle = color;
        c.lineWidth = w * base;
        for (const leg of list) {
          const u = Math.min(1, (t - leg.t0) / leg.len); // an outbound leg grows with its robot
          c.beginPath();
          arrow(c, X(leg.x0), Y(leg.y0), X(leg.x0 + u * (leg.x1 - leg.x0)), Y(leg.y0 + u * (leg.y1 - leg.y0)), head);
          c.stroke();
          c.fill();
        }
      }
    }

    // communication discs (and the sweeper's sensing disc)
    c.save();
    c.beginPath();
    c.rect(geo.pad, geo.pad, geo.w, geo.w);
    c.clip(); // ranges end at the edge of Q
    if (state.ov.disc) {
      // one path per group fills the union of the discs once; outlines only where they stay readable
      const rr = m.p.r * geo.w;
      for (const relay of [false, true]) {
        let count = 0;
        c.beginPath();
        for (let i = 0; i < n; i++) {
          if ((st[i] === RELAY) !== relay) continue;
          const x = X(pos[i][0]);
          const y = Y(pos[i][1]);
          c.moveTo(x + rr, y);
          c.arc(x, y, rr, 0, 2 * Math.PI);
          count++;
        }
        if (!count) continue;
        c.fillStyle = relay ? colors['disc-relay'] : colors.disc;
        c.fill('nonzero');
        if (count * Math.PI * m.p.r * m.p.r < 12) {
          c.strokeStyle = relay ? colors['disc-relay-edge'] : colors['disc-edge'];
          c.lineWidth = Math.max(0.6, 0.8 * base);
          c.stroke();
        }
      }
    }
    if (m.sweep && t > 0 && t < m.sweep.tSensed) {
      const i = m.sweep.sweeper;
      c.strokeStyle = colors.sweep;
      c.lineWidth = 1.2 * base;
      c.globalAlpha = 0.7;
      c.beginPath();
      c.arc(X(pos[i][0]), Y(pos[i][1]), m.p.rs * geo.w, 0, 2 * Math.PI);
      c.stroke();
      c.globalAlpha = 1;
    }
    c.restore();

    // targets
    const ring = dot * 1.25;
    c.strokeStyle = colors.target;
    c.lineWidth = Math.max(1, 1.2 * base);
    c.beginPath();
    for (let j = 0; j < n; j++) {
      const x = X(G[j][0]);
      const y = Y(G[j][1]);
      c.moveTo(x + ring, y);
      c.arc(x, y, ring, 0, 2 * Math.PI);
    }
    c.stroke();

    // robots, relays on top
    const order = [WAIT, ARRIVE, DRIVE, RELAY];
    const fill = { [WAIT]: colors.wait, [RELAY]: colors.relay, [DRIVE]: colors.drive, [ARRIVE]: colors.arrive };
    c.strokeStyle = colors.canvas;
    c.lineWidth = Math.max(0.8, 1 * base);
    for (const s of order) {
      const rad = s === RELAY ? dot * 1.3 : dot;
      c.fillStyle = fill[s];
      c.beginPath();
      for (let i = 0; i < n; i++) {
        if (st[i] !== s) continue;
        const x = X(pos[i][0]);
        const y = Y(pos[i][1]);
        c.moveTo(x + rad, y);
        c.arc(x, y, rad, 0, 2 * Math.PI);
      }
      c.fill();
      c.stroke();
    }

    // robots outside G(0)'s largest component
    if (state.ov.g0) {
      const comp = g0Components(m);
      if (comp.count > 1) {
        c.strokeStyle = colors.apart;
        c.lineWidth = Math.max(1.2, 1.5 * base);
        c.beginPath();
        for (let i = 0; i < n; i++) {
          if (comp.label[i] === comp.giant) continue;
          const x = X(pos[i][0]);
          const y = Y(pos[i][1]);
          c.moveTo(x + dot * 1.7, y);
          c.arc(x, y, dot * 1.7, 0, 2 * Math.PI);
        }
        c.stroke();
      }
    }

    // leaders: the robot that computes sigma (thin grey rings: Strategy 5's round A)
    for (const L of m.leaders || []) {
      const p = pos[L.robot];
      c.strokeStyle = L.top ? colors.leader : colors.muted;
      c.lineWidth = Math.max(1, (L.top ? 2 : 1.2) * base);
      c.beginPath();
      c.arc(X(p[0]), Y(p[1]), dot * (L.top ? 2.1 : 1.8), 0, 2 * Math.PI);
      c.stroke();
      if (L.top && m.p.s >= 3 && t >= L.t) {
        c.fillStyle = colors.leader;
        c.font = '600 ' + Math.round(13 * Math.max(0.85, base)) + 'px system-ui, sans-serif';
        c.textBaseline = 'middle';
        const lx = X(p[0]) + dot * 2.4;
        c.fillText('σ', lx + 12 > geo.css ? X(p[0]) - dot * 2.4 - 9 : lx, Y(p[1]) - dot * 1.6);
      }
    }
    updateCounts(st);
  }

  const countEls = { [WAIT]: $('c-wait'), [RELAY]: $('c-relay'), [DRIVE]: $('c-drive'), [ARRIVE]: $('c-arrive') };
  let lastCounts = [];
  function updateCounts(st) {
    const cnt = [0, 0, 0, 0];
    for (let i = 0; i < st.length; i++) cnt[st[i]]++;
    cnt.forEach((v, s) => {
      if (lastCounts[s] !== v) countEls[s].textContent = String(v);
    });
    lastCounts = cnt;
  }

  // ------------------------------------------------------------------- text

  const f2 = (x) => (Number.isFinite(x) ? x.toFixed(2) : '–');
  const f3 = (x) => (Number.isFinite(x) ? x.toFixed(3) : '–');
  const big = (x) => Math.ceil(x).toLocaleString('en-US');

  /** Theorem 4's two conditions for Strategy 1: {connected, parts, seen, ok}. */
  function theorem4(m) {
    if (m.th4) return m.th4;
    const parts = g0Components(m).count;
    const seen = m.p.rs === null ? true : RN.allTargetsObserved(m.inst.robots, m.inst.targets, m.p.rs);
    m.th4 = { connected: parts <= 1, parts, seen, ok: parts <= 1 && seen };
    return m.th4;
  }

  /**
   * What the relays of a group of rounds do at t (legs drawn on the canvas, i.e. of positive length): the first
   * departure, the next one after t (and whether it is a middle-row leg), and, while their centers wait for
   * t_sigma, whether every waiting center waits for a side's timeout and the earliest such t_sigma.
   */
  function relayActivity(rounds, t) {
    const eps = 1e-9;
    let first = Infinity, next = Infinity, nextFlat = false, out = false, returning = false, gathering = false;
    let vertical = false, vertDone = true, timeout = true, tWait = Infinity;
    for (const rr of rounds) {
      if (t < rr.tSigma) {
        gathering = true;
        tWait = Math.min(tWait, rr.tSigma);
        if (!rr.sigmaTimeout) timeout = false;
      }
      if (rr.vertEnd > -Infinity) vertical = true;
      if (rr.vertEnd > t + eps) vertDone = false;
      for (const l of rr.legs) {
        first = Math.min(first, l.t0);
        if (t >= l.t0 && t < l.t0 + l.len) out = true; // on an outbound leg
        if (t >= rr.tSigma && t >= l.t0 && t < l.back) returning = true; // away while sigma comes back
        if (l.t0 > t + eps && l.t0 < next) {
          next = l.t0;
          nextFlat = l.flat;
        }
      }
    }
    return { first, next, inPlace: vertical && vertDone && nextFlat, out, returning, gathering, timeout, tWait,
      tSigma: Math.max(...rounds.map((rr) => rr.tSigma)) };
  }

  function phaseText(m, t) {
    if (!m.plan) return '';
    const d = m.duration;
    if (t >= d) return 'All robots are at their targets.';
    const s = m.p.s;
    if (s === 1) {
      const th = theorem4(m);
      if (th.ok) return 'Every robot knows its target at t = 0 and drives straight to it.';
      return 'Reference plan: ' + (th.connected ? 'a target is unseen' : 'G(0) has ' + th.parts + ' parts') +
        ', so the robots cannot compute it.';
    }
    if (s === 2) return 'Every robot knows its target at t = 0 and drives straight to it.';
    if (m.sweep && t < m.tGo) {
      if (t < m.sweep.tSensed) return 'Sweep: robot ' + m.sweep.sweeper + ' comes within sensing range of every target.';
      if (t < m.sweep.tComm) return 'Sweep: robot ' + m.sweep.sweeper + ' retraces its path.';
      return 'Sweep: robot ' + m.sweep.sweeper + ' broadcasts the targets to every robot, then returns.';
    }
    const eps = 1e-9;
    const setOut = (a, where) => (a.first <= t + eps ? 'one robot per cell sets out for ' + where + '.'
      : 'one robot per cell will set out for ' + where + '; the first at t = ' + f2(a.first) + '.');
    if (s === 5 && t < m.t0Top) {
      const a = relayActivity(m.rounds.filter((rr) => !rr.top), t);
      if (a.gathering && a.first < Infinity && t < a.first + eps) return 'Round A: ' + setOut(a, 'its middle square’s center');
      if (a.out) return 'Round A: relays carry each middle square’s leftovers to its center.';
      if (a.returning) return 'Round A: the middle squares computed their σ; relays carry it back.';
      if (a.gathering) {
        if (a.next < Infinity) return 'Round A: ' + (a.inPlace ? 'vertical relays are in place; middle-row relays set out at t = '
          : 'no relay is moving; the next one sets out at t = ') + f2(a.next) + '.';
        return 'Round A: no relay is moving; ' + (a.timeout ? 'the centers wait for their timeouts, the first at t = '
          : 'the next middle square computes σ at t = ') + f2(a.tWait) + '.';
      }
      return 'Round A is over; round B starts at t = ' + f2(m.t0Top) + ', once no round A can be running.';
    }
    const a = relayActivity(m.rounds.filter((rr) => rr.top), t);
    const pre = s === 5 ? 'Round B: ' : '';
    const say = (x) => pre + (pre ? x : x[0].toUpperCase() + x.slice(1));
    const lead = m.leaders.length ? 'robot ' + m.leaders[m.leaders.length - 1].robot : 'center';
    if (a.gathering) {
      if (a.first < Infinity && t < a.first + eps) return say(setOut(a, 'the center'));
      if (a.out) return say('relays carry what their cells know toward the center.');
      // nobody moves: name what happens next (a departure, the center's timeout, or a carrier already in range)
      if (a.next < Infinity) return say((a.inPlace ? 'vertical relays are in place; the middle row sets out at t = '
        : 'no relay is moving; the next one sets out at t = ') + f2(a.next) + '.');
      return say('no relay is moving; the center ' + (a.timeout ? 'waits for its timeout at t = ' : 'computes σ at t = ') +
        f2(a.tSigma) + '.');
    }
    if (a.returning) return 'The leader (' + lead + ') computed σ at t = ' + f2(a.tSigma) + '; relays carry it back.';
    return 'Every robot knows its target; the last ones are driving.';
  }

  function captionText(m) {
    const p = m.p;
    const sweep = p.s >= 3 && m.sweep;
    let text = CAPTIONS[p.s](sweep ? 'Then' : 'At t = 0');
    if (sweep) {
      text = 'With r<sub>sense</sub> = ' + p.rs + ' the robots must first learn the targets: robot ' + m.sweep.sweeper +
        ' sweeps the square, retraces its path and broadcasts what it saw (Section VI-C). Everything else starts when it ' +
        'is back, at t = ' + f2(m.tGo) + (m.sweep.boost > 1 ? ' (playback runs the sweep ' + m.sweep.boost + '&times; faster)' : '') +
        '. ' + text;
    }
    if (p.s === 1 && m.plan && !theorem4(m).ok) text += ' They fail here, so the plan is shown for reference only.';
    return text;
  }

  function setTitle(m) {
    const p = m.p;
    $('stage-title').textContent = NAMES[p.s];
    const parts = ['n = ' + p.n];
    if (p.s !== 2 || p.lv === '2' || p.lv === '3') parts.push('r<sub>comm</sub> = ' + fmtR(p.r));
    if (p.s >= 3) parts.push(m.b + ' × ' + m.b + ' cells');
    if (p.s === 2 && m.levels) parts.push('levels ' + m.levels.join(', '));
    if (p.rs !== null && p.s !== 2) parts.push('r<sub>sense</sub> = ' + p.rs);
    parts.push('seed ' + p.seed);
    $('stage-sub').innerHTML = parts.join(' · '); // numbers and fixed text only
  }

  function row(label, value, cls, note) {
    return '<div class="kv-row"><dt>' + label + (note ? '<small>' + note + '</small>' : '') + '</dt><dd' +
      (cls ? ' class="' + cls + '"' : '') + '>' + value + '</dd></div>';
  }
  const yesNo = (ok, yes, no) => '<span class="' + (ok ? 'yes' : 'no') + '">' + (ok ? (yes || 'yes') : (no || 'no')) + '</span>';
  const holds = (x, bound) => f2(x) + ' &le; ' + f2(bound) + ' ' + yesNo(x <= bound + 1e-9, '✓', '✗');
  /** Relay distance (2 x legs) bound, for every instance: 2L(g - 1/g) per round on g x g cells of side L/g. */
  function relayBound(m) {
    const b = m.b;
    return m.p.s === 5 ? 4 * b - 2 - 2 / b : 2 * b - 2 / b; // Strategy 5: k^2 rounds A (2b - 2 in all) and round B
  }

  const NOTES = 'https://github.com/ru-arcl/robotic-networks/blob/main/docs/notes/01-rendezvous-protocol.md';
  /** A link to item k of our notes on the relay protocol (fixed text). */
  const noteLink = (k, slug) => '<a href="' + NOTES + '#' + k + '-' + slug + '">our notes, item ' + k + '</a>';

  function renderMetrics(m) {
    const p = m.p;
    const out = [];
    const bnd = [];
    let note = '';
    if (!m.plan) {
      $('metrics').innerHTML = row('Plan', 'none', '', 'see the message on the canvas');
      $('bounds').innerHTML = '';
      $('bound-note').textContent = '';
      $('bound-title').hidden = true;
      $('result').hidden = true;
      return;
    }
    $('bound-title').hidden = false;
    const plan = m.plan;
    const Dstar = m.opt.cost;
    const reference = p.s === 1 && !theorem4(m).ok; // Strategy 1 without Theorem 4: the optimum, not reachable
    out.push(row('Total distance D<sub>n</sub>', f2(plan.D)));
    out.push(row('Optimal D*<sub>n</sub>', f2(Dstar)));
    out.push(row('Ratio D<sub>n</sub> / D*<sub>n</sub>', f3(plan.D / Dstar), '', reference ? 'reference plan, not reachable' : ''));
    if (p.s >= 3) {
      out.push(row('Relay distance', f2(m.relay), '', m.sweep ? '2 &times; legs + sweep' : '2 &times; legs'));
    }
    out.push(row('Completion time T<sub>n</sub>', f2(plan.T), '', 'sum of arrival times'));
    out.push(row('Duration', f2(m.duration), '', 'last arrival'));
    if (p.s >= 3) out.push(row('Cells', m.b + ' &times; ' + m.b, '', 'b = &lceil;&radic;2 / r<sub>comm</sub>&rceil;'));
    if (p.s === 5) {
      out.push(row('Middle squares', m.k + ' &times; ' + m.k, '', 'of ' + m.k + ' &times; ' + m.k + ' cells; our paper’s k = &radic;m = ' + m.b));
    }
    if (p.s === 2) {
      out.push(row('Squares per side', m.levels.join(', ')));
      out.push(row('Matched per level', plan.meta.matchedByLevel.join(' / '), '', 'all of Q first, finest last'));
    }
    if (p.s >= 4) {
      out.push(row('Left for the relays', (p.n - m.local) + ' <small>of ' + p.n + '</small>', '', 'not matched in their cell'));
      out.push(row('Largest assignment', m.largest + ' <small>robots</small>', '', 'Strategy 3: all ' + p.n));
    }
    if (p.s >= 3 && m.leaders.length) {
      const L = m.leaders[m.leaders.length - 1];
      out.push(row('Leader', 'robot ' + L.robot, '', '&sigma; at t = ' + f2(m.tSigma)));
    }

    if (p.s === 1) {
      const { connected, parts, seen, ok } = theorem4(m);
      out.push(row('G(0) connected', yesNo(connected, 'yes', 'no, ' + parts + ' parts'), '', 'r<sub>comm</sub> = ' + fmtR(p.r)));
      out.push(row('Every target seen', yesNo(seen), '', p.rs === null ? 'global sensing' : 'r<sub>sense</sub> = ' + p.rs));
      out.push(row('Theorem 4 holds', yesNo(ok), '', 'D*<sub>n</sub> achievable'));
      const b5 = Math.ceil(Math.sqrt(5) / p.r);
      bnd.push(row('Lemma 5, &epsilon; = 0.01', 'n &ge; ' + big(RN.bounds.lemma5N(p.r, 0.01)), '', 'connected G(0) w.p. &ge; 0.99'));
      if (p.rs !== null) bnd.push(row('Lemma 11, &epsilon; = 0.01', 'n &ge; ' + big(RN.bounds.lemma11N(p.rs, 0.01)), '', 'every target seen w.p. &ge; 0.99'));
      bnd.push(row('D<sub>n</sub> &minus; D*<sub>n</sub>', f3(plan.D - Dstar)));
      note = 'Lemma 5 cuts the square into ' + b5 + ' &times; ' + b5 + ' cells of side at most r<sub>comm</sub>/&radic;5 (shaded when occupied). ' +
        'If every cell holds a robot, G(0) is connected. ' + (ok ? '' : 'The plan shown is the optimum anyway; without both conditions the robots could not compute it at t = 0.');
    } else {
      const lv = plan.meta.levels || m.levels || [1];
      let above = 0; // cost of the matches made above the finest level
      if (plan.meta.level) plan.meta.level.forEach((l, i) => { if (l < lv.length) above += plan.leg[i]; });
      if (p.s === 2) {
        const sum = RN.bounds.hierarchyOverhead(p.n, lv);
        bnd.push(row('Matches above the finest level', f2(above)));
        bnd.push(row('Eq. (17) term', f2(sum), '', '&Sigma; &radic;(n m<sub>i+1</sub> / m<sub>i</sub>)'));
        note = 'Theorem 16: E[D<sub>n</sub>] &le; C&radic;(n log n) + &Sigma; &radic;(n m<sub>i+1</sub>/m<sub>i</sub>). ' +
          'The sum bounds the mean cost of the matches made above the finest level.';
      } else if (p.s === 3) {
        bnd.push(row('Relay, 2 &times; legs', holds(m.relayLegs, relayBound(m)), '', '2b &minus; 2/b, always'));
        note = 'D<sub>n</sub> = D*<sub>n</sub> + relay distance. The relay bound holds for every instance: one column’s legs ' +
          'fit inside the column, and the retrace doubles them. Our paper prints the rounder 2b + 2.';
      } else if (p.s === 4) {
        const mm = m.b * m.b;
        bnd.push(row('Top-level matches', f2(above) + ' <small>vs</small> ' + f2(Math.sqrt(mm * p.n)), '', '&radic;(mn), m = b&sup2;'));
        bnd.push(row('Relay, 2 &times; legs', holds(m.relayLegs, relayBound(m)), '', '2&radic;m &minus; 2/&radic;m, always'));
        bnd.push(row('Both', f2(above + m.relayLegs) + ' <small>vs</small> ' + f2(RN.bounds.corollary18Extra(p.n, mm)), '', 'eq. (20) without C&radic;(n log n)'));
        note = 'Corollary 18: E[D<sub>n</sub>] &le; C&radic;(n log n) + &radic;(mn) + 2&radic;m + 2. The &radic;(mn) term bounds ' +
          'the mean cost of the matches made at the top; the relay bound holds for every instance. What Strategy 4 buys: ' +
          'the center assigns ' + m.leftovers + ' robots instead of ' + p.n + '. ' + (m.sweep
          ? 'With finite r<sub>sense</sub>, though, every robot first waits for the sweep, until t = ' + f2(m.tGo) +
            ', so T<sub>n</sub> &ge; ' + p.n + ' &times; ' + f2(m.tGo) + ' grows like n and does not stay within a constant ' +
            'factor of its optimum; that needs r<sub>sense</sub> &ge; &radic;2 (' +
            noteLink(7, 'the-sweep-for-a-small-sensing-radius') + ').'
          : 'Robots matched in their own cell leave at once, except one in each cell with no leftover robot, kept back ' +
            'to report the cell’s open targets (here ' + m.localNow + ' of ' + m.local + ' leave at t = 0). Only the ' +
            'leftovers and at most one robot per cell wait, so T<sub>n</sub> stays within a constant factor of its ' +
            'optimum as n grows (in Strategy 3 everyone waits for &sigma;).');
      } else {
        const mm = m.b * m.b;
        const hier = RN.bounds.hierarchyOverhead(p.n, lv);
        bnd.push(row('Matches above the cells', f2(above) + ' <small>vs</small> ' + f2(hier), '', '2&radic;(n&radic;m)'));
        bnd.push(row('Relay, 2 &times; legs', holds(m.relayLegs, relayBound(m)), '', '4&radic;m &minus; 2 &minus; 2/&radic;m, always'));
        note = 'Our Corollary 19 states 4&radic;m + 2 for the relay part (m = ' + mm + '). Counting (2g + 2)L per round ' +
          'of side L on a g &times; g grid, as our paper counts Strategy 3, gives more, 4&radic;m + 2m<sup>1/4</sup> + 2; ' +
          'the sharp count, 2L(g &minus; 1/g), gives the bound above, so (22) holds (' +
          noteLink(6, 'corollary-19-the-overhead-term-is-not-derived') + '). The 2&radic;(n&radic;m) term bounds the mean ' +
          'cost of the matches made above the cells.';
      }
      if (m.sweep && p.s >= 3) {
        bnd.push(row('Sweep', f2(m.sweep.length) + ' <small>vs &asymp; ' + RN.bounds.sweepOverhead(p.rs, p.r) + '</small>', '',
          'Sec. VI-C estimate 2&lceil;1/2r<sub>s</sub>&rceil; + &lceil;1/2r<sub>c</sub>&rceil;'));
        note += ' Our sweep also counts the turns and the trips to and from the path.';
      }
      // the relay part (and the sweep) does not grow with n; D*_n does
      if (p.s >= 3) {
        const tryN = p.n < 1000 ? ' (<button type="button" class="linkish" data-n="1000">try n = 1000</button>)' : '';
        const fixed = m.sweep ? ' Neither the relay part nor the sweep grows with n' : ' The relay part stays below its bound whatever n is';
        if (p.s === 3) {
          note += fixed + ', while D*<sub>n</sub> grows like &radic;(n log n), so the ratio D<sub>n</sub> / D*<sub>n</sub> ' +
            'falls as n grows' + tryN + '.';
        } else {
          note += fixed + ', so ' + (m.sweep ? 'their' : 'its') + ' share of D<sub>n</sub> fades as n grows' + tryN + '. The ratio D<sub>n</sub> / D*<sub>n</sub> ' +
            'does not go to 1, though: matches made inside a ' + (p.s === 5 ? 'cell or middle square' : 'cell') + ' are not ' +
            'globally optimal, so the ratio approaches that of Strategy 2 with the same levels, which Corollary 17 keeps bounded.';
        }
      }
    }
    $('metrics').innerHTML = out.join('');
    $('bounds').innerHTML = bnd.join('');
    $('bound-note').innerHTML = note; // fixed text, numbers and fixed links only
    const res = $('result');
    res.innerHTML = 'D<sub>n</sub> / D*<sub>n</sub> = ' + f2(plan.D) + ' / ' + f2(Dstar) + ' = <b>' + f3(plan.D / Dstar) + '</b>' +
      (reference ? ' (reference plan)' : '');
    res.hidden = false;
  }

  function renderNotice(m) {
    const el = $('notice');
    if (!m.error) {
      el.hidden = true;
      el.innerHTML = '';
      return;
    }
    const chips = PRESETS.map((r) => '<button type="button" class="chip" data-r="' + r + '">' + r +
      '<small>b = ' + RN.cellsPerSideComm(r) + '</small></button>').join('');
    const what = m.error === 's5' ? 'Strategy 5 needs' : 'Three levels need';
    el.innerHTML = '<p><b>' + what + ' b to be a perfect square.</b></p><p>b = &lceil;&radic;2 / r<sub>comm</sub>&rceil;; r<sub>comm</sub> = ' +
      fmtR(m.p.r) + ' gives b = ' + m.b + '. Our paper picks r<sub>comm</sub> so that b = 9, 16, 25 or 36:</p><div class="presets">' + chips + '</div>';
    el.hidden = false;
  }

  function updateLegend(m) {
    const s = m.p.s;
    const show = (id, on) => { $(id).hidden = !on; };
    const relayStrat = s >= 3;
    const planned = !!m.plan;
    document.querySelectorAll('.lg-state').forEach((li, k) => { li.hidden = planned ? !relayStrat && (k === WAIT || k === RELAY) : k !== WAIT; });
    show('lg-leader', planned && s !== 2);
    show('lg-legs', planned && relayStrat && state.ov.legs);
    show('lg-sweep', planned && relayStrat && !!m.sweep && state.ov.legs);
    show('lg-assign', planned && s !== 2 && state.ov.assign);
    show('lg-levels', planned && s === 2 && state.ov.assign);
    show('lg-mid', relayStrat && state.ov.grid);
    show('lg-occ', s === 1 && state.ov.grid);
    show('lg-g0', state.ov.g0);
    show('lg-disc', state.ov.disc);
    $('lg-disc-extra').textContent = relayStrat && planned ? '; orange: relays' : '';
    $('lg-mid-text').textContent = s === 5 ? 'middle row and center (round B); centers of round A' : 'middle row, center cell';
    $('lg-levels-text').textContent = 'matched in all of Q → in a finest square';
    // Strategy 1 without Theorem 4: the robots cannot compute the plan, so the drive is the reference optimum
    const reference = s === 1 && planned && !theorem4(m).ok;
    $('lg-drive-text').textContent = reference ? 'driving the reference plan' : 'knows its target, driving';
    $('lg-leader-text').textContent = s === 1 ? (theorem4(m).ok ? 'highest label: computes σ' : 'highest label: would compute σ')
      : (s === 5 ? 'leader: computes σ (grey: round A)' : 'leader: computes σ');
    $('lg-g0-extra').textContent = state.ov.g0 && g0Components(m).count > 1 ? '; red: outside the largest part' : '';
  }

  // ---------------------------------------------------------------- controls

  const ui = {
    strategy: document.querySelectorAll('input[name="strategy"]'),
    nRange: $('n-range'), nNum: $('n-num'), rRange: $('r-range'), rOut: $('r-out'), rHint: $('r-hint'),
    seed: $('seed'), pick: document.querySelectorAll('input[name="pick"]'), levels: $('levels'),
    sense: document.querySelectorAll('input[name="sense"]'), rsRange: $('rs-range'), rsOut: $('rs-out'),
    play: $('play'), restart: $('restart'), scrub: $('scrub'), time: $('time'), speed: $('speed'),
  };

  function syncControls() {
    ui.strategy.forEach((el) => { el.checked = Number(el.value) === state.s; });
    ui.nRange.value = String(state.n);
    ui.nNum.value = String(state.n);
    ui.rRange.value = String(state.r);
    ui.rOut.textContent = state.r.toFixed(3);
    const b = RN.cellsPerSideComm(state.r);
    const k = isqrt(b);
    document.querySelectorAll('.controls .chip').forEach((ch) => ch.setAttribute('aria-pressed', String(Math.abs(Number(ch.dataset.r) - state.r) < 1e-9)));
    const use = state.s === 1 ? '; Strategy 1 uses r<sub>comm</sub> only to check G(0)'
      : state.s === 2 && state.lv[0] === 'q' ? '; the quad-tree does not use r<sub>comm</sub>' : '';
    ui.rHint.innerHTML = 'b = ' + b + ' cells per side' + (k * k === b ? ' (b = ' + k + '²)' : '') + use;
    const s5 = $('s5-note');
    if (k * k === b) {
      s5.textContent = 'match in cells, then in middle squares, then at the center';
      s5.classList.remove('warn');
    } else {
      s5.textContent = 'needs b to be a perfect square (now b = ' + b + ')';
      s5.classList.add('warn');
    }
    ui.seed.value = String(state.seed);
    ui.pick.forEach((el) => { el.checked = el.value === state.pick; el.disabled = !(state.s === 2 || state.s >= 4); });
    $('pick-field').classList.toggle('is-off', !(state.s === 2 || state.s >= 4));
    ui.levels.value = state.lv;
    ui.levels.disabled = state.s !== 2;
    $('levels-field').classList.toggle('is-off', state.s !== 2);
    ui.levels.querySelector('option[value="3"]').disabled = !(k * k === b && k > 1);
    ui.levels.querySelector('option[value="2"]').textContent = 'Two levels: 1, ' + b + ' × ' + b;
    ui.levels.querySelector('option[value="3"]').textContent = k * k === b && k > 1
      ? 'Three levels: 1, ' + k + ' × ' + k + ', ' + b + ' × ' + b
      : 'Three levels (needs b to be a square)';
    const senseOn = state.s !== 2;
    ui.sense.forEach((el) => { el.checked = (el.value === 'global') === (state.rs === null); el.disabled = !senseOn; });
    ui.rsRange.disabled = !senseOn || state.rs === null;
    if (state.rs !== null) ui.rsRange.value = String(state.rs);
    ui.rsOut.textContent = state.rs === null ? '≥ √2' : Number(ui.rsRange.value).toFixed(2);
    $('sense-field').classList.toggle('is-off', !senseOn);
    OVERLAYS.forEach((k2) => { $('ov-' + k2).checked = state.ov[k2]; });
    $('ov-legs').disabled = state.s < 3; // Strategies 1-2 have no relays
    ui.speed.value = String(state.speed);
  }

  function updatePlayButton() {
    const playing = state.playing;
    ui.play.setAttribute('aria-label', playing ? 'Pause' : 'Play');
    ui.play.querySelector('use').setAttribute('href', playing ? '#i-pause' : '#i-play');
    ui.play.querySelector('.btn-text').textContent = playing ? 'Pause' : 'Play';
    ui.play.disabled = !(model && model.plan);
    ui.restart.disabled = ui.play.disabled;
  }

  // The timeline's spoken value: while playing, at most once a second, so a focused timeline does not chatter
  let valueText = '';
  let valueTextAt = -Infinity;
  function setValueText(text) {
    if (text === undefined) text = valueText; // flush the latest text (on pause and at the end)
    const now = performance.now();
    if (state.playing && now - valueTextAt < 1000) {
      valueText = text;
      return;
    }
    valueText = text;
    valueTextAt = state.playing ? now : -Infinity;
    if (ui.scrub.getAttribute('aria-valuetext') !== text) ui.scrub.setAttribute('aria-valuetext', text);
  }

  function updateTimeUI() {
    const m = model;
    const d = m && m.duration ? m.duration : 0;
    const t = Math.min(state.time, d);
    ui.scrub.value = String(d ? Math.round(t / d * 1000) : 0);
    ui.scrub.disabled = !d;
    const fast = m && m.sweep && m.sweep.boost > 1 && t < m.tGo;
    setValueText('t = ' + f2(t) + ' of ' + f2(d) + (fast ? ', sweep' : ''));
    ui.time.textContent = 't = ' + f2(t) + ' / ' + f2(d) + (fast ? ' · sweep at ' + m.sweep.boost + '× speed' : '');
    const ph = m && m.plan ? phaseText(m, t) : '';
    $('phase').textContent = STAGE && m && m.plan ? 't = ' + f2(t) + ' · ' + ph : ph || ' ';
  }

  function placeSigmaTick(m) {
    const tick = $('sigma-tick');
    const ok = !!m.plan && m.p.s >= 3 && m.duration > 0 && Number.isFinite(m.tSigma);
    tick.hidden = !ok;
    if (ok) {
      const f = m.tSigma / m.duration;
      tick.style.left = 'calc(' + (f * 100).toFixed(3) + '% + ' + ((0.5 - f) * 16).toFixed(2) + 'px)';
      tick.title = 'σ computed at t = ' + f2(m.tSigma);
    }
    // the sweep's share of the timeline (it plays faster)
    const band = $('sweep-band');
    const sw = !!m.plan && !!m.sweep && m.duration > 0;
    band.hidden = !sw;
    if (sw) band.style.width = 'calc(' + (m.tGo / m.duration).toFixed(4) + ' * (100% - 16px))';
  }

  function updateAria() {
    const m = model;
    if (!m) return;
    const c = lastCounts;
    canvas.setAttribute('aria-label', NAMES[m.p.s] + ', ' + m.p.n + ' robots' + (m.plan
      ? ', t = ' + f2(state.time) + ': ' + c[WAIT] + ' waiting, ' + c[RELAY] + ' relaying, ' + c[DRIVE] + ' driving, ' + c[ARRIVE] + ' arrived.'
      : ': no plan for these settings.'));
  }

  // ------------------------------------------------------------------ flow

  function setReady(v) {
    ready = v;
    if (v) {
      const w = readyWaiters;
      readyWaiters = [];
      w.forEach((f) => f());
    }
  }

  function requestCompute(delay, then) {
    setReady(false);
    clearTimeout(computeTimer);
    if (!STAGE) $('phase').textContent = 'Computing…';
    computeTimer = setTimeout(() => requestAnimationFrame(() => setTimeout(() => runCompute(then), 0)), delay || 0);
  }

  function runCompute(then) {
    computeTimer = 0;
    const wasPlaying = state.playing;
    try {
      model = buildModel(state);
    } catch (err) {
      model = { p: Object.assign({}, state), inst: RN.randomInstance(state.n, state.seed), b: RN.cellsPerSideComm(state.r), plan: null, error: null, duration: 0 };
      console.error(err);
    }
    state.time = 0;
    staticDirty = true;
    valueTextAt = -Infinity; // a new plan: say its timeline at once
    setTitle(model);
    renderNotice(model);
    renderMetrics(model);
    updateLegend(model);
    $('caption').innerHTML = captionText(model); // fixed text and numbers only
    placeSigmaTick(model);
    syncControls();
    if (then) then();
    else state.playing = wasPlaying;
    if (!model.plan) state.playing = false;
    updatePlayButton();
    drawFrame();
    updateTimeUI();
    updateAria();
    writeUrlSoon();
    if (state.playing) startLoop();
    setReady(true);
  }

  let raf = 0;
  let lastTick = 0;
  function startLoop() {
    if (raf) return;
    lastTick = performance.now();
    raf = requestAnimationFrame(tick);
  }
  function tick(now) {
    raf = 0;
    if (!state.playing || !model || !model.plan) return;
    const dt = Math.min(0.1, Math.max(0, (now - lastTick) / 1000));
    lastTick = now;
    const step = dt * RATE * state.speed;
    const m = model;
    // the sweep runs boost times faster; the frame that ends it stops at t_go
    if (m.sweep && state.time < m.tGo) state.time = Math.min(m.tGo, state.time + step * m.sweep.boost);
    else state.time = Math.min(m.duration, state.time + step);
    if (state.time >= model.duration) {
      state.playing = false;
      updatePlayButton();
      writeUrlSoon();
    }
    drawFrame();
    updateTimeUI();
    if (state.playing) raf = requestAnimationFrame(tick);
    else updateAria();
  }

  function play() {
    if (!model || !model.plan) return;
    if (state.time >= model.duration) state.time = 0;
    state.playing = true;
    updatePlayButton();
    writeUrl();
    startLoop();
  }
  function pause() {
    state.playing = false;
    setValueText();
    updatePlayButton();
    updateAria();
    writeUrlSoon();
  }
  function setTime(t) {
    state.time = Math.max(0, Math.min(model && model.duration ? model.duration : 0, t));
    drawFrame();
    updateTimeUI();
  }

  /** A change made with the controls: recompute, then play the new plan from the start. */
  function change(p, delay) {
    applyParams(p);
    syncControls();
    requestCompute(delay, () => { state.playing = !REDUCE; });
  }

  ui.strategy.forEach((el) => el.addEventListener('change', () => change({ s: el.value })));
  ui.nRange.addEventListener('input', () => { ui.nNum.value = ui.nRange.value; change({ n: ui.nRange.value }, 180); });
  ui.nNum.addEventListener('change', () => change({ n: ui.nNum.value }));
  ui.rRange.addEventListener('input', () => {
    ui.rOut.textContent = Number(ui.rRange.value).toFixed(3);
    change({ r: ui.rRange.value }, 150);
  });
  document.addEventListener('click', (e) => {
    const chip = e.target.closest && e.target.closest('.chip[data-r]');
    if (chip) {
      // a chip in the canvas notice disappears with the notice: keep focus on the same radius in the controls
      const twin = chip.closest('#notice') && document.querySelector('.controls .chip[data-r="' + chip.dataset.r + '"]');
      if (twin) twin.focus({ preventScroll: true });
      change({ r: chip.dataset.r });
    }
    const more = e.target.closest && e.target.closest('button[data-n]');
    if (more) {
      ui.nRange.focus({ preventScroll: true }); // the note is redrawn without this button
      change({ n: more.dataset.n });
    }
  });
  ui.seed.addEventListener('change', () => change({ seed: ui.seed.value }));
  $('new-instance').addEventListener('click', () => {
    let s = state.seed;
    while (s === state.seed) s = 1 + Math.floor(Math.random() * 99999);
    change({ seed: s });
  });
  ui.pick.forEach((el) => el.addEventListener('change', () => change({ pick: el.value })));
  ui.levels.addEventListener('change', () => change({ lv: ui.levels.value }));
  ui.sense.forEach((el) => el.addEventListener('change', () => change({ rs: el.value === 'global' ? null : ui.rsRange.value })));
  ui.rsRange.addEventListener('input', () => {
    ui.rsOut.textContent = Number(ui.rsRange.value).toFixed(2);
    change({ rs: ui.rsRange.value }, 150);
  });
  OVERLAYS.forEach((k) => $('ov-' + k).addEventListener('change', (e) => {
    state.ov[k] = e.target.checked;
    staticDirty = true;
    if (model) updateLegend(model);
    drawFrame();
    writeUrlSoon();
  }));
  ui.play.addEventListener('click', () => (state.playing ? pause() : play()));
  ui.restart.addEventListener('click', () => { setTime(0); play(); });
  ui.scrub.addEventListener('input', () => {
    if (state.playing) pause();
    setTime(Number(ui.scrub.value) / 1000 * (model ? model.duration : 0));
  });
  ui.scrub.addEventListener('change', () => { updateAria(); writeUrlSoon(); });
  // arrow keys step 1% of the plan (Shift: 0.1%); the range's own step is 0.1%
  ui.scrub.addEventListener('keydown', (e) => {
    const dir = { ArrowRight: 1, ArrowUp: 1, ArrowLeft: -1, ArrowDown: -1 }[e.key];
    if (!dir || e.altKey || e.ctrlKey || e.metaKey || !model || !model.duration) return;
    e.preventDefault();
    if (state.playing) pause();
    const at = Math.round(state.time / model.duration * 1000);
    setTime(Math.max(0, Math.min(1000, at + dir * (e.shiftKey ? 1 : 10))) / 1000 * model.duration);
    updateAria();
    writeUrlSoon();
  });
  ui.speed.addEventListener('change', () => { applyParams({ speed: ui.speed.value }); writeUrlSoon(); });

  document.addEventListener('keydown', (e) => {
    if (e.altKey || e.ctrlKey || e.metaKey) return;
    const tag = e.target && e.target.tagName;
    const typing = tag === 'SELECT' || tag === 'TEXTAREA' || (tag === 'INPUT' && !['range', 'checkbox', 'radio'].includes(e.target.type));
    if (typing) return;
    const timeline = e.target === ui.scrub; // Space and R also work while the timeline has focus
    if (e.key === ' ' && tag !== 'BUTTON' && (tag !== 'INPUT' || timeline)) {
      e.preventDefault();
      if (state.playing) pause(); else play();
    } else if ((e.key === 'r' || e.key === 'R') && (tag !== 'INPUT' || timeline)) {
      setTime(0);
      play();
    }
  });

  // theme: auto (system), light, dark
  const themeBtn = $('theme');
  function applyTheme() {
    if (themeMode === 'auto') document.documentElement.removeAttribute('data-theme');
    else document.documentElement.setAttribute('data-theme', themeMode);
    const label = 'Theme: ' + themeMode;
    themeBtn.setAttribute('aria-label', label);
    themeBtn.title = label;
    themeBtn.querySelector('use').setAttribute('href', themeMode === 'auto' ? '#i-auto' : themeMode === 'light' ? '#i-sun' : '#i-moon');
    readColors();
    drawFrame();
  }
  themeBtn.addEventListener('click', () => {
    themeMode = themeMode === 'auto' ? 'light' : themeMode === 'light' ? 'dark' : 'auto';
    applyTheme();
    writeUrl();
  });
  if (window.matchMedia) {
    const mq = window.matchMedia('(prefers-color-scheme: dark)');
    const onScheme = () => { readColors(); drawFrame(); };
    if (mq.addEventListener) mq.addEventListener('change', onScheme); else if (mq.addListener) mq.addListener(onScheme);
  }

  const onResize = () => {
    const before = geo.css;
    resize();
    if (geo.css !== before || staticDirty) drawFrame();
  };
  if (window.ResizeObserver) new ResizeObserver(onResize).observe($('canvas-wrap'));
  window.addEventListener('resize', onResize);

  // ---------------------------------------------------------------- testing

  window.RoboticNetworksDemo = {
    get state() { return JSON.parse(JSON.stringify(state)); },
    get plan() { return model && model.plan; },
    get model() { return model; },
    get ready() { return ready; },
    whenReady() { return ready ? Promise.resolve() : new Promise((r) => readyWaiters.push(r)); },
    /** Change parameters (URL names: s, n, r, seed, pick, lv, rs, ov, speed; t = fraction). Resolves when drawn. */
    setParams(obj) {
      const o = Object.assign({}, obj);
      const t = 't' in o ? clamp(o.t, 0, 1, 0) : null;
      delete o.t;
      const playing = !!o.playing;
      delete o.playing;
      applyParams(o);
      syncControls();
      requestCompute(0, () => {
        state.playing = t === null && playing;
        if (t !== null) state.time = t * model.duration;
      });
      return this.whenReady();
    },
    /** Pause and show the moment at this fraction of the plan's duration. */
    setTime(fraction) {
      if (state.playing) pause();
      setTime(clamp(fraction, 0, 1, 0) * (model ? model.duration : 0));
      updateAria();
      writeUrlSoon();
      return lastCounts.slice();
    },
    play,
    pause,
    /** Robots by state at the current time: [waiting, relaying, driving, arrived]. */
    counts() { return lastCounts.slice(); },
    /** The numbers of the metrics panel. */
    metrics() {
      const m = model;
      if (!m || !m.plan) return null;
      return { D: m.plan.D, Dstar: m.opt.cost, ratio: m.plan.D / m.opt.cost, relay: m.relay, relayLegs: m.relayLegs,
        T: m.plan.T, duration: m.duration, b: m.b, k: m.k, sweep: m.sweep ? m.sweep.length : 0,
        assignment: m.plan.assignmentCost, tSigma: m.tSigma, tKnown: m.tKnown,
        leader: m.leaders.length ? m.leaders[m.leaders.length - 1].robot : -1 };
    },
  };

  // ------------------------------------------------------------------- boot

  const init = readUrl();
  applyParams(init.p);
  applyTheme();
  resize();
  syncControls();
  // synchronous, so that a screenshot taken at the load event already shows the plan
  runCompute(() => {
    if (init.t !== null) {
      state.time = init.t * model.duration;
      state.playing = false;
    } else {
      state.playing = !STAGE && !REDUCE;
    }
  });
})();
