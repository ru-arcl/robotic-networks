/*
 * Target assignment in robotic networks: the browser engine.
 *
 * A port of the Python package (src/robotic_networks/), module by module, with
 * the same semantics (docs/DESIGN.md). tests/js/parity.test.js reruns every case
 * of tests/fixtures/parity.json and requires the same permutations, anchors,
 * relay legs and leaders, and times and positions equal to 1e-9.
 *
 * Classic script, no dependencies, no build step. It defines the global
 * RoboticNetworks (and module.exports under Node).
 *
 * Conventions: points are [x, y] with y up. Cells are (row, col), row 0 at the
 * top; maps keyed by a cell use the string cellKey(row, col) = "row,col". The
 * cells of a relay round are local to its region (round.origin is the global
 * cell of the region's top-left corner). Distances are sqrt(dx*dx + dy*dy),
 * which can differ from NumPy's hypot in the last bit.
 */
var RoboticNetworks = (function () {
  'use strict';

  const SQRT2 = Math.SQRT2;
  const SQRT5 = Math.sqrt(5);
  const SQRT10 = Math.sqrt(10);

  function hypot(dx, dy) {
    return Math.sqrt(dx * dx + dy * dy);
  }

  function cellKey(row, col) {
    return row + ',' + col;
  }

  function maxOf(arr) {
    let m = -Infinity;
    for (const v of arr) if (v > m) m = v;
    return m;
  }

  // ---------------------------------------------------------------- rng.py

  /** mulberry32 by Tommy Ettinger, bit-identical to rng.Mulberry32. */
  class Mulberry32 {
    constructor(seed) {
      if (!Number.isFinite(Number(seed))) throw new Error('seed must be a finite number');
      this.state = Number(seed) >>> 0;
    }

    nextU32() {
      this.state = (this.state + 0x6D2B79F5) >>> 0;
      let t = this.state;
      t = Math.imul(t ^ (t >>> 15), t | 1);
      t = (t + Math.imul(t ^ (t >>> 7), t | 61)) ^ t;
      return (t ^ (t >>> 14)) >>> 0;
    }

    /** A float in [0, 1). */
    random() {
      return this.nextU32() / 4294967296;
    }
  }

  // ----------------------------------------------------------- instance.py

  function toPoints(pts, what) {
    if (!pts || typeof pts.length !== 'number') throw new Error(what + ' must be an array of [x, y] points');
    const out = new Array(pts.length);
    for (let i = 0; i < pts.length; i++) {
      const p = pts[i];
      if (!p || p.length !== 2) throw new Error(what + ' must be an array of [x, y] points');
      out[i] = Object.freeze([Number(p[0]), Number(p[1])]);
    }
    return Object.freeze(out);
  }

  /** Initial robot locations X^0 and target locations Y^0. Robot i starts at robots[i]. */
  class Instance {
    constructor(robots, targets) {
      const r = toPoints(robots, 'robots');
      const t = toPoints(targets, 'targets');
      if (r.length !== t.length) {
        throw new Error('need as many targets as robots, got ' + r.length + ' and ' + t.length);
      }
      for (const p of r.concat(t)) {
        if (!(p[0] >= 0 && p[0] <= 1 && p[1] >= 0 && p[1] <= 1)) {
          throw new Error('all points must lie in the unit square [0, 1]^2');
        }
      }
      this.robots = r;
      this.targets = t;
      Object.freeze(this);
    }

    get n() {
      return this.robots.length;
    }
  }

  /** n robots and n targets from mulberry32(seed): x0, y0, x1, y1, ... for the robots, then the targets. */
  function randomInstance(n, seed) {
    n = Math.trunc(Number(n));
    if (!(n >= 0)) throw new Error('n must be non-negative');
    const g = new Mulberry32(seed === undefined ? 0 : seed);
    const v = new Array(4 * n);
    for (let i = 0; i < 4 * n; i++) v[i] = g.random();
    const robots = new Array(n);
    const targets = new Array(n);
    for (let i = 0; i < n; i++) {
      robots[i] = [v[2 * i], v[2 * i + 1]];
      targets[i] = [v[2 * n + 2 * i], v[2 * n + 2 * i + 1]];
    }
    return new Instance(robots, targets);
  }

  // --------------------------------------------------------------- grid.py

  /** b = ceil(sqrt(2) / r_comm): every cell then has diagonal <= r_comm. */
  function cellsPerSideComm(rComm) {
    if (!(rComm > 0)) throw new Error('r_comm must be positive');
    return Math.max(1, Math.ceil(SQRT2 / rComm));
  }

  /** Row (from the top) and column of each point in the b x b partition. */
  function rowCol(points, b) {
    const n = points.length;
    const row = new Array(n);
    const col = new Array(n);
    for (let i = 0; i < n; i++) {
      const c = Math.min(Math.floor(points[i][0] * b), b - 1);
      const r = Math.min(Math.floor((1 - points[i][1]) * b), b - 1);
      row[i] = Math.max(r, 0);
      col[i] = Math.max(c, 0);
    }
    return { row, col };
  }

  /** Cells of a coarser partition that contain the given fine cells. */
  function coarsen(row, col, bFine, bCoarse) {
    if (![bFine, bCoarse].every((b) => Number.isInteger(b) && b > 0)) {
      throw new Error('cells per side must be positive integers, got ' + bFine + ' and ' + bCoarse);
    }
    if (bFine % bCoarse) throw new Error(bCoarse + ' does not divide ' + bFine);
    const k = bFine / bCoarse;
    return { row: row.map((r) => Math.floor(r / k)), col: col.map((c) => Math.floor(c / k)) };
  }

  /** [x_min, x_max, y_min, y_max] of cell (row, col). */
  function cellBounds(row, col, b) {
    const s = 1 / b;
    return [col * s, (col + 1) * s, 1 - (row + 1) * s, 1 - row * s];
  }

  const showList = (xs) => '[' + xs.map((x) => (typeof x === 'string' ? JSON.stringify(x) : String(x))).join(', ') + ']';

  /** levels as an array; each must be a positive integer number (9 or 9.0, not 4.5 or '4'), as grid.as_levels. */
  function asLevels(levels) {
    const out = Array.from(levels);
    if (!out.every((b) => typeof b === 'number' && Number.isInteger(b) && b > 0)) {
      throw new Error('levels must be positive integers, got ' + showList(out));
    }
    return out;
  }

  /** Levels are cells per side from coarse to fine; each must divide the next. Returns them. */
  function checkNested(levels) {
    levels = asLevels(levels);
    if (!levels.length) throw new Error('need at least one level');
    for (let i = 0; i + 1 < levels.length; i++) {
      if (levels[i + 1] % levels[i]) throw new Error('levels must be nested (each divides the next), got ' + showList(levels));
    }
    return levels;
  }

  // --------------------------------------------------------- assignment.py

  /** Row-major Float64Array of the distances between point sets a and b. */
  function distanceMatrix(a, b) {
    const na = a.length;
    const nb = b.length;
    const d = new Float64Array(na * nb);
    const bx = Float64Array.from(b, (p) => p[0]);
    const by = Float64Array.from(b, (p) => p[1]);
    for (let i = 0; i < na; i++) {
      const ax = a[i][0];
      const ay = a[i][1];
      for (let j = 0; j < nb; j++) d[i * nb + j] = hypot(ax - bx[j], ay - by[j]);
    }
    return d;
  }

  /**
   * Minimum-cost assignment for an nr x nc cost matrix (row-major array, or an
   * array of rows). Shortest augmenting paths with dual variables (Crouse 2016),
   * step for step as in SciPy's linear_sum_assignment, ties included. The smaller
   * side is matched completely. Returns {rows, cols}, sorted by row.
   */
  function linearSumAssignment(cost, nr, nc) {
    if (nr === undefined) {
      nr = cost.length;
      nc = nr ? cost[0].length : 0;
      const flat = new Float64Array(nr * nc);
      for (let i = 0; i < nr; i++) {
        if (cost[i].length !== nc) throw new Error('cost matrix rows differ in length');
        for (let j = 0; j < nc; j++) flat[i * nc + j] = cost[i][j];
      }
      cost = flat;
    }
    if (nr === 0 || nc === 0) return { rows: [], cols: [] };
    const transpose = nc < nr;
    let C = cost;
    if (transpose) {
      C = new Float64Array(nr * nc);
      for (let i = 0; i < nr; i++) for (let j = 0; j < nc; j++) C[j * nr + i] = cost[i * nc + j];
      const tmp = nr;
      nr = nc;
      nc = tmp;
    }
    for (let i = 0; i < nr * nc; i++) {
      if (C[i] !== C[i] || C[i] === -Infinity) throw new Error('cost matrix contains NaN or -inf');
    }
    const u = new Float64Array(nr);
    const v = new Float64Array(nc);
    const spc = new Float64Array(nc); // shortest path costs
    const path = new Int32Array(nc).fill(-1);
    const col4row = new Int32Array(nr).fill(-1);
    const row4col = new Int32Array(nc).fill(-1);
    const SR = new Uint8Array(nr);
    const SC = new Uint8Array(nc);
    const remaining = new Int32Array(nc);
    for (let curRow = 0; curRow < nr; curRow++) {
      let minVal = 0;
      let i = curRow;
      let numRemaining = nc;
      // filled in reverse so that a constant matrix gives the identity (SciPy #11602)
      for (let it = 0; it < nc; it++) remaining[it] = nc - it - 1;
      SR.fill(0);
      SC.fill(0);
      spc.fill(Infinity);
      let sink = -1;
      while (sink === -1) {
        let index = -1;
        let lowest = Infinity;
        SR[i] = 1;
        const base = i * nc;
        const ui = u[i];
        for (let it = 0; it < numRemaining; it++) {
          const j = remaining[it];
          const r = minVal + C[base + j] - ui - v[j];
          let sj = spc[j];
          if (r < sj) {
            path[j] = i;
            spc[j] = sj = r;
          }
          if (sj < lowest || (sj === lowest && row4col[j] === -1)) {
            lowest = sj;
            index = it;
          }
        }
        minVal = lowest;
        if (minVal === Infinity) throw new Error('cost matrix is infeasible');
        const j = remaining[index];
        if (row4col[j] === -1) sink = j;
        else i = row4col[j];
        SC[j] = 1;
        remaining[index] = remaining[--numRemaining];
      }
      u[curRow] += minVal;
      for (let r = 0; r < nr; r++) if (SR[r] && r !== curRow) u[r] += minVal - spc[col4row[r]];
      for (let j = 0; j < nc; j++) if (SC[j]) v[j] -= minVal - spc[j];
      let j = sink;
      for (;;) {
        const r = path[j];
        row4col[j] = r;
        const next = col4row[r];
        col4row[r] = j;
        j = next;
        if (r === curRow) break;
      }
    }
    if (transpose) {
      // rows of the transposed problem are the original columns
      const order = Array.from(col4row.keys()).sort((a, b) => col4row[a] - col4row[b]);
      return { rows: order.map((k) => col4row[k]), cols: order };
    }
    return { rows: Array.from(col4row.keys()), cols: Array.from(col4row) };
  }

  /**
   * Optimal matching between robots and targets: {perm, cost}. Robot i goes to
   * target perm[i]; with unequal counts the smaller side is matched completely
   * and unmatched robots get -1.
   */
  function optimalAssignment(robots, targets) {
    const na = robots.length;
    const ng = targets.length;
    const perm = new Array(na).fill(-1);
    if (na === 0 || ng === 0) return { perm, cost: 0 };
    const d = distanceMatrix(robots, targets);
    const { rows, cols } = linearSumAssignment(d, na, ng);
    let cost = 0;
    for (let k = 0; k < rows.length; k++) {
      perm[rows[k]] = cols[k];
      cost += d[rows[k] * ng + cols[k]];
    }
    return { perm, cost };
  }

  /** D*_n: the minimum total distance (eq. (6)). */
  function optimalCost(robots, targets) {
    return optimalAssignment(robots, targets).cost;
  }

  // ------------------------------------------------------- connectivity.py

  /** Uniform grid over the bounding box of pts, with cells no smaller than r. */
  function gridHash(pts, r) {
    let x0 = Infinity;
    let y0 = Infinity;
    let x1 = -Infinity;
    let y1 = -Infinity;
    for (const p of pts) {
      if (p[0] < x0) x0 = p[0];
      if (p[0] > x1) x1 = p[0];
      if (p[1] < y0) y0 = p[1];
      if (p[1] > y1) y1 = p[1];
    }
    const ext = Math.max(x1 - x0, y1 - y0);
    let h = Math.max(r, ext / 1e6); // cap the number of cells
    if (h === Infinity) h = Math.max(ext, 1);
    if (!(h > 0)) h = 1;
    const nx = Math.floor((x1 - x0) / h) + 1;
    const ny = Math.floor((y1 - y0) / h) + 1;
    const cells = new Map();
    return {
      add(i, p) {
        const key = Math.floor((p[0] - x0) / h) * ny + Math.floor((p[1] - y0) / h);
        const list = cells.get(key);
        if (list) list.push(i);
        else cells.set(key, [i]);
      },
      /** Calls fn(j) for every added point in the 3 x 3 cells around p (all within r of p are among them). */
      near(p, fn) {
        const cx = Math.floor((p[0] - x0) / h);
        const cy = Math.floor((p[1] - y0) / h);
        for (let ix = Math.max(cx - 1, 0); ix <= Math.min(cx + 1, nx - 1); ix++) {
          for (let iy = Math.max(cy - 1, 0); iy <= Math.min(cy + 1, ny - 1); iy++) {
            const list = cells.get(ix * ny + iy);
            if (list) for (const j of list) fn(j);
          }
        }
      },
    };
  }

  /** Component label of each point in the disc graph with radius r; labels 0, 1, ... by smallest index. */
  function components(points, r) {
    const n = points.length;
    if (n === 0) return [];
    const parent = new Int32Array(n);
    for (let i = 0; i < n; i++) parent[i] = i;
    const find = (a) => {
      while (parent[a] !== a) {
        parent[a] = parent[parent[a]];
        a = parent[a];
      }
      return a;
    };
    if (r >= 0) {
      const r2 = r * r;
      const grid = gridHash(points, r);
      for (let i = 0; i < n; i++) {
        const p = points[i];
        grid.near(p, (j) => {
          const dx = points[j][0] - p[0];
          const dy = points[j][1] - p[1];
          if (dx * dx + dy * dy <= r2) {
            const a = find(i);
            const b = find(j);
            if (a !== b) parent[a] = b;
          }
        });
        grid.add(i, p);
      }
    }
    const label = new Map();
    const out = new Array(n);
    for (let i = 0; i < n; i++) {
      const root = find(i);
      if (!label.has(root)) label.set(root, label.size);
      out[i] = label.get(root);
    }
    return out;
  }

  /** Is G(0) connected? (condition (i) of Theorem 4) */
  function isConnected(points, rComm) {
    return points.length <= 1 || maxOf(components(points, rComm)) === 0;
  }

  /** Is every target within r_sense of some robot? (condition (ii) of Theorem 4) */
  function allTargetsObserved(robots, targets, rSense) {
    if (targets.length === 0) return true;
    if (robots.length === 0) return false;
    const grid = gridHash(robots, rSense);
    robots.forEach((p, i) => grid.add(i, p));
    for (const t of targets) {
      let seen = false;
      grid.near(t, (j) => {
        if (!seen && hypot(robots[j][0] - t[0], robots[j][1] - t[1]) <= rSense) seen = true;
      });
      if (!seen) return false;
    }
    return true;
  }

  /** Theorem 4: D*_n is achievable (w.p. 1) iff G(0) is connected and every target is seen. */
  function optimalityAchievable(robots, targets, rComm, rSense) {
    return isConnected(robots, rComm) && allTargetsObserved(robots, targets, rSense);
  }

  // ------------------------------------------------------------- bounds.py

  function checkBound(r, eps) {
    if (!(r > 0)) throw new Error('radius must be positive');
    if (!(eps > 0 && eps < 1)) throw new Error('eps must be in (0, 1)');
  }

  const bounds = {
    /** Eq. (7): with n >= this many robots, G(0) is connected w.p. >= 1 - eps. */
    lemma5N(rComm, eps) {
      checkBound(rComm, eps);
      const m = Math.ceil(SQRT5 / rComm) ** 2;
      return m * Math.log(m / eps);
    },
    /** Eq. (8): the comb of Fig. 4 needs only b^2/2 + b occupied squares. */
    corollary6N(rComm, eps) {
      checkBound(rComm, eps);
      const b = Math.ceil(SQRT5 / rComm);
      return b * b * Math.log((b * b / 2 + b) / eps);
    },
    /** Eq. (9): asymptotically, G(0) is connected w.p. exp(-exp(-c)). */
    lemma7N(rComm, c) {
      const b = Math.ceil(SQRT5 / rComm);
      return (2 * Math.log(b) + c) * b * b;
    },
    /** Eq. (14): every target is within r_sense of a robot w.p. >= 1 - eps. */
    lemma11N(rSense, eps) {
      checkBound(rSense, eps);
      const m = Math.ceil(SQRT2 / rSense) ** 2;
      return m * Math.log(m / eps);
    },
    /** Eq. (15): both conditions of Theorem 4 hold w.p. >= 1 - eps. */
    theorem12N(rComm, rSense, eps) {
      checkBound(Math.min(rComm, rSense), eps);
      const theta = Math.min(SQRT5 * rSense, SQRT2 * rComm);
      const m = Math.ceil(SQRT10 / theta) ** 2;
      return m * Math.log(m / eps);
    },
    /** Eq. (4), Penrose: the larger root n of pi n r^2 - log n = c with exp(-exp(-c)) = prob. */
    penroseN(rComm, prob) {
      if (!(prob > 0 && prob < 1)) throw new Error('prob must be in (0, 1)');
      const c = -Math.log(-Math.log(prob));
      const a = Math.PI * rComm * rComm;
      let lo = 1 / a;
      let hi = 1 / a;
      while (a * hi - Math.log(hi) - c < 0) hi *= 2;
      for (let it = 0; it < 200; it++) {
        const mid = (lo + hi) / 2;
        if (a * mid - Math.log(mid) - c < 0) lo = mid;
        else hi = mid;
      }
      return hi;
    },
    /** The sum in eq. (17): sum_i sqrt(n m_{i+1} / m_i) with m_i = levels[i]^2. */
    hierarchyOverhead(n, levels) {
      const ms = levels.map((b) => b * b);
      let s = 0;
      for (let i = 0; i + 1 < ms.length; i++) s += Math.sqrt(n * ms[i + 1] / ms[i]);
      return s;
    },
    /** Strategy 3: D_n < D*_n + 2b + 2 (Section VI-A). */
    rendezvousOverhead(b) {
      return 2 * b + 2;
    },
    /** Eq. (20) minus its C sqrt(n log n) term: sqrt(mn) + 2 sqrt(m) + 2. */
    corollary18Extra(n, m) {
      return Math.sqrt(m * n) + 2 * Math.sqrt(m) + 2;
    },
    /** Eq. (22) minus its C sqrt(n log n) term: 2 sqrt(n sqrt(m)) + 4 sqrt(m) + 2. */
    corollary19Extra(n, m) {
      return 2 * Math.sqrt(n * Math.sqrt(m)) + 4 * Math.sqrt(m) + 2;
    },
    /** Lemma 14: expected number of robots left unmatched in m regions is <= sqrt(n(m-1)/2). */
    lemma14Unmatched(n, m) {
      return Math.sqrt(n * (m - 1) / 2);
    },
    /** Section VI-C: about 2 ceil(1/(2 r_sense)) + ceil(1/(2 r_comm)) to learn all targets. */
    sweepOverhead(rSense, rComm) {
      return 2 * Math.ceil(1 / (2 * rSense)) + Math.ceil(1 / (2 * rComm));
    },
  };

  // ------------------------------------------------------- hierarchical.py

  function groupByCell(idx, cell) {
    const groups = new Map();
    for (let k = 0; k < idx.length; k++) {
      const list = groups.get(cell[k]);
      if (list) list.push(idx[k]);
      else groups.set(cell[k], [idx[k]]);
    }
    for (const list of groups.values()) list.sort((a, b) => a - b);
    return groups;
  }

  /** Match robots rIdx to targets tIdx inside each cell; returns [robot, target] pairs. */
  function matchInGroups(robots, targets, rIdx, tIdx, rCell, tCell, pick) {
    if (pick !== 'first' && pick !== 'optimal') throw new Error("pick must be 'first' or 'optimal', got " + pick);
    const pairs = [];
    if (rIdx.length === 0 || tIdx.length === 0) return pairs;
    const rBy = groupByCell(rIdx, rCell);
    const tBy = groupByCell(tIdx, tCell);
    const cells = Array.from(rBy.keys()).sort((a, b) => a - b);
    for (const c of cells) {
      let ts = tBy.get(c);
      if (ts === undefined) continue;
      let rs = rBy.get(c);
      if (pick === 'first') {
        const k = Math.min(rs.length, ts.length);
        rs = rs.slice(0, k);
        ts = ts.slice(0, k);
      }
      const { perm } = optimalAssignment(rs.map((i) => robots[i]), ts.map((j) => targets[j]));
      perm.forEach((p, a) => {
        if (p >= 0) pairs.push([rs[a], ts[p]]);
      });
    }
    return pairs;
  }

  /**
   * Strategy 2 with nested levels (squares per side, coarse to fine; a leading 1
   * is added if missing). Returns {perm, level, levels, cost, costByLevel,
   * matchedByLevel}; level[i] is the 1-based level at which robot i was matched.
   */
  function hierarchicalAssignment(robots, targets, levels, pick) {
    pick = pick === undefined ? 'first' : pick;
    const n = robots.length;
    if (targets.length !== n) throw new Error('need as many targets as robots');
    levels = asLevels(levels);
    if (!levels.length || levels[0] !== 1) levels = [1].concat(levels);
    checkNested(levels);
    const fine = levels[levels.length - 1];
    const R = rowCol(robots, fine);
    const T = rowCol(targets, fine);
    const perm = new Array(n).fill(-1);
    const level = new Array(n).fill(0);
    const tUsed = new Array(n).fill(false);
    const costByLevel = new Array(levels.length).fill(0);
    const matchedByLevel = new Array(levels.length).fill(0);
    for (let li = levels.length - 1; li >= 0; li--) {
      const b = levels[li];
      const k = Math.floor(fine / b);
      const rIdx = [];
      const tIdx = [];
      for (let i = 0; i < n; i++) {
        if (perm[i] < 0) rIdx.push(i);
        if (!tUsed[i]) tIdx.push(i);
      }
      const rCell = rIdx.map((i) => Math.floor(R.row[i] / k) * b + Math.floor(R.col[i] / k));
      const tCell = tIdx.map((j) => Math.floor(T.row[j] / k) * b + Math.floor(T.col[j] / k));
      for (const [i, j] of matchInGroups(robots, targets, rIdx, tIdx, rCell, tCell, pick)) {
        perm[i] = j;
        tUsed[j] = true;
        level[i] = li + 1;
        costByLevel[li] += hypot(robots[i][0] - targets[j][0], robots[i][1] - targets[j][1]);
        matchedByLevel[li] += 1;
      }
    }
    if (perm.some((p) => p < 0)) throw new Error('internal error: a robot was left unmatched');
    let cost = 0;
    for (let i = 0; i < n; i++) cost += hypot(robots[i][0] - targets[perm[i]][0], robots[i][1] - targets[perm[i]][1]);
    return { perm, level, levels, cost, costByLevel, matchedByLevel };
  }

  /** The quad-tree hierarchy m_i = 4^(i-1), i = 1..h, as squares per side. */
  function quadLevels(h) {
    const out = [];
    for (let i = 0; i < h; i++) out.push(2 ** i);
    return out;
  }

  // --------------------------------------------------------------- plan.py

  /** Position on a path of [t, x, y] waypoints at time t (unit speed or waiting in between). */
  function positionOn(path, t) {
    if (t <= path[0][0]) return [path[0][1], path[0][2]];
    for (let q = 0; q + 1 < path.length; q++) {
      const a = path[q];
      const b = path[q + 1];
      if (t <= b[0]) {
        if (b[0] <= a[0]) return [b[1], b[2]];
        const u = (t - a[0]) / (b[0] - a[0]);
        return [a[1] + u * (b[1] - a[1]), a[2] + u * (b[2] - a[2])];
      }
    }
    const last = path[path.length - 1];
    return [last[1], last[2]];
  }

  function pathLength(path) {
    let s = 0;
    for (let q = 0; q + 1 < path.length; q++) s += hypot(path[q + 1][1] - path[q][1], path[q + 1][2] - path[q][2]);
    return s;
  }

  /**
   * What every robot does over time. paths[i] lists robot i's [t, x, y]
   * waypoints; start[i] is when it leaves for target perm[i]; D (eq. (5)) is the
   * total distance and T the sum of arrival times.
   */
  class Plan {
    constructor(strategy, instance, perm, paths, start, relayDistance, meta) {
      this.strategy = strategy;
      this.instance = instance;
      this.perm = perm;
      this.paths = paths;
      this.start = start;
      this.relayDistance = relayDistance;
      this.meta = meta || {};
      const n = instance.n;
      const R = instance.robots;
      const G = instance.targets;
      this.leg = new Array(n);
      this.arrival = new Array(n);
      this.distance = new Array(n);
      let D = 0;
      let T = 0;
      let A = 0;
      let dur = 0;
      for (let i = 0; i < n; i++) {
        this.leg[i] = hypot(R[i][0] - G[perm[i]][0], R[i][1] - G[perm[i]][1]);
        this.arrival[i] = start[i] + this.leg[i];
        this.distance[i] = pathLength(paths[i]);
        D += this.distance[i];
        T += this.arrival[i];
        A += this.leg[i];
        if (this.arrival[i] > dur) dur = this.arrival[i];
      }
      this.D = D;
      this.T = T;
      /** Distance of the final legs alone (robots driving straight from X^0). */
      this.assignmentCost = A;
      /** Time at which the last robot reaches its target. */
      this.duration = dur;
    }

    get n() {
      return this.instance.n;
    }

    /** All robot positions at time t, as [x, y]. */
    positions(t) {
      return this.paths.map((p) => positionOn(p, t));
    }
  }

  /** Accumulates one robot's waypoints, merging repeated points. */
  class PathBuilder {
    constructor(t, x, y) {
      this.pts = [[t, x, y]];
    }

    get here() {
      const p = this.pts[this.pts.length - 1];
      return [p[1], p[2]];
    }

    get now() {
      return this.pts[this.pts.length - 1][0];
    }

    waitUntil(t) {
      if (t > this.now) {
        const p = this.pts[this.pts.length - 1];
        this.pts.push([t, p[1], p[2]]);
      }
    }

    moveTo(x, y) {
      const p = this.pts[this.pts.length - 1];
      const d = hypot(x - p[1], y - p[2]);
      if (d > 0) this.pts.push([p[0] + d, x, y]);
    }
  }

  // -------------------------------------------------------------- relay.py

  const DIRS = { down: [0, -1], up: [0, 1], right: [1, 0], left: [-1, 0] };

  /** One straight move of a carrier, from the cell it represented to the cell it handed over to. */
  class Leg {
    constructor(robot, tDepart, start, end, kind, fromCell, toCell) {
      this.robot = robot;
      this.tDepart = tDepart;
      this.start = start;
      this.end = end;
      this.kind = kind; // "down", "up", "right" or "left"
      this.fromCell = fromCell;
      this.toCell = toCell;
    }

    get length() {
      return hypot(this.end[0] - this.start[0], this.end[1] - this.start[1]);
    }

    get tArrive() {
      return this.tDepart + this.length;
    }
  }

  /** Outcome of one relay round; maps are keyed by cellKey (cells local to the region) or by robot. */
  class RoundResult {
    constructor(t0, region, g, center) {
      this.t0 = t0;
      this.region = region; // [x0, y0, L]: lower-left corner and side
      this.g = g;
      this.center = center;
      this.origin = [0, 0];
      this.tSigma = 0;
      this.leader = -1; // robot that computes the assignment (-1: nobody took part)
      this.legs = [];
      this.cellSigma = new Map(); // cell -> time its waiting robots learn sigma
      this.robotSigma = new Map(); // relay robot -> time it learns sigma at its stop
      this.robotBack = new Map(); // relay robot -> time it is back at its origin
      this.acting = new Map(); // empty middle-row cell -> acting anchor
    }

    get relayDistance() {
      let s = 0;
      for (const leg of this.legs) s += leg.length;
      return s;
    }

    /** Time by which every robot of the round knows sigma and relays are back. */
    get end() {
      return Math.max(this.tSigma, ...this.cellSigma.values(), ...this.robotBack.values());
    }
  }

  /** Latest possible t_sigma - t0 (the center's timeout). */
  function roundTimeBound(L, g) {
    if (g <= 1) return 0;
    const c = Math.ceil(g / 2) - 1;
    return L / 2 + Math.max(c, g - 1 - c) * (L / g);
  }

  /** First time >= tScan at which the carrier is within r of a point, or reaches the edge. */
  function contact(p, td, dir, tScan, tEdge, pts, r2) {
    const [ux, uy] = DIRS[dir];
    let best = tEdge;
    for (const q of pts) {
      const dx = q[0] - p[0];
      const dy = q[1] - p[1];
      const ahead = dx * ux + dy * uy;
      const lateral = dx * uy - dy * ux;
      if (lateral * lateral > r2) continue;
      const h = Math.sqrt(r2 - lateral * lateral);
      if (ahead < -h) continue; // behind the carrier and out of range
      best = Math.min(best, td + Math.max(0, ahead - h));
    }
    return Math.max(tScan, best);
  }

  /**
   * Simulate one relay round (relay.relay_round). pos holds every robot's
   * position at t0; waiting maps cellKey(row, col) to the cell's waiting robots
   * (anchor included) and anchor maps it to the cell's anchor. Cells without an
   * anchor are empty. Plain objects work in place of Maps.
   */
  function relayRound(pos, region, g, waiting, anchor, rComm, t0) {
    t0 = t0 === undefined ? 0 : t0;
    waiting = waiting instanceof Map ? waiting : new Map(Object.entries(waiting));
    anchor = anchor instanceof Map ? anchor : new Map(Object.entries(anchor));
    const x0 = Number(region[0]);
    const y0 = Number(region[1]);
    const L = Number(region[2]);
    const s = L / g;
    if (SQRT2 * s > rComm * (1 + 1e-12)) throw new Error('cells of side ' + s + ' are too large for r_comm = ' + rComm);
    const c = Math.ceil(g / 2) - 1;
    const r2 = rComm * rComm;
    const center = [c, c];
    const centerKey = cellKey(c, c);
    const res = new RoundResult(t0, [x0, y0, L], g, center);

    const edgeOf = (cell, dir) => {
      const [row, col] = cell;
      if (dir === 'down') return y0 + L - row * s;
      if (dir === 'up') return y0 + L - (row + 1) * s;
      if (dir === 'right') return x0 + col * s;
      return x0 + (col + 1) * s;
    };
    const timeToEdge = (p, td, dir, edge) => td + Math.abs(edge - (dir === 'down' || dir === 'up' ? p[1] : p[0]));
    const at = (p, td, dir, t) => [p[0] + DIRS[dir][0] * (t - td), p[1] + DIRS[dir][1] * (t - td)];

    const stopPos = new Map(); // relay robot -> where it stopped (it waits there)
    const attached = new Map(); // cell -> relay robots that handed over to it
    const waitPts = (cell) => (waiting.get(cellKey(cell[0], cell[1])) || []).map((w) => [pos[w][0], pos[w][1]]);

    const handover = (carrier, cell, dir, tScan, pts) => {
      const { rob, p, td, frm } = carrier;
      const tR = contact(p, td, dir, tScan, timeToEdge(p, td, dir, edgeOf(cell, dir)), pts, r2);
      const end = at(p, td, dir, tR);
      res.legs.push(new Leg(rob, td, p, end, dir, frm, cell));
      stopPos.set(rob, end);
      const key = cellKey(cell[0], cell[1]);
      if (attached.has(key)) attached.get(key).push(rob);
      else attached.set(key, [rob]);
      return tR;
    };

    // relay through cells (outermost first) into final; returns the arrival time or null
    const chain = (cells, timeouts, dir, anchors, ptsOf, final, finalPts, floor) => {
      let carrier = null;
      let tScan = null;
      for (let q = 0; q < cells.length; q++) {
        const cell = cells[q];
        const a = anchors.get(cellKey(cell[0], cell[1]));
        if (a === undefined) {
          if (carrier !== null) tScan = timeToEdge(carrier.p, carrier.td, dir, edgeOf(cell, dir));
          continue;
        }
        const depart = carrier !== null ? handover(carrier, cell, dir, tScan, ptsOf(cell)) : Math.max(timeouts[q], floor);
        const p = stopPos.has(a) ? stopPos.get(a) : [pos[a][0], pos[a][1]];
        carrier = { rob: a, p, td: depart, frm: cell };
        tScan = depart;
      }
      if (carrier === null) return null;
      return handover(carrier, final, dir, tScan, finalPts);
    };

    // 1. vertical relays toward the middle row
    const vert = new Map();
    for (let j = 0; j < g; j++) {
      const mid = [c, j];
      const above = [];
      const tAbove = [];
      for (let i = 0; i < c; i++) {
        above.push([i, j]);
        tAbove.push(t0 + i * s);
      }
      const below = [];
      const tBelow = [];
      for (let i = g - 1; i > c; i--) {
        below.push([i, j]);
        tBelow.push(t0 + (g - 1 - i) * s);
      }
      const tA = chain(above, tAbove, 'down', anchor, waitPts, mid, waitPts(mid), t0);
      const tB = chain(below, tBelow, 'up', anchor, waitPts, mid, waitPts(mid), t0);
      vert.set(j, [tA, tB]);
      const midKey = cellKey(c, j);
      if (!anchor.has(midKey) && attached.has(midKey) && attached.get(midKey).length) {
        res.acting.set(midKey, maxOf(attached.get(midKey)));
      }
    }

    // 2. horizontal relays along the middle row (vertical carriers are all in place by then)
    const midAnchor = new Map(anchor);
    for (const [key, a] of res.acting) midAnchor.set(key, a);
    const h0 = t0 + (g > 1 ? L / 2 : 0);
    const verticalAttached = new Map();
    for (const [key, rs] of attached) verticalAttached.set(key, rs.slice());
    const midPts = (cell) =>
      waitPts(cell).concat((verticalAttached.get(cellKey(cell[0], cell[1])) || []).map((w) => stopPos.get(w)));
    const leftCells = [];
    const tLeftOut = [];
    for (let j = 0; j < c; j++) {
      leftCells.push([c, j]);
      tLeftOut.push(h0 + j * s);
    }
    const rightCells = [];
    const tRightOut = [];
    for (let j = g - 1; j > c; j--) {
      rightCells.push([c, j]);
      tRightOut.push(h0 + (g - 1 - j) * s);
    }
    const cp = midPts(center);
    const tLeft = chain(leftCells, tLeftOut, 'right', midAnchor, midPts, center, cp, h0);
    const tRight = chain(rightCells, tRightOut, 'left', midAnchor, midPts, center, cp, h0);

    // 3. the center knows everything at t_sigma (each side: arrival, or its timeout if nobody came)
    let tSigma = t0;
    const [tA, tB] = vert.get(c);
    const sides = [
      [c > 0, tA, t0 + c * s],
      [g - 1 - c > 0, tB, t0 + (g - 1 - c) * s],
      [c > 0, tLeft, h0 + c * s],
      [g - 1 - c > 0, tRight, h0 + (g - 1 - c) * s],
    ];
    for (const [exists, tArr, tOut] of sides) {
      if (exists) tSigma = Math.max(tSigma, tArr !== null ? tArr : tOut);
    }
    res.tSigma = tSigma;
    const group = (waiting.get(centerKey) || []).concat(attached.get(centerKey) || []);
    res.leader = group.length ? maxOf(group) : -1;

    // 4. delivery: every relay retraces its legs, handing sigma back cell by cell
    const legsByRobot = new Map();
    for (const leg of res.legs) {
      if (legsByRobot.has(leg.robot)) legsByRobot.get(leg.robot).push(leg);
      else legsByRobot.set(leg.robot, [leg]);
    }
    const finalStop = new Map(); // cell -> relay robots whose last leg ended there
    for (const [rob, legs] of legsByRobot) {
      const last = legs[legs.length - 1].toCell;
      const key = cellKey(last[0], last[1]);
      if (finalStop.has(key)) finalStop.get(key).push(rob);
      else finalStop.set(key, [rob]);
    }
    if (group.length) {
      res.cellSigma.set(centerKey, tSigma);
      const queue = [center];
      for (let head = 0; head < queue.length; head++) {
        const key = cellKey(queue[head][0], queue[head][1]);
        const t = res.cellSigma.get(key);
        const robs = (finalStop.get(key) || []).slice().sort((a, b) => a - b);
        for (const rob of robs) {
          res.robotSigma.set(rob, t);
          let back = t;
          const legs = legsByRobot.get(rob);
          for (let q = legs.length - 1; q >= 0; q--) {
            back += legs[q].length;
            const fk = cellKey(legs[q].fromCell[0], legs[q].fromCell[1]);
            if (!res.cellSigma.has(fk)) {
              res.cellSigma.set(fk, back);
              queue.push(legs[q].fromCell);
            }
          }
          res.robotBack.set(rob, back);
        }
      }
    }
    return res;
  }

  // -------------------------------------------------------------- sweep.py

  /** Zig-zag through ceil(1/(2r)) horizontal strips from the top-left corner; covers Q within r. */
  function boustrophedon(r) {
    if (!(r > 0)) throw new Error('radius must be positive');
    const k = Math.max(1, Math.ceil(1 / (2 * r)));
    const pts = [];
    for (let i = 0; i < k; i++) {
      const y = 1 - (i + 0.5) / k;
      if (i % 2 === 0) pts.push([0, y], [1, y]);
      else pts.push([1, y], [0, y]);
    }
    return pts;
  }

  function polylineLength(pts) {
    let s = 0;
    for (let q = 0; q + 1 < pts.length; q++) s += hypot(pts[q + 1][0] - pts[q][0], pts[q + 1][1] - pts[q][1]);
    return s;
  }

  /** {sweeper, route}: the robot nearest the sweep's start, and its route from and back to its position. */
  function sweepRoute(robots, rSense, rComm) {
    if (robots.length === 0) return { sweeper: -1, route: [] };
    const sense = boustrophedon(rSense);
    const comm = boustrophedon(rComm);
    const st = sense[0];
    let sweeper = 0;
    let best = Infinity;
    robots.forEach((p, i) => {
      const d = hypot(p[0] - st[0], p[1] - st[1]);
      if (d < best) {
        best = d;
        sweeper = i;
      }
    });
    const home = [robots[sweeper][0], robots[sweeper][1]];
    return { sweeper, route: [home].concat(sense, sense.slice().reverse(), comm, [home]) };
  }

  // --------------------------------------------------------- strategies.py

  function straightPlan(name, inst, perm, meta) {
    const paths = inst.robots.map((p, i) => {
      const pb = new PathBuilder(0, p[0], p[1]);
      pb.moveTo(inst.targets[perm[i]][0], inst.targets[perm[i]][1]);
      return pb.pts;
    });
    const zeros = new Array(inst.n).fill(0);
    return new Plan(name, inst, perm, paths, zeros, zeros.slice(), Object.assign({ sweep: null }, meta));
  }

  /** Centralized assignment (Strategy 1): every robot drives straight to its optimal target. */
  function strategy1(inst) {
    const { perm, cost } = optimalAssignment(inst.robots, inst.targets);
    return straightPlan('strategy1', inst, perm, { optimalCost: cost });
  }

  /** Hierarchical divide-and-conquer (Strategy 2) under region-based communication. */
  function strategy2(inst, levels, pick) {
    pick = pick === undefined ? 'first' : pick;
    const h = hierarchicalAssignment(inst.robots, inst.targets, levels, pick);
    const meta = { levels: h.levels, level: h.level, costByLevel: h.costByLevel, matchedByLevel: h.matchedByLevel, pick };
    return straightPlan('strategy2', inst, h.perm, meta);
  }

  /** cellOf[i] = [row, col] of robot i; members: cellKey -> {row, col, robots} in order of first robot. */
  function cellsOf(inst, b) {
    const { row, col } = rowCol(inst.robots, b);
    const cellOf = row.map((r, i) => [r, col[i]]);
    const members = new Map();
    cellOf.forEach(([r, c], i) => {
      const key = cellKey(r, c);
      if (members.has(key)) members.get(key).robots.push(i);
      else members.set(key, { row: r, col: c, robots: [i] });
    });
    return { cellOf, members };
  }

  /** Each cell's anchor: its highest label that still needs an assignment, or else its highest label. */
  function anchorsOf(members, needs) {
    const out = new Map();
    for (const [key, m] of members) {
      const want = m.robots.filter((i) => needs[i]);
      out.set(key, want.length ? maxOf(want) : maxOf(m.robots));
    }
    return out;
  }

  /** Builds every robot's path from the relay rounds it takes part in. */
  class Timeline {
    constructor(inst) {
      this.inst = inst;
      this.paths = inst.robots.map((p) => new PathBuilder(0, p[0], p[1]));
      this.relay = new Array(inst.n).fill(0);
      this.sweep = null;
    }

    /** Section VI-C prefix when r_sense < sqrt(2); returns the time everyone may start. */
    addSweep(rSense, rComm) {
      if (rSense === undefined || rSense === null || rSense >= SQRT2 || this.inst.n === 0) return 0;
      const { sweeper, route } = sweepRoute(this.inst.robots, rSense, rComm);
      const pb = this.paths[sweeper];
      for (let q = 1; q < route.length; q++) pb.moveTo(route[q][0], route[q][1]);
      this.relay[sweeper] += polylineLength(route);
      this.sweep = { sweeper, route };
      return pb.now;
    }

    addRound(rr) {
      const byRobot = new Map();
      for (const leg of rr.legs) {
        if (byRobot.has(leg.robot)) byRobot.get(leg.robot).push(leg);
        else byRobot.set(leg.robot, [leg]);
      }
      for (const [rob, legs] of byRobot) {
        const pb = this.paths[rob];
        for (const leg of legs) {
          pb.waitUntil(leg.tDepart);
          pb.moveTo(leg.end[0], leg.end[1]);
        }
        if (!rr.robotSigma.has(rob)) throw new Error('relay robot ' + rob + ' never learned the assignment');
        pb.waitUntil(rr.robotSigma.get(rob));
        for (let q = legs.length - 1; q >= 0; q--) pb.moveTo(legs[q].start[0], legs[q].start[1]);
        if (!(Math.abs(pb.now - rr.robotBack.get(rob)) < 1e-9)) {
          throw new Error('internal error: robot ' + rob + ' back at ' + pb.now + ', expected ' + rr.robotBack.get(rob));
        }
        let len = 0;
        for (const leg of legs) len += leg.length;
        this.relay[rob] += 2 * len;
      }
    }

    finish(name, perm, start, meta) {
      this.paths.forEach((pb, i) => {
        if (!(start[i] >= pb.now - 1e-9)) throw new Error('internal error: robot ' + i + ' leaves before it is back');
        pb.waitUntil(start[i]);
        pb.moveTo(this.inst.targets[perm[i]][0], this.inst.targets[perm[i]][1]);
      });
      return new Plan(name, this.inst, perm, this.paths.map((pb) => pb.pts), start, this.relay,
        Object.assign({}, meta, { sweep: this.sweep }));
    }
  }

  /** One relay round over the g x g cells whose top-left cell is origin (global coordinates). */
  function roundOver(inst, origin, g, region, members, anchors, needs, rComm, t0, select) {
    const waiting = new Map();
    const anchor = new Map();
    for (const [key, m] of members) {
      if (select && !select(m.row, m.col)) continue;
      const lk = cellKey(m.row - origin[0], m.col - origin[1]);
      const a = anchors.get(key);
      anchor.set(lk, a);
      const w = m.robots.filter((i) => needs[i]);
      if (!w.includes(a)) w.push(a);
      waiting.set(lk, w.sort((x, y) => x - y));
    }
    const rr = relayRound(inst.robots, region, g, waiting, anchor, rComm, t0);
    rr.origin = [origin[0], origin[1]];
    return rr;
  }

  /** When the waiting robots of a (global) cell learn sigma in round rr. */
  function sigmaAt(rr, cell) {
    const t = rr.cellSigma.get(cellKey(cell[0] - rr.origin[0], cell[1] - rr.origin[1]));
    if (t === undefined) throw new Error('internal error: cell ' + cell + ' was never served');
    return t;
  }

  /** When robot i (waiting in its cell) may leave after round rr: back home, or sigma reached its cell. */
  function learned(rr, i, cell) {
    return rr.robotBack.has(i) ? rr.robotBack.get(i) : sigmaAt(rr, cell);
  }

  /** Rendezvous (Strategy 3): relay all positions to the center, assign globally, relay back. */
  function strategy3(inst, rComm, rSense) {
    const b = cellsPerSideComm(rComm);
    const { cellOf, members } = cellsOf(inst, b);
    const needs = new Array(inst.n).fill(true);
    const anchors = anchorsOf(members, needs);
    const tl = new Timeline(inst);
    const tGo = tl.addSweep(rSense, rComm);
    const rr = roundOver(inst, [0, 0], b, [0, 0, 1], members, anchors, needs, rComm, tGo);
    tl.addRound(rr);
    const { perm, cost } = optimalAssignment(inst.robots, inst.targets);
    const start = cellOf.map((cell, i) => learned(rr, i, cell));
    const meta = { b, rComm, rounds: [rr], anchors, optimalCost: cost, leader: rr.leader, tSigma: rr.tSigma };
    return tl.finish('strategy3', perm, start, meta);
  }

  /** Two-level hierarchical rendezvous (Strategy 4). */
  function strategy4(inst, rComm, pick, rSense) {
    pick = pick === undefined ? 'first' : pick;
    const b = cellsPerSideComm(rComm);
    const { cellOf, members } = cellsOf(inst, b);
    const h = hierarchicalAssignment(inst.robots, inst.targets, [1, b], pick);
    const needs = h.level.map((l) => l < 2); // not matched inside its own cell
    const anchors = anchorsOf(members, needs);
    const tl = new Timeline(inst);
    const tGo = tl.addSweep(rSense, rComm);
    const rr = roundOver(inst, [0, 0], b, [0, 0, 1], members, anchors, needs, rComm, tGo);
    tl.addRound(rr);
    const anchorSet = new Set(anchors.values());
    const start = cellOf.map((cell, i) => (needs[i] || anchorSet.has(i) ? learned(rr, i, cell) : tGo));
    const meta = { b, rComm, rounds: [rr], anchors, level: h.level, levels: h.levels, pick, leader: rr.leader,
      tSigma: rr.tSigma };
    return tl.finish('strategy4', h.perm, start, meta);
  }

  /** Three-level hierarchical rendezvous (Strategy 5): b x b cells, k x k middle squares (b = k^2), Q. */
  function strategy5(inst, rComm, pick, rSense) {
    pick = pick === undefined ? 'first' : pick;
    const b = cellsPerSideComm(rComm);
    let k = Math.floor(Math.sqrt(b));
    while (k * k > b) k--;
    while ((k + 1) * (k + 1) <= b) k++;
    if (k * k !== b) {
      throw new Error('Strategy 5 needs b = ceil(sqrt(2)/r_comm) to be a perfect square, got b = ' + b);
    }
    const { cellOf, members } = cellsOf(inst, b);
    const h = hierarchicalAssignment(inst.robots, inst.targets, [1, k, b], pick);
    const needsA = h.level.map((l) => l < 3); // not matched inside its own cell
    const needsB = h.level.map((l) => l < 2); // not matched inside its middle square either
    const anchors = anchorsOf(members, needsA);
    const anchorSet = new Set(anchors.values());
    const tl = new Timeline(inst);
    const tGo = tl.addSweep(rSense, rComm);
    const L = 1 / k;
    const roundsA = [];
    for (let mr = 0; mr < k; mr++) {
      for (let mc = 0; mc < k; mc++) {
        const region = [mc * L, 1 - (mr + 1) * L, L];
        const rr = roundOver(inst, [mr * k, mc * k], k, region, members, anchors, needsA, rComm, tGo,
          (row, col) => Math.floor(row / k) === mr && Math.floor(col / k) === mc);
        roundsA.push(rr);
        tl.addRound(rr);
      }
    }
    const t0B = tGo + 2 * roundTimeBound(L, k);
    if (!roundsA.every((rr) => rr.end <= t0B + 1e-9)) throw new Error('internal error: round A overruns round B');
    const rrB = roundOver(inst, [0, 0], b, [0, 0, 1], members, anchors, needsB, rComm, t0B);
    tl.addRound(rrB);
    const start = cellOf.map((cell, i) => {
      if (needsB[i] || anchorSet.has(i)) return learned(rrB, i, cell);
      if (needsA[i]) return sigmaAt(roundsA[Math.floor(cell[0] / k) * k + Math.floor(cell[1] / k)], cell);
      return tGo;
    });
    const meta = { b, k, rComm, rounds: roundsA.concat([rrB]), anchors, level: h.level, levels: h.levels, pick,
      t0Top: t0B, leader: rrB.leader, tSigma: rrB.tSigma };
    return tl.finish('strategy5', h.perm, start, meta);
  }

  /**
   * Run Strategy 1-5 by number. opts: {rComm, levels, pick, rSense}; rSense below
   * sqrt(2) adds the sweep of Section VI-C to Strategies 3-5.
   */
  function solve(inst, strategy, opts) {
    const o = opts || {};
    const pick = o.pick === undefined || o.pick === null ? 'first' : o.pick;
    const rComm = o.rComm === undefined ? null : o.rComm;
    strategy = Number(strategy);
    if (strategy === 1) return strategy1(inst);
    if (strategy === 2) {
      let levels = o.levels;
      if (levels === undefined || levels === null) {
        if (rComm === null) throw new Error('Strategy 2 needs levels (or rComm to derive [1, b])');
        levels = [1, cellsPerSideComm(rComm)];
      }
      return strategy2(inst, levels, pick);
    }
    if (rComm === null) throw new Error('Strategy ' + strategy + ' needs rComm');
    if (strategy === 3) return strategy3(inst, rComm, o.rSense);
    if (strategy === 4) return strategy4(inst, rComm, pick, o.rSense);
    if (strategy === 5) return strategy5(inst, rComm, pick, o.rSense);
    throw new Error('unknown strategy ' + strategy);
  }

  return {
    version: '1.0.0',
    Mulberry32,
    Instance,
    randomInstance,
    cellKey,
    cellsPerSideComm,
    rowCol,
    coarsen,
    cellBounds,
    asLevels,
    checkNested,
    distanceMatrix,
    linearSumAssignment,
    optimalAssignment,
    optimalCost,
    components,
    isConnected,
    allTargetsObserved,
    optimalityAchievable,
    bounds,
    hierarchicalAssignment,
    quadLevels,
    Plan,
    PathBuilder,
    positionOn,
    Leg,
    RoundResult,
    roundTimeBound,
    relayRound,
    boustrophedon,
    polylineLength,
    sweepRoute,
    strategy1,
    strategy2,
    strategy3,
    strategy4,
    strategy5,
    solve,
  };
})();

if (typeof module !== 'undefined') module.exports = RoboticNetworks;
