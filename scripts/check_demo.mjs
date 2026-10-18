// End-to-end check of the browser demo in headless Chrome over the DevTools protocol.
// Node 22, no dependencies:  node scripts/check_demo.mjs [--shots DIR] [--chrome PATH]
// Runs Strategies 1-5 on several (n, r_comm) settings, plays and scrubs them, checks the
// metrics against the engine and the phase line against the robots' motion, drives every
// control by mouse and keyboard, checks themes, forced colours, laptop and phone screens,
// the stage-only view and URL round trips, saves screenshots, and exits non-zero on any
// page error or failed assertion. Chrome: --chrome PATH, else $CHROME, else the first of
// CHROMES below that exists.
import { spawn } from "node:child_process";
import { existsSync, mkdtempSync, mkdirSync, readFileSync, rmSync, writeFileSync } from "node:fs";
import { createServer } from "node:net";
import { tmpdir } from "node:os";
import { dirname, join, resolve } from "node:path";
import { fileURLToPath, pathToFileURL } from "node:url";

const ROOT = resolve(dirname(fileURLToPath(import.meta.url)), "..");
const PAGE = pathToFileURL(join(ROOT, "docs", "index.html")).href;
const arg = (name, dflt) => { const i = process.argv.indexOf(name); return i > 0 && i + 1 < process.argv.length ? process.argv[i + 1] : dflt; };
const CHROMES = ["/usr/bin/google-chrome", "/usr/bin/google-chrome-stable", "/usr/bin/chromium", "/usr/bin/chromium-browser",
  "/Applications/Google Chrome.app/Contents/MacOS/Google Chrome", "/Applications/Chromium.app/Contents/MacOS/Chromium"];
const CHROME = arg("--chrome", process.env.CHROME || CHROMES.find((p) => existsSync(p)) || CHROMES[0]);
const SHOTS = resolve(arg("--shots", join(tmpdir(), "robotic-networks-shots")));
const sleep = (ms) => new Promise((r) => setTimeout(r, ms));

function freePort() {
  return new Promise((ok, fail) => {
    const s = createServer();
    s.once("error", fail);
    s.listen(0, "127.0.0.1", () => { const { port } = s.address(); s.close(() => ok(port)); });
  });
}

// ---------- DevTools connection ----------

const port = await freePort();
const profile = mkdtempSync(join(tmpdir(), "rn-chrome-"));
const chrome = spawn(CHROME, ["--headless=new", "--disable-gpu", "--no-first-run", "--no-default-browser-check",
  "--hide-scrollbars", `--remote-debugging-port=${port}`, `--user-data-dir=${profile}`, "--window-size=1280,900",
  "about:blank"], { stdio: "ignore" });
let exiting = false;
function shutdown(code) {
  if (exiting) return;
  exiting = true;
  try { chrome.kill("SIGKILL"); } catch { /* already gone */ }
  setTimeout(() => { try { rmSync(profile, { recursive: true, force: true }); } catch { /* busy */ } process.exit(code); }, 300);
}
process.on("SIGINT", () => shutdown(130));
process.on("uncaughtException", (err) => { console.error("check_demo: " + (err && err.stack || err)); shutdown(2); });
let target = null;
chrome.once("error", (err) => {
  console.error(err.code === "ENOENT" ? `Chrome not found at ${CHROME}; pass --chrome PATH or set CHROME`
    : `Could not start Chrome at ${CHROME} (${err.message}); pass --chrome PATH or set CHROME`);
  shutdown(2);
});
chrome.once("exit", (code, signal) => {
  if (!target && !exiting && (code || signal)) {
    console.error(`Chrome at ${CHROME} exited (${signal || "code " + code}) before DevTools came up; pass --chrome PATH or set CHROME`);
    shutdown(2);
  }
});

for (let i = 0; i < 300 && !target; i++) {
  try {
    const list = await (await fetch(`http://127.0.0.1:${port}/json/list`)).json();
    target = list.find((t) => t.type === "page");
  } catch { /* not up yet */ }
  if (!target) await sleep(100);
}
if (!target) { console.error("Chrome DevTools did not come up on port " + port); shutdown(2); await sleep(1e9); }

const ws = new WebSocket(target.webSocketDebuggerUrl);
await new Promise((ok, fail) => { ws.onopen = ok; ws.onerror = () => fail(new Error("websocket failed")); });
let nextId = 0;
const pending = new Map(), waiters = [], requests = new Map();
const problems = []; // console errors and warnings, exceptions, failed requests
ws.onmessage = (ev) => {
  const m = JSON.parse(ev.data);
  if (m.id) {
    const p = pending.get(m.id);
    pending.delete(m.id);
    if (p) m.error ? p.fail(new Error(p.method + ": " + m.error.message)) : p.ok(m.result);
    return;
  }
  const P = m.params || {};
  if (m.method === "Runtime.exceptionThrown") {
    const d = P.exceptionDetails;
    problems.push("exception: " + ((d.exception && d.exception.description) || d.text));
  } else if (m.method === "Runtime.consoleAPICalled" && ["error", "assert", "warning"].includes(P.type)) {
    problems.push("console." + P.type + ": " + P.args.map((a) => a.value ?? a.description).join(" "));
  } else if (m.method === "Log.entryAdded" && ["error", "warning"].includes(P.entry.level)) {
    problems.push("log " + P.entry.level + ": " + P.entry.text + (P.entry.url ? " (" + P.entry.url + ")" : ""));
  } else if (m.method === "Network.loadingFailed" && !P.canceled) {
    problems.push("request failed: " + P.errorText + " " + (requests.get(P.requestId) || ""));
  } else if (m.method === "Network.requestWillBeSent") {
    requests.set(P.requestId, P.request.url);
    if (!P.request.url.startsWith("file:") && !P.request.url.startsWith("data:") && P.request.url !== "about:blank") {
      problems.push("network request off the page's own files: " + P.request.url);
    }
  }
  for (let i = waiters.length - 1; i >= 0; i--) {
    if (waiters[i].method === m.method) { waiters[i].ok(P); waiters.splice(i, 1); }
  }
};
const send = (method, params = {}) => new Promise((ok, fail) => {
  const id = ++nextId;
  pending.set(id, { ok, fail, method });
  ws.send(JSON.stringify({ id, method, params }));
});
const once = (method) => new Promise((ok) => waiters.push({ method, ok }));

async function js(expr) {
  const r = await send("Runtime.evaluate", { expression: expr, returnByValue: true, awaitPromise: true });
  if (r.exceptionDetails) throw new Error((r.exceptionDetails.exception && r.exceptionDetails.exception.description) || r.exceptionDetails.text);
  return r.result.value;
}
// Run fn(...args) in the page; fn is serialized, so it must be self-contained.
const call = (fn, ...args) => js(`(${fn})(...${JSON.stringify(args)})`);

async function viewport(width, height, mobile = false) {
  await send("Emulation.setDeviceMetricsOverride", { width, height, deviceScaleFactor: 1, mobile });
}
async function scheme(value, reduce = "reduce") {
  await send("Emulation.setEmulatedMedia", { features: [
    { name: "prefers-color-scheme", value }, { name: "prefers-reduced-motion", value: reduce }] });
}
async function open(query = "") {
  const loaded = once("Page.loadEventFired");
  await send("Page.navigate", { url: PAGE + query });
  await loaded;
  if (!(await js("!!window.RoboticNetworksDemo"))) throw new Error("RoboticNetworksDemo missing after load");
  await js("RoboticNetworksDemo.whenReady()");
  await js("new Promise((r) => requestAnimationFrame(() => requestAnimationFrame(r)))");
}
const shots = [];
async function shot(name, full = false) {
  const r = await send("Page.captureScreenshot", { format: "png", captureBeyondViewport: full });
  const file = join(SHOTS, name + ".png");
  writeFileSync(file, Buffer.from(r.data, "base64"));
  shots.push(file);
}
const KEYS = { " ": [32, " ", "Space"], r: [82, "r", "KeyR"], Tab: [9, "", "Tab"], Enter: [13, "\r", "Enter"],
  ArrowRight: [39, "", "ArrowRight"], ArrowLeft: [37, "", "ArrowLeft"] };
async function press(key, modifiers = 0) {
  const [vk, text, code] = KEYS[key];
  await send("Input.dispatchKeyEvent", { type: text ? "keyDown" : "rawKeyDown", key, code, windowsVirtualKeyCode: vk, text, modifiers });
  await send("Input.dispatchKeyEvent", { type: "keyUp", key, code, windowsVirtualKeyCode: vk, modifiers });
}
// A real mouse click at the centre of the element (hit-tested by the browser).
async function click(selector) {
  const box = await js(`(() => { const el = document.querySelector(${JSON.stringify(selector)}); if (!el) return null;
    el.scrollIntoView({ block: "center" }); const r = el.getBoundingClientRect(); return { x: r.left + r.width / 2, y: r.top + r.height / 2 }; })()`);
  if (!box) throw new Error("no element " + selector);
  for (const type of ["mousePressed", "mouseReleased"]) {
    await send("Input.dispatchMouseEvent", { type, x: box.x, y: box.y, button: "left", clickCount: 1 });
  }
  await js("RoboticNetworksDemo.whenReady()");
}

// ---------- in-page checks (serialized into the page) ----------

// Metrics, identities and the engine's own answer for the current parameters.
const CHECK_PLAN = function () {
  const D = window.RoboticNetworksDemo, RN = window.RoboticNetworks, st = D.state, m = D.metrics(), plan = D.plan;
  const notes = [];
  if (!m || !plan) return { notes: ["no plan"] };
  for (const k of ["D", "Dstar", "ratio", "relay", "T", "duration", "assignment"]) {
    if (!Number.isFinite(m[k])) notes.push(k + " is not finite: " + m[k]);
  }
  if (!(m.D >= m.Dstar - 1e-9)) notes.push(`D_n ${m.D} < D*_n ${m.Dstar}`);
  if (!(m.ratio >= 1 - 1e-12)) notes.push("ratio below 1: " + m.ratio);
  if (Math.abs(m.D - (m.assignment + m.relay)) > 1e-9) notes.push("D != assignment + relay");
  if (st.s === 1 && Math.abs(m.D - m.Dstar) > 1e-9) notes.push("Strategy 1 is not optimal");
  if (st.s <= 2 && Math.abs(m.T - m.D) > 1e-9) notes.push("T != D for a strategy without waiting");
  // relay bounds with the sharp count 2L(g - 1/g) per round (docs/notes/01, items 4 and 6)
  if ((st.s === 3 || st.s === 4) && !(m.relayLegs <= 2 * m.b - 2 / m.b + 1e-9)) notes.push("Strategy " + st.s + " relay above 2b - 2/b");
  if (st.s === 5 && !(m.relayLegs <= 4 * m.b - 2 - 2 / m.b + 1e-9)) notes.push("Strategy 5 relay above 4b - 2 - 2/b");
  if ((st.s >= 3 && st.rs !== null) !== (m.sweep > 0)) notes.push("sweep present = " + (m.sweep > 0) + " for rs = " + st.rs);
  // the page's plan equals a fresh engine run with the same parameters
  const inst = RN.randomInstance(st.n, st.seed);
  const b = RN.cellsPerSideComm(st.r), k = Math.round(Math.sqrt(b));
  const levels = st.s !== 2 ? undefined : st.lv === "2" ? [1, b] : st.lv === "3" ? [1, k, b] : RN.quadLevels(Number(st.lv.slice(1)));
  const fresh = RN.solve(inst, st.s, { rComm: st.r, pick: st.pick, levels, rSense: st.rs === null ? undefined : st.rs });
  if (Math.abs(fresh.D - m.D) > 1e-12 || Math.abs(fresh.T - m.T) > 1e-12) notes.push("page plan differs from a fresh engine run");
  if (Math.abs(RN.optimalCost(inst.robots, inst.targets) - m.Dstar) > 1e-9) notes.push("D*_n differs from the engine");
  // the panel shows the same numbers
  const panel = document.getElementById("metrics").textContent;
  if (!panel.includes(m.D.toFixed(2)) || !panel.includes(m.Dstar.toFixed(2)) || !panel.includes(m.ratio.toFixed(3))) notes.push("metrics panel does not show D_n, D*_n and the ratio");
  if (/NaN|undefined|Infinity/.test(panel + document.getElementById("bounds").textContent)) notes.push("panel shows NaN/undefined/Infinity");
  // robot states over time
  const n = st.n, sum = (c) => c.reduce((a, v) => a + v, 0);
  const c0 = D.setTime(0), c1 = D.setTime(1);
  if (sum(c0) !== n || sum(c1) !== n) notes.push("state counts do not add up to n");
  if (c1[3] !== n) notes.push("not everyone arrived at the end: " + c1);
  const nowDriving = plan.start.filter((s, i) => s === 0 && plan.arrival[i] > 0).length;
  if (c0[2] !== nowDriving) notes.push(`at t = 0, ${c0[2]} driving, expected ${nowDriving}`);
  if (st.s <= 2 && c0[0] + c0[1] !== 0) notes.push("waiting or relaying robots in Strategy " + st.s);
  if (st.s === 3 && c0[0] !== n) notes.push("Strategy 3 at t = 0: not everyone waiting: " + c0);
  const mid = D.setTime(m.tSigma !== undefined ? 0.5 * m.tSigma / m.duration : 0.5);
  if (st.s >= 3 && mid[1] === 0) notes.push("nobody relaying halfway to t_sigma");
  const legend = ["c-wait", "c-relay", "c-drive", "c-arrive"].map((id) => +document.getElementById(id).textContent);
  if (legend.join() !== mid.join()) notes.push("legend counts " + legend + " differ from " + mid);
  const phase = document.getElementById("phase").textContent.trim();
  if (!phase) notes.push("empty phase text");
  // the phase line, caption and legend say what is on screen
  const caption = document.getElementById("caption").textContent;
  if (st.s === 1) {
    const ok = RN.isConnected(inst.robots, st.r) && (st.rs === null || RN.allTargetsObserved(inst.robots, inst.targets, st.rs));
    D.setTime(0.5);
    const ph = document.getElementById("phase").textContent, lead = document.getElementById("lg-leader-text").textContent;
    if (ok !== /^Every robot knows its target/.test(ph) || ok === /^Reference plan/.test(ph)) notes.push("Strategy 1 phase with Theorem 4 " + ok + ": " + ph);
    if (ok === /would/.test(lead)) notes.push("Strategy 1 leader legend with Theorem 4 " + ok + ": " + lead);
    const drive = document.getElementById("lg-drive-text").textContent;
    if (ok === /reference plan/.test(drive) || ok === /reference plan/.test(panel)) notes.push("Strategy 1 legend or ratio row with Theorem 4 " + ok + ": " + drive);
  }
  if (st.s >= 3) {
    const bounds = document.getElementById("bounds").textContent, note = document.getElementById("bound-note").textContent;
    const sharp = st.s === 5 ? 4 * m.b - 2 - 2 / m.b : 2 * m.b - 2 / m.b;
    if (!bounds.includes(m.relayLegs.toFixed(2) + " ≤ " + sharp.toFixed(2))) notes.push("bounds panel does not check the relay part against " + sharp.toFixed(2));
    // Strategy 3: D_n = D*_n + relay, so the ratio falls with n; Strategies 4-5 tend to Strategy 2's ratio, not to 1
    if (st.s === 3 && !/falls as n grows/.test(note)) notes.push("bound note does not say the ratio falls with n");
    if (st.s >= 4 && (/falls as n grows/.test(note) || !/fades as n grows/.test(note) || !/does not go to 1/.test(note))) notes.push("bound note on n for Strategy " + st.s + ": " + note.slice(-260));
    if (st.s >= 4 && !/Largest assignment/.test(panel)) notes.push("no largest-assignment row");
    if (st.s === 4) {
      // who leaves at once: locally matched robots that do not wait (none with a sweep: everyone waits for it)
      const h = plan.meta.levels.length, local = plan.meta.level.filter((l) => l === h).length;
      const now = plan.meta.level.filter((l, i) => l === h && plan.start[i] === 0).length;
      const said = /here (\d+) of (\d+) leave at t = 0/.exec(note);
      if (st.rs === null ? !said || +said[1] !== now || +said[2] !== local || now !== c0[2] : !/waits for the sweep/.test(note) || /leave at once/.test(note)) {
        notes.push(`Strategy 4 note on who leaves at once (${now} of ${local}, ${c0[2]} driving at t = 0): ` + note.slice(0, 400));
      }
    }
    if (st.s === 5 && (/\bk × k\b/.test(caption) || !panel.includes("Middle squares" + "of " + m.k))) notes.push("Strategy 5 middle squares: " + caption.slice(0, 120));
    if (!/orange: relays/.test(document.getElementById("lg-disc").textContent)) notes.push("legend does not explain the orange relay discs");
    const tick = document.getElementById("sigma-tick");
    if (!tick.hidden && tick.title !== "σ computed at t = " + m.tSigma.toFixed(2)) notes.push("sigma tick title: " + tick.title);
  }
  if (st.s >= 3 && (st.rs !== null) !== /sweeps the square/.test(caption)) notes.push("caption and sweep disagree: " + caption.slice(0, 80));
  if (st.s >= 4 && (st.rs !== null) === /At t = 0/.test(caption)) notes.push("caption says At t = 0 with a sweep, or not without: " + caption.slice(0, 80));
  const seen = [];
  if (st.s >= 3) {
    // sampled: "carry" needs a moving relay; "no relay is moving" and "in place" none; "one robot per cell ... set out"
    // and "is over" nobody away; "set(s) out at t = X" a relay leaving at X; any other pause no relay leaving later;
    // a timeout no carrier reaching the center at t_sigma (engine data: positive-length legs are the ones that move)
    const R0 = inst.robots, d = m.duration, all = plan.meta.rounds;
    const reachesCenter = (rr) => rr.legs.some((l) => l.toCell[0] === rr.center[0] && l.toCell[1] === rr.center[1] && Math.abs(l.tArrive - rr.tSigma) < 1e-9);
    for (let q = 0; q < 100; q++) {
      const t = d * q / 100;
      D.setTime(q / 100);
      const ph = document.getElementById("phase").textContent;
      let away = 0, moving = 0;
      for (let i = 0; i < n; i++) {
        if (t >= plan.start[i]) continue;
        const p = RN.positionOn(plan.paths[i], t), p2 = RN.positionOn(plan.paths[i], t + 1e-6 * d);
        if (Math.abs(p[0] - R0[i][0]) > 1e-9 || Math.abs(p[1] - R0[i][1]) > 1e-9) away++;
        if (Math.hypot(p2[0] - p[0], p2[1] - p[1]) > 1e-12) moving++;
      }
      const roundA = st.s === 5 && t < plan.meta.t0Top;
      const rounds = all.filter((rr, ri) => st.s !== 5 || roundA === (ri < all.length - 1));
      const legs = rounds.flatMap((rr) => rr.legs.filter((l) => l.length > 1e-12));
      const at = /sets? out at t = (\d+\.\d+)/.exec(ph);
      const wrong = (/carry/.test(ph) && !moving) || (/no relay is moving|in place/i.test(ph) && moving) ||
        (/one robot per cell (sets|will set) out|is over/.test(ph) && away) ||
        (at && !legs.some((l) => l.tDepart > t && Math.abs(l.tDepart - +at[1]) <= 0.005 + 1e-9)) ||
        (/no relay is moving/i.test(ph) && !at && legs.some((l) => l.tDepart > t + 1e-9)) ||
        (/timeout/.test(ph) && rounds.some((rr) => t < rr.tSigma && reachesCenter(rr)));
      if (wrong) { notes.push(`phase at t = ${t.toFixed(3)} with ${away} away, ${moving} moving: ${ph}`); break; }
      seen.push(ph.replace(/[\d.]+/g, "#"));
    }
  }
  // something was drawn: count pixels that differ from the canvas background
  const cv = document.getElementById("stage"), copy = document.createElement("canvas");
  copy.width = cv.width;
  copy.height = cv.height;
  const g = copy.getContext("2d", { willReadFrequently: true });
  g.drawImage(cv, 0, 0);
  const img = g.getImageData(0, 0, cv.width, cv.height).data;
  const bg = [img[0], img[1], img[2]];
  let ink = 0;
  for (let q = 0; q < img.length; q += 16) if (Math.abs(img[q] - bg[0]) + Math.abs(img[q + 1] - bg[1]) + Math.abs(img[q + 2] - bg[2]) > 30) ink++;
  if (ink < 200) notes.push("canvas looks blank (" + ink + " ink samples)");
  const links = [...document.querySelectorAll("a[href]")].map((a) => a.href);
  return { notes, m, counts: mid, phase, caption: document.getElementById("caption").textContent.slice(0, 60), seen: [...new Set(seen)], links };
};

const LAYOUT = function () {
  const doc = document.documentElement;
  const bad = [...document.querySelectorAll("body *")].filter((el) => {
    const r = el.getBoundingClientRect();
    return r.width && (r.right > doc.clientWidth + 0.5 || r.left < -0.5) && !el.closest("svg") && getComputedStyle(el).position !== "absolute";
  }).map((el) => el.tagName.toLowerCase() + (el.id ? "#" + el.id : el.className && typeof el.className === "string" ? "." + el.className.split(" ")[0] : ""));
  const rect = (sel) => { const r = document.querySelector(sel).getBoundingClientRect(); return { top: r.top + scrollY, bottom: r.bottom + scrollY, left: r.left, right: r.right, width: r.width }; };
  return { scrollWidth: doc.scrollWidth, clientWidth: doc.clientWidth, overflow: bad.slice(0, 6),
    canvas: rect("#stage"), controls: rect(".controls"), metrics: rect(".metrics"), result: rect("#result"), height: doc.scrollHeight };
};

// Frames per second during up to 1 s of playback, then the mean time of 30 setTime frames.
// Chrome records canvas commands and draws them later, so each timed frame ends with a one-pixel
// read-back that waits for the drawing (timing setTime alone measures only the recording).
const FRAME_SPEED = async function () {
  const D = window.RoboticNetworksDemo, cv = document.getElementById("stage");
  const fps = await new Promise((ok) => {
    let frames = 0, start = 0;
    const step = (now) => {
      if (start) frames++; else start = now;
      if (D.state.playing && now - start < 1000) return requestAnimationFrame(step);
      D.pause();
      ok(now > start ? frames * 1000 / (now - start) : 0);
    };
    D.setTime(0);
    D.play();
    requestAnimationFrame(step);
  });
  const g = Object.assign(document.createElement("canvas"), { width: 1, height: 1 }).getContext("2d", { willReadFrequently: true });
  const drawn = () => { g.drawImage(cv, 0, 0, 1, 1, 0, 0, 1, 1); g.getImageData(0, 0, 1, 1); };
  D.setTime(0.2);
  drawn();
  const t0 = performance.now();
  for (let i = 1; i <= 30; i++) { D.setTime(0.2 + i / 60); drawn(); }
  return { fps, ms: (performance.now() - t0) / 30 };
};

// Every form control and button has an accessible name.
const NAMES = function () {
  const out = [];
  for (const el of document.querySelectorAll("input, select, button")) {
    if (el.closest("[hidden]") || getComputedStyle(el).display === "none") continue;
    const name = (el.getAttribute("aria-label") || (el.labels && [...el.labels].map((l) => l.textContent).join(" ")) || el.textContent || el.title || "").trim();
    if (!name) out.push(el.outerHTML.slice(0, 80));
  }
  return out;
};

// WCAG contrast of the text tokens on the surfaces they sit on.
const CONTRAST = function () {
  const cs = getComputedStyle(document.documentElement);
  const hex = (v) => {
    const c = document.createElement("canvas").getContext("2d");
    c.fillStyle = v.trim();
    const h = c.fillStyle;
    return [1, 3, 5].map((i) => parseInt(h.slice(i, i + 2), 16));
  };
  const lum = (rgb) => { const f = (u) => { u /= 255; return u <= 0.03928 ? u / 12.92 : ((u + 0.055) / 1.055) ** 2.4; }; const [r, g, b] = rgb.map(f); return 0.2126 * r + 0.7152 * g + 0.0722 * b; };
  const ratio = (a, b) => { const [x, y] = [lum(hex(a)), lum(hex(b))].sort((p, q) => q - p); return (x + 0.05) / (y + 0.05); };
  const v = (k) => cs.getPropertyValue("--" + k);
  const pairs = [["text", "surface"], ["muted", "surface"], ["muted", "bg"], ["text", "bg"], ["accent", "surface"], ["accent", "bg"],
    ["on-accent", "accent"], ["muted", "surface-2"], ["text", "accent-soft"], ["muted", "accent-soft"], ["yes", "surface"], ["no", "surface"], ["no", "accent-soft"],
    ["muted", "canvas"], ["text", "canvas"]];
  return pairs.map(([f, b]) => ({ f, b, r: +ratio(v(f), v(b)).toFixed(2) })).filter((p) => p.r < 4.5);
};

// Links into our repository point at files that exist, and at headings that exist (GitHub's anchor slugs).
const REPO = "https://github.com/ru-arcl/robotic-networks/blob/main/";
const slug = (h) => h.trim().toLowerCase().replace(/[^\p{L}\p{N}\s_-]/gu, "").replace(/\s/g, "-");
function badRepoLink(href) {
  if (!href.startsWith(REPO)) return null;
  const [path, anchor] = href.slice(REPO.length).split("#");
  const file = join(ROOT, path);
  if (!existsSync(file)) return "missing file " + path;
  if (!anchor) return null;
  const heads = readFileSync(file, "utf8").split("\n").filter((l) => /^#{1,6} /.test(l)).map((l) => slug(l.replace(/^#+ /, "")));
  return heads.includes(anchor) ? null : "no heading #" + anchor + " in " + path;
}

// ---------- run ----------

const CASES = [
  // [strategy, n, r_comm, extra parameters, screenshot time fraction]
  [1, 200, 0.09, {}, 0.5],
  [1, 40, 0.2, { ov: "grid,assign,g0" }, 0.4],
  [1, 1000, 0.04, { rs: 0.06 }, 0.5],
  [2, 200, 0.09, { lv: "2" }, 0.5],
  [2, 150, 0.09, { lv: "3", pick: "optimal" }, 0.5],
  [2, 400, 0.3, { lv: "q5" }, 0.6],
  [3, 200, 0.09, {}, 0.3],
  [3, 10, 0.16, {}, 0.35],
  [3, 1000, 0.04, {}, 0.35],
  [3, 60, 0.16, { rs: 0.3 }, 0.1],
  [4, 200, 0.09, {}, 0.3],
  [4, 10, 0.5, {}, 0.4],
  [4, 500, 0.057, { pick: "optimal", ov: "grid,assign,legs,disc" }, 0.35],
  [4, 200, 0.09, { rs: 0.25 }, 0.4],
  [5, 200, 0.09, {}, 0.35],
  [5, 1000, 0.04, {}, 0.45],
  [5, 100, 0.16, { rs: 0.2, pick: "optimal" }, 0.9],
];

const rows = [];
const phrases = new Set();
const links = new Set();
const failures = [];
const fail = (s) => failures.push(s);
let status = 0;
try {
  mkdirSync(SHOTS, { recursive: true });
  await Promise.all(["Page.enable", "Runtime.enable", "Log.enable", "Network.enable"].map((m) => send(m)));
  await viewport(1280, 900);
  await scheme("light");
  await open();
  const st0 = await js("RoboticNetworksDemo.state");
  if (st0.s !== 4 || st0.n !== 200 || st0.r !== 0.09 || st0.seed !== 1) fail("defaults: " + JSON.stringify(st0));

  for (const [s, n, r, extra, tf] of CASES) {
    const params = Object.assign({ s, n, r, seed: 1, pick: "first", rs: null, ov: "grid,assign,legs" }, extra);
    const t0 = Date.now();
    await js(`RoboticNetworksDemo.setParams(${JSON.stringify(params)})`);
    const ms = Date.now() - t0;
    const res = await call(CHECK_PLAN);
    await js(`RoboticNetworksDemo.setTime(${tf})`);
    const tag = `s${s}-n${n}-r${r}` + (extra.rs ? `-rs${extra.rs}` : "") + (extra.lv ? `-lv${extra.lv}` : "") + (extra.pick ? "-" + extra.pick : "");
    await js("window.scrollTo(0, 0)");
    await shot("desk-" + tag);
    await sleep(300); // the URL is written after a short debounce
    const q = new URLSearchParams(await js("location.search"));
    if (+q.get("s") !== s || +q.get("n") !== n || +q.get("r") !== r) res.notes.push("URL not updated: " + q.toString());
    if (Math.abs(+q.get("t") - tf) > 1e-3) res.notes.push("URL t = " + q.get("t") + ", expected " + tf);
    const m = res.m || {};
    rows.push({ tag, ms, D: m.D, Dstar: m.Dstar, ratio: m.ratio, T: m.T, dur: m.duration, counts: res.counts, ok: res.notes.length === 0 });
    res.notes.forEach((x) => fail(tag + ": " + x));
    (res.seen || []).forEach((x) => phrases.add(x));
    (res.links || []).forEach((x) => links.add(x));
  }
  // the sampled phase lines include the pause before a relay leaves (and are checked above)
  if (![...phrases].some((x) => /sets out at t = #/.test(x))) fail("no phase line names the next departure: " + [...phrases].join(" / "));
  for (const href of links) { const bad = badRepoLink(href); if (bad) fail("link " + href + ": " + bad); }
  if (![...links].some((x) => x.includes("docs/notes/01-rendezvous-protocol.md#"))) fail("no bound note links to our notes");

  // Drawing speed with n = 1000 and every overlay on (G(0) at r_comm = 0.5 has 234,462 edges).
  const perf = [];
  for (const [s, r] of [[5, 0.04], [3, 0.04], [1, 0.5]]) {
    await open(`?s=${s}&n=1000&r=${r}&seed=2&ov=grid,assign,legs,disc,g0&t=0.3`);
    const { fps, ms } = await call(FRAME_SPEED);
    perf.push(`S${s} r=${r}: ${ms.toFixed(1)} ms, ${fps.toFixed(0)} fps`);
    if (ms > 200 || fps < 5) fail(`drawing S${s} n=1000 r=${r}: ${ms.toFixed(0)} ms per frame, ${fps.toFixed(1)} frames/s in playback`);
    if (s === 1) await shot("desk-s1-n1000-r0.5-all-overlays");
  }
  console.log("drawing, n = 1000, all overlays (time per drawn frame, playback rate): " + perf.join("; "));

  // Without reduced motion the page plays on load; with it, it waits for Play.
  await scheme("light", "no-preference");
  await open("?s=3&n=100&r=0.16");
  await sleep(400);
  const auto = await js("RoboticNetworksDemo.state");
  if (!auto.playing || !(auto.time > 0)) fail("no autoplay on load: " + JSON.stringify({ playing: auto.playing, time: auto.time }));
  await scheme("light");

  // Playback through the buttons and keys.
  await open("?s=4&n=200&r=0.09&seed=1");
  {
    const t0 = await js("RoboticNetworksDemo.state.time");
    if (t0 !== 0) fail("reduced motion: the page should not autoplay (t = " + t0 + ")");
    await click("#play");
    await sleep(600);
    const a = await js("RoboticNetworksDemo.state");
    if (!a.playing || !(a.time > 0)) fail("Play did not start playback: " + JSON.stringify({ playing: a.playing, time: a.time }));
    if ((await js("document.getElementById('play').getAttribute('aria-label')")) !== "Pause") fail("play button not relabelled Pause");
    await click("#play");
    const b = await js("RoboticNetworksDemo.state");
    await sleep(300);
    const b2 = await js("RoboticNetworksDemo.state");
    if (b.playing || b2.time !== b.time) fail("Pause did not stop playback");
    await js("document.getElementById('speed').value = '16'; document.getElementById('speed').dispatchEvent(new Event('change'))");
    await click("#restart");
    await sleep(200);
    const c = await js("RoboticNetworksDemo.state");
    if (!c.playing || c.speed !== 16) fail("Restart at 16x: " + JSON.stringify({ playing: c.playing, speed: c.speed }));
    await sleep(1600);
    const d = await js("({ s: RoboticNetworksDemo.state, dur: RoboticNetworksDemo.model.duration, counts: RoboticNetworksDemo.counts() })");
    if (d.s.playing || Math.abs(d.s.time - d.dur) > 1e-9 || d.counts[3] !== 200) fail("16x playback did not end with everyone arrived: " + JSON.stringify(d.counts));
    await js("document.activeElement.blur()");
    await press(" ");
    await sleep(150);
    if (!(await js("RoboticNetworksDemo.state.playing"))) fail("Space did not start playback");
    await press(" ");
    if (await js("RoboticNetworksDemo.state.playing")) fail("Space did not pause");
    await js("RoboticNetworksDemo.setTime(0.6)");
    await press("r");
    await sleep(50);
    const e = await js("RoboticNetworksDemo.state");
    if (!e.playing || e.time > 0.3) fail("R did not restart: " + JSON.stringify({ playing: e.playing, time: e.time }));
    await js("RoboticNetworksDemo.pause()");
    // the scrubber
    await js("(() => { const s = document.getElementById('scrub'); s.value = '500'; s.dispatchEvent(new Event('input')); s.dispatchEvent(new Event('change')); })()");
    const f = await js("({ t: RoboticNetworksDemo.state.time, d: RoboticNetworksDemo.model.duration, txt: document.getElementById('time').textContent })");
    if (Math.abs(f.t / f.d - 0.5) > 1e-9 || !f.txt.includes(f.t.toFixed(2))) fail("scrubber to 50%: " + JSON.stringify(f));
    // the timeline by keyboard: arrows step 1% of the plan (Shift: 0.1%), Space and R work there too
    const frac = "RoboticNetworksDemo.state.time / RoboticNetworksDemo.model.duration";
    await js("RoboticNetworksDemo.setTime(0.3); document.getElementById('scrub').focus()");
    await press("ArrowRight");
    const k1 = await js(frac);
    await press("ArrowLeft", 8);
    const k2 = await js(frac);
    if (Math.abs(k1 - 0.31) > 1e-9 || Math.abs(k2 - 0.309) > 1e-9) fail("arrow keys on the timeline: 0.3 -> " + k1 + " -> " + k2);
    await press(" ");
    await sleep(150);
    const k3 = await js("RoboticNetworksDemo.state.playing");
    await press(" ");
    const k4 = await js("RoboticNetworksDemo.state.playing");
    if (!k3 || k4) fail("Space on the timeline: playing " + k3 + ", then " + k4);
    await js("RoboticNetworksDemo.setTime(0.6); document.getElementById('scrub').focus()");
    await press("r");
    await sleep(50);
    const k5 = await js("RoboticNetworksDemo.state");
    if (!k5.playing || k5.time > 0.3) fail("R on the timeline did not restart: " + JSON.stringify({ playing: k5.playing, time: k5.time }));
    await js("RoboticNetworksDemo.pause()");
  }

  // A focused timeline says its value about once a second while playing, not every frame; the radius readouts
  // next to their sliders are not live regions (the sliders already say their value).
  {
    await open("?s=4&n=200&r=0.09&seed=1");
    const vt = await js(`new Promise((ok) => {
      const s = document.getElementById("scrub"), D = RoboticNetworksDemo;
      let count = 0;
      new MutationObserver((l) => { count += l.length; }).observe(s, { attributes: true, attributeFilter: ["aria-valuetext"] });
      s.focus();
      D.play();
      setTimeout(() => { D.pause(); setTimeout(() => ok({ count, playing: D.state.playing, focus: document.activeElement.id,
        text: s.getAttribute("aria-valuetext"), time: D.state.time, d: D.model.duration }), 50); }, 2000);
    })`);
    const want = "t = " + vt.time.toFixed(2) + " of " + vt.d.toFixed(2);
    if (vt.count > 4 || vt.count < 2 || vt.text !== want || vt.focus !== "scrub") fail("timeline value while playing: " + JSON.stringify(vt) + ", expected 2-4 updates ending in " + want);
    const live = await js("['r-out', 'rs-out'].map((id) => document.getElementById(id).getAttribute('aria-live'))");
    if (live.join() !== "off,off") fail("radius readouts are live regions: " + live);
  }

  // "Largest assignment" is the largest problem solved: with pick 'first' a square solves min(R, T) x min(R, T).
  // The sizes were recorded from our Python package, with optimal_assignment patched to log its inputs.
  for (const [q, want] of [["?s=4&n=1000&r=0.5&seed=2", 117], ["?s=4&n=1000&r=0.5&seed=2&pick=optimal", 127],
    ["?s=5&n=1000&r=0.4&seed=2", 72], ["?s=5&n=1000&r=0.4&seed=2&pick=optimal", 73], ["?s=4&n=200&r=0.09&seed=1", 113]]) {
    await open(q);
    const got = await js("RoboticNetworksDemo.model.largest");
    if (got !== want) fail(`largest assignment for ${q}: ${got}, expected ${want}`);
  }

  // Every control, clicked as a visitor would.
  {
    const tops = [];
    for (const s of [1, 2, 3, 5, 4]) {
      await click(`input[name="strategy"][value="${s}"]`);
      const st = await js("RoboticNetworksDemo.state");
      if (st.s !== s) fail("strategy radio " + s + " gave s = " + st.s);
      tops.push(Math.round(await js("document.getElementById('stage').getBoundingClientRect().top + scrollY")));
      const legsOff = await js("document.getElementById('ov-legs').disabled");
      if (legsOff !== s < 3) fail("Relay legs toggle disabled = " + legsOff + " in Strategy " + s);
      const title = await js("document.getElementById('stage-title').textContent");
      if (!title.startsWith("Strategy " + s)) fail("title after radio " + s + ": " + title);
      const cap = await js("document.getElementById('caption').textContent");
      if (cap.length < 80) fail("short caption for Strategy " + s);
    }
    if (new Set(tops).size !== 1) fail("the canvas moves when the strategy changes: top at " + tops.join(", "));
    await click('.controls .chip[data-r="0.04"]');
    let st = await js("RoboticNetworksDemo.state");
    if (st.r !== 0.04 || (await js("RoboticNetworksDemo.model.b")) !== 36) fail("preset 0.04 did not give b = 36");
    if ((await js("document.querySelector('.controls .chip[data-r=\"0.04\"]').getAttribute('aria-pressed')")) !== "true") fail("preset chip not pressed");
    // a custom radius with b = 21: Strategy 5 explains instead of failing
    await click('input[name="strategy"][value="5"]');
    await js("(() => { const r = document.getElementById('r-range'); r.value = '0.07'; r.dispatchEvent(new Event('input')); })()");
    await js("new Promise((r) => setTimeout(r, 250))");
    await js("RoboticNetworksDemo.whenReady()");
    const err = await js("({ plan: !!RoboticNetworksDemo.plan, notice: !document.getElementById('notice').hidden, text: document.getElementById('notice').textContent, play: document.getElementById('play').disabled, restart: document.getElementById('restart').disabled, note: document.getElementById('s5-note').textContent })");
    if (err.plan || !err.notice || !/perfect square/.test(err.text) || !/b = 21/.test(err.text) || !err.play || !err.restart) fail("Strategy 5 with b = 21: " + JSON.stringify(err));
    if (!/perfect square/.test(err.note)) fail("Strategy 5 radio does not say it needs a square b: " + err.note);
    await shot("desk-s5-not-square");
    await click('#notice .chip[data-r="0.057"]');
    st = await js("RoboticNetworksDemo.state");
    if (st.r !== 0.057 || !(await js("!!RoboticNetworksDemo.plan")) || !(await js("document.getElementById('notice').hidden")) ||
      (await js("document.getElementById('restart').disabled"))) fail("notice preset did not restore Strategy 5");
    // by keyboard: focus stays on the same radius in the controls when the notice goes away
    await js("RoboticNetworksDemo.setParams({ r: 0.07 })");
    await js("document.querySelector('#notice .chip[data-r=\"0.16\"]').focus()");
    await press("Enter");
    await js("RoboticNetworksDemo.whenReady()");
    const foc = await js("({ r: RoboticNetworksDemo.state.r, plan: !!RoboticNetworksDemo.plan, focus: document.activeElement.matches('.controls .chip[data-r=\"0.16\"]') })");
    if (foc.r !== 0.16 || !foc.plan || !foc.focus) fail("Enter on a notice chip: " + JSON.stringify(foc));
    await js("RoboticNetworksDemo.setParams({ r: 0.057 })");
    // levels: three levels only when b is a square
    await click('input[name="strategy"][value="2"]');
    const lv = await js("({ dis: document.getElementById('levels').disabled, three: document.querySelector('#levels option[value=\"3\"]').disabled })");
    if (lv.dis || lv.three) fail("levels select at b = 25: " + JSON.stringify(lv));
    await js("(() => { const s = document.getElementById('levels'); s.value = 'q4'; s.dispatchEvent(new Event('change')); })()");
    await js("RoboticNetworksDemo.whenReady()");
    if ((await js("RoboticNetworksDemo.plan.meta.levels.join()")) !== "1,2,4,8") fail("quad-tree h = 4 not applied");
    if (!(await js("document.querySelector('input[name=sense][value=finite]').disabled"))) fail("sensing not disabled for Strategy 2");
    await click('input[name="pick"][value="optimal"]');
    if ((await js("RoboticNetworksDemo.plan.meta.pick")) !== "optimal") fail("pick radio not applied");
    await click('input[name="strategy"][value="3"]');
    if (!(await js("document.querySelector('input[name=pick][value=first]').disabled"))) fail("pick not disabled for Strategy 3");
    await click('input[name="sense"][value="finite"]');
    st = await js("RoboticNetworksDemo.state");
    if (st.rs === null || !(await js("RoboticNetworksDemo.metrics().sweep > 0"))) fail("finite sensing did not add the sweep");
    await js("RoboticNetworksDemo.setTime(0.05)");
    await shot("desk-s3-sweep");
    await click('input[name="sense"][value="global"]');
    if ((await js("RoboticNetworksDemo.state.rs")) !== null) fail("global sensing not restored");
    // n, seed and a new instance
    await js("(() => { const e = document.getElementById('n-num'); e.value = '333'; e.dispatchEvent(new Event('change')); })()");
    await js("RoboticNetworksDemo.whenReady()");
    if ((await js("RoboticNetworksDemo.plan.n")) !== 333) fail("n box did not apply");
    const seed0 = await js("RoboticNetworksDemo.state.seed");
    await click("#new-instance");
    const seed1 = await js("RoboticNetworksDemo.state.seed");
    if (seed1 === seed0 || (await js("+document.getElementById('seed').value")) !== seed1) fail("new instance kept seed " + seed0);
    // overlays
    for (const k of ["grid", "assign", "legs", "disc", "g0"]) {
      const before = await js(`RoboticNetworksDemo.state.ov.${k}`);
      await click("#ov-" + k);
      const after = await js(`RoboticNetworksDemo.state.ov.${k}`);
      if (after === before) fail("overlay " + k + " did not toggle");
    }
    await js("RoboticNetworksDemo.setTime(0.4)");
    await shot("desk-overlays-flipped");
    // keyboard reach: Tab visits every enabled control (Strategy 2 enables the hierarchy menu)
    await js("RoboticNetworksDemo.setParams({ s: 2 })");
    await js("document.activeElement.blur(); window.scrollTo(0, 0)");
    const seen = new Set();
    for (let i = 0; i < 60; i++) {
      await press("Tab");
      seen.add(await js("(() => { const a = document.activeElement; return a ? (a.id || a.name || a.className || a.tagName) : ''; })()"));
    }
    for (const id of ["play", "restart", "scrub", "speed", "strategy", "n-range", "n-num", "r-range", "seed", "new-instance", "levels", "ov-grid", "ov-g0", "theme"]) {
      if (!seen.has(id)) fail("Tab never reaches " + id);
    }
    const unnamed = await call(NAMES);
    unnamed.forEach((x) => fail("control without an accessible name: " + x));
  }

  // With finite sensing the sweep plays faster, so that the relays come within reach at 1x.
  {
    await open("?s=4&n=200&r=0.09&rs=0.25");
    await js("RoboticNetworksDemo.play()");
    await sleep(500);
    const sw = await js("({ t: RoboticNetworksDemo.state.time, boost: RoboticNetworksDemo.model.sweep.boost, txt: document.getElementById('time').textContent })");
    await js("RoboticNetworksDemo.pause()");
    if (!(sw.boost > 1) || !(sw.t > 0.25) || !/sweep at \d+× speed/.test(sw.txt)) fail("sweep playback: " + JSON.stringify(sw)); // 1x alone: 0.1 in 0.5 s
  }

  // The bound note's "try n = 1000" link: the ratio falls with n, and focus stays on the n slider.
  {
    await open("?s=3&n=200&r=0.09&seed=1");
    const r0 = await js("RoboticNetworksDemo.metrics().ratio");
    await click("#bound-note button[data-n]");
    const tn = await js("({ n: RoboticNetworksDemo.state.n, ratio: RoboticNetworksDemo.metrics().ratio, focus: document.activeElement.id })");
    if (tn.n !== 1000 || !(tn.ratio < r0) || tn.focus !== "n-range") fail("try n = 1000: " + JSON.stringify(tn) + ", ratio at n = 200: " + r0);
  }

  // URL round trip: a shared link restores the view.
  {
    await open("?s=5&n=300&r=0.057&seed=7&pick=optimal&t=0.5&ov=grid,legs&speed=4");
    const a = await js("({ st: RoboticNetworksDemo.state, d: RoboticNetworksDemo.model.duration, b: RoboticNetworksDemo.model.b, ov: ['grid','assign','legs','disc','g0'].map((k) => document.getElementById('ov-' + k).checked), sp: document.getElementById('speed').value })");
    const ok = a.st.s === 5 && a.st.n === 300 && a.st.r === 0.057 && a.st.seed === 7 && a.st.pick === "optimal" && a.b === 25 &&
      Math.abs(a.st.time / a.d - 0.5) < 1e-9 && !a.st.playing && a.ov.join() === "true,false,true,false,false" && a.sp === "4";
    if (!ok) fail("URL round trip: " + JSON.stringify(a));
    await shot("desk-url-s5");
    await open("?s=9&n=5000&r=7&seed=-3&pick=x&lv=zz&rs=abc&t=4&ov=&speed=3");
    const c = await js("RoboticNetworksDemo.state");
    if (c.s !== 5 || c.n !== 1000 || c.r !== 0.5 || c.seed !== 0 || c.pick !== "first") fail("bad URL values not clamped: " + JSON.stringify(c));
  }

  // Contrast of text tokens, light and dark.
  for (const th of ["light", "dark"]) {
    await open("?theme=" + th);
    const low = await call(CONTRAST);
    low.forEach((p) => fail(`${th}: contrast ${p.f} on ${p.b} is ${p.r}:1 (< 4.5)`));
  }

  // Dark theme: explicit and from the system preference; light wins over a dark system.
  {
    const dark = [["?theme=dark&s=4&n=200&r=0.09&t=0.3", "light", true], ["?s=3&n=200&r=0.09&t=0.45", "dark", true],
      ["?s=1&n=200&r=0.09&t=0.5&ov=grid,assign,g0", "dark", true], ["?s=2&n=200&lv=q3&t=0.5&theme=dark", "light", true],
      ["?s=5&n=200&r=0.09&t=0.4&theme=light", "dark", false]];
    for (const [q, sys, isDark] of dark) {
      await scheme(sys);
      await open(q);
      const bg = await js("getComputedStyle(document.body).backgroundColor");
      const px = await js(`(() => { const cv = document.getElementById("stage"), c = document.createElement("canvas"); c.width = c.height = 4;
        const g = c.getContext("2d", { willReadFrequently: true }); g.drawImage(cv, 0, 0); return Array.from(g.getImageData(2, 2, 1, 1).data.slice(0, 3)); })()`);
      const darkBg = bg === "rgb(15, 15, 14)", darkPx = px[0] < 60;
      if (darkBg !== isDark || darkPx !== isDark) fail(`theme ${q} (system ${sys}): body ${bg}, canvas ${px}`);
      await shot(`${isDark ? "dark" : "light"}-${q.match(/s=(\d)/)[1]}-sys-${sys}`);
    }
    await scheme("light");
    await open("?s=4");
    await click("#theme");
    const t1 = await js("[document.documentElement.getAttribute('data-theme'), document.getElementById('theme').getAttribute('aria-label')]");
    await click("#theme");
    const t2 = await js("[document.documentElement.getAttribute('data-theme'), new URLSearchParams(location.search).get('theme')]");
    await click("#theme");
    const t3 = await js("document.documentElement.getAttribute('data-theme')");
    if (t1[0] !== "light" || t1[1] !== "Theme: light" || t2[0] !== "dark" || t2[1] !== "dark" || t3 !== null) fail("theme button cycle: " + JSON.stringify([t1, t2, t3]));
  }

  // Laptop and tablet screens: the canvas, legend, play bar and phase line fit in the first screen; where the
  // metrics card is below the controls (up to 1180 px), so does a line with D_n / D*_n.
  for (const [w, h] of [[1280, 689], [1366, 657], [1440, 789], [1536, 730], [1920, 955], [1180, 820], [1100, 700], [1024, 768], [768, 1024]]) {
    await viewport(w, h);
    for (const s of [1, 4, 5]) {
      await open(`?s=${s}&n=200&r=0.09&t=0.3`);
      const r = await js(`({ phase: document.getElementById('phase').getBoundingClientRect().bottom, vh: innerHeight, sw: document.documentElement.scrollWidth,
        result: document.getElementById('result').getBoundingClientRect().bottom, shown: getComputedStyle(document.getElementById('result')).display !== 'none',
        text: document.getElementById('result').textContent, ratio: RoboticNetworksDemo.metrics().ratio.toFixed(3) })`);
      if (r.phase > r.vh + 0.5 || r.sw > w) fail(`${w}x${h} Strategy ${s}: phase line ends at ${r.phase} (screen ${r.vh}), scrollWidth ${r.sw}`);
      if (r.shown !== (w <= 1180) || (r.shown && (r.result > r.vh + 0.5 || !r.text.includes("= " + r.ratio)))) fail(`${w}x${h} Strategy ${s}: result line ${JSON.stringify(r)}`);
    }
  }
  await viewport(1280, 900);

  // Forced colours (Windows high contrast): the colour key and the pressed radius stay visible.
  {
    await send("Emulation.setEmulatedMedia", { features: [{ name: "forced-colors", value: "active" }, { name: "prefers-reduced-motion", value: "reduce" }] });
    await open("?s=4&n=200&r=0.09&t=0.3");
    const fc = await js(`(() => { const cs = (sel) => getComputedStyle(document.querySelector(sel));
      return { forced: matchMedia("(forced-colors: active)").matches, page: getComputedStyle(document.body).backgroundColor,
        sw: [".sw.wait", ".sw.relay", ".sw.drive", ".sw.arrive", ".sw.arrow", ".sw.line"].map((s) => cs(s).backgroundColor),
        on: cs('.controls .chip[data-r="0.09"]').outlineStyle, off: cs('.controls .chip[data-r="0.16"]').outlineStyle,
        selects: ["#speed", "#levels"].map((s) => cs(s).appearance) }; })()`);
    if (fc.forced && (fc.sw.some((c) => c === fc.page) || new Set(fc.sw.slice(0, 4)).size !== 4 || fc.on === fc.off ||
      fc.selects.includes("none"))) fail("forced colours: " + JSON.stringify(fc));
    if (fc.forced) await shot("forced-colors");
    await scheme("light");
  }

  // Phone widths: one column, controls under the canvas, no horizontal scroll.
  for (const [w, q] of [[360, "?s=4&n=200&r=0.09&t=0.3"], [360, "?s=1&n=40&r=0.2&t=0.5&theme=dark&ov=grid,assign,g0"],
    [360, "?s=5&n=200&r=0.09&t=0.35"], [390, "?s=3&n=200&r=0.09&rs=0.25&t=0.1"], [360, "?s=2&n=150&r=0.09&lv=3&t=0.5"]]) {
    await viewport(w, 740, true);
    await open(q);
    const lay = await call(LAYOUT);
    const tag = `phone${w}-s${q.match(/s=(\d)/)[1]}`;
    if (lay.scrollWidth > w) fail(`${tag}: scrollWidth ${lay.scrollWidth} (${lay.overflow.join(" ")})`);
    if (lay.overflow.length) fail(`${tag}: elements past the right edge: ${lay.overflow.join(" ")}`);
    if (!(lay.controls.top >= lay.canvas.bottom)) fail(`${tag}: controls (top ${lay.controls.top}) not under the canvas (bottom ${lay.canvas.bottom})`);
    if (!(lay.result.top > lay.canvas.bottom && lay.result.bottom < lay.controls.top && lay.result.width > 0)) fail(`${tag}: no result line between the canvas and the controls`);
    if (lay.canvas.width > w - 20 || lay.canvas.width < w - 70) fail(`${tag}: canvas ${lay.canvas.width}px wide`);
    await shot(tag);
    await viewport(w, lay.height, true);
    await shot(tag + "-full");
  }

  // Tablet / small laptop: two columns, no horizontal scroll.
  for (const w of [960, 1100]) {
    await viewport(w, 900);
    await open("?s=4&n=200&r=0.09&t=0.3");
    const lay = await call(LAYOUT);
    if (lay.scrollWidth > lay.clientWidth) fail(`${w}: scrollWidth ${lay.scrollWidth} (${lay.overflow.join(" ")})`);
    await shot("w" + w);
  }

  // Stage-only view used for the README GIF.
  {
    await viewport(720, 820);
    await open("?s=4&n=200&r=0.09&seed=1&t=0.3&ui=stage&theme=light");
    const st = await js(`(() => { const vis = (s) => { const e = document.querySelector(s); return !!e && getComputedStyle(e).display !== "none"; };
      return { controls: vis(".controls"), metrics: vis(".metrics"), play: vis(".playbar"), head: vis(".site"), result: vis("#result"),
        w: document.getElementById("stage").getBoundingClientRect().width, phase: document.getElementById("phase").textContent }; })()`);
    if (st.controls || st.metrics || st.play || st.head || st.result || st.w !== 640 || !/^t = /.test(st.phase)) fail("ui=stage: " + JSON.stringify(st));
    await shot("stage-s4");
  }
} catch (err) {
  fail("driver: " + (err && err.stack || err));
}

// ---------- report ----------

const fmt = (x, d = 3) => (typeof x === "number" ? x.toFixed(d) : String(x));
const head = ["case", "ms", "D_n", "D*_n", "ratio", "T_n", "duration", "mid counts w/r/d/a", "result"];
const body = rows.map((r) => [r.tag, String(r.ms), fmt(r.D), fmt(r.Dstar), fmt(r.ratio), fmt(r.T, 1), fmt(r.dur), (r.counts || []).join("/"), r.ok ? "PASS" : "FAIL"]);
const widths = head.map((h, i) => Math.max(h.length, ...body.map((b) => b[i].length)));
const line = (cells) => cells.map((c, i) => c.padEnd(widths[i])).join("  ");
console.log(line(head));
console.log(widths.map((w) => "-".repeat(w)).join("  "));
body.forEach((b) => console.log(line(b)));
console.log(`\n${shots.length} screenshots in ${SHOTS}`);
if (problems.length) console.log("\nPage problems:\n  " + [...new Set(problems)].join("\n  "));
if (failures.length) console.log("\nFailures:\n  " + failures.join("\n  "));
status = problems.length || failures.length ? 1 : 0;
console.log(`\n${status ? "FAILED" : "PASSED"}: ${rows.filter((r) => r.ok).length}/${rows.length} cases, ${problems.length} page problems, ${failures.length} failures`);
ws.close();
shutdown(status);
