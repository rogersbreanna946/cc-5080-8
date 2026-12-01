// Constraint solver.
//
// Strategy (per conflict group, chosen by measured cost, not at random):
//   A. detour  - insert one or more waypoints into the offending object's
//                path on the conflicting interval, then re-fit with monotone
//                cubic. Cost = integrated area between authored and solved path.
//   B. retiming- locally shift the object's own time over the conflict window,
//                changing the object-time curve smoothly (edges preserved).
// Both leave locked windows untouched (enforced by weight and re-verified).
// If neither candidate produces a constraint-clean result, the solver returns
// the best attempt plus the residual report; it never reports success.
//
// All corrections become functions of time (per-object adjustment channels),
// so the authored document stays editable: the solver composes ON TOP of the
// authored keyframes rather than replacing them.

import { makeChannel, addChannels, composeWarpOffsets } from './motion.mjs';
import { normalizeConstraints, evalConstraint, verifyScene, lockWindowsOf } from './verify.mjs';
import { setAdjustments, worldPose, worldPoly, anchorPointInRect, intrinsicSize } from './scene.mjs';

const EPS_MIN = 0.35; // solver aims for this much clearance beyond the requested gap

function aabbGapSat(A, B) {
  // signed clearance of two convex polys (max separation axis), positive apart
  let best = -Infinity;
  const axes = [];
  const addAxes = (P) => {
    for (let i = 0; i < P.length; i++) {
      const [x1, y1] = P[i], [x2, y2] = P[(i + 1) % P.length];
      const ex = x2 - x1, ey = y2 - y1, l = Math.hypot(ex, ey);
      if (l > 1e-9) axes.push([-ey / l, ex / l]);
    }
  };
  addAxes(A); addAxes(B);
  let minOv = Infinity;
  for (const [ax, ay] of axes) {
    let amin = Infinity, amax = -Infinity, bmin = Infinity, bmax = -Infinity;
    for (const [x, y] of A) { const s = x * ax + y * ay; amin = Math.min(amin, s); amax = Math.max(amax, s); }
    for (const [x, y] of B) { const s = x * ax + y * ay; bmin = Math.min(bmin, s); bmax = Math.max(bmax, s); }
    minOv = Math.min(minOv, Math.min(amax, bmax) - Math.max(amin, bmin));
  }
  best = Number.isFinite(minOv) ? -minOv : 0;
  return best;
}

function overlapAreaSat(A, B) {
  // approximate overlap area from the SAT penetration on the two object axes
  let best = Infinity, axesInfo = null;
  const axes = [];
  const addAxes = (P) => {
    for (let i = 0; i < P.length; i++) {
      const [x1, y1] = P[i], [x2, y2] = P[(i + 1) % P.length];
      const ex = x2 - x1, ey = y2 - y1, l = Math.hypot(ex, ey);
      if (l > 1e-9) axes.push([-ey / l, ex / l]);
    }
  };
  addAxes(A); addAxes(B);
  for (const [ax, ay] of axes) {
    let amin = Infinity, amax = -Infinity, bmin = Infinity, bmax = -Infinity;
    for (const [x, y] of A) { const s = x * ax + y * ay; amin = Math.min(amin, s); amax = Math.max(amax, s); }
    for (const [x, y] of B) { const s = x * ax + y * ay; bmin = Math.min(bmin, s); bmax = Math.max(bmax, s); }
    const ov = Math.min(amax, bmax) - Math.max(amin, bmin);
    if (ov < best) { best = ov; axesInfo = [ax, ay]; }
  }
  if (best <= 0) return { area: 0, axis: axesInfo };
  // pen on the second axis as a rough width
  return { area: best * best, axis: axesInfo };
}

// Debug logging is environment-gated; guard for the browser where `process`
// does not exist.
const DEBUG = typeof process !== 'undefined' && process.env && process.env.SOLVER_DEBUG;

// ---------------------------------------------------------------------------
// Correction curve helpers

// Fit a correction that is exactly zero outside [t0,t1] and `amounts` at
// listed times, using a smooth (cosine-windowed) bump so edges are C1.
function bumpCurve(t0, t1, points) {
  // points: interior samples; boundary value is forced to 0 so locked
  // endpoints are never perturbed.
  if (t1 - t0 <= 1e-6) return null;
  const eps = Math.min(1e-4, (t1 - t0) / 4);
  const interior = points
    .filter((p) => p.t > t0 + 1e-9 && p.t < t1 - 1e-9)
    .map((p) => ({ t: Math.max(t0 + eps, Math.min(t1 - eps, p.t)), v: p.v }));
  if (!interior.length) return null;
  const keys = [{ t: t0, v: 0 }, ...interior, { t: t1, v: 0 }].sort((a, b) => a.t - b.t);
  return makeChannel(keys, 0);
}

// ---------------------------------------------------------------------------
// Candidate construction

function cloneAdjMap(adj) {
  const m = new Map();
  for (const [k, v] of adj) m.set(k, { ...v });
  return m;
}

function emptyAdj() {
  return new Map();
}

// Directional push for constraints whose violation is a single signed axis:
// order (B before A along x/y) and inside-frame (all four frame edges).
// Returns the unit push direction and distance needed at time t.
function requiredPush(scene, c, mover, t) {
  const eps = 0.25;
  if (c.type === 'order') {
    const A = c.a === 'frame' ? frameAabb(scene, t) : worldPoly(scene, c.a, t);
    const B = c.b === 'frame' ? frameAabb(scene, t) : worldPoly(scene, c.b, t);
    const gap = c.gap ?? 0;
    if (c.axis === 'x') {
      // before: mover (a) must satisfy A.x1 <= B.x0 - gap
      const aMax = polyMax(A, 0), bMin = polyMin(B, 0);
      const need = (aMax - (bMin - gap));
      if (c.a === mover) return { dx: -Math.max(need, 0) - eps, dy: 0, need };
      return { dx: Math.max(need, 0) + eps, dy: 0, need };
    }
    const aMax = polyMax(A, 1), bMin = polyMin(B, 1);
    const need = (aMax - (bMin - gap));
    if (c.a === mover) return { dx: 0, dy: -Math.max(need, 0) - eps, need };
    return { dx: 0, dy: Math.max(need, 0) + eps, need };
  }
  if (c.type === 'inside-frame') {
    const f = scene.frame.valueAt(t);
    const m = c.margin ?? 0;
    const P = worldPoly(scene, mover, t);
    const x0 = polyMin(P, 0), x1 = polyMax(P, 0), y0 = polyMin(P, 1), y1 = polyMax(P, 1);
    const left = (x0 - (-f.w / 2 + m)), right = ((f.w / 2 - m) - x1);
    const top = (y0 - (-f.h / 2 + m)), bottom = ((f.h / 2 - m) - y1);
    const list = [
      { dx: -left - eps, dy: 0 }, { dx: right + eps, dy: 0 },
      { dx: 0, dy: -top - eps }, { dx: 0, dy: bottom + eps },
    ];
    // choose the smallest correction that fixes the worst violation
    let worst = null, worstVal = Infinity;
    for (const cand of list) {
      const v = Math.hypot(cand.dx, cand.dy);
      if (v < worstVal) { worstVal = v; worst = cand; }
    }
    return { ...worst, need: worstVal };
  }
  return null;
}

function polyMin(P, axis) {
  let m = Infinity;
  for (const p of P) {
    const v = Array.isArray(p) ? p[axis] : (axis === 0 ? p.x0 : p.y0);
    m = Math.min(m, v);
  }
  return m;
}
function polyMax(P, axis) {
  let m = -Infinity;
  for (const p of P) {
    const v = Array.isArray(p) ? p[axis] : (axis === 0 ? p.x1 : p.y1);
    m = Math.max(m, v);
  }
  return m;
}
function frameAabb(scene, t) {
  const { w, h } = scene.frame.valueAt(t);
  return { x0: -w / 2, y0: -h / 2, x1: w / 2, y1: h / 2 };
}

// Build a detour: a fixed displacement vector, faded in and out by a smooth
// envelope, that clears the blocker for the whole encounter. The envelope is
// flat across the measured penetration span and smoothly zero at the widened
// edges, so locked endpoints and the rest of the path are untouched. The
// magnitude is found by doubling + bisection *against the real envelope*, so
// the applied correction cannot be weaker than the checked one.
export function detourCandidate(scene, adj, c, conflictTimes, sign, mode) {
  const { mover, blocker } = c;
  const CC = c.constraint || c;
  setAdjustments(scene, adj);

  // 1. measure where the constraint is actually violated now
  const G = 240;
  let penStart = Infinity, penEnd = -Infinity;
  for (let i = 0; i <= G; i++) {
    const t = (scene.duration * i) / G;
    const v = evalConstraintAt(scene, CC, mover, blocker, t);
    if (v < 0) { penStart = Math.min(penStart, t); penEnd = Math.max(penEnd, t); }
  }
  if (!(penStart < penEnd)) {
    // no overlap right now: use the given conflict times
    const ts = conflictTimes.map((x) => (typeof x === 'number' ? x : x.t));
    penStart = Math.min(...ts); penEnd = Math.max(...ts);
  }
  const fade = Math.max(0.06, encounterDuration(scene, mover, blocker));
  const t0 = Math.max(0, penStart - fade);
  const t1 = Math.min(scene.duration, penEnd + fade);
  if (t1 - t0 < 1e-4) return null;

  const env = (t) => {
    if (t <= t0 || t >= t1) return 0;
    if (t >= penStart && t <= penEnd) return 1;
    const w = t < penStart
      ? smoothstep((t - t0) / Math.max(1e-6, penStart - t0))
      : smoothstep((t1 - t) / Math.max(1e-6, t1 - penEnd));
    return w;
  };

  // 2. candidate directions
  const dirs = [];
  if (mode === 'axis') {
    const push = requiredPush(scene, CC, mover, (penStart + penEnd) / 2);
    if (push && Math.hypot(push.dx, push.dy) > 1e-6) {
      const l = Math.hypot(push.dx, push.dy);
      dirs.push([push.dx / l, push.dy / l]);
    }
  }
  {
    const tm = clampNum((penStart + penEnd) / 2, 0, scene.duration);
    const A = worldPoly(scene, mover, tm);
    const B = blocker === 'frame' ? framePoly(scene, tm) : worldPoly(scene, blocker, tm);
    const { axis } = overlapAreaSat(A, B);
    const ca = centerOf(A), cb = centerOf(B);
    let ax = axis ? axis[0] : 0, ay = axis ? axis[1] : -1;
    const dotp = (ca[0] - cb[0]) * ax + (ca[1] - cb[1]) * ay;
    if (dotp < 0 || (Math.abs(dotp) < 1e-6 && ay > 0)) { ax = -ax; ay = -ay; }
    dirs.push([ax, ay]);
  }
  {
    const tm = clampNum((penStart + penEnd) / 2, 0, scene.duration);
    const o = scene.byId.get(mover);
    let vx = o.x.derivativeAt(tm), vy = o.y.derivativeAt(tm);
    if (blocker !== 'frame' && scene.byId.has(blocker)) {
      const b = scene.byId.get(blocker);
      vx -= b.x.derivativeAt(tm); vy -= b.y.derivativeAt(tm);
    }
    const l = Math.hypot(vx, vy);
    if (l > 1e-6) dirs.push([-vy / l, vx / l], [vy / l, -vx / l]);
  }

  // 3. magnitude search against the real envelope
  const sampleT = [];
  const M = 120;
  for (let i = 0; i <= M; i++) sampleT.push(t0 + ((t1 - t0) * i) / M);

  // A correction is a list of [ux,uy,mag] terms summed with independent
  // envelopes. Search: first single directions; then compose pairs to fix
  // secondary violations (e.g. a vertical detour that pushes into the frame).
  const vecAt = (terms, t) => {
    let x = 0, y = 0;
    for (const [ux, uy, mag, e] of terms) { const w = e(t); x += ux * mag * w; y += uy * mag * w; }
    return [x, y];
  };
  const clearsTerms = (terms) => {
    const prev = scene.adjust;
    for (const t of sampleT) {
      const [x, y] = vecAt(terms, t);
      if (Math.abs(x) < 1e-9 && Math.abs(y) < 1e-9) continue;
      const a = new Map(prev);
      const cur = a.get(mover) || {};
      a.set(mover, { ...cur, dx: addChannels(cur.dx, constChannel(x)), dy: addChannels(cur.dy, constChannel(y)) });
      setAdjustments(scene, a);
      if (evalConstraintAt(scene, CC, mover, blocker, t) < 0) { setAdjustments(scene, prev); return false; }
    }
    setAdjustments(scene, prev);
    return true;
  };

  const searchMag = (terms) => {
    // returns [mag, terms'] or null
    let hi = 1, found = false;
    for (let k = 0; k < 15; k++) {
      if (clearsTerms(terms(hi))) { found = true; break; }
      hi *= 1.6;
    }
    if (!found) return null;
    let lo = hi / 1.6;
    for (let k = 0; k < 18; k++) {
      const mid = (lo + hi) / 2;
      if (clearsTerms(terms(mid))) hi = mid; else lo = mid;
    }
    return hi * 1.03 + 0.75;
  };

  const unitDirs = [];
  const seen = new Set();
  for (const [dx, dy] of dirs) {
    for (const sgn of [1, -1]) {
      const ux = dx * sgn, uy = dy * sgn;
      const kk = ux.toFixed(3) + ',' + uy.toFixed(3);
      if (seen.has(kk)) continue;
      seen.add(kk);
      unitDirs.push([ux, uy]);
    }
  }

  // Collect term-sets: every single direction, then pairs, strongest-need
  // last. Each is verified on the constraint it targets here; the caller then
  // verifies globally and rejects ones that break neighbours.
  const termSets = [];
  for (const u of unitDirs) {
    const mag = searchMag((m) => [[u[0], u[1], m, env]]);
    if (mag != null) termSets.push({ terms: [[u[0], u[1], mag, env]], cost: mag });
  }
  for (let i = 0; i < unitDirs.length; i++) {
    for (let j = i + 1; j < unitDirs.length; j++) {
      const u1 = unitDirs[i], u2 = unitDirs[j];
      const mag = searchMag((m) => [[u1[0], u1[1], m, env], [u2[0], u2[1], m, env]]);
      if (mag != null) termSets.push({ terms: [[u1[0], u1[1], mag, env], [u2[0], u2[1], mag, env]], cost: 2 * mag });
    }
  }
  if (!termSets.length) return null;
  termSets.sort((a, b) => a.cost - b.cost);
  const bestTerms = termSets[0].terms;

  // 4. build channels from the composed envelope terms
  const keysX = [], keysY = [];
  const K = 64;
  for (let i = 0; i <= K; i++) {
    const t = t0 + ((t1 - t0) * i) / K;
    const [x, y] = vecAt(bestTerms, t);
    keysX.push({ t, v: x });
    keysY.push({ t, v: y });
  }
  const vx = bestTerms.reduce((a, tm) => a + tm[0] * tm[2], 0);
  const vy = bestTerms.reduce((a, tm) => a + tm[1] * tm[2], 0);
  const dxCurve = makeChannel([{ t: Math.max(0, t0 - 1e-6), v: 0 }, ...keysX, { t: Math.min(scene.duration, t1 + 1e-6), v: 0 }].sort((a, b) => a.t - b.t));
  const dyCurve = makeChannel([{ t: Math.max(0, t0 - 1e-6), v: 0 }, ...keysY, { t: Math.min(scene.duration, t1 + 1e-6), v: 0 }].sort((a, b) => a.t - b.t));
  const out = cloneAdjMap(adj);
  const cur = out.get(mover) || {};
  out.set(mover, { ...cur, dx: addChannels(cur.dx, dxCurve), dy: addChannels(cur.dy, dyCurve) });
  return { adj: out, win: [t0, t1], kind: 'detour', dir: `${mode}(${vx.toFixed(0)},${vy.toFixed(0)})`, _alt: termSets, _env: env, _span: [t0, t1] };
}

function buildTermsCandidate(scene, adj, c, base, ts, mover) {
  const [t0, t1] = base._span;
  const env = base._env;
  const keysX = [], keysY = [];
  const K = 64;
  for (let i = 0; i <= K; i++) {
    const t = t0 + ((t1 - t0) * i) / K;
    let x = 0, y = 0;
    for (const [ux, uy, mag] of ts.terms) { const w = mag * env(t); x += ux * w; y += uy * w; }
    keysX.push({ t, v: x }); keysY.push({ t, v: y });
  }
  const dxCurve = makeChannel([{ t: Math.max(0, t0 - 1e-6), v: 0 }, ...keysX, { t: Math.min(scene.duration, t1 + 1e-6), v: 0 }].sort((a, b) => a.t - b.t));
  const dyCurve = makeChannel([{ t: Math.max(0, t0 - 1e-6), v: 0 }, ...keysY, { t: Math.min(scene.duration, t1 + 1e-6), v: 0 }].sort((a, b) => a.t - b.t));
  const out = cloneAdjMap(adj);
  const cur = out.get(mover) || {};
  out.set(mover, { ...cur, dx: addChannels(cur.dx, dxCurve), dy: addChannels(cur.dy, dyCurve) });
  const vx = ts.terms.reduce((a, tm) => a + tm[0] * tm[2], 0);
  const vy = ts.terms.reduce((a, tm) => a + tm[1] * tm[2], 0);
  return { adj: out, win: [t0, t1], kind: 'detour', dir: `${base.dir}+`, cost: ts.cost };
}

function clampNum(v, a, b) { return v < a ? a : v > b ? b : v; }

// Turn a detour's alternative term sets into concrete adj maps, in cost order.
export function detourAlternatives(scene, adj, c, conflictTimes, sign, mode) {
  const base = detourCandidate(scene, adj, c, conflictTimes, sign, mode);
  if (!base) return [];
  if (!base._alt || base._alt.length <= 1) return [base];
  const out = [];
  const { mover } = c;
  // reconstruct window/env from the base candidate is not exposed; instead
  // re-run by rebuilding channels per term set through a small internal call
  for (const ts of base._alt.slice(0, 6)) {
    out.push(buildTermsCandidate(scene, adj, c, base, ts, mover));
  }
  return out.filter(Boolean);
}

function smoothstep(x) { x = Math.max(0, Math.min(1, x)); return x * x * (3 - 2 * x); }

// Check a full-strength displacement at every sample (candidate scoring later
// re-verifies with real channels).
export function clearsVector(scene, constraint, mover, blocker, sampleT, v) {
  const prev = scene.adjust;
  for (const t of sampleT) {
    const a = new Map(prev);
    const cur = a.get(mover) || {};
    a.set(mover, {
      ...cur,
      dx: addChannels(cur.dx, constChannel(v[0])),
      dy: addChannels(cur.dy, constChannel(v[1])),
    });
    setAdjustments(scene, a);
    const ev = evalConstraintAt(scene, constraint, mover, blocker, t);
    if (ev < 0) { setAdjustments(scene, prev); return false; }
  }
  setAdjustments(scene, prev);
  return true;
}

function constChannel(value, scene) {
  return makeChannel([{ t: 0, v: value }], value);
}

export function evalConstraintAt(scene, c, mover, blocker, t) {
  if (c.type === 'separate' || c.type === 'distance') {
    const A = worldPoly(scene, c.a, t);
    const B = c.b === 'frame' ? framePoly(scene, t) : worldPoly(scene, c.b, t);
    return aabbGapSat(A, B) - (c.gap ?? 0);
  }
  if (c.type === 'inside-frame') {
    const f = scene.frame.valueAt(t);
    const P = worldPoly(scene, mover, t);
    const m = c.margin ?? 0;
    return Math.min(polyMin(P, 0) - (-f.w / 2 + m), (f.w / 2 - m) - polyMax(P, 0), polyMin(P, 1) - (-f.h / 2 + m), (f.h / 2 - m) - polyMax(P, 1));
  }
  if (c.type === 'order') {
    const A = c.a === 'frame' ? frameAabb(scene, t) : aabbOfPoly(worldPoly(scene, c.a, t));
    const B = c.b === 'frame' ? frameAabb(scene, t) : aabbOfPoly(worldPoly(scene, c.b, t));
    const gap = c.gap ?? 0;
    if (c.axis === 'x') return c.mode === 'before' ? B.x0 - gap - A.x1 : A.x0 - gap - B.x1;
    return c.mode === 'before' ? B.y0 - gap - A.y1 : A.y0 - gap - B.y1;
  }
  return Infinity;
}

function aabbOfPoly(poly) {
  let x0 = Infinity, y0 = Infinity, x1 = -Infinity, y1 = -Infinity;
  for (const [x, y] of poly) { x0 = Math.min(x0, x); x1 = Math.max(x1, x); y0 = Math.min(y0, y); y1 = Math.max(y1, y); }
  return { x0, y0, x1, y1 };
}

function requiredDisplacement(scene, c, mover, blocker, sampleT) {
  if (c.type === 'separate' || c.type === 'distance') return (c.gap ?? 0) + 0.5;
  return 0.5;
}

// Time for the pair to close their relative distance, used to widen a detour
// so the bump does not begin inside the overlap.
function encounterDuration(scene, mover, blocker) {
  const speedAt = (obj) => {
    let v = 0;
    for (let i = 0; i <= 20; i++) {
      const t = (scene.duration * i) / 20;
      v = Math.max(v, Math.hypot(obj.x.derivativeAt(t), obj.y.derivativeAt(t)));
    }
    return v;
  };
  const o = scene.byId.get(mover);
  let v = speedAt(o);
  if (blocker && blocker !== 'frame' && scene.byId.has(blocker)) v += speedAt(scene.byId.get(blocker));
  const size = Math.max(o.wChan.maxAbsValue(0, scene.duration), o.hChan.maxAbsValue(0, scene.duration), 40);
  return v > 1e-6 ? Math.min(scene.duration * 0.25, size / v) : scene.duration * 0.12;
}

function framePoly(scene, t) {
  const { w, h } = scene.frame.valueAt(t);
  return [[-w / 2, -h / 2], [w / 2, -h / 2], [w / 2, h / 2], [-w / 2, h / 2]];
}

function minAxisOverlap(A, B, ax, ay) {
  let amin = Infinity, amax = -Infinity, bmin = Infinity, bmax = -Infinity;
  for (const [x, y] of A) { const s = x * ax + y * ay; if (s < amin) amin = s; if (s > amax) amax = s; }
  for (const [x, y] of B) { const s = x * ax + y * ay; if (s < bmin) bmin = s; if (s > bmax) bmax = s; }
  return Math.min(amax, bmax) - Math.max(amin, bmin);
}

function centerOf(P) {
  let x = 0, y = 0;
  for (const p of P) { x += p[0]; y += p[1]; }
  return [x / P.length, y / P.length];
}

function requiredClearance(scene, c) {
  const cc = c.constraint || c;
  if (cc.type === 'separate' || cc.type === 'distance') return (cc.gap ?? 0) + EPS_MIN;
  return EPS_MIN;
}



export function conflictWindow(times, duration) {
  const ts = times.map((x) => (typeof x === 'number' ? x : x.t));
  let a = Math.min(...ts), b = Math.max(...ts);
  // A crossing needs time to steer around: at least ~12% of the timeline,
  // but never so wide that it swallows a locked endpoint.
  const pad = Math.max(duration * 0.12, (b - a) * 0.75);
  a = Math.max(0, a - pad);
  b = Math.min(duration, b + pad);
  return [a, b];
}

// Local retiming candidate: delay the mover over a window so it reaches the
// conflict zone later than the blocker. The warp is an identity-plus-bump
// reparameterisation (smooth, returns to identity at window edges).
function retimeCandidate(scene, adj, c, conflictTimes, amount) {
  const mover = c.mover;
  // Retiming changes the object's *timing*, so it needs a compact window, not
  // the whole constraint span; centre on the witness times.
  const ts = conflictTimes.map((x) => (typeof x === 'number' ? x : x.t));
  const cw = conflictWindow([Math.min(...ts), Math.max(...ts)], scene.duration);
  const t0 = cw[0], t1 = cw[1];
  if (t1 - t0 < 1e-6) return null;
  const mid = (t0 + t1) / 2;
  // warp(t) = t + offset(t) with offset zero at both edges, so the endpoint
  // poses are unchanged and the object's authored motion is only re-timed
  // locally. Clamp into the authored domain to avoid extrapolation.
  const dur = scene.duration;
  // Identity at the timeline edges AND at the window edges: outside the
  // conflict window local time equals global time exactly, so locks elsewhere
  // are untouched.
  const clampV = (v) => Math.max(0, Math.min(dur, v));
  const keys = [
    { t: 0, v: 0 },
    { t: t0, v: t0 },
    { t: mid, v: mid + amount },
    { t: t1, v: t1 },
    { t: dur, v: dur },
  ].filter((k, i, arr) => i === 0 || k.t > arr[i - 1].t + 1e-9 || i === arr.length - 1);
  const warp = makeChannel(keys.map((k) => ({ t: k.t, v: clampV(k.v) })), 0);
  const out = cloneAdjMap(adj);
  const cur = out.get(mover) || {};
  const composed = composeWarpOffsets(cur.warp, warp);
  out.set(mover, { ...cur, warp: composed });
  return { adj: out, win: [t0, t1], kind: 'retime', sign: amount > 0 ? '+' : '-' };
}

// ---------------------------------------------------------------------------
// Main solve loop

export function solveScene(scene, opts = {}) {
  const constraints = opts.constraints || normalizeConstraints(scene);
  const maxPasses = opts.maxPasses ?? 12;
  const log = [];
  let adj = emptyAdj();
  const locks = lockWindowsOf(scene);
  const maxWork = opts.candidateWork ?? 40000;

  for (let pass = 0; pass < maxPasses; pass++) {
    setAdjustments(scene, adj);
    const report = verifyScene(scene, { constraints, maxDepth: opts.maxDepth ?? 14 });
    const bad = report.constraints.filter((r) => r.status !== 'satisfied');
    if (!bad.length) return finalize(scene, adj, report, log);
    // Work on the constraint with the largest residual first; it is the one
    // whose motion most needs changing.
    bad.sort((x, y) => (y.worstResidual || 0) - (x.worstResidual || 0));
    let progressed = false;

    for (const r of bad) {
      const c = constraints.find((x) => x.id === r.id);
      if (!c) continue;
      const conflict = analyzeConflict(scene, c, r);
      if (!conflict) { log.push({ constraint: c.id, skipped: 'not-solvable-by-motion' }); continue; }
      const { mover, blocker, times } = conflict;
      if (scene.byId.get(mover)?.movable === false) { log.push({ constraint: c.id, skipped: 'object-declared-fixed', mover }); continue; }
      if (!canMove(scene, mover, locks, times)) { log.push({ constraint: c.id, skipped: 'window-locked', mover, times }); continue; }
      const [winA, winB] = conflict.window;
      const baseBad = countBad(report);
      const baseSlack = r.minSlack ?? -Infinity;
      const baseResidual = report.worstResidual || 0;
      // Cost of the corrections already in force, so a no-op candidate neither
      // improves the residual nor looks cheaper than the current state.
      const baseCost = candidateCost(scene, adj, mover, winA, winB);

      const candidates = [];
      const push = (cand) => { if (cand) candidates.push(cand); };
      for (const mode of ['perp', 'axis']) {
        const base = detourCandidate(scene, adj, { mover, blocker, constraint: c }, times, 1, mode);
        if (!base) continue;
        push(base);
        // composed alternatives (two directions at once) fix cases where a
        // single push breaks a neighbour constraint
        for (let ai = 1; ai < Math.min(6, base._alt?.length || 0); ai++) {
          const alt = buildTermsCandidate(scene, adj, { mover }, base, base._alt[ai], mover);
          if (alt) push(alt);
        }
      }
      for (const sign of [+1, -1]) push(retimeCandidate(scene, adj, { mover, blocker, constraint: c }, times, sign * Math.max(0.08, (winB - winA) * 0.5)));

      let best = null;
      for (const cand of candidates) {
        setAdjustments(scene, cand.adj);
        if (locksViolated(scene, cand.adj, locks)) { if (DEBUG) log.push({ constraint: c.id, candidate: cand.kind + (cand.dir || cand.sign || ''), rejected: 'locks' }); continue; }
        const rep = verifyScene(scene, { constraints, maxDepth: opts.candidateDepth ?? 8, nodeBudget: 1500 });
        const badN = countBad(rep);
        const thisRes = rep.constraints.find((x) => x.id === r.id);
        const thisSlack = thisRes ? thisRes.minSlack : null;
        const worstResidual = rep.worstResidual || 0;
        const cost = candidateCost(scene, cand.adj, mover, winA, winB);
        const score = { badN, thisSlack: thisSlack ?? -Infinity, worstResidual, cost };
        if (DEBUG) log.push({ candEval: cand.kind + (cand.dir || cand.sign || ''), badN, worstResidual, cost: round4(cost) });
        if (!best || better2(score, best.score)) best = { cand, score, rep };
      }
      if (best && better2(best.score, { badN: baseBad, worstResidual: baseResidual, cost: baseCost })) {
        adj = best.cand.adj;
        progressed = true;
        log.push({ pass, constraint: c.id, chosen: best.cand.kind, dir: best.cand.dir ?? best.cand.sign, window: best.cand.win.map(round4), badAfter: best.score.badN, slackAfter: round4(best.score.thisSlack), cost: round4(best.score.cost) });
      } else {
        log.push({ pass, constraint: c.id, rejected: 'no-candidate-improved', best: best ? best.score : null });
      }
      setAdjustments(scene, adj);
    }
    if (!progressed) {
      const nudged = globalRetimeFallback(scene, adj, constraints, locks);
      if (nudged) { adj = nudged; log.push({ pass, fallback: 'global-retime' }); continue; }
      break;
    }
  }
  setAdjustments(scene, adj);
  const report = verifyScene(scene, { constraints, maxDepth: 16 });
  return finalize(scene, adj, report, log);
}

// Candidate ranking: fewer violated constraints, then smaller worst residual,
// then lower bend cost. A candidate must beat the current state on badN or
// worstResidual to be accepted.
function better2(a, b) {
  if (a.badN !== b.badN) return a.badN < b.badN;
  if (a.worstResidual < b.worstResidual - 0.5) return true;
  if (a.worstResidual > b.worstResidual + 0.5) return false;
  return a.cost < b.cost;
}

function globalRetimeFallback(scene, adj, constraints, locks) {
  // Nudge every still-violating non-locked object by a small time shift and
  // keep it only if the violation count strictly drops.
  const rep = verifyScene(scene, { constraints, maxDepth: 8 });
  const bad = rep.constraints.filter((r) => r.status === 'violated');
  const involved = new Set();
  for (const r of bad) {
    const c = constraints.find((x) => x.id === r.id);
    if (!c) continue;
    for (const id of [c.a, c.b, c.object, ...(c.objects || [])]) if (id && id !== 'frame') involved.add(id);
  }
  if (!involved.size) return null;
  const before = countBad(rep);
  const dur = scene.duration;
  for (const shift of [0.25, -0.25, 0.5, -0.5, 0.1, -0.1]) {
    const cand = cloneAdjMap(adj);
    let ok = true;
    const offset = makeChannel([
      { t: 0, v: 0 },
      { t: dur / 2, v: shift },
      { t: dur, v: 0 },
    ], 0);
    const warp = makeChannel([{ t: 0, v: 0 }, { t: dur / 2, v: dur / 2 + shift }, { t: dur, v: dur }], 0);
    for (const id of involved) {
      if (!canMove(scene, id, locks, null)) { ok = false; break; }
      const cur = cand.get(id) || {};
      cand.set(id, { ...cur, warp: composeWarpOffsets(cur.warp, warp) });
    }
    if (!ok) continue;
    if (locksViolated(scene, cand, locks)) continue;
    setAdjustments(scene, cand);
    const r2 = verifyScene(scene, { constraints, maxDepth: 8 });
    if (countBad(r2) < before) return cand;
  }
  return null;
}

function canMove(scene, id, locks, times) {
  for (const w of locks) {
    if (w.kind !== 'window') continue;
    if (w.scope !== '*' && w.scope !== id) continue;
    if (!times) return false;
    // A correction may extend slightly past the conflict for smoothness, so
    // only an actual conflict time inside the lock forbids the move.
    const margin = 0.02;
    for (const t of times) {
      const tt = typeof t === 'number' ? t : t.t;
      if (tt >= w.t0 - margin && tt <= w.t1 + margin) return false;
    }
  }
  return true;
}

function locksViolated(scene, adj, locks) {
  const prev = scene.adjust;
  setAdjustments(scene, adj);
  // evaluate corrections at lock windows
  for (const w of locks) {
    const ids = w.scope === '*' ? scene.objects.map((o) => o.id) : [w.scope];
    for (const id of ids) {
      const a = adj.get(id);
      if (!a) continue;
      const ts = w.t0 === w.t1 ? [w.t0] : [w.t0, (w.t0 + w.t1) / 2, w.t1];
      for (const t of ts) {
        const val = (ch) => (ch ? ch.valueAt(t) : 0);
        const endpoint = w.kind === 'endpoint';
        const mag = Math.max(
          // an endpoint lock pins the translated pose; a retime reparameterises
          // time locally and is an explicit, separate solver move, so it is
          // only checked against windows, never against endpoint pins.
          endpoint ? 0 : Math.abs(val(a.dx)),
          endpoint ? 0 : Math.abs(val(a.dy)),
          Math.abs(val(a.drot)) * 100,
          Math.abs(val(a.dsx)), Math.abs(val(a.dsy)),
        );
        if (mag > 1e-4) {
          scene.adjust = prev;
          return true;
        }
      }
    }
  }
  scene.adjust = prev;
  return false;
}

function analyzeConflict(scene, c, r) {
  // Identify the moving side and the witness time span.
  if (c.type === 'separate' || c.type === 'distance' || c.type === 'order') {
    const times = c.type === 'order' ? constraintWindowTimes(scene, c, r) : conflictTimesFor(scene, c, r);
    // Prefer a movable object as the mover; break ties by path speed, then by
    // preferring to move the object whose anchors do not depend on the other.
    const va = c.a === 'frame' ? Infinity : pathSpeed(scene, c.a, times);
    const vb = c.b === 'frame' ? Infinity : pathSpeed(scene, c.b, times);
    const ma = c.a !== 'frame' && (scene.byId.get(c.a)?.movable !== false);
    const mb = c.b !== 'frame' && (scene.byId.get(c.b)?.movable !== false);
    let mover;
    if (ma && !mb) mover = c.a;
    else if (mb && !ma) mover = c.b;
    else if (c.b === 'frame') mover = c.a;
    else if (c.a === 'frame') mover = c.b;
    else if (ma && mb) mover = va >= vb ? c.a : c.b;
    else return null; // neither side may move
    const blocker = mover === c.a ? c.b : c.a;
    if (blocker === 'frame') return { mover: c.a, blocker: 'frame', times, window: conflictWindow(times, scene.duration) };
    return { mover, blocker, times, window: conflictWindow(times, scene.duration) };
  }
  if (c.type === 'inside-frame') {
    const id = r.witness?.info?.object || (c.objects || [c.object])[0];
    const times = constraintWindowTimes(scene, c, r);
    return { mover: id, blocker: 'frame', times, window: conflictWindow(times, scene.duration) };
  }
  if (c.type === 'anchored') {
    // cannot move an attachment without breaking its declaration; leave it
    return null;
  }
  return null;
}

// For constraints that must hold across a declared time window (order,
// inside-frame), the whole window is the conflict span; a detour must cover
// it, not only the worst sample.
function constraintWindowTimes(scene, c, r) {
  const out = new Set();
  const t0 = c.t0 ?? 0, t1 = c.t1 ?? scene.duration;
  out.add(t0); out.add(t1); out.add((t0 + t1) / 2);
  if (r.witness) out.add(r.witness.t);
  for (const tw of r.tightWindows || []) { out.add(tw.span[0]); out.add(tw.span[1]); }
  return [...out].sort((a, b) => a - b);
}

function conflictTimesFor(scene, c, r) {
  const times = new Set();
  if (r.witness) times.add(r.witness.t);
  if (r.worstTime !== undefined) times.add(r.worstTime);
  for (const tw of r.tightWindows || []) { times.add(tw.span[0]); times.add(tw.span[1]); }
  if (!times.size) times.add(r.worstTime ?? scene.duration / 2);
  return [...times].sort((a, b) => a - b);
}

function pathSpeed(scene, id, times) {
  if (id === 'frame') return 0;
  const obj = scene.byId.get(id);
  let v = 0;
  for (const t of times) {
    v = Math.max(v, Math.abs(obj.x.derivativeAt(t)) + Math.abs(obj.y.derivativeAt(t)));
  }
  return v;
}

function countBad(rep) {
  return rep.constraints.filter((r) => r.status === 'violated').length;
}

function minSlackOf(rep) {
  let m = Infinity;
  for (const r of rep.constraints) if (r.status !== 'satisfied') m = Math.min(m, r.minSlack ?? -1);
  return m;
}

function better(a, b) {
  if (a.badN !== b.badN) return a.badN < b.badN;
  const sa = Number.isFinite(a.minSlack) ? a.minSlack : 0;
  const sb = Number.isFinite(b.minSlack) ? b.minSlack : 0;
  if (Math.abs(sa - sb) > 0.5) return sa > sb;
  return a.cost < b.cost;
}

function candidateCost(scene, after, mover, t0, t1) {
  const a = after.get(mover) || {};
  let cost = 0;
  const N = 32;
  for (let i = 0; i <= N; i++) {
    const t = t0 + ((t1 - t0) * i) / N;
    const dx = a.dx ? a.dx.valueAt(t) : 0;
    const dy = a.dy ? a.dy.valueAt(t) : 0;
    cost += Math.hypot(dx, dy);
    if (a.warp) cost += Math.abs(a.warp.valueAt(t) - t) * 300;
  }
  return (cost / (N + 1)) * (t1 - t0);
}

function round4(v) { return Number.isFinite(v) ? Math.round(v * 1e4) / 1e4 : v; }

function finalize(scene, adj, report, log, success) {
  setAdjustments(scene, adj);
  // Re-run final verification with full depth.
  const finalReport = verifyScene(scene, { maxDepth: 16 });
  const adjustments = {};
  for (const [id, fn] of adj) {
    const o = {};
    for (const k of ['dx', 'dy', 'dsx', 'dsy', 'drot', 'warp']) {
      if (fn[k]) {
        o[k] = sampleCurve(fn[k], scene);
      }
    }
    adjustments[id] = o;
  }
  return {
    solved: finalReport.status === 'satisfied',
    status: finalReport.status,
    adjustments,
    correctionKeys: adjustmentKeysFrom(scene, adj),
    report: finalReport,
    log,
  };
}

function adjustmentKeysFrom(scene, adj) {
  const out = {};
  for (const [id, fn] of adj) {
    const o = {};
    for (const k of ['dx', 'dy', 'dsx', 'dsy', 'drot']) {
      if (fn[k]) {
        o[k] = sampleCurve(fn[k], scene);
      }
    }
    if (fn.warp) {
      o.warpOffset = sampleCurve({ valueAt: (t) => fn.warp.valueAt(t) - t }, scene);
    }
    out[id] = o;
  }
  return out;
}

// Sample every breakpoint plus midpoints into [t, value] keys that the browser
// can re-import through makeChannel. Curves are smooth between breakpoints, so
// the sampled correction reproduces them to display precision.
function sampleCurve(ch, scene) {
  const ts = new Set();
  for (let i = 0; i < scene.breakpoints.length; i++) {
    ts.add(scene.breakpoints[i]);
    if (i + 1 < scene.breakpoints.length) ts.add((scene.breakpoints[i] + scene.breakpoints[i + 1]) / 2);
  }
  // include extremes introduced by candidate bumps
  const extra = [];
  for (const t of ts) extra.push(t);
  // dense uniform fallback so narrow bumps are captured
  const N = Math.min(400, Math.max(40, Math.ceil(scene.duration * 20)));
  for (let i = 0; i <= N; i++) extra.push((scene.duration * i) / N);
  const sorted = [...new Set(extra)].sort((a, b) => a - b);
  const keys = [];
  for (const t of sorted) keys.push({ t: Math.round(t * 1e6) / 1e6, v: Number(ch.valueAt(t).toFixed(6)) });
  return keys;
}

// Deep-copy a document so the solver never mutates the authored one.
export function cloneDoc(doc) {
  return JSON.parse(JSON.stringify(doc));
}
