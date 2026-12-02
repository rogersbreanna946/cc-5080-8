// Independent time-domain acceptance for the motion layout.
//
// This is a separate oracle from verify.mjs. It does not read the engine's
// certification; it re-evaluates the compiled motion and decides, for each
// declared constraint, one of
//
//   accepted     - every declared window is proven clear, or
//   rejected     - a concrete continuous-time violation exists, with its
//                  first crossing, its extent and its exceedance amount, or
//   undetermined - the analysis budget ran out before a proof (never
//                  "accepted").
//
// Two strategies:
//
//   analytic  - the motion is a PCHIP cubic; on each breakpoint interval the
//               signed clearance is itself a cubic. The oracle fits that cubic
//               exactly from four evaluations, solves for its real roots, and
//               classifies sign between them. Used when the constraint's
//               geometry is polynomial in time (translation-only, constant
//               orientation/size, static frame).
//
//   adaptive  - conservative derivative bounds prove a span clear or negative;
//               otherwise it subdivides. Sign changes are detected from the
//               evaluations gathered while certifying and refined by bisection,
//               so a conflict window is bracketed continuously rather than read
//               off a frame grid. Unproven leaves are reported undetermined.
//
// Nothing here trusts a fixed-fps frame grid. `frameScan` is provided only to
// show what a frame-aligned detector would report, so the acceptance report can
// expose its wrong first-collision time/position.

import { normalizeConstraints, constraintLipschitz } from './verify.mjs';
import { worldPoly, worldPose, anchorPointInRect, intrinsicSize } from './scene.mjs';
import { aabbOf, pointRectDistance, edgeNormals, axisGap } from './geometry.mjs';
import { polyAdd, scale, rootsInUnit, valuePolyOn, evalCoeff } from './poly.mjs';

// ---------------------------------------------------------------------------
// Signed margin of every constraint, re-derived here (independent of verify.mjs
// and solver.mjs). slack >= 0 means the requirement holds at time t.

function frameAabb(scene, t) {
  const { w, h } = scene.frame.valueAt(t);
  return { x0: -w / 2, y0: -h / 2, x1: w / 2, y1: h / 2 };
}

function gaplessObb(A, B) {
  let minOv = Infinity;
  for (const [ax, ay] of [...edgeNormals(A), ...edgeNormals(B)]) {
    const ov = -axisGap(A, B, ax, ay);
    if (ov < minOv) minOv = ov;
  }
  return -minOv;
}

export function marginAt(scene, c, t) {
  const gap = c.gap ?? 0;
  switch (c.type) {
    case 'separate':
    case 'distance': {
      const A = worldPoly(scene, c.a, t);
      const B = c.b === 'frame' ? framePoly(scene, t) : worldPoly(scene, c.b, t);
      let clearance;
      if (c.metric === 'aabb') {
        const a = aabbOf(A), b = aabbOf(B);
        clearance = Math.max(a.x0 - b.x1, b.x0 - a.x1, a.y0 - b.y1, b.y0 - a.y1);
      } else {
        clearance = gaplessObb(A, B);
      }
      return { slack: clearance - gap, detail: { clearance } };
    }
    case 'inside-frame': {
      const f = frameAabb(scene, t);
      const m = c.margin ?? 0;
      const list = c.objects || (c.object ? [c.object] : []);
      let worst = Infinity, worstObj = null;
      for (const id of list) {
        const a = aabbOf(worldPoly(scene, id, t));
        const s = Math.min(a.x0 - (f.x0 + m), (f.x1 - m) - a.x1, a.y0 - (f.y0 + m), (f.y1 - m) - a.y1);
        if (s < worst) { worst = s; worstObj = id; }
      }
      return { slack: worst, detail: { object: worstObj } };
    }
    case 'order': {
      const A = c.a === 'frame' ? frameAabb(scene, t) : aabbOf(worldPoly(scene, c.a, t));
      const B = c.b === 'frame' ? frameAabb(scene, t) : aabbOf(worldPoly(scene, c.b, t));
      let v;
      if (c.axis === 'x') v = c.mode === 'before' ? B.x0 - gap - A.x1 : A.x0 - gap - B.x1;
      else v = c.mode === 'before' ? B.y0 - gap - A.y1 : A.y0 - gap - B.y1;
      return { slack: v, detail: {} };
    }
    case 'anchored': {
      const pose = worldPose(scene, c.object, t);
      const self = c.self || { box: 'center' };
      const [lx, ly] = anchorPointInRect(self, pose.w / 2, pose.h / 2);
      const cc = Math.cos(pose.rot), ss = Math.sin(pose.rot);
      const x = lx * pose.sx, y = ly * pose.sy;
      const px = pose.x + x * cc - y * ss;
      const py = pose.y + x * ss + y * cc;
      const target = targetRect(scene, c.to, t);
      const dist = pointRectDistance(target.cx, target.cy, target.w, target.h, target.rot, px, py);
      let slack;
      if (c.mode === 'at-least') slack = dist - gap;
      else if (c.mode === 'at-most') slack = gap - dist;
      else slack = (c.tol ?? 0.75) - Math.abs(dist - gap);
      return { slack, detail: { distance: dist, point: [px, py] } };
    }
    default:
      throw new Error(`unknown constraint type '${c.type}'`);
  }
}

function framePoly(scene, t) {
  const { w, h } = scene.frame.valueAt(t);
  return [[-w / 2, -h / 2], [w / 2, -h / 2], [w / 2, h / 2], [-w / 2, h / 2]];
}

function targetRect(scene, to, t) {
  if (to === 'frame') {
    const { w, h } = scene.frame.valueAt(t);
    return { cx: 0, cy: 0, w, h, rot: 0 };
  }
  const pose = worldPose(scene, to, t);
  return { cx: pose.x, cy: pose.y, w: pose.w * pose.sx, h: pose.h * pose.sy, rot: pose.rot };
}

// ---------------------------------------------------------------------------
// Analytic feasibility: can the clearance be expressed as an exact cubic in t?

function independentChannels(scene, id) {
  const o = scene.byId.get(id);
  const adj = scene.adjust.get(id) || null;
  if (!o) return null;
  // Solver corrections break the pure-PCHIP cubic form for translation.
  if (adj) return null;
  return { x: o.x, y: o.y, angle: o.angleChannel };
}

function angleStatic(channel, t0, t1) {
  let v = channel.valueAt(t0);
  for (const k of channel.keys) if (k.t > t0 && k.t < t1) return null;
  if (Math.abs(channel.valueAt(t1) - v) > 1e-9) return null;
  return v;
}

function sizeStatic(scene, obj, t0, t1) {
  const wc = obj.wChan, hc = obj.hChan;
  const sxc = obj.sxFactor, syc = obj.syFactor, scc = obj.sc;
  for (const ch of [wc, hc, sxc, syc, scc]) {
    for (const k of ch.keys) if (k.t > t0 + 1e-12 && k.t < t1 - 1e-12) return false;
    if (Math.abs(ch.valueAt(t1) - ch.valueAt(t0)) > 1e-9) return false;
  }
  return true;
}

function frameStatic(scene, t0, t1) {
  for (const k of scene.frame.keys) if (k.t > t0 + 1e-12 && k.t < t1 - 1e-12) return false;
  const a = scene.frame.valueAt(t0), b = scene.frame.valueAt(t1);
  return Math.abs(a.w - b.w) < 1e-9 && Math.abs(a.h - b.h) < 1e-9;
}

function staticHalfAxes(scene, obj, t, angle) {
  const size = sizeAt(scene, obj, t);
  const c = Math.cos(angle), s = Math.sin(angle);
  return { size, c, s };
}

function sizeAt(scene, obj, t) {
  const it = intrinsicSize(scene, obj, t);
  const sx = Math.max(0, obj.sxFactor.valueAt(t) * obj.sc.valueAt(t));
  const sy = Math.max(0, obj.syFactor.valueAt(t) * obj.sc.valueAt(t));
  return { w: it.w * sx, h: it.h * sy, hw: it.w * sx / 2, hh: it.h * sy / 2 };
}

export function analyticCapable(scene, c, t0, t1) {
  switch (c.type) {
    case 'separate':
    case 'distance': {
      if (c.metric === 'aabb') return false;
      for (const id of [c.a, c.b]) {
        if (id === 'frame') return false;
        const o = scene.byId.get(id);
        if (o.type !== 'rect') return false;
        if (!independentChannels(scene, id)) return false;
        if (angleStatic(o.angleChannel, t0, t1) == null) return false;
        if (!sizeStatic(scene, o, t0, t1)) return false;
      }
      return true;
    }
    case 'inside-frame': {
      const ids = c.objects || (c.object ? [c.object] : []);
      if (!frameStatic(scene, t0, t1)) return false;
      if (!ids.length) return false;
      for (const id of ids) {
        const o = scene.byId.get(id);
        if (!o || o.type !== 'rect') return false;
        if (!independentChannels(scene, id)) return false;
        if (angleStatic(o.angleChannel, t0, t1) == null) return false;
        if (!sizeStatic(scene, o, t0, t1)) return false;
      }
      return true;
    }
    case 'order':
      return false;
    default:
      return false;
  }
}

// ---------------------------------------------------------------------------
// Exact analytic analysis on one breakpoint interval.

function combineXY(scene, id, a, b) {
  const o = scene.byId.get(id);
  return {
    x: valuePolyOn(o.x, a, b),
    y: valuePolyOn(o.y, a, b),
  };
}

function polyLin(ux, uy, px, py) {
  // ux*px + uy*py where px,py are coefficient arrays over the same unit u.
  return polyAdd(scale(px, ux), scale(py, uy));
}

function subPoly(p, q) { return polyAdd(p, scale(q, -1)); }

function timesOfRoots(poly, a, b) {
  const h = b - a;
  return rootsInUnit(poly).map((u) => a + u * h);
}

// Exact violated windows for a separation/distance constraint over [a,b].
function analyticSeparate(scene, c, a, b) {
  const A = scene.byId.get(c.a), B = scene.byId.get(c.b);
  const angA = angleStatic(A.angleChannel, a, b);
  const angB = angleStatic(B.angleChannel, a, b);
  if (angA == null || angB == null) return null;
  const szA = sizeAt(scene, A, a), szB = sizeAt(scene, B, a);
  const e1A = [Math.cos(angA), Math.sin(angA)], e2A = [-Math.sin(angA), Math.cos(angA)];
  const e1B = [Math.cos(angB), Math.sin(angB)], e2B = [-Math.sin(angB), Math.cos(angB)];
  const axes = [e1A, e2A, e1B, e2B];

  const xA = combineXY(scene, c.a, a, b), xB = combineXY(scene, c.b, a, b);
  const dx = subPoly(xB.x, xA.x), dy = subPoly(xB.y, xA.y);

  const gap = c.gap ?? 0;
  const axisData = axes.map((u) => {
    const s = polyLin(u[0], u[1], dx, dy);
    const rA = szA.hw * Math.abs(u[0] * e1A[0] + u[1] * e1A[1]) + szA.hh * Math.abs(u[0] * e2A[0] + u[1] * e2A[1]);
    const rB = szB.hw * Math.abs(u[0] * e1B[0] + u[1] * e1B[1]) + szB.hh * Math.abs(u[0] * e2B[0] + u[1] * e2B[1]);
    return { s, R: rA + rB + gap };
  });

  const cuts = [a, b];
  for (const { s, R } of axisData) {
    cuts.push(...timesOfRoots(subPoly(s, [R]), a, b));
    cuts.push(...timesOfRoots(polyAdd(s, [R]), a, b));
  }
  const ts = dedupeTimes(cuts, a, b);
  const slackAt = (t) => {
    const u = (t - a) / (b - a);
    let best = -Infinity;
    for (const { s, R } of axisData) best = Math.max(best, Math.abs(evalCoeff(s, u)) - R);
    return best;
  };
  return { slackAt, ts, kind: 'separate' };
}

// Exact violated windows for an inside-frame constraint over [a,b].
function analyticInside(scene, c, a, b) {
  const f0 = scene.frame.valueAt(a), f1 = scene.frame.valueAt(b);
  if (Math.abs(f0.w - f1.w) > 1e-9 || Math.abs(f0.h - f1.h) > 1e-9) return null;
  if (scene.frame.keys.some((k) => k.t > a + 1e-12 && k.t < b - 1e-12)) return null;
  const m = c.margin ?? 0;
  const W = f0.w / 2 - m, H = f0.h / 2 - m;
  const ids = c.objects || (c.object ? [c.object] : []);
  const edgePolys = [];
  for (const id of ids) {
    const o = scene.byId.get(id);
    const ang = angleStatic(o.angleChannel, a, b);
    if (ang == null) return null;
    const sz = sizeAt(scene, o, a);
    const hbx = sz.hw * Math.abs(Math.cos(ang)) + sz.hh * Math.abs(Math.sin(ang));
    const hby = sz.hw * Math.abs(Math.sin(ang)) + sz.hh * Math.abs(Math.cos(ang));
    const { x, y } = combineXY(scene, id, a, b);
    edgePolys.push(polyAdd(x, [W - hbx]));      // left: x - hbx - (-W) = x+W-hbx
    edgePolys.push(polyAdd(scale(x, -1), [W - hbx])); // right: W - (x+hbx)
    edgePolys.push(polyAdd(y, [H - hby]));
    edgePolys.push(polyAdd(scale(y, -1), [H - hby]));
  }
  const cuts = [a, b];
  for (const e of edgePolys) cuts.push(...timesOfRoots(e, a, b));
  const ts = dedupeTimes(cuts, a, b);
  const slackAt = (t) => {
    const u = (t - a) / (b - a);
    let best = Infinity;
    for (const e of edgePolys) best = Math.min(best, evalCoeff(e, u));
    return best;
  };
  return { slackAt, ts, kind: 'inside' };
}

function dedupeTimes(cuts, a, b) {
  const out = [];
  for (let t of cuts) {
    if (!Number.isFinite(t)) continue;
    t = Math.max(a, Math.min(b, t));
    if (!out.some((o) => Math.abs(o - t) < 1e-9)) out.push(t);
  }
  return out.sort((x, y) => x - y);
}

// Turn an exact slack function + its crossing candidates into violated
// windows: between consecutive candidates the sign is constant, so one
// midpoint evaluation classifies the whole sub-interval.
function windowsFromExact(analysis, a, b, eps) {
  const { ts, slackAt } = analysis;
  const windows = [];
  for (let i = 0; i < ts.length - 1; i++) {
    const ta = ts[i], tb = ts[i + 1];
    if (tb - ta <= 1e-12) continue;
    const mid = (ta + tb) / 2;
    const sm = slackAt(mid);
    if (sm < -eps) windows.push({ t0: ta, t1: tb });
  }
  return windows;
}

// ---------------------------------------------------------------------------
// Adaptive analysis: conservative bounding with bracketed refinement.

export function adaptiveWindow(scene, c, t0, t1, opts = {}, budget) {
  const maxDepth = opts.maxDepth ?? 16;
  const eps = opts.eps ?? 1e-7;
  const windows = [];
  const undetermined = [];
  const stats = { samples: 0, subdivisions: 0, maxDepthReached: 0, budgetExhausted: 0, nodes: 0 };

  const f = (t) => { stats.samples++; return marginAt(scene, c, t).slack; };

  const refineWindow = (a, b, probeTimes) => {
    // March a fine grid, then bisect each sign boundary so the reported
    // conflict window is continuous, not a sample point.
    const N = 64;
    const grid = [];
    for (let i = 0; i <= N; i++) grid.push(a + ((b - a) * i) / N);
    const vals = grid.map(f);
    const found = [];
    let i = 0;
    while (i < grid.length) {
      if (vals[i] >= 0) { i++; continue; }
      let j = i;
      while (j + 1 < grid.length && vals[j + 1] < 0) j++;
      const entry = i === 0 ? grid[0] : bisect(f, grid[i - 1], grid[i], 40, eps);
      const exit = j === grid.length - 1 ? grid[grid.length - 1] : bisect(f, grid[j], grid[j + 1], 40, eps);
      found.push({ t0: Math.max(a, Math.min(b, entry)), t1: Math.max(a, Math.min(b, exit)) });
      i = j + 1;
    }
    for (const w of found) windows.push(w);
    // A negative probe that landed between grid points (a sub-grid sliver) must
    // still produce a window, or the verdict would silently become "accepted".
    for (const p of probeTimes) {
      if (p < -eps && !found.some((w) => p >= w.t0 - 1e-7 && p <= w.t1 + 1e-7)) {
        windows.push({ t0: a, t1: b });
        return;
      }
    }
  };

  const certify = (a, b, depth, inheritedNeg) => {
    stats.nodes++;
    if (depth > stats.maxDepthReached) stats.maxDepthReached = depth;
    if (b - a <= 1e-9) {
      const s = f(a);
      if (s < -eps) windows.push({ t0: a, t1: b });
      return;
    }
    // Budget check: once exhausted, every remaining span is undetermined.
    if (budget && stats.nodes > budget.nodes) {
      stats.budgetExhausted++;
      undetermined.push({ t0: a, t1: b });
      return;
    }
    const mid = (a + b) / 2;
    const inner0 = a + eps, inner1 = b - eps;
    const probes = inner1 > inner0 ? [inner0, mid, inner1] : [mid];
    const vals = probes.map(f);
    let minSlack = Infinity;
    for (const v of vals) minSlack = Math.min(minSlack, v);
    if (minSlack < 0) {
      refineWindow(a, b, probes);
      return; // concrete violation, already recorded; rejected not accepted
    }
    // Conservative proof of clearance using the engine's derivative bounds.
    const L = constraintLipschitz(scene, c, a, b, budget?.memo);
    const half = (b - a) / 2;
    if (Number.isFinite(L) && minSlack - L * half >= 0) return;
    if (depth >= maxDepth) {
      undetermined.push({ t0: a, t1: b });
      return;
    }
    stats.subdivisions++;
    certify(a, mid, depth + 1, false);
    certify(mid, b, depth + 1, false);
  };

  certify(t0, t1, 0, false);
  return { windows: mergeWindows(windows), undetermined: mergeWindows(undetermined), stats };
}

function mergeWindows(ws) {
  if (!ws.length) return [];
  ws.sort((x, y) => x.t0 - y.t0);
  const out = [ws[0]];
  for (const w of ws.slice(1)) {
    const last = out[out.length - 1];
    if (w.t0 <= last.t1 + 1e-6) last.t1 = Math.max(last.t1, w.t1);
    else out.push(w);
  }
  return out;
}

function bisect(f, lo, hi, iters, eps) {
  const fLo = f(lo);
  const negLo = fLo < 0;
  let a = lo, b = hi;
  for (let k = 0; k < iters && b - a > eps; k++) {
    const m = (a + b) / 2;
    const fm = f(m);
    if ((fm < 0) === negLo) a = m; else b = m;
  }
  return (a + b) / 2;
}

// ---------------------------------------------------------------------------
// Driver

function windowOf(c, scene) {
  return [c.t0 ?? 0, c.t1 ?? scene.duration];
}

function constraintPosition(scene, c, t) {
  try {
    if (c.type === 'separate' || c.type === 'distance') {
      const a = worldPose(scene, c.a, t), b = worldPose(scene, c.b, t);
      return [(a.x + b.x) / 2, (a.y + b.y) / 2];
    }
    if (c.type === 'inside-frame') {
      const id = c.objects?.[0] || c.object;
      const p = worldPose(scene, id, t);
      return [p.x, p.y];
    }
    if (c.type === 'order') {
      const id = (c.a !== 'frame' ? c.a : c.b);
      if (id === 'frame') return [0, 0];
      const p = worldPose(scene, id, t);
      return [p.x, p.y];
    }
    if (c.type === 'anchored') {
      const p = worldPose(scene, c.object, t);
      return [p.x, p.y];
    }
  } catch { /* frame or unknown */ }
  return [0, 0];
}

function analyzeConstraint(scene, c, opts, breaks, budget) {
  const [w0, w1] = windowOf(c, scene);
  const lo = Math.max(0, Math.min(scene.duration, w0));
  const hi = Math.max(0, Math.min(scene.duration, w1));
  const strategy = opts.strategy || 'auto';
  const windows = [];
  const undetermined = [];
  const stats = { samples: 0, subdivisions: 0, maxDepthReached: 0, budgetExhausted: 0, nodes: 0 };
  let usedStrategy = 'adaptive';

  // Breakpoint-aligned sub-intervals inside the window.
  const cuts = breaks.filter((t) => t >= lo - 1e-9 && t <= hi + 1e-9);
  if (cuts.length < 2 || cuts[0] > lo) cuts.unshift(lo);
  if (cuts[cuts.length - 1] < hi) cuts.push(hi);

  for (let i = 0; i < cuts.length - 1; i++) {
    const a = cuts[i], b = cuts[i + 1];
    if (b - a <= 1e-12) continue;
    const capable = strategy === 'analytic' || strategy === 'auto';
    if (capable && analyticCapable(scene, c, a, b)) {
      usedStrategy = 'analytic';
      let analysis = null;
      if (c.type === 'separate' || c.type === 'distance') analysis = analyticSeparate(scene, c, a, b);
      else if (c.type === 'inside-frame') analysis = analyticInside(scene, c, a, b);
      if (analysis) {
        stats.samples += analysis.ts.length;
        for (const w of windowsFromExact(analysis, a, b, opts.eps ?? 1e-7)) windows.push(w);
        continue;
      }
    }
    if (strategy === 'analytic') {
      // Analytic was forced but not capable here: undetermined, never accepted.
      undetermined.push({ t0: a, t1: b });
      continue;
    }
    usedStrategy = 'adaptive';
    const res = adaptiveWindow(scene, c, a, b, opts, budget);
    windows.push(...res.windows);
    undetermined.push(...res.undetermined);
    stats.samples += res.stats.samples;
    stats.subdivisions += res.stats.subdivisions;
    stats.maxDepthReached = Math.max(stats.maxDepthReached, res.stats.maxDepthReached);
    stats.budgetExhausted += res.stats.budgetExhausted;
    stats.nodes += res.stats.nodes;
  }

  const merged = mergeWindows(windows);
  const undet = mergeWindows(undetermined);

  // Magnitude within each violated window (independent re-evaluation).
  let maxExceedance = 0, worstT = null;
  for (const w of merged) {
    const N = 48;
    for (let i = 0; i <= N; i++) {
      const t = w.t0 + ((w.t1 - w.t0) * i) / N;
      const { slack } = marginAt(scene, c, t);
      if (-slack > maxExceedance) { maxExceedance = -slack; worstT = t; }
    }
  }

  let status;
  if (merged.length) status = 'rejected';
  else if (undet.length) status = 'undetermined';
  else status = 'accepted';

  const first = merged.length ? merged[0] : null;
  const firstCollision = first ? {
    t: first.t0,
    end: first.t1,
    position: constraintPosition(scene, c, (first.t0 + first.t1) / 2),
    residual: round6(-marginAt(scene, c, (first.t0 + first.t1) / 2).slack),
  } : null;

  return {
    id: c.id,
    type: c.type,
    label: c.label || c.id,
    status,
    strategy: usedStrategy,
    window: [round6(lo), round6(hi)],
    violatedWindows: merged.map((w) => ({ t0: round6(w.t0), t1: round6(w.t1) })),
    undeterminedWindows: undet.map((w) => ({ t0: round6(w.t0), t1: round6(w.t1) })),
    firstCollision: firstCollision ? {
      ...firstCollision,
      t: round6(firstCollision.t),
      end: round6(firstCollision.end),
      position: [round6(firstCollision.position[0]), round6(firstCollision.position[1])],
      residual: round6(firstCollision.residual),
    } : null,
    maxExceedance: round6(maxExceedance),
    worstTime: worstT == null ? null : round6(worstT),
    stats,
  };
}

function round6(v) { return Number.isFinite(v) ? Math.round(v * 1e6) / 1e6 : v; }

// A fixed-fps frame-aligned detector, included only as the naive comparison:
// it reports the worst *sampled* slack and, separately, the first sample at
// which it sees a violation. It never sees motion between frames, so both the
// first-collision time and position it reports can be wrong.
export function frameScan(scene, constraints, fps = 30) {
  const step = 1 / fps;
  const rows = [];
  for (const c of constraints) {
    const [w0, w1] = windowOf(c, scene);
    let minSlack = Infinity, at = w0;
    let firstT = null;
    const lo = Math.max(0, w0), hi = Math.min(scene.duration, w1);
    for (let t = lo; t <= hi + 1e-9; t += step) {
      const { slack } = marginAt(scene, c, t);
      if (slack < minSlack) { minSlack = slack; at = t; }
      if (slack < 0 && firstT === null) firstT = t;
    }
    rows.push({
      id: c.id,
      minSlack: round6(minSlack),
      at: round6(at),
      violated: minSlack < 0,
      firstViolationT: firstT == null ? null : round6(firstT),
      firstViolationPos: firstT == null ? null : constraintPosition(scene, c, firstT).map(round6),
    });
  }
  return rows;
}

// Compare an exact acceptance report with the frame scan. For every continuous
// violation window either the scan never saw it, or the first sample the scan
// calls a collision is later than the true first crossing and at a different
// position. Both are reported so a reviewer can see a sample grid's error.
export function scanDisagreements(report, scan) {
  const out = [];
  for (const r of report.constraints) {
    if (!r.violatedWindows.length) continue;
    const row = scan.find((s) => s.id === r.id);
    const first = r.firstCollision;
    if (!row || row.firstViolationT == null) {
      out.push({
        id: r.id,
        kind: 'missed',
        clear: true,
        trueT: first ? first.t : null,
        truePos: first ? first.position : null,
      });
      continue;
    }
    // Is the scan's first violating sample inside the first true window?
    const inside = row.firstViolationT >= first.t - 1e-9 && row.firstViolationT <= first.end + 1e-9;
    if (!inside) {
      out.push({
        id: r.id,
        kind: 'none-inside-first-window',
        clear: true,
        trueT: first.t, truePos: first.position,
        scanT: row.firstViolationT, scanPos: row.firstViolationPos,
      });
      continue;
    }
    // It saw a collision, but did it land on the true entry crossing?
    if (Math.abs(row.firstViolationT - first.t) > 0.5 / 30) {
      out.push({
        id: r.id,
        kind: 'late-first-collision',
        clear: false,
        trueT: first.t, truePos: first.position,
        scanT: row.firstViolationT, scanPos: row.firstViolationPos,
        lag: round6(row.firstViolationT - first.t),
      });
    }
  }
  return out;
}

export function acceptScene(scene, opts = {}) {
  const constraints = opts.constraints || normalizeConstraints(scene);
  const breaks = scene.breakpoints;
  const budget = { nodes: opts.nodeBudget ?? 200000, memo: new Map() };
  const report = {
    status: 'accepted',
    strategy: opts.strategy || 'auto',
    constraints: [],
    coverage: { samples: 0, subdivisions: 0, maxDepthReached: 0, budgetExhausted: 0 },
    rejectedWindows: 0,
    undeterminedWindows: 0,
  };
  for (const c of constraints) {
    const r = analyzeConstraint(scene, c, opts, breaks, budget);
    report.constraints.push(r);
    report.coverage.samples += r.stats.samples;
    report.coverage.subdivisions += r.stats.subdivisions;
    report.coverage.maxDepthReached = Math.max(report.coverage.maxDepthReached, r.stats.maxDepthReached);
    report.coverage.budgetExhausted += r.stats.budgetExhausted;
    report.rejectedWindows += r.violatedWindows.length;
    report.undeterminedWindows += r.undeterminedWindows.length;
    if (r.status === 'rejected') report.status = 'rejected';
    else if (r.status === 'undetermined' && report.status === 'accepted') report.status = 'undetermined';
  }
  return report;
}
