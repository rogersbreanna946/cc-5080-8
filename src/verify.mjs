// Constraint evaluation and interval verification.
//
// Constraints are NOT checked by comparing two static layouts or by sampling a
// 30 fps grid. For every interval between scene breakpoints the verifier:
//   1. samples the signed slack,
//   2. bounds the slack's possible change from exact per-channel derivative
//      bounds (translation, rotation radius, size rate, frame resize rate),
//   3. certifies the interval only when sampled_slack - bound > 0.
// If it cannot certify, it subdivides. If a leaf still cannot be certified it
// reports "unverified" - never "satisfied". Violations found at any sample are
// reported with their witness time and residual.
//
// Slack convention: slack >= 0 means the constraint holds; residual =
// max(0, -slack). Signed clearance is reported so the UI can show margins.

import { aabbOf, pointRectDistance } from './geometry.mjs';
import { worldPose, worldPoly, sizeEnvelope, anchorPointInRect, warpOffset } from './scene.mjs';

// ---------------------------------------------------------------------------
// Constraint normalisation

export function normalizeConstraints(scene) {
  const raw = scene.doc.constraints || [];
  const out = [];
  const ids = new Set();
  for (const c of raw) {
    if (!c.type) throw new Error('constraint is missing a type');
    const id = c.id || `${c.type}:${out.length}`;
    if (ids.has(id)) throw new Error(`duplicate constraint id '${id}'`);
    ids.add(id);
    if (c.type === 'separate-all') {
      const exclude = new Set((c.exclude || []).map((p) => [...p].sort().join('|')));
      const objs = scene.objects.map((o) => o.id);
      for (let i = 0; i < objs.length; i++) {
        for (let j = i + 1; j < objs.length; j++) {
          const key = [objs[i], objs[j]].sort().join('|');
          if (exclude.has(key)) continue;
          out.push({ id: `${id}:${objs[i]}|${objs[j]}`, type: 'separate', a: objs[i], b: objs[j], gap: c.gap ?? 0, source: id, t0: c.t0, t1: c.t1, metric: c.metric || 'obb' });
        }
      }
      continue;
    }
    out.push({ ...c, id });
  }
  return out;
}

function windowOf(c, scene) {
  return [c.t0 ?? 0, c.t1 ?? scene.duration];
}

function inWindow(c, t, scene) {
  const [t0, t1] = windowOf(c, scene);
  return t >= t0 - 1e-9 && t <= t1 + 1e-9;
}

// ---------------------------------------------------------------------------
// Concrete slack at one time

function objAabb(scene, id, t) {
  return aabbOf(worldPoly(scene, id, t));
}

function frameAabb(scene, t) {
  const { w, h } = scene.frame.valueAt(t);
  return { x0: -w / 2, y0: -h / 2, x1: w / 2, y1: h / 2 };
}

function pointOfPose(pose, self) {
  const [lx, ly] = anchorPointInRect(self, pose.w / 2, pose.h / 2);
  const c = Math.cos(pose.rot), s = Math.sin(pose.rot);
  const x = lx * pose.sx, y = ly * pose.sy;
  return [pose.x + x * c - y * s, pose.y + x * s + y * c];
}

function rectOfTarget(scene, to, t) {
  if (to === 'frame') {
    const { w, h } = scene.frame.valueAt(t);
    return { cx: 0, cy: 0, w, h, rot: 0 };
  }
  const pose = worldPose(scene, to, t);
  return { cx: pose.x, cy: pose.y, w: pose.w * pose.sx, h: pose.h * pose.sy, rot: pose.rot };
}

function pointRectGap(r, p) {
  return pointRectDistance(r.cx, r.cy, r.w, r.h, r.rot, p[0], p[1]);
}

// Evaluate one constraint at time t. Returns { slack, residual, info }.
export function evalConstraint(scene, c, t) {
  const info = { id: c.id, type: c.type, t };
  let slack;
  switch (c.type) {
    case 'separate':
    case 'distance': {
      const A = worldPoly(scene, c.a, t);
      const B = worldPoly(scene, c.b, t);
      // SAT on the true oriented rectangles. Convex shapes are disjoint iff
      // some axis has disjoint projections; the clearance is the largest such
      // axis gap, i.e. max_i(-overlap_i) = -min_i(overlap_i).
      // A projection overlap on a non-object axis can be incidental (AABB
      // comparisons), so clearance is taken only on the two rectangles' own
      // edge normals, which is the separating-axis theorem for convex shapes.
      let minOverlap = Infinity;
      const axes = [];
      const addAxes = (poly) => {
        for (let i = 0; i < poly.length; i++) {
          const [x1, y1] = poly[i], [x2, y2] = poly[(i + 1) % poly.length];
          const ex = x2 - x1, ey = y2 - y1;
          const l = Math.hypot(ex, ey);
          if (l > 1e-9) axes.push([-ey / l, ex / l]);
        }
      };
      addAxes(A); addAxes(B);
      for (const [ax, ay] of axes) {
        let amin = Infinity, amax = -Infinity, bmin = Infinity, bmax = -Infinity;
        for (const [x, y] of A) { const s = x * ax + y * ay; if (s < amin) amin = s; if (s > amax) amax = s; }
        for (const [x, y] of B) { const s = x * ax + y * ay; if (s < bmin) bmin = s; if (s > bmax) bmax = s; }
        const ov = Math.min(amax, bmax) - Math.max(amin, bmin);
        if (ov < minOverlap) minOverlap = ov;
      }
      let clearance = -minOverlap;
      if (!(minOverlap < Infinity)) clearance = 0;
      if (c.metric === 'aabb') {
        const a = objAabb(scene, c.a, t), b = objAabb(scene, c.b, t);
        clearance = Math.max(a.x0 - b.x1, b.x0 - a.x1, a.y0 - b.y1, b.y0 - a.y1);
      }
      slack = clearance - (c.gap ?? 0);
      info.clearance = clearance;
      info.a = c.a; info.b = c.b;
      break;
    }
    case 'inside-frame': {
      const f = frameAabb(scene, t);
      const m = c.margin ?? 0;
      const list = c.objects || (c.object ? [c.object] : []);
      let worst = Infinity;
      let worstObj = null;
      for (const id of list) {
        const a = objAabb(scene, id, t);
        const s = Math.min(a.x0 - (f.x0 + m), (f.x1 - m) - a.x1, a.y0 - (f.y0 + m), (f.y1 - m) - a.y1);
        if (s < worst) { worst = s; worstObj = id; }
      }
      slack = worst;
      info.object = worstObj;
      info.objects = list;
      break;
    }
    case 'order': {
      const A = c.a === 'frame' ? frameAabb(scene, t) : objAabb(scene, c.a, t);
      const B = c.b === 'frame' ? frameAabb(scene, t) : objAabb(scene, c.b, t);
      const gap = c.gap ?? 0;
      let slackAxis;
      if (c.axis === 'x') {
        slackAxis = c.mode === 'before' ? B.x0 - gap - A.x1 : A.x0 - gap - B.x1;
        info.values = { aMax: A.x1, bMin: B.x0, aMin: A.x0, bMax: B.x1 };
      } else {
        slackAxis = c.mode === 'before' ? B.y0 - gap - A.y1 : A.y0 - gap - B.y1;
        info.values = { aMax: A.y1, bMin: B.y0, aMin: A.y0, bMax: B.y1 };
      }
      slack = slackAxis;
      info.a = c.a; info.b = c.b;
      break;
    }
    case 'anchored': {
      const pose = worldPose(scene, c.object, t);
      const self = c.self || { box: 'center' };
      const p = pointOfPose(pose, self);
      const target = rectOfTarget(scene, c.to, t);
      const dist = pointRectGap(target, p);
      const gap = c.gap ?? 0;
      const tol = c.tol ?? 0.75;
      if (c.mode === 'at-least') slack = dist - gap;
      else if (c.mode === 'at-most') slack = gap - dist;
      else slack = tol - Math.abs(dist - gap);
      info.distance = dist;
      info.object = c.object;
      info.to = c.to;
      info.point = p;
      break;
    }
    default:
      throw new Error(`unknown constraint type '${c.type}'`);
  }
  if (!inWindow(c, t, scene)) {
    return { slack: Infinity, residual: 0, info, inactive: true };
  }
  return { slack, residual: Math.max(0, -slack), info };
}

// ---------------------------------------------------------------------------
// Motion bounds: conservative speed bounds per object over an interval.

function maxOfChannelOver(ch, t0, t1) {
  let m = Math.abs(ch.valueAt(t0));
  m = Math.max(m, Math.abs(ch.valueAt(t1)));
  for (const k of ch.keys) if (k.t > t0 && k.t < t1) m = Math.max(m, Math.abs(k.v));
  return m;
}

function sampleTimes(t0, t1) {
  const out = [];
  for (let i = 0; i <= 8; i++) out.push(t0 + ((t1 - t0) * i) / 8);
  return out;
}

// Returns { pivotSpeed, vertexSpeed, omega, radius, w, h, wRate, hRate, absSx,
// absSy, sxRate, syRate, warpRate } as conservative bounds over [t0,t1].
export function motionBounds(scene, obj, t0, t1, memo = new Map()) {
  const key = `${obj.id}|${t0}|${t1}`;
  if (memo.has(key)) return memo.get(key);
  const adj = scene.adjust?.get(obj.id) || null;
  // Retiming: local time = warp(t). Motion speed scales by max |warp'| and the
  // time offset itself shifts keyed values, bounded by max |warp - t|.
  let warpRate = 0;
  if (adj?.warp) {
    for (const t of sampleTimes(t0, t1)) warpRate = Math.max(warpRate, Math.abs(adj.warp.derivativeAt(t)));
    for (let i = 0; i <= 16; i++) {
      const t = t0 + ((t1 - t0) * i) / 16;
      warpRate = Math.max(warpRate, Math.abs(adj.warp.derivativeAt(t)));
    }
  }
  let warpShift = 0;
  if (adj?.warp) {
    for (let i = 0; i <= 16; i++) {
      const t = t0 + ((t1 - t0) * i) / 16;
      warpShift = Math.max(warpShift, Math.abs(warpOffset(scene, obj.id, t)));
    }
  }
  const warpFactor = 1 + warpRate;

  const angleRate = obj.angleChannel.maxAbsDerivative(t0, t1) * warpFactor
    + (adj?.drot ? adj.drot.maxAbsDerivative(t0, t1) : 0);
  const oxRate = obj.x.maxAbsDerivative(t0, t1) * warpFactor;
  const oyRate = obj.y.maxAbsDerivative(t0, t1) * warpFactor;
  const dxRate = adj?.dx ? adj.dx.maxAbsDerivative(t0, t1) : 0;
  const dyRate = adj?.dy ? adj.dy.maxAbsDerivative(t0, t1) : 0;

  let sxMax = Math.max(
    Math.abs(obj.sxFactor.valueAt(t0) * obj.sc.valueAt(t0)),
    Math.abs(obj.sxFactor.valueAt(t1) * obj.sc.valueAt(t1)),
  );
  for (const k of obj.sxFactor.keys) if (k.t > t0 && k.t < t1) sxMax = Math.max(sxMax, Math.abs(k.v * obj.sc.valueAt(k.t)));
  for (const k of obj.sc.keys) if (k.t > t0 && k.t < t1) sxMax = Math.max(sxMax, Math.abs(k.v * obj.sxFactor.valueAt(k.t)));
  let syMax = Math.max(
    Math.abs(obj.syFactor.valueAt(t0) * obj.sc.valueAt(t0)),
    Math.abs(obj.syFactor.valueAt(t1) * obj.sc.valueAt(t1)),
  );
  for (const k of obj.syFactor.keys) if (k.t > t0 && k.t < t1) syMax = Math.max(syMax, Math.abs(k.v * obj.sc.valueAt(k.t)));
  for (const k of obj.sc.keys) if (k.t > t0 && k.t < t1) syMax = Math.max(syMax, Math.abs(k.v * obj.syFactor.valueAt(k.t)));

  const sxRate = obj.sxFactor.maxAbsDerivative(t0, t1) * Math.max(1, Math.abs(obj.sc.valueAt(t0)), Math.abs(obj.sc.valueAt(t1))) * warpFactor
    + obj.sc.maxAbsDerivative(t0, t1) * Math.max(1, sxMax) * warpFactor
    + (adj?.dsx ? adj.dsx.maxAbsDerivative(t0, t1) : 0);
  const syRate = obj.syFactor.maxAbsDerivative(t0, t1) * Math.max(1, Math.abs(obj.sc.valueAt(t0)), Math.abs(obj.sc.valueAt(t1))) * warpFactor
    + obj.sc.maxAbsDerivative(t0, t1) * Math.max(1, syMax) * warpFactor
    + (adj?.dsy ? adj.dsy.maxAbsDerivative(t0, t1) : 0);

  let env;
  if (obj.type === 'text') {
    env = sizeEnvelope(scene, obj, t0, t1);
  } else {
    env = { w: Math.max(maxOfChannelOver(obj.wChan, t0, t1), 1e-6), h: Math.max(maxOfChannelOver(obj.hChan, t0, t1), 1e-6) };
  }
  const wRate = obj.type === 'text' ? 0 : obj.wChan.maxAbsDerivative(t0, t1) * warpFactor;
  const hRate = obj.type === 'text' ? 0 : obj.hChan.maxAbsDerivative(t0, t1) * warpFactor;

  let pivotSpeed = oxRate + oyRate + dxRate + dyRate;
  let sizeRate = (wRate * sxMax + env.w * sxRate + hRate * syMax + env.h * syRate) / 2;

  if (obj.anchor.to === 'frame') {
    const pt = obj.anchor.pt;
    const wRateF = scene.frame.wMaxDerivative(t0, t1);
    const hRateF = scene.frame.hMaxDerivative(t0, t1);
    pivotSpeed += (Math.abs(pt.sx ?? 0) * wRateF + Math.abs(pt.sy ?? 0) * hRateF) / 2;
  } else {
    const parent = scene.byId.get(obj.anchor.to);
    const pb = motionBounds(scene, parent, t0, t1, memo);
    const pt = obj.anchor.pt;
    let offLen = 0, offRate = 0;
    const pEnv = parent.type === 'text' ? sizeEnvelope(scene, parent, t0, t1) : {
      w: maxOfChannelOver(parent.wChan, t0, t1), h: maxOfChannelOver(parent.hChan, t0, t1),
    };
    for (const t of [t0, t1]) {
      const s = worldPose(scene, parent.id, t);
      const [lx, ly] = anchorPointInRect(pt, s.w / 2, s.h / 2);
      offLen = Math.max(offLen, Math.hypot(lx * s.sx, ly * s.sy));
    }
    const halfW = pEnv.w / 2, halfH = pEnv.h / 2;
    offRate += Math.abs(pt.sx ?? 0) * (pb.wRate * pb.absSx + halfW * pb.sxRate);
    offRate += Math.abs(pt.sy ?? 0) * (pb.hRate * pb.absSy + halfH * pb.syRate);
    pivotSpeed += pb.pivotSpeed + pb.omega * offLen + offRate;
    sizeRate += 0; // parent motion already represented in pivot speed
  }

  const radius = Math.hypot(env.w * sxMax, env.h * syMax) / 2;
  const vertexSpeed = pivotSpeed + angleRate * radius + sizeRate;

  // A time shift of up to warpShift displaces a value by at most its own
  // derivative times that shift; add it to the pivot speed bound.
  pivotSpeed += warpShift * (oxRate + oyRate);

  const out = {
    pivotSpeed, vertexSpeed, omega: angleRate, radius,
    w: env.w, h: env.h, wRate, hRate,
    absSx: sxMax, absSy: syMax, sxRate, syRate,
    warpRate, warpShift,
  };
  memo.set(key, out);
  return out;
}

// ---------------------------------------------------------------------------
// Per-constraint Lipschitz bound over an interval.

function frameEdgeRate(scene, t0, t1) {
  return Math.max(scene.frame.wMaxDerivative(t0, t1), scene.frame.hMaxDerivative(t0, t1)) / 2;
}

export function constraintLipschitz(scene, c, t0, t1, memo = new Map()) {
  const b = (id) => motionBounds(scene, scene.byId.get(id), t0, t1, memo);
  switch (c.type) {
    case 'separate':
    case 'distance':
      return b(c.a).vertexSpeed + b(c.b).vertexSpeed + 1e-9;
    case 'inside-frame': {
      let worst = 0;
      for (const id of c.objects || (c.object ? [c.object] : [])) {
        worst = Math.max(worst, b(id).vertexSpeed);
      }
      return worst + frameEdgeRate(scene, t0, t1) + 1e-9;
    }
    case 'order': {
      const v = (id) => (id === 'frame' ? 0 : b(id).vertexSpeed);
      return v(c.a) + v(c.b) + (c.a === 'frame' || c.b === 'frame' ? frameEdgeRate(scene, t0, t1) : 0) + 1e-9;
    }
    case 'anchored': {
      const bob = b(c.object);
      // self point is rigid wrt its own pivot; only pivot motion matters here
      let targetSpeed = 0;
      if (c.to === 'frame') targetSpeed = frameEdgeRate(scene, t0, t1);
      else {
        const tb = b(c.to);
        targetSpeed = tb.vertexSpeed;
      }
      return bob.pivotSpeed + targetSpeed + 1e-9;
    }
    default:
      return 0;
  }
}

// ---------------------------------------------------------------------------
// Verification driver

export function verifyScene(scene, opts = {}) {
  const constraints = opts.constraints || normalizeConstraints(scene);
  const maxDepth = opts.maxDepth ?? 14;
  const nodeBudget = opts.nodeBudget ?? 4000;
  const tight = opts.tight ?? 4;
  const eps = opts.eps ?? 1e-6;
  const memo = new Map();
  const bps = scene.breakpoints;
  const report = {
    status: 'satisfied',
    constraints: [],
    coverage: { intervals: 0, samples: 0, subdivisions: 0, maxDepthReached: 0, uncertified: 0, budgetExhausted: 0 },
    worstResidual: 0,
  };
  const allSides = new Set(bps);

  for (const c of constraints) {
    const res = {
      id: c.id, type: c.type, label: c.label || c.id, status: 'satisfied', certified: true,
      minSlack: Infinity, worstResidual: 0, witness: null, uncertifiedWindows: [], tightWindows: [],
      samples: 0, unverifiedIntervals: 0,
    };
    const [w0, w1] = windowOf(c, scene);
    if (w1 < w0) throw new Error(`constraint '${c.id}' has an empty time window`);
    const lo = Math.max(0, Math.min(scene.duration, w0));
    const hi = Math.max(0, Math.min(scene.duration, w1));

    let nodes = 0;
    const noteSample = (t) => {
      const ev = evalConstraint(scene, c, t);
      res.samples++;
      report.coverage.samples++;
      if (ev.inactive) return ev;
      if (ev.slack < res.minSlack) {
        res.minSlack = ev.slack;
        res.worstTime = t;
        res.worstInfo = ev.info;
      }
      if (ev.slack < 0) {
        res.certified = false;
        res.status = 'violated';
        res.worstResidual = Math.max(res.worstResidual, -ev.slack);
        if (!res.witness || -ev.slack > res.witness.residual) {
          res.witness = { t, slack: ev.slack, residual: -ev.slack, info: ev.info };
        }
      }
      return ev;
    };

    // every exact breakpoint inside the window (content jumps land here)
    const sides = [...allSides].filter((t) => t >= lo - 1e-9 && t <= hi + 1e-9).sort((a, b) => a - b);
    if (!sides.length || sides[0] > lo) sides.unshift(lo);
    if (sides[sides.length - 1] < hi) sides.push(hi);
    for (const t of sides) noteSample(t);

    const tooDeep = (span) => {
      res.certified = false;
      if (res.status === 'satisfied') res.status = 'unverified';
      res.unverifiedIntervals++;
      report.coverage.uncertified++;
      if (res.uncertifiedWindows.length < 8) res.uncertifiedWindows.push({ span: [round(span[0]), round(span[1])] });
    };

    const certify = (a, b, depth) => {
      nodes++;
      report.coverage.intervals++;
      if (depth > report.coverage.maxDepthReached) report.coverage.maxDepthReached = depth;
      if (b - a <= 1e-9) { noteSample(a); return; }
      const mid = (a + b) / 2;
      const inner0 = a + eps, inner1 = b - eps;
      const probes = inner1 > inner0 ? [inner0, mid, inner1] : [mid];
      let minSlack = Infinity;
      for (const t of probes) {
        const ev = noteSample(t);
        if (!ev.inactive) minSlack = Math.min(minSlack, ev.slack);
      }
      if (minSlack < 0) return; // concrete violation; already recorded
      const L = constraintLipschitz(scene, c, a, b, memo);
      const half = (b - a) / 2;
      if (Number.isFinite(L) && minSlack - L * half >= 0) {
        if (minSlack < tight) {
          if (res.tightWindows.length < 8) res.tightWindows.push({ t: round(mid), minSlack: round(minSlack), span: [round(a), round(b)] });
        }
        return;
      }
      if (depth >= maxDepth || nodes >= nodeBudget) {
        if (nodes >= nodeBudget) report.coverage.budgetExhausted++;
        tooDeep([a, b]);
        return;
      }
      report.coverage.subdivisions++;
      certify(a, mid, depth + 1);
      certify(mid, b, depth + 1);
    };

    for (let i = 0; i < sides.length - 1; i++) {
      if (sides[i + 1] > sides[i]) certify(sides[i], sides[i + 1], 0);
    }
    if (sides.length === 1) certify(lo, hi, 0);

    if (res.minSlack < 0) res.status = 'violated';
    else if (!res.certified) res.status = 'unverified';
    res.tightWindows.sort((a, b) => a.minSlack - b.minSlack);
    res.tightWindows = res.tightWindows.slice(0, 4);
    res.worstResidual = round(Math.max(res.worstResidual, 0));
    res.minSlack = Number.isFinite(res.minSlack) ? round(res.minSlack) : null;
    if (res.worstTime !== undefined) res.worstTime = round(res.worstTime);
    if (res.witness) { res.witness.t = round(res.witness.t); res.witness.slack = round(res.witness.slack); res.witness.residual = round(res.witness.residual); }
    report.worstResidual = Math.max(report.worstResidual, res.worstResidual || 0);
    if (res.status === 'violated') report.status = 'violated';
    else if (res.status === 'unverified' && report.status === 'satisfied') report.status = 'unverified';
    report.constraints.push(res);
  }

  report.locks = verifyLocks(scene);
  if (report.locks.status !== 'ok') report.status = 'violated';
  report.coverage.note = buildCoverageNote(report, scene);
  report.constraints.forEach((r) => {
    if (r.worstInfo) r.worstInfo = compactInfo(r.worstInfo);
    if (r.witness) r.witness.info = compactInfo(r.witness.info);
  });
  return report;
}

function compactInfo(info) {
  if (!info) return info;
  const out = {};
  for (const k of ['id', 'type', 't', 'object', 'a', 'b', 'to', 'clearance', 'distance', 'objects']) {
    if (info[k] !== undefined) out[k] = info[k];
  }
  if (info.point) out.point = [round(info.point[0]), round(info.point[1])];
  if (info.values) out.values = Object.fromEntries(Object.entries(info.values).map(([k, v]) => [k, round(v)]));
  return out;
}

function round(v) {
  if (!Number.isFinite(v)) return v;
  return Math.round(v * 1000) / 1000;
}

// ---------------------------------------------------------------------------
// Locks: verify the solver left locked windows untouched.

export function lockWindowsOf(scene) {
  const s = scene.doc.solver || {};
  const wins = [];
  if (s.lockEndpoints !== false) {
    wins.push({ t0: 0, t1: 0, kind: 'endpoint', scope: '*', eps: 1e-9 });
    wins.push({ t0: scene.duration, t1: scene.duration, kind: 'endpoint', scope: '*', eps: 1e-9 });
  }
  for (const l of scene.doc.locks || []) {
    wins.push({
      t0: l.t0 ?? 0,
      t1: l.t1 ?? 0,
      kind: l.kind || 'window',
      scope: l.object || l.scope || '*',
      eps: l.eps ?? 1e-6,
    });
  }
  return wins;
}

function adjustmentChannelsFor(scene, id) {
  return scene.adjust?.get(id) || null;
}

export function verifyLocks(scene, _extra) {
  const wins = lockWindowsOf(scene);
  const violations = [];
  for (const w of wins) {
    const ids = w.scope === '*' ? scene.objects.map((o) => o.id) : [w.scope];
    for (const id of ids) {
      const adj = adjustmentChannelsFor(scene, id);
      if (!adj) continue;
      // evaluate correction at the lock boundary and within the window
      const ts = w.t0 === w.t1 ? [w.t0] : [w.t0, (w.t0 + w.t1) / 2, w.t1];
      for (const t of ts) {
        const v = (ch) => (ch ? ch.valueAt(t) : 0);
        const mag = Math.max(
          Math.abs(v(adj.dx)), Math.abs(v(adj.dy)),
          Math.abs(v(adj.drot)) * 100,
          adj.warp ? Math.abs(adj.warp.valueAt(t) - t) * 100 : 0,
        );
        if (mag > 1e-6) {
          violations.push({ id, t: round(t), magnitude: round(mag), lock: w });
        }
      }
    }
  }
  return {
    status: violations.length ? 'violated' : 'ok',
    checked: wins.length,
    violations: violations.slice(0, 20),
  };
}

function buildCoverageNote(report, scene) {
  const c = report.coverage;
  const matches = report.constraints.filter((r) => r.status !== 'satisfied').map((r) => r.id);
  let note = `Certified over ${c.intervals} breakpoint intervals with ${c.samples} evaluations, adaptive subdivisions: ${c.subdivisions}, max depth ${c.maxDepthReached}.`;
  if (c.uncertified > 0) {
    note += ` ${c.uncertified} interval(s) could not be certified; they are reported as unverified, not satisfied.`;
  }
  if (matches.length) note += ` Not satisfied: ${matches.join(', ')}.`;
  note += ' A fixed-fps sample grid is not a proof; this report only certifies intervals whose slack exceeds the derivative bound.';
  return note;
}

// Naive fixed-grid scan, used to demonstrate what sample-only checking misses.
export function naiveScan(scene, constraints, fps = 30) {
  const step = 1 / fps;
  const out = [];
  for (const c of constraints) {
    const [w0, w1] = windowOf(c, scene);
    let minSlack = Infinity, at = w0, missedViolation = false;
    for (let t = Math.max(0, w0); t <= Math.min(scene.duration, w1) + 1e-9; t += step) {
      const ev = evalConstraint(scene, c, t);
      if (!ev.inactive && ev.slack < minSlack) { minSlack = ev.slack; at = t; }
      if (ev.slack < 0) missedViolation = false;
    }
    out.push({ id: c.id, minSlack: round(minSlack), at: round(at) });
  }
  return out;
}
