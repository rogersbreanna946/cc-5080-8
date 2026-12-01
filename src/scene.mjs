// Scene compilation.
//
// An authored document is compiled once into per-object channel functions.
// Everything downstream (solver, verifier, renderer, UI) evaluates pure
// functions of time: worldPose(scene, id, t) and worldPoly(scene, id, t).
//
// Pose composition, per object:
//   A(t) = anchor object's world pose (or the frame rectangle when to='frame')
//   P(t) = anchorPoint(A(t)) + (x(t), y(t))
//   rot  = angle(t) [+ A.rot when anchor.rotFollow]
//   size = intrinsic size(t) * (sx(t), sy(t))
// The anchor point is expressed in the anchor's local rect and then rotated
// with it, so a resizing or rotating anchor moves the attachment honestly.
//
// Text objects take their size from real glyph metrics of their current
// content. Content may be keyed ({t, text}[]); bounds are measured per
// content, never estimated from character counts.
//
// Author rotations are degrees clockwise; the kernel stores radians.

import { DEG, makeChannel, makeFrame } from './motion.mjs';
import { placePoly, rectCorners, rotatePoints } from './geometry.mjs';
import { textLineLayout } from './text.mjs';

export class SceneError extends Error {
  constructor(message, path) {
    super(message);
    this.name = 'SceneError';
    this.path = path;
  }
}

export function paramValue(v, params) {
  if (v == null) return 0;
  if (typeof v === 'number') return v;
  if (typeof v === 'string') {
    if (!(v in params)) throw new SceneError(`unknown parameter '${v}'`);
    return Number(params[v]);
  }
  if (typeof v === 'object' && v.p) {
    if (!(v.p in params)) throw new SceneError(`unknown parameter '${v.p}'`);
    return Number(params[v.p]) * (v.mul ?? 1) + (v.add ?? 0);
  }
  throw new SceneError(`invalid numeric value ${JSON.stringify(v)}`);
}

export function anchorPointInRect(pt, hw, hh) {
  if (!pt) return [0, 0];
  if (pt.box) {
    switch (pt.box) {
      case 'center': return [0, 0];
      case 'top': return [0, -hh];
      case 'bottom': return [0, hh];
      case 'left': return [-hw, 0];
      case 'right': return [hw, 0];
      case 'top-left': return [-hw, -hh];
      case 'top-right': return [hw, -hh];
      case 'bottom-left': return [-hw, hh];
      case 'bottom-right': return [hw, hh];
      default: throw new SceneError(`unknown anchor box '${pt.box}'`);
    }
  }
  return [(pt.sx ?? 0) * hw, (pt.sy ?? 0) * hh];
}

function normalizeFrame(doc) {
  const base = { w: Number(doc.canvas?.width ?? 1080), h: Number(doc.canvas?.height ?? 720) };
  const f = doc.frame;
  if (!f) {
    const c = doc.canvas || {};
    if (c.width && c.height && !c.dynamic) {
      return [{ t: 0, w: base.w, h: base.h }, { t: doc.duration, w: base.w, h: base.h }];
    }
    return [{ t: 0, w: base.w, h: base.h }, { t: doc.duration, w: base.w, h: base.h }];
  }
  if (Array.isArray(f)) {
    if (!f.length) throw new SceneError('frame array must not be empty');
    return f
      .map((k) => ({ t: Number(k.t ?? 0), w: Number(k.w ?? base.w), h: Number(k.h ?? base.h) }))
      .sort((a, b) => a.t - b.t);
  }
  return [
    { t: 0, w: Number(f.w ?? base.w), h: Number(f.h ?? base.h) },
    { t: doc.duration, w: Number(f.w ?? base.w), h: Number(f.h ?? base.h) },
  ];
}

function contentType(o) {
  return o.type || (o.text !== undefined ? 'text' : 'rect');
}

function textKeysOf(raw) {
  if (raw.text === undefined) return [];
  if (Array.isArray(raw.text)) {
    return raw.text
      .map((k) => ({ t: Number(k.t ?? 0), text: String(k.text ?? '') }))
      .sort((a, b) => a.t - b.t);
  }
  return [{ t: 0, text: String(raw.text) }];
}

function channelFrom(keys, params, fallback) {
  if (keys == null) return makeChannel([], paramValue(fallback ?? 0, params));
  if (!Array.isArray(keys)) {
    return makeChannel([{ t: 0, v: paramValue(keys, params) }], 0);
  }
  const mapped = keys.map((k) => ({
    t: Number(k.t ?? 0),
    v: paramValue(k.v !== undefined ? k.v : k.value, params),
  }));
  return makeChannel(mapped, paramValue(fallback ?? 0, params));
}

function angleKeysOf(raw, params) {
  const src = raw.angle !== undefined ? raw.angle : raw.rot;
  if (src == null) return [];
  const list = Array.isArray(src) ? src : [src];
  const keys = list.map((k) => {
    if (!Array.isArray(src)) {
      const deg = typeof src === 'number' ? src : paramValue(src, params);
      return { t: 0, v: deg * DEG };
    }
    const rawV = k.v !== undefined ? k.v : k.value;
    if (rawV && typeof rawV === 'object' && rawV.relTo) {
      return { t: Number(k.t ?? 0), relTo: rawV.relTo, add: Number(rawV.add ?? 0) * DEG };
    }
    const deg = typeof rawV === 'number' ? rawV : paramValue(rawV ?? 0, params);
    return { t: Number(k.t ?? 0), v: deg * DEG };
  }).sort((a, b) => a.t - b.t);
  // unwrap absolute keys around a non-relative pivot
  let prev = null;
  return keys.map((k) => {
    if (k.relTo) return k;
    let v = k.v;
    if (prev !== null) {
      while (v - prev > Math.PI) v -= 2 * Math.PI;
      while (v - prev < -Math.PI) v += 2 * Math.PI;
    }
    prev = v;
    return { t: k.t, v };
  });
}

export function compileScene(doc, measurer) {
  if (!doc || typeof doc !== 'object') throw new SceneError('document must be an object');
  if (!(doc.duration > 0)) throw new SceneError('duration must be > 0');
  const params = doc.params || {};
  const ids = new Set();
  const objects = (doc.objects || []).map((raw, idx) => {
    if (!raw.id) throw new SceneError(`objects[${idx}] is missing an id`);
    if (ids.has(raw.id)) throw new SceneError(`duplicate object id '${raw.id}'`);
    ids.add(raw.id);
    const p = { ...params, ...(raw.params || {}) };
    const type = contentType(raw);
    const anchor = raw.anchor || { to: 'frame', pt: { sx: 0, sy: 0 } };
    if (!anchor.to) throw new SceneError(`object '${raw.id}' anchor needs a target`);
    return {
      id: raw.id,
      label: raw.label || raw.id,
      type,
      raw,
      params: p,
      x: channelFrom(raw.x, p, 0),
      y: channelFrom(raw.y, p, 0),
      sxFactor: channelFrom(raw.sx, p, 1),
      syFactor: channelFrom(raw.sy, p, 1),
      sc: channelFrom(raw.scale, p, 1),
      wChan: channelFrom(raw.w, p, 0),
      hChan: channelFrom(raw.h, p, 0),
      angleKeys: angleKeysOf(raw, p),
      angleChannel: null,
      movable: raw.movable !== false,
      anchor: {
        to: anchor.to,
        pt: anchor.pt || { sx: 0, sy: 0 },
        rotFollow: !!anchor.rotFollow,
      },
      textKeys: textKeysOf(raw),
      font: raw.font
        ? {
            family: raw.font.family || 'DejaVu Sans',
            weight: raw.font.weight ?? 400,
            size: raw.font.size ?? 32,
            lineHeight: raw.font.lineHeight ?? 1.16,
          }
        : null,
      textAlign: raw.textAlign || 'center',
      padX: raw.padX ?? 0,
      padY: raw.padY ?? 0,
      style: raw.style || {},
      authored: {
        x: raw.x || null,
        y: raw.y || null,
        sx: raw.sx || null,
        sy: raw.sy || null,
      },
    };
  });

  const byId = new Map(objects.map((o) => [o.id, o]));
  for (const o of objects) {
    if (o.anchor.to !== 'frame' && !byId.has(o.anchor.to)) {
      throw new SceneError(`object '${o.id}' anchors to unknown object '${o.anchor.to}'`);
    }
    for (const k of o.angleKeys) {
      if (k.relTo === o.id) throw new SceneError(`object '${o.id}' cannot rotate relative to itself`);
      if (k.relTo && !byId.has(k.relTo)) {
        throw new SceneError(`object '${o.id}' rotates relative to unknown object '${k.relTo}'`);
      }
    }
  }
  // anchor cycles
  const color = new Map();
  const visit = (id, stack) => {
    if (color.get(id) === 1) throw new SceneError(`anchor cycle: ${[...stack, id].join(' -> ')}`);
    if (color.get(id) === 2) return;
    color.set(id, 1);
    const next = byId.get(id).anchor.to;
    if (next && next !== 'frame') visit(next, [...stack, id]);
    color.set(id, 2);
  };
  for (const o of objects) visit(o.id, []);

  if (!measurer) throw new SceneError('a text measurer is required');

  const scene = {
    doc,
    duration: doc.duration,
    fps: doc.fps ?? 30,
    params,
    objects,
    byId,
    frame: makeFrame(normalizeFrame(doc)),
    measurer,
    poseMemo: new Map(),
    adjust: new Map(),
    textBoundsCache: new Map(),
    breakpoints: null,
  };

  validateObjects(scene);
  resolveAngles(scene);
  // A solved document carries its correction channels (see solver.mjs);
  // recompiling it reproduces the solved motion without re-running the solver.
  scene.adjust = buildAdjustmentsFromCorrections(scene, doc.corrections || {});
  scene.breakpoints = collectBreakpoints(scene);
  return scene;
}

// Rebuild the runtime adjustment map from serialized correction keys. Warp
// corrections are stored as offsets (warp(t) - t) so identity is all-zero.
export function buildAdjustmentsFromCorrections(scene, corrections) {
  const m = new Map();
  for (const [id, c] of Object.entries(corrections || {})) {
    if (!scene.byId.has(id)) continue;
    const a = {};
    if (c.dx && c.dx.length) a.dx = makeChannel(c.dx.map((k) => ({ t: k.t, v: k.v })));
    if (c.dy && c.dy.length) a.dy = makeChannel(c.dy.map((k) => ({ t: k.t, v: k.v })));
    if (c.dsx && c.dsx.length) a.dsx = makeChannel(c.dsx.map((k) => ({ t: k.t, v: k.v })));
    if (c.dsy && c.dsy.length) a.dsy = makeChannel(c.dsy.map((k) => ({ t: k.t, v: k.v })));
    if (c.drot && c.drot.length) a.drot = makeChannel(c.drot.map((k) => ({ t: k.t, v: k.v })));
    if (c.warpOffset && c.warpOffset.length) {
      a.warp = makeChannel(c.warpOffset.map((k) => ({ t: k.t, v: k.t + k.v })));
    }
    m.set(id, a);
  }
  return m;
}

function validateObjects(scene) {
  for (const o of scene.objects) {
    if (o.type === 'text') {
      if (!o.font) throw new SceneError(`text object '${o.id}' needs a font`);
      if (!o.textKeys.length) throw new SceneError(`text object '${o.id}' needs text`);
    } else if (o.type === 'rect') {
      if (o.wChan.isConstant && o.wChan.values[0] <= 0) throw new SceneError(`rect '${o.id}' needs a positive w`);
      if (o.hChan.isConstant && o.hChan.values[0] <= 0) throw new SceneError(`rect '${o.id}' needs a positive h`);
      if (!o.wChan.isConstant && Math.min(...o.wChan.values) <= 0) throw new SceneError(`rect '${o.id}' width keys must stay positive`);
      if (!o.hChan.isConstant && Math.min(...o.hChan.values) <= 0) throw new SceneError(`rect '${o.id}' height keys must stay positive`);
    } else {
      throw new SceneError(`object '${o.id}' has unknown type '${o.type}'`);
    }
  }
}

function resolveAngles(scene) {
  const resolving = new Set();
  function resolve(obj) {
    if (obj.angleChannel) return obj.angleChannel;
    if (resolving.has(obj.id)) throw new SceneError(`relative-angle cycle at '${obj.id}'`);
    resolving.add(obj.id);
    const keys = obj.angleKeys.map((k) => {
      if (!k.relTo) return { t: k.t, v: k.v };
      const ref = scene.byId.get(k.relTo);
      resolve(ref);
      return { t: k.t, v: ref.angleChannel.valueAt(k.t) + k.add };
    }).sort((a, b) => a.t - b.t);
    // unwrap the resolved sequence so rotations relative to a spinning object
    // stay continuous
    let prev = null;
    const unwrapped = keys.map((k) => {
      let v = k.v;
      if (prev !== null) {
        while (v - prev > Math.PI) v -= 2 * Math.PI;
        while (v - prev < -Math.PI) v += 2 * Math.PI;
      }
      prev = v;
      return { t: k.t, v };
    });
    obj.angleChannel = makeChannel(unwrapped, 0);
    resolving.delete(obj.id);
    return obj.angleChannel;
  }
  for (const o of scene.objects) resolve(o);
}

// ---------------------------------------------------------------------------
// Text measurement

export function textContentAt(obj, t) {
  let cur = obj.textKeys[0].text;
  for (const k of obj.textKeys) {
    if (k.t <= t + 1e-9) cur = k.text;
    else break;
  }
  return cur;
}

export function textMetricsAt(scene, obj, t) {
  const content = textContentAt(obj, t);
  const key = `${obj.id}|${content}`;
  if (scene.textBoundsCache.has(key)) return scene.textBoundsCache.get(key);
  const m = scene.measurer.measure(content, obj.font);
  const layout = textLineLayout(m, obj.font);
  const box = { content, m, layout, w: m.width + 2 * obj.padX, h: m.height + 2 * obj.padY };
  scene.textBoundsCache.set(key, box);
  return box;
}

// Intrinsic (unscaled) size at time t.
export function intrinsicSize(scene, obj, t) {
  if (obj.type === 'text') {
    const b = textMetricsAt(scene, obj, t);
    return { w: b.w, h: b.h };
  }
  return { w: Math.abs(obj.wChan.valueAt(t)), h: Math.abs(obj.hChan.valueAt(t)) };
}

// Largest intrinsic size on the closed interval (for conservative occupancy;
// text content changes are treated as instantaneous jumps between measured
// boxes, so the envelope is the max over both sides of each content change).
export function sizeEnvelope(scene, obj, t0, t1) {
  let w = 0, h = 0;
  const note = (tt) => {
    const s = intrinsicSize(scene, obj, tt);
    w = Math.max(w, s.w);
    h = Math.max(h, s.h);
  };
  note(t0);
  note(t1);
  note((t0 + t1) / 2);
  if (obj.type === 'rect') {
    for (const k of obj.wChan.keys) if (k.t >= t0 && k.t <= t1) note(k.t);
    for (const k of obj.hChan.keys) if (k.t >= t0 && k.t <= t1) note(k.t);
  } else {
    for (const k of obj.textKeys) if (k.t >= t0 && k.t <= t1) note(k.t);
  }
  return { w, h };
}

// ---------------------------------------------------------------------------
// Breakpoints: every channel key time, every frame key and every text content
// key, propagated down anchor chains (children inherit the times at which
// their attachment geometry changes).

function ownTimes(obj) {
  return [
    ...obj.x.times, ...obj.y.times, ...obj.sxFactor.times, ...obj.syFactor.times,
    ...obj.sc.times, ...obj.wChan.times, ...obj.hChan.times,
    ...obj.angleChannel.times, ...obj.textKeys.map((k) => k.t),
  ];
}

export function collectBreakpoints(scene) {
  const set = new Set([0, scene.duration]);
  for (const o of scene.objects) ownTimes(o).forEach((t) => set.add(roundT(t)));
  for (const k of scene.frame.keys) set.add(roundT(k.t));
  for (const fn of scene.adjust.values()) {
    for (const k of ['dx', 'dy', 'dsx', 'dsy', 'drot', 'warp']) {
      if (fn[k]) fn[k].times.forEach((t) => set.add(roundT(t)));
    }
  }

  const childrenOf = new Map();
  for (const o of scene.objects) {
    if (o.anchor.to && o.anchor.to !== 'frame') {
      if (!childrenOf.has(o.anchor.to)) childrenOf.set(o.anchor.to, []);
      childrenOf.get(o.anchor.to).push(o.id);
    }
  }
  const closureTimes = (id, memo = new Map()) => {
    if (memo.has(id)) return memo.get(id);
    const o = scene.byId.get(id);
    const ts = new Set(ownTimes(o).map(roundT));
    if (o.anchor.to && o.anchor.to !== 'frame') {
      for (const t of closureTimes(o.anchor.to, memo)) ts.add(t);
    }
    const arr = [...ts];
    memo.set(id, arr);
    return arr;
  };
  const memo = new Map();
  for (const o of scene.objects) closureTimes(o.id, memo).forEach((t) => set.add(t));

  return [...set].filter((t) => t >= 0 && t <= scene.duration + 1e-9).sort((a, b) => a - b);
}

function roundT(t) { return Math.round(t * 1e6) / 1e6; }

// ---------------------------------------------------------------------------
// Poses and geometry (with solver adjustments applied)

export function frameRect(scene, t) {
  const { w, h } = scene.frame.valueAt(t);
  return { cx: 0, cy: 0, w, h, rot: 0 };
}

// Adjustment objects produced by the solver: per-object functions of time for
// delta translation, delta scale, delta rotation. Missing pieces are zero.
export function localTime(scene, id, t) {
  const adj = scene.adjust.get(id);
  const w = adj && adj.warp;
  if (!w) return t;
  return w.valueAt(t);
}

// Global offset applied to an object's authored motion at time t (0 if none),
// used by the verifier to bound retiming speed.
export function warpOffset(scene, id, t) {
  const adj = scene.adjust.get(id);
  if (!adj || !adj.warp) return 0;
  return adj.warp.valueAt(t) - t;
}

export function setAdjustments(scene, adjust) {
  scene.adjust = adjust;
  scene.poseMemo.clear();
}

// Adjustment lookups are cheap (a Map get + channel call); no per-object memo
// is kept because the solver swaps the adjustment map between candidates and
// must never read a stale entry.
function adjustFor(scene, id) {
  return scene.adjust.get(id) || null;
}

// World pose of an object at time t: { x, y, rot, sx, sy, w, h, anchorPt }.
export function worldPose(scene, id, t) {
  let perTime = scene.poseMemo.get(t);
  if (perTime && perTime.has(id)) return perTime.get(id);
  if (scene.poseMemo.size > 4000) scene.poseMemo.clear();
  const obj = scene.byId.get(id);
  if (!obj) throw new SceneError(`unknown object '${id}'`);

  // anchor geometry
  let ax = 0, ay = 0, arot = 0;
  if (obj.anchor.to === 'frame') {
    const f = scene.frame.valueAt(t);
    const [lx, ly] = anchorPointInRect(obj.anchor.pt, f.w / 2, f.h / 2);
    ax = lx; ay = ly;
  } else {
    const ap = worldPose(scene, obj.anchor.to, t);
    const [lx, ly] = anchorPointInRect(obj.anchor.pt, ap.w / 2, ap.h / 2);
    const c = Math.cos(ap.rot), s = Math.sin(ap.rot);
    ax = ap.x + lx * c - ly * s;
    ay = ap.y + lx * s + ly * c;
    arot = ap.rot;
  }

  const adj = adjustFor(scene, id);
  // Local (warped) time governs the object's authored motion; the anchor
  // geometry is evaluated at global time so attachment is physical. `dt` is a
  // small additive time offset used inside verification windows.
  const lt = localTime(scene, id, t);
  const dx = adj?.dx ? adj.dx.valueAt(t) : 0;
  const dy = adj?.dy ? adj.dy.valueAt(t) : 0;
  let rot = obj.angleChannel.valueAt(lt);
  if (obj.anchor.rotFollow) rot += arot;
  if (adj?.drot) rot += adj.drot.valueAt(t);
  const sx = Math.max(0, obj.sxFactor.valueAt(lt) * obj.sc.valueAt(lt) + (adj?.dsx ? adj.dsx.valueAt(t) : 0));
  const sy = Math.max(0, obj.syFactor.valueAt(lt) * obj.sc.valueAt(lt) + (adj?.dsy ? adj.dsy.valueAt(t) : 0));
  const size = intrinsicSize(scene, obj, lt);

  const pose = {
    x: ax + obj.x.valueAt(lt) + dx,
    y: ay + obj.y.valueAt(lt) + dy,
    rot,
    sx,
    sy,
    w: size.w,
    h: size.h,
    ax, ay, arot, lt,
  };
  if (!perTime) { perTime = new Map(); scene.poseMemo.set(t, perTime); }
  perTime.set(id, pose);
  return pose;
}

// World polygon of an object at time t (its four corners).
export function worldPoly(scene, id, t) {
  const pose = worldPose(scene, id, t);
  const local = rectCorners(0, 0, pose.w, pose.h);
  const scaled = local.map(([x, y]) => [x * pose.sx, y * pose.sy]);
  const rotated = pose.rot ? rotatePoints(scaled, pose.rot) : scaled;
  return rotated.map(([x, y]) => [x + pose.x, y + pose.y]);
}

export function worldAabb(scene, id, t) {
  const poly = worldPoly(scene, id, t);
  let x0 = Infinity, y0 = Infinity, x1 = -Infinity, y1 = -Infinity;
  for (const [x, y] of poly) {
    if (x < x0) x0 = x;
    if (y < y0) y0 = y;
    if (x > x1) x1 = x;
    if (y > y1) y1 = y;
  }
  return { x0, y0, x1, y1, cx: (x0 + x1) / 2, cy: (y0 + y1) / 2, hw: (x1 - x0) / 2, hh: (y1 - y0) / 2 };
}
