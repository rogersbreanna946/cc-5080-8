// Motion channels and frame channel.
//
// Numeric channels interpolate keyframes with a strictly monotone cubic
// (PCHIP), so holds stay held and easing never overshoots. Each channel also
// reports exact interval derivative bounds, which lets the verifier prove
// continuity of derived quantities between samples instead of trusting the
// sample grid.
//
// Exported angles are radians; the scene layer handles degree input and
// angle keys expressed relative to another object.

import { pchipSlopes } from './util.mjs';

export const DEG = Math.PI / 180;

function normalizeKeys(keys, fallback) {
  const arr = (keys && keys.length ? keys : [{ t: 0, v: fallback }])
    .map((k) => {
      const val = k.v !== undefined ? k.v : k.value;
      return { t: Number(k.t ?? 0), v: Number(val ?? fallback ?? 0) };
    })
    .sort((a, b) => a.t - b.t);
  // collapse exact-duplicate times (last wins) so slopes are well-defined
  const out = [];
  for (const k of arr) {
    if (out.length && Math.abs(k.t - out[out.length - 1].t) < 1e-9) out[out.length - 1] = k;
    else out.push(k);
  }
  return out;
}

export function makeChannel(keys, fallback = 0) {
  const ks = normalizeKeys(keys, fallback);
  const ts = ks.map((k) => k.t);
  const vs = ks.map((k) => k.v);
  const slopes = ks.length > 1 ? pchipSlopes(ts, vs) : [0];

  function valueAt(t) {
    if (ks.length === 1) return vs[0];
    if (t <= ts[0]) return vs[0];
    if (t >= ts[ts.length - 1]) return vs[vs.length - 1];
    let lo = 0, hi = ts.length - 1;
    while (hi - lo > 1) {
      const mid = (lo + hi) >> 1;
      if (ts[mid] <= t) lo = mid; else hi = mid;
    }
    const h = ts[hi] - ts[lo];
    const s = (t - ts[lo]) / h;
    const s2 = s * s, s3 = s2 * s;
    const h00 = 2 * s3 - 3 * s2 + 1;
    const h10 = s3 - 2 * s2 + s;
    const h01 = -2 * s3 + 3 * s2;
    const h11 = s3 - s2;
    return h00 * vs[lo] + h10 * h * slopes[lo] + h01 * vs[hi] + h11 * h * slopes[hi];
  }

  function derivativeAt(t) {
    if (ks.length === 1) return 0;
    if (t < ts[0] || t > ts[ts.length - 1]) return 0;
    let lo = 0;
    while (lo < ts.length - 2 && ts[lo + 1] < t) lo++;
    const h = ts[lo + 1] - ts[lo];
    const s = (t - ts[lo]) / h;
    const s2 = s * s;
    const d00 = 6 * s2 - 6 * s;
    const d10 = 3 * s2 - 4 * s + 1;
    const d01 = -6 * s2 + 6 * s;
    const d11 = 3 * s2 - 2 * s;
    return (d00 * vs[lo] + d10 * h * slopes[lo] + d01 * vs[lo + 1] + d11 * h * slopes[lo + 1]) / h;
  }

  // Exact supremum of |d value/dt| on [t0,t1]. The derivative of a Hermite
  // segment is a quadratic in the normalized parameter, so its extrema on the
  // segment are the endpoints plus at most one interior stationary point. This
  // bound is what lets the verifier certify motion between samples.
  function maxAbsDerivative(t0, t1) {
    if (ks.length === 1) return 0;
    if (t1 < ts[0] || t0 > ts[ts.length - 1]) return 0;
    let best = 0;
    const a0 = Math.max(0, Math.min(ts.length - 2, findSeg(t0)));
    const a1 = Math.max(0, Math.min(ts.length - 2, findSeg(t1)));
    for (let i = a0; i <= a1; i++) {
      const lo = Math.max(t0, ts[i]);
      const hi = Math.min(t1, ts[i + 1]);
      if (hi < lo) continue;
      const h = ts[i + 1] - ts[i];
      if (h <= 0) continue;
      const A = 6 * (vs[i] - vs[i + 1]) + 3 * h * (slopes[i] + slopes[i + 1]);
      const B = 6 * (vs[i + 1] - vs[i]) - 4 * h * slopes[i] - 2 * h * slopes[i + 1];
      const C = h * slopes[i];
      const q = (s) => (A * s * s + B * s + C) / h;
      const sLo = (lo - ts[i]) / h;
      const sHi = (hi - ts[i]) / h;
      best = Math.max(best, Math.abs(q(sLo)), Math.abs(q(sHi)));
      if (Math.abs(A) > 1e-15) {
        const sStar = -B / (2 * A);
        if (sStar >= sLo && sStar <= sHi) best = Math.max(best, Math.abs(q(sStar)));
      }
    }
    return best;
  }

  function findSeg(t) {
    if (t <= ts[0]) return 0;
    if (t >= ts[ts.length - 1]) return Math.max(0, ts.length - 2);
    let lo = 0, hi = ts.length - 1;
    while (hi - lo > 1) {
      const mid = (lo + hi) >> 1;
      if (ts[mid] <= t) lo = mid; else hi = mid;
    }
    return lo;
  }

  // Supremum of |value| on [t0,t1]. PCHIP is monotone within each key segment,
  // so the extreme lies at an interval endpoint or an enclosed key.
  function maxAbsValue(t0, t1) {
    let best = Math.max(Math.abs(valueAt(t0)), Math.abs(valueAt(t1)));
    for (const v of vs) best = Math.max(best, Math.abs(v));
    return best;
  }

  // Lipschitz bound of the channel (max |d value/dt| over its whole domain).
  const lip = maxAbsDerivative(0, sceneEnd(ts));

  return {
    keys: ks,
    times: ts,
    values: vs,
    valueAt,
    derivativeAt,
    maxAbsDerivative,
    maxAbsValue,
    lipschitz: lip,
    domain: ks.length ? [Math.max(0, ts[0]), ts[ts.length - 1]] : [0, 0],
    isConstant: vs.every((v) => Math.abs(v - vs[0]) < 1e-12),
  };
}

function sceneEnd(ts) { return ts.length ? ts[ts.length - 1] : 0; }

// Channel arithmetic on a shared key grid (used to compose solver
// corrections with the authored motion).
export function addChannels(a, b) {
  if (!a) return b;
  if (!b) return a;
  const ts = [...new Set([...a.times, ...b.times])].sort((x, y) => x - y);
  return makeChannel(ts.map((t) => ({ t, v: a.valueAt(t) + b.valueAt(t) })));
}

// Compose retiming offsets: warp(t) = t + offA(t) + offB(t).
export function composeWarpOffsets(a, b) {
  if (!a) return b;
  if (!b) return a;
  const ts = [...new Set([...a.times, ...b.times])].sort((x, y) => x - y);
  return makeChannel(ts.map((t) => ({ t, v: t + (a.valueAt(t) - t) + (b.valueAt(t) - t) })), ts[0]);
}

export function makeFrame(keys) {
  const ts = keys.map((k) => k.t);
  const chW = makeChannel(keys.map((k) => ({ t: k.t, v: k.w })));
  const chH = makeChannel(keys.map((k) => ({ t: k.t, v: k.h })));
  return {
    wAt: chW.valueAt,
    hAt: chH.valueAt,
    aspectAt: (t) => chW.valueAt(t) / chH.valueAt(t),
    wMaxDerivative: chW.maxAbsDerivative,
    hMaxDerivative: chH.maxAbsDerivative,
    keys,
    times: ts,
    isStatic: chW.isConstant && chH.isConstant,
    valueAt(t) {
      return { w: chW.valueAt(t), h: chH.valueAt(t) };
    },
  };
}

