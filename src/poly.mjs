// Exact cubic pieces and real-root isolation for the acceptance oracle.
//
// A PCHIP channel is a piecewise cubic Hermite curve. On every segment
// [t_i, t_{i+1}] its value is exactly a cubic in the normalised local parameter
// s = (t - t_i) / h. This module re-derives the coefficients from the channel's
// stored keys and slopes (Fritsch-Carlson, the same rule the motion layer
// uses) so acceptance can reason about the *exact* polynomial instead of
// trusting samples.
//
// A polynomial is a coefficient array [c0, c1, ...] of c0 + c1 u + c2 u^2 + ...
// over the unit interval u in [0, 1].

import { pchipSlopes } from './util.mjs';

function channelData(channel) {
  const ts = channel.keys.map((k) => k.t);
  const vs = channel.keys.map((k) => k.v);
  const slopes = ts.length > 1 ? pchipSlopes(ts, vs) : [0];
  return { ts, vs, slopes };
}

// Hermite cubic on segment i, expressed in its parent normalised s in [0,1].
function segCoeff(ts, vs, slopes, i) {
  const h = ts[i + 1] - ts[i];
  const v0 = vs[i], v1 = vs[i + 1], m0 = slopes[i], m1 = slopes[i + 1];
  return [
    v0,
    h * m0,
    -3 * v0 + 3 * v1 - h * (2 * m0 + m1),
    2 * v0 - 2 * v1 + h * (m0 + m1),
  ];
}

// Expand p(s0 + du * u) from coefficients in s.
function rebase(coeffS, s0, du) {
  const out = [0, 0, 0, 0];
  for (let k = 0; k < 4; k++) {
    const ck = coeffS[k] || 0;
    if (ck === 0) continue;
    if (k === 0) out[0] += ck;
    else if (k === 1) { out[0] += ck * s0; out[1] += ck * du; }
    else if (k === 2) { out[0] += ck * s0 * s0; out[1] += ck * 2 * s0 * du; out[2] += ck * du * du; }
    else {
      out[0] += ck * s0 * s0 * s0;
      out[1] += ck * 3 * s0 * s0 * du;
      out[2] += ck * 3 * s0 * du * du;
      out[3] += ck * du * du * du;
    }
  }
  return trimZero(out);
}

// Exact value polynomial of `channel` on [a, b], where [a, b] lies entirely
// within a single segment (or entirely outside the key domain, in which case
// the channel holds a constant). Returns coefficients over u in [0,1] of the
// interval [a,b].
export function valuePolyOn(channel, a, b) {
  const { ts, vs, slopes } = channelData(channel);
  if (b - a <= 0) return [0];
  if (ts.length <= 1) return trimZero([vs[0] ?? 0]);
  if (a < ts[0] || b > ts[ts.length - 1]) {
    // Hold: constant at whichever end the sub-interval touches.
    return trimZero([a < ts[0] ? (vs[0] ?? 0) : (vs[vs.length - 1] ?? 0)]);
  }
  const i = segmentIndex(ts, a, b);
  const h = ts[i + 1] - ts[i];
  const s0 = (a - ts[i]) / h;
  const du = (b - a) / h;
  return rebase(segCoeff(ts, vs, slopes, i), s0, du);
}

function segmentIndex(ts, a, b) {
  for (let i = 0; i < ts.length - 1; i++) {
    if (a >= ts[i] - 1e-12 && b <= ts[i + 1] + 1e-12) return i;
  }
  // Fallback: nearest segment containing the midpoint.
  const m = (a + b) / 2;
  let best = 0, bestD = Infinity;
  for (let i = 0; i < ts.length - 1; i++) {
    const d = Math.max(ts[i] - m, m - ts[i + 1], 0);
    if (d < bestD) { bestD = d; best = i; }
  }
  return best;
}

// All candidate cut times for one channel over [t0, t1]: its segment
// boundaries (clamped into the span) plus the domain edges crossed.
export function cutTimes(channel, t0, t1, into) {
  const ts = channel.keys.map((k) => k.t);
  into.add(t0); into.add(t1);
  if (ts.length) {
    if (ts[0] > t0 && ts[0] < t1) into.add(ts[0]);
    if (ts[ts.length - 1] > t0 && ts[ts.length - 1] < t1) into.add(ts[ts.length - 1]);
  }
  for (const k of ts) if (k > t0 && k < t1) into.add(k);
  return into;
}

// Split [t0, t1] at the union of both channels' segment boundaries so every
// output interval carries one exact cubic per channel.
export function commonPieces(cA, cB, t0, t1) {
  const cuts = new Set();
  cutTimes(cA, t0, t1, cuts);
  cutTimes(cB, t0, t1, cuts);
  const ts = [...cuts].filter((t) => t >= t0 - 1e-12 && t <= t1 + 1e-12).sort((a, b) => a - b);
  const out = [];
  for (let i = 0; i < ts.length - 1; i++) {
    const a = ts[i], b = ts[i + 1];
    if (b - a <= 1e-12) continue;
    out.push({ t0: a, t1: b, pa: valuePolyOn(cA, a, b), pb: valuePolyOn(cB, a, b) });
  }
  return out;
}

function trimZero(c) {
  while (c.length > 1 && Math.abs(c[c.length - 1]) < 1e-14) c.pop();
  return c;
}

// ---------------------------------------------------------------------------
// Polynomial arithmetic over the unit interval.

export function evalCoeff(coeff, u) {
  let v = 0;
  for (let k = coeff.length - 1; k >= 0; k--) v = v * u + coeff[k];
  return v;
}
export function polyAdd(a, b) {
  const n = Math.max(a.length, b.length);
  const out = new Array(n).fill(0);
  for (let i = 0; i < n; i++) out[i] = (a[i] || 0) + (b[i] || 0);
  return trimZero(out);
}
export function scale(a, k) { return trimZero(a.map((c) => c * k)); }
export function polySub(a, b) { return polyAdd(a, scale(b, -1)); }
export function polyMul(a, b) {
  const out = new Array(a.length + b.length - 1).fill(0);
  for (let i = 0; i < a.length; i++) for (let j = 0; j < b.length; j++) out[i + j] += a[i] * b[j];
  return trimZero(out);
}
export function polyDeriv(a) {
  if (a.length <= 1) return [0];
  const out = [];
  for (let i = 1; i < a.length; i++) out.push(a[i] * i);
  return trimZero(out);
}
export function polyShift(a, k) { const out = a.slice(); out[0] = (out[0] || 0) + k; return trimZero(out); }

// ---------------------------------------------------------------------------
// Real roots of a degree <= 3 polynomial on the closed unit interval.

export function rootsInUnit(c) {
  const coeff = trimZero(c.slice());
  while (coeff.length > 1 && Math.abs(coeff[coeff.length - 1]) < 1e-12) coeff.pop();
  const deg = coeff.length - 1;
  if (deg <= 0) return [];
  if (deg === 1) {
    const u = -coeff[0] / coeff[1];
    return u >= -1e-9 && u <= 1 + 1e-9 ? [clampUnit(u)] : [];
  }
  if (deg === 2) {
    const [a0, b0, a2] = [coeff[0], coeff[1], coeff[2]];
    const disc = b0 * b0 - 4 * a2 * a0;
    if (disc < 0) return [];
    const sq = Math.sqrt(Math.max(0, disc));
    const r = [(-b0 - sq) / (2 * a2)];
    if (sq > 1e-9) r.push((-b0 + sq) / (2 * a2));
    return dedupeInRange(r);
  }
  return dedupeInRange(cubicRoots(coeff[0], coeff[1], coeff[2], coeff[3]));
}

// a3 u^3 + a2 u^2 + a1 u + a0 with the (a0,a1,a2,a3) argument order.
function cubicRoots(a0, a1, a2, a3) {
  const a = a3, b = a2, c = a1, d = a0;
  if (Math.abs(a) < 1e-15) {
    if (Math.abs(b) < 1e-15) return Math.abs(c) > 1e-15 ? [-d / c] : [];
    const disc = c * c - 4 * b * d;
    if (disc < 0) return [];
    const sq = Math.sqrt(disc);
    const r = [(-c - sq) / (2 * b)];
    if (sq > 1e-9) r.push((-c + sq) / (2 * b));
    return r;
  }
  const A = b / a, B = c / a, C = d / a;
  const shift = -A / 3;
  const pDep = B - A * A / 3;
  const qDep = (2 * A * A * A) / 27 - (A * B) / 3 + C;
  const disc = (qDep * qDep) / 4 + (pDep * pDep * pDep) / 27;
  const out = [];
  if (disc > 1e-15) {
    const sq = Math.sqrt(disc);
    out.push(Math.cbrt(-qDep / 2 + sq) + Math.cbrt(-qDep / 2 - sq) + shift);
  } else if (Math.abs(disc) <= 1e-15) {
    const u1 = Math.cbrt(-qDep / 2);
    out.push(2 * u1 + shift, -u1 + shift);
  } else {
    const rho = Math.sqrt(-(pDep * pDep * pDep) / 27);
    const theta = Math.acos(clampNum((-qDep / 2) / rho, -1, 1));
    const m = 2 * Math.sqrt(-pDep / 3);
    for (let k = 0; k < 3; k++) out.push(m * Math.cos((theta + 2 * k * Math.PI) / 3) + shift);
  }
  const pc = [d, c, b, a], dc = [c, 2 * b, 3 * a];
  return out.map((x) => newtonPolish(x, pc, dc));
}

function newtonPolish(x, p, dp) {
  let z = x;
  for (let i = 0; i < 5; i++) {
    const f = ((p[3] * z + p[2]) * z + p[1]) * z + p[0];
    const g = (3 * p[3] * z + 2 * p[2]) * z + p[1];
    if (Math.abs(g) < 1e-15) break;
    z -= f / g;
  }
  return z;
}

function dedupeInRange(rs) {
  const out = [];
  for (let r of rs) {
    if (!Number.isFinite(r)) continue;
    r = clampUnit(r);
    if (!out.some((o) => Math.abs(o - r) < 1e-7)) out.push(r);
  }
  return out.sort((a, b) => a - b);
}

function clampUnit(u) { return u < 0 ? 0 : u > 1 ? 1 : u; }
function clampNum(v, a, b) { return v < a ? a : v > b ? b : v; }

// Supremum of |dp/dt| of a value piece on [t0,t1].
export function pieceDerivBound(piece) {
  const h = piece.t1 - piece.t0;
  if (h <= 0) return 0;
  const d = polyDeriv(piece.coeff);
  let best = Math.max(Math.abs(evalCoeff(d, 0)), Math.abs(evalCoeff(d, 1)));
  if (d.length >= 3 && Math.abs(2 * d[2]) > 1e-15) {
    const uStar = -d[1] / (2 * d[2]);
    if (uStar > 0 && uStar < 1) best = Math.max(best, Math.abs(evalCoeff(d, uStar)));
  }
  return best / h;
}
