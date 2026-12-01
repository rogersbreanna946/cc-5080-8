// Small shared helpers for the motion-layout kernel.

export function hyp(x, y) { return Math.hypot(x, y); }
export const EPS = 1e-9;
export const TAU = Math.PI * 2;

export function clamp(v, lo, hi) { return v < lo ? lo : v > hi ? hi : v; }
export function lerp(a, b, t) { return a + (b - a) * t; }

// Strictly monotone cubic Hermite (Fritsch-Carlson / PCHIP). Prevents the
// easing curves from overshooting a keyframe pose, which would make an
// authored "hold" actually sag between keys.
export function pchipSlopes(ts, vs) {
  const n = ts.length;
  const d = new Array(n).fill(0);
  const delta = [];
  for (let i = 0; i < n - 1; i++) delta.push((vs[i + 1] - vs[i]) / (ts[i + 1] - ts[i]));
  for (let i = 1; i < n - 1; i++) {
    if (delta[i - 1] * delta[i] <= 0) {
      d[i] = 0;
    } else {
      const w1 = 2 * (ts[i + 1] - ts[i]) + (ts[i] - ts[i - 1]);
      const w2 = (ts[i + 1] - ts[i]) + 2 * (ts[i] - ts[i - 1]);
      d[i] = (w1 + w2) / (w1 / delta[i - 1] + w2 / delta[i]);
    }
  }
  return d;
}

// Area of the symmetric difference between two convex polygons.
export function convexDiffArea(A, B) {
  const ax = new Array(A.length), ay = new Array(A.length);
  const bx = new Array(B.length), by = new Array(B.length);
  for (let i = 0; i < A.length; i++) { ax[i] = A[i][0]; ay[i] = A[i][1]; }
  for (let i = 0; i < B.length; i++) { bx[i] = B[i][0]; by[i] = B[i][1]; }
  const clips = [A, B];
  let total = 0;
  for (let s = 0; s < 2; s++) {
    const subject = s === 0 ? A : B;
    let out = subject.map((p) => [p[0], p[1]]);
    let sx = s === 0 ? bx : ax;
    let sy = s === 0 ? by : ay;
    const sign = Math.sign(signedArea2(sx, sy));
    const n = sx.length;
    for (let e = 0; e < n && out.length; e++) {
      const ex1 = sx[e], ey1 = sy[e], ex2 = sx[(e + 1) % n], ey2 = sy[(e + 1) % n];
      const inside = (px, py) => sign * ((ex2 - ex1) * (py - ey1) - (ey2 - ey1) * (px - ex1)) >= -1e-9;
      const inter = (px, py, qx, qy) => {
        const a1 = ex2 - ex1, b1 = ey2 - ey1;
        const a2 = qx - px, b2 = qy - py;
        const den = a1 * b2 - a2 * b1;
        if (Math.abs(den) < 1e-15) return [qx, qy];
        const t = ((px - ex1) * b1 - (py - ey1) * a1) / den;
        return [px + a2 * t, py + b2 * t];
      };
      const inp = out.filter((p) => inside(p[0], p[1]));
      const next = [];
      for (let i = 0; i < out.length; i++) {
        const P = out[i], Q = out[(i + 1) % out.length];
        const pin = inside(P[0], P[1]), qin = inside(Q[0], Q[1]);
        if (pin) next.push(P);
        if (pin !== qin) next.push(inter(P[0], P[1], Q[0], Q[1]));
      }
      out = next;
    }
    let a = 0;
    for (let i = 0; i < out.length; i++) {
      const p = out[i], q = out[(i + 1) % out.length];
      a += p[0] * q[1] - q[0] * p[1];
    }
    total += Math.abs(a) / 2;
  }
  return total;
}

export function signedArea2(xs, ys) {
  let a = 0;
  for (let i = 0; i < xs.length; i++) {
    const j = (i + 1) % xs.length;
    a += xs[i] * ys[j] - xs[j] * ys[i];
  }
  return a / 2;
}

export function round(v, n = 6) {
  const f = 10 ** n;
  return Math.round(v * f) / f;
}
