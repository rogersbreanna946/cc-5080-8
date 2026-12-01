// Convex geometry for the motion-layout kernel.
//
// Polygons are arrays of [x, y] in world space (y grows DOWN like the screen).
// A rotated rect is always represented by its four corners; screen-aligned
// extents are derived explicitly so callers can never confuse the two.

export const EPS = 1e-9;

export function rectCorners(cx, cy, w, h) {
  const hw = w / 2, hh = h / 2;
  return [[cx - hw, cy - hh], [cx + hw, cy - hh], [cx + hw, cy + hh], [cx - hw, cy + hh]];
}

// Rotate points about (ox, oy) by `ang` radians.
export function rotatePoints(pts, ang, ox = 0, oy = 0) {
  const c = Math.cos(ang), s = Math.sin(ang);
  return pts.map(([x, y]) => {
    const dx = x - ox, dy = y - oy;
    return [ox + dx * c - dy * s, oy + dx * s + dy * c];
  });
}

// Convert a cached screen-space (orientation 0) polygon by a rigid pose.
export function placePoly(cachedPoly, pose) {
  let out = cachedPoly;
  if (pose.rot) out = rotatePoints(out, pose.rot);
  if (pose.sx !== 1 || pose.sy !== 1) {
    out = out.map(([x, y]) => [x * pose.sx, y * pose.sy]);
    if (pose.rot) out = rotatePoints(out, pose.rot);
  }
  return out.map(([x, y]) => [x + pose.x, y + pose.y]);
}

// Screen-axis-aligned bounding rectangle of any point set.
export function aabbOf(pts) {
  let x0 = Infinity, y0 = Infinity, x1 = -Infinity, y1 = -Infinity;
  for (const [x, y] of pts) {
    if (x < x0) x0 = x;
    if (y < y0) y0 = y;
    if (x > x1) x1 = x;
    if (y > y1) y1 = y;
  }
  return { x0, y0, x1, y1, cx: (x0 + x1) / 2, cy: (y0 + y1) / 2, hw: (x1 - x0) / 2, hh: (y1 - y0) / 2 };
}

// Bounding polygon of a point set as a parallelogram (unused for SAT but handy
// for debug drawing): the oriented box actually used is the object's own rect.

function project(pts, ax, ay) {
  let lo = Infinity, hi = -Infinity;
  for (const [x, y] of pts) {
    const s = x * ax + y * ay;
    if (s < lo) lo = s;
    if (s > hi) hi = s;
  }
  return [lo, hi];
}

// Unit edge normals of a convex polygon.
export function edgeNormals(pts) {
  const out = [];
  for (let i = 0; i < pts.length; i++) {
    const [x1, y1] = pts[i], [x2, y2] = pts[(i + 1) % pts.length];
    const ex = x2 - x1, ey = y2 - y1;
    const l = Math.hypot(ex, ey);
    if (l > EPS) out.push([-ey / l, ex / l]);
  }
  return out;
}

// Overlap along one axis (positive means pens overlap; negative = gap).
export function axisGap(A, B, ax, ay) {
  const [alo, ahi] = project(A, ax, ay);
  const [blo, bhi] = project(B, ax, ay);
  return Math.max(alo, blo) - Math.min(ahi, bhi);
}

// Separation value: > 0 means the convex polygons are disjoint by that much
// (the largest gap among the candidate separating axes). <= 0 means overlap.
export function polygonGap(A, B) {
  let best = -Infinity;
  for (const [ax, ay] of [...edgeNormals(A), ...edgeNormals(B)]) {
    const g = axisGap(A, B, ax, ay);
    if (g > best) best = g;
  }
  return best;
}

export function polygonsOverlap(A, B) {
  return polygonGap(A, B) <= 0;
}

// True if two AABBs {x0,y0,x1,y1} are separated by at least `clear` in some
// axis. Returns the gap (negative = overlap).
export function aabbGap(a, b) {
  return Math.max(a.x0 - (b.x1), b.x0 - (a.x1), a.y0 - a.y1 + 0, 0);
}

// Distance between two AABBs (0 when overlapping).
export function aabbDistance(a, b) {
  const dx = Math.max(b.x0 - a.x1, a.x0 - b.x1, 0);
  const dy = Math.max(b.y0 - a.y1, a.y0 - b.y1, 0);
  return Math.hypot(dx, dy);
}

export function expandAabb(a, m) {
  return { x0: a.x0 - m, y0: a.y0 - m, x1: a.x1 + m, y1: a.y1 + m };
}

export function aabbContainsPoint(a, x, y) {
  return x >= a.x0 && x <= a.x1 && y >= a.y0 && y <= a.y1;
}

export function aabbIntersect(a, b) {
  const x0 = Math.max(a.x0, b.x0), y0 = Math.max(a.y0, b.y0);
  const x1 = Math.min(a.x1, b.x1), y1 = Math.min(a.y1, b.y1);
  if (x1 < x0 || y1 < y0) return null;
  return { x0, y0, x1, y1 };
}

// Signed distance from a world point to the boundary of an AABB, positive
// outside (shortest distance to the box), used for anchor-in-frame checks.
export function aabbSignedDistance(a, x, y) {
  const dx = Math.max(a.x0 - x, x - a.x1);
  const dy = Math.max(a.y0 - y, y - a.y1);
  if (dx > 0 || dy > 0) return Math.hypot(Math.max(dx, 0), Math.max(dy, 0));
  return Math.max(dx, dy); // negative inside
}

// Segment (p0 + s*(p1-p0), s in [0,1]) versus AABB; returns [s0,s1] or null.
export function segmentAabb(p0, p1, a) {
  let t0 = 0, t1 = 1;
  const dx = p1[0] - p0[0], dy = p1[1] - p0[1];
  const tests = [
    [-dx, p0[0] - a.x0], [dx, a.x1 - p0[0]],
    [-dy, p0[1] - a.y0], [dy, a.y1 - p0[1]],
  ];
  for (const [p, q] of tests) {
    if (Math.abs(p) < EPS) {
      if (q < 0) return null;
    } else {
      const r = q / p;
      if (p < 0) {
        if (r > t1) return null;
        if (r > t0) t0 = r;
      } else {
        if (r < t0) return null;
        if (r < t1) t1 = r;
      }
    }
  }
  return [t0, t1];
}

// Distance from a point to the boundary of a convex polygon (positive inside,
// negative outside) - used to anchor points exactly to an object's outline.
export function pointToPolygonInteriorDistance(poly, x, y) {
  // For a convex polygon: min distance to each edge line.
  let minIn = Infinity;
  let inside = true;
  const sign = Math.sign(signedArea(poly));
  for (let i = 0; i < poly.length; i++) {
    const [x1, y1] = poly[i], [x2, y2] = poly[(i + 1) % poly.length];
    const ex = x2 - x1, ey = y2 - y1;
    const l = Math.hypot(ex, ey);
    const cross = sign * ((ex * (y - y1) - ey * (x - x1)) / (l || 1));
    if (cross < minIn) minIn = cross;
  }
  if (minIn < 0) inside = false;
  return inside ? minIn : -distanceToPolyEdge(poly, x, y);
}

export function distanceToPolyEdge(poly, x, y) {
  let best = Infinity;
  for (let i = 0; i < poly.length; i++) {
    const [x1, y1] = poly[i], [x2, y2] = poly[(i + 1) % poly.length];
    best = Math.min(best, pointSegmentDistance(x, y, x1, y1, x2, y2));
  }
  return best;
}

export function pointSegmentDistance(px, py, x1, y1, x2, y2) {
  const dx = x2 - x1, dy = y2 - y1;
  const l2 = dx * dx + dy * dy;
  let t = l2 > EPS ? ((px - x1) * dx + (py - y1) * dy) / l2 : 0;
  t = Math.max(0, Math.min(1, t));
  return Math.hypot(px - (x1 + t * dx), py - (y1 + t * dy));
}

export function signedArea(poly) {
  let a = 0;
  for (let i = 0; i < poly.length; i++) {
    const [x1, y1] = poly[i], [x2, y2] = poly[(i + 1) % poly.length];
    a += x1 * y2 - x2 * y1;
  }
  return a / 2;
}

// Exact distance from a world point to an oriented rect given centre, size
// and rotation.
export function pointRectDistance(cx, cy, w, h, ang, px, py) {
  const c = Math.cos(ang), s = Math.sin(ang);
  const dx = px - cx, dy = py - cy;
  const lx = dx * c + dy * s;
  const ly = -dx * s + dy * c;
  const ex = Math.max(Math.abs(lx) - w / 2, 0);
  const ey = Math.max(Math.abs(ly) - h / 2, 0);
  return Math.hypot(ex, ey);
}

export function pointInRect(cx, cy, w, h, ang, px, py) {
  const c = Math.cos(ang), s = Math.sin(ang);
  const dx = px - cx, dy = py - cy;
  const lx = dx * c + dy * s;
  const ly = -dx * s + dy * c;
  return Math.abs(lx) <= w / 2 + EPS && Math.abs(ly) <= h / 2 + EPS;
}

// Closest point on an oriented rect boundary (or inside) to a point.
export function closestPointOnRect(cx, cy, w, h, ang, px, py) {
  const c = Math.cos(ang), s = Math.sin(ang);
  const dx = px - cx, dy = py - cy;
  const lx = dx * c + dy * s;
  const ly = -dx * s + dy * c;
  const clampedX = Math.max(-w / 2, Math.min(w / 2, lx));
  const clampedY = Math.max(-h / 2, Math.min(h / 2, ly));
  let ox, oy;
  if (clampedX === lx && clampedY === ly) {
    // Inside: project to nearest edge.
    const dl = lx + w / 2, dr = w / 2 - lx, dt = ly + h / 2, db = h / 2 - ly;
    const m = Math.min(dl, dr, dt, db);
    ox = m === dl ? -w / 2 : m === dr ? w / 2 : lx;
    oy = m === dt ? -h / 2 : m === db ? h / 2 : ly;
  } else {
    ox = clampedX;
    oy = clampedY;
  }
  return [cx + ox * c - oy * s, cy + ox * s + oy * c];
}

// Intersection points of a segment with an oriented rect's outline.
export function segmentRectIntersections(cx, cy, w, h, ang, p0, p1) {
  // Work in local space.
  const c = Math.cos(-ang), s = Math.sin(-ang);
  const tx = (x, y) => [cx + (x - cx) * c - (y - cy) * s, cy + (x - cx) * s + (y - cy) * c];
  const a = tx(p0[0], p0[1]), b = tx(p1[0], p1[1]);
  const box = { x0: cx - w / 2, y0: cy - h / 2, x1: cx + w / 2, y1: cy + h / 2 };
  const seg = segmentAabb(a, b, box);
  if (!seg) return [];
  const [s0, s1] = seg;
  const dx = b[0] - a[0], dy = b[1] - a[1];
  // Re-express in world space using the original segment parameterisation.
  const wdx = p1[0] - p0[0], wdy = p1[1] - p0[1];
  const out = [s0, s1].map((t) => [p0[0] + wdx * t, p0[1] + wdy * t]);
  return out;
}
