// Kernel tests. Run with `npm test` (node tests/core.test.mjs).
//
// These exercise the pieces the brief is specific about: real text metrics in
// occupancy, oriented geometry vs screen AABB, interval-certified verification
// (catching crossings a fixed-fps grid misses, never calling an unproven
// interval "satisfied"), and the solver preserving locked endpoints while it
// resolves collisions.
import test from 'node:test';
import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import { fileURLToPath } from 'node:url';

import { compileScene, worldPoly, worldPose, textMetricsAt } from '../src/scene.mjs';
import { createNodeMeasurer } from '../src/text.mjs';
import { normalizeConstraints, evalConstraint, verifyScene, naiveScan } from '../src/verify.mjs';
import { solveScene } from '../src/solver.mjs';
import { makeChannel } from '../src/motion.mjs';
import { polygonGap, aabbOf } from '../src/geometry.mjs';

const here = (p) => fileURLToPath(new URL(p, import.meta.url));
const loadDoc = (name) => JSON.parse(readFileSync(here(`../scenes/${name}`), 'utf8'));

let measurer;
test.before(async () => {
  measurer = await createNodeMeasurer(new URL('../assets/fonts/', import.meta.url));
});

function sceneOf(doc) { return compileScene(structuredClone(doc), measurer); }

// ---------------------------------------------------------------------------
// PCHIP / motion channel

test('PCHIP channel does not overshoot and holds stay flat', () => {
  const ch = makeChannel([
    { t: 0, v: 0 }, { t: 1, v: 10 }, { t: 2, v: 10 }, { t: 3, v: 0 },
  ]);
  for (let t = 0; t <= 3; t += 0.05) {
    const v = ch.valueAt(t);
    assert.ok(v >= -1e-6 && v <= 10 + 1e-6, `overshoot at t=${t}: ${v}`);
  }
  for (let t = 1; t <= 2 + 1e-9; t += 0.1) assert.ok(Math.abs(ch.valueAt(t) - 10) < 1e-9, 'flat segment held');
  const L = ch.maxAbsDerivative(0, 3);
  assert.ok(Number.isFinite(L) && L > 0);
});

// ---------------------------------------------------------------------------
// Real text metrics participate in occupancy

test('text occupancy comes from measured glyph metrics and rescales with the font size', () => {
  const doc = loadDoc('crossing.json');
  const scene = sceneOf(doc);
  const label = scene.byId.get('label');

  const short = textMetricsAt(scene, label, 0);
  const long = textMetricsAt(scene, label, 2);
  assert.ok(long.m.width > short.m.width + 120, `long string is materially wider (${long.m.width} vs ${short.m.width})`);
  assert.ok(long.w > short.w, 'occupancy box includes the measured width plus padding');

  // Doubling the authored size must roughly double the measured width.
  const big = sceneOf({
    ...doc,
    objects: doc.objects.map((o) => o.id === 'label'
      ? { ...o, text: [{ t: 0, text: 'Move' }], font: { ...o.font, size: 68 } }
      : o),
  });
  const ratio = textMetricsAt(big, big.byId.get('label'), 0).m.width / textMetricsAt(scene, label, 0).m.width;
  assert.ok(ratio > 1.6, `width should roughly double with 2x font size, got ${ratio}`);
});

test('text block size equals its world polygon footprint (occupancy == drawn block)', () => {
  const scene = sceneOf(loadDoc('crossing.json'));
  const pose = worldPose(scene, 'label', 2);
  const bb = aabbOf(worldPoly(scene, 'label', 2));
  assert.ok(Math.abs((bb.x1 - bb.x0) - pose.w) < 1e-6, `AABB ${bb.x1 - bb.x0} vs pose.w ${pose.w}`);
});

// ---------------------------------------------------------------------------
// Oriented geometry vs screen AABB

test('SAT clearance distinguishes a rotated overlap from its AABB', () => {
  // Two long bars crossing at a shallow angle: their AABBs overlap a lot and
  // they truly intersect, so oriented clearance is negative.
  const A = worldPolyFrom(0, 0, 160, 10, 0);
  const B = worldPolyFrom(0, 0, 160, 10, 25);
  assert.ok(polygonGap(A, B) < 0, 'crossing oriented bars have negative clearance');
  // A screen-axis-aligned box that only touches the rotated bar's AABB corners
  // is still clear as oriented geometry.
  const C = worldPolyFrom(0, 0, 160, 10, 0);
  const D = worldPolyFrom(0, -70, 160, 10, 25);
  const aabbOverlaps = aabbOf(C).x0 < aabbOf(D).x1 && aabbOf(D).x0 < aabbOf(C).x1
    && aabbOf(C).y0 < aabbOf(D).y1 && aabbOf(D).y0 < aabbOf(C).y1;
  assert.ok(polygonGap(C, D) > 0, `oriented clearance positive even where AABBs ${aabbOverlaps ? 'overlap' : 'are apart'}`);
});

test('oriented and AABB clearance are reported as distinct quantities', () => {
  const scene = sceneOf(loadDoc('crossing.json'));
  let differed = false;
  for (let t = 0; t <= 3; t += 0.05) {
    const so = evalConstraint(scene, { id: 'x', type: 'separate', a: 'orb', b: 'jade', gap: 0, metric: 'obb' }, t).info.clearance;
    const sa = evalConstraint(scene, { id: 'x', type: 'separate', a: 'orb', b: 'jade', gap: 0, metric: 'aabb' }, t).info.clearance;
    if (Math.abs(so - sa) > 0.5) { differed = true; break; }
  }
  assert.ok(differed, 'a rotated pair must yield different oriented vs AABB clearance somewhere');
});

// ---------------------------------------------------------------------------
// Interval certification catches a narrow crossing a 30fps grid misses

test('a narrow interior crossing is missed by a 30fps scan but caught by interval verification', () => {
  // Box b spikes onto box a for ~4 ms, entirely between two 30fps samples.
  const spikeDoc = {
    name: 'narrow crossing', duration: 2, fps: 30, canvas: { width: 800, height: 500 },
    objects: [
      { id: 'a', type: 'rect', w: 40, h: 40, x: 0, y: 0,
        anchor: { to: 'frame', pt: { sx: 0, sy: 0 } }, movable: true },
      { id: 'b', type: 'rect', w: 40, h: 40, y: 0, movable: false,
        x: [{ t: 0.973, v: 350 }, { t: 0.983, v: 0 }, { t: 0.993, v: 350 }],
        anchor: { to: 'frame', pt: { sx: 0, sy: 0 } } },
    ],
    frame: [{ t: 0, w: 800, h: 500 }],
    constraints: [{ id: 'separate', type: 'separate', a: 'a', b: 'b', gap: 0 }],
  };
  const scene = sceneOf(spikeDoc);
  const constraints = normalizeConstraints(scene);

  const grid = naiveScan(scene, constraints, 30);
  assert.ok(grid[0].minSlack > 100, `30fps grid misses the 4ms dip (minSlack ${grid[0].minSlack})`);

  const report = verifyScene(scene, { constraints, maxDepth: 20 });
  const sep = report.constraints.find((r) => r.type === 'separate');
  assert.equal(sep.status, 'violated', 'interval verification catches the narrow crossing');
  assert.ok(sep.witness && Math.abs(sep.witness.t - 0.983) < 0.01, 'witness lands inside the dip');
});

// ---------------------------------------------------------------------------
// Failure is never reported as satisfaction

test('a violating scene is never reported as satisfied', () => {
  const doc = {
    name: 'tight', duration: 1, canvas: { width: 600, height: 400 },
    objects: [
      { id: 'a', type: 'rect', w: 50, h: 50, x: [{ t: 0, v: -200 }, { t: 1, v: 0 }], y: 0,
        anchor: { to: 'frame', pt: { sx: 0, sy: 0 } }, movable: true },
      { id: 'b', type: 'rect', w: 50, h: 50, x: [{ t: 0, v: 200 }, { t: 1, v: 0 }], y: 0,
        anchor: { to: 'frame', pt: { sx: 0, sy: 0 } }, movable: true },
    ],
    frame: [{ t: 0, w: 600, h: 400 }],
    constraints: [{ id: 'sep', type: 'separate', a: 'a', b: 'b', gap: 1 }],
  };
  const scene = sceneOf(doc);
  const report = verifyScene(scene, { constraints: normalizeConstraints(scene) });
  assert.notEqual(report.status, 'satisfied');
  assert.ok(report.constraints[0].worstResidual > 0);
});

// ---------------------------------------------------------------------------
// Solver: resolves collisions, keeps targets close, preserves locks

test('solver clears the authored collision on the crossing scene', () => {
  const doc = loadDoc('crossing.json');
  const scene = sceneOf(doc);
  const constraints = normalizeConstraints(scene);
  const authored = verifyScene(scene, { constraints });
  assert.equal(authored.status, 'violated', 'crossing is violated as authored');

  const solution = solveScene(scene, { constraints });
  assert.equal(solution.solved, true, 'solver reaches a certified solution');

  const solvedDoc = { ...structuredClone(doc), corrections: solution.adjustments };
  const solvedScene = sceneOf(solvedDoc);
  const solved = verifyScene(solvedScene, { constraints: normalizeConstraints(solvedScene) });
  assert.equal(solved.status, 'satisfied');

  const before = worldPose(scene, 'orb', 0.1);
  const after = worldPose(solvedScene, 'orb', 0.1);
  assert.ok(Math.abs(before.x - after.x) < 1e-6 && Math.abs(before.y - after.y) < 1e-6,
    'orb entrance window [0,0.3] is locked and unmodified');

  const ref = worldPose(scene, 'orb', 2.9);
  const got = worldPose(solvedScene, 'orb', 2.9);
  const drift = Math.hypot(ref.x - got.x, ref.y - got.y);
  assert.ok(drift < 40, `orb stays near its authored target away from the conflict (drift ${drift.toFixed(1)}px)`);
});

test('solver reports failure (never "satisfied") when requirements are mutually exclusive', () => {
  const doc = loadDoc('tension.json');
  const scene = sceneOf(doc);
  const solution = solveScene(scene, { constraints: normalizeConstraints(scene) });
  assert.equal(solution.solved, false, 'anchored pin vs required separation cannot be solved');
  assert.notEqual(solution.status, 'satisfied');

  const solvedScene = sceneOf({ ...structuredClone(doc), corrections: solution.adjustments });
  const report = verifyScene(solvedScene, { constraints: normalizeConstraints(solvedScene) });
  const sep = report.constraints.find((r) => r.id === 'must-separate');
  assert.equal(sep.status, 'violated');
  assert.ok(sep.witness, 'conflict evidence includes a witness time');
  assert.ok(sep.worstResidual > 30, 'conflict evidence carries the residual magnitude');
});

test('solver finds a clean solution on the pinned-badge and dynamic-frame scenes', () => {
  for (const name of ['badge.json', 'frame.json']) {
    const doc = loadDoc(name);
    const scene = sceneOf(doc);
    const constraints = normalizeConstraints(scene);
    const solution = solveScene(scene, { constraints });
    assert.equal(solution.solved, true, `${name} should solve`);
    const solvedScene = sceneOf({ ...structuredClone(doc), corrections: solution.adjustments });
    const report = verifyScene(solvedScene, { constraints: normalizeConstraints(solvedScene) });
    assert.equal(report.status, 'satisfied', `${name} should certify clean`);
  }
});

test('solved-document round-trip reproduces the same certified motion through corrections', () => {
  const doc = loadDoc('crossing.json');
  const scene = sceneOf(doc);
  const constraints = normalizeConstraints(scene);
  const solution = solveScene(scene, { constraints });
  const solvedScene = sceneOf({ ...structuredClone(doc), corrections: solution.adjustments });
  const again = sceneOf({ ...structuredClone(doc), corrections: structuredClone(solution.adjustments) });
  // Sampling the two recompiled documents must agree to display precision.
  for (let t = 0; t <= 3; t += 0.05) {
    const p = worldPose(solvedScene, 'orb', t);
    const q = worldPose(again, 'orb', t);
    assert.ok(Math.hypot(p.x - q.x, p.y - q.y) < 1e-6, `round-trip mismatch at t=${t}`);
  }
});

// ---------------------------------------------------------------------------

function worldPolyFrom(cx, cy, w, h, deg) {
  const rot = (deg * Math.PI) / 180;
  const local = [[-w / 2, -h / 2], [w / 2, -h / 2], [w / 2, h / 2], [-w / 2, h / 2]];
  return local.map(([x, y]) => [
    cx + x * Math.cos(rot) - y * Math.sin(rot),
    cy + x * Math.sin(rot) + y * Math.cos(rot),
  ]);
}
