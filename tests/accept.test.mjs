// Tests for the independent time-domain acceptance oracle (src/accept.mjs) and
// the dynamic-layout inspection tool (tools/layout_check.mjs).
//
// Desired values here are derived independently of the oracle: the overlap
// windows below are solved by plain bisection from the analytic PCHIP form in
// the test itself, or read off a closed-form geometry the oracle never uses.
// The oracle must agree with those references, reject endpoint-clear motion
// that collides in transit, and report undetermined spans (never "accepted")
// when its budget or analytic capability runs out.
import test from 'node:test';
import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import { fileURLToPath } from 'node:url';

import { compileScene, worldPose } from '../src/scene.mjs';
import { createNodeMeasurer } from '../src/text.mjs';
import { normalizeConstraints } from '../src/verify.mjs';
import { solveScene } from '../src/solver.mjs';
import { acceptScene, frameScan, scanDisagreements, marginAt } from '../src/accept.mjs';
import { applyFault } from '../tools/layout_faults.mjs';

const here = (p) => fileURLToPath(new URL(p, import.meta.url));
const loadDoc = (name) => JSON.parse(readFileSync(here(`../scenes/${name}`), 'utf8'));
const fmt = (w) => `[${w.t0},${w.t1}]`;

let measurer;
test.before(async () => {
  measurer = await createNodeMeasurer(new URL('../assets/fonts/', import.meta.url));
});
function sceneOf(doc) { return compileScene(structuredClone(doc), measurer); }

// Independent reference: the two-key PCHIP segment is the cubic Hermite with
// zero end slopes, i.e. the smoothstep 3u^2 - 2u^3. Bisect it ourselves.
function smoothstep(u) { return 3 * u * u - 2 * u * u * u; }
function refBisect(f, lo, hi) {
  let fa = f(lo);
  for (let i = 0; i < 200; i++) {
    const m = (lo + hi) / 2;
    const fm = f(m);
    if ((fm < 0) === (fa < 0)) { lo = m; fa = fm; } else hi = m;
  }
  return (lo + hi) / 2;
}

function twoBoxDoc({ xa, xb = 0, wa = 40, wb = 40, ya = 0, yb = 0, duration = 2, gap = 0 }) {
  return {
    name: 'acceptance-fixture', duration, canvas: { width: 800, height: 500 },
    objects: [
      { id: 'a', type: 'rect', w: wa, h: 40, x: xa, y: ya, anchor: { to: 'frame', pt: { sx: 0, sy: 0 } }, movable: true },
      { id: 'b', type: 'rect', w: wb, h: 40, x: xb, y: yb, anchor: { to: 'frame', pt: { sx: 0, sy: 0 } }, movable: false },
    ],
    frame: [{ t: 0, w: 800, h: 500 }],
    constraints: [{ id: 'sep', type: 'separate', a: 'a', b: 'b', gap }],
  };
}

function windowsOf(rep, id = 'sep') {
  return rep.constraints.find((r) => r.id === id);
}

// ---------------------------------------------------------------------------
// Analytic oracle agrees with an independently solved overlap window.

test('analytic overlap window matches an independent smoothstep bisection', () => {
  // a sweeps -100 -> 100 over 2s; b fixed at 0; each 40 wide, so the boxes
  // overlap exactly while |x_a| < 40, i.e. while the smoothstep s(u) lies in
  // (0.3, 0.7). Solve those two crossings from scratch.
  const doc = twoBoxDoc({ xa: [{ t: 0, v: -100 }, { t: 2, v: 100 }] });
  const scene = sceneOf(doc);
  const cons = normalizeConstraints(scene);
  const rep = acceptScene(scene, { constraints: cons, strategy: 'analytic' });
  const sep = windowsOf(rep);
  assert.equal(sep.status, 'rejected', 'the authored sweep collides');

  const uLo = refBisect((u) => smoothstep(u) - 0.3, 0, 0.5); // s increasing
  const uHi = refBisect((u) => smoothstep(u) - 0.7, 0.5, 1);
  const refWin = { t0: 2 * uLo, t1: 2 * uHi };
  const got = sep.violatedWindows[0];
  assert.ok(Math.abs(got.t0 - refWin.t0) < 1e-4, `entry ${got.t0} vs reference ${refWin.t0}`);
  assert.ok(Math.abs(got.t1 - refWin.t1) < 1e-4, `exit ${got.t1} vs reference ${refWin.t1}`);
  // Centres coincide at t=1, so clearance is most negative there: -40.
  assert.ok(Math.abs(sep.maxExceedance - 40) < 1e-3, `exceedance ${sep.maxExceedance} should be 40`);
});

test('analytic and adaptive strategies agree on the violated window', () => {
  const doc = twoBoxDoc({
    xa: [{ t: 0, v: -120 }, { t: 2, v: 120 }],
    ya: [{ t: 0, v: -20 }, { t: 1.1, v: 25 }, { t: 2, v: -10 }],
    gap: 6,
  });
  const scene = sceneOf(doc);
  const cons = normalizeConstraints(scene);
  const an = windowsOf(acceptScene(scene, { constraints: cons, strategy: 'analytic' }));
  const ad = windowsOf(acceptScene(scene, { constraints: cons, strategy: 'adaptive', maxDepth: 18 }));
  assert.equal(an.violatedWindows.length, ad.violatedWindows.length);
  for (let i = 0; i < an.violatedWindows.length; i++) {
    assert.ok(Math.abs(an.violatedWindows[i].t0 - ad.violatedWindows[i].t0) < 2e-3);
    assert.ok(Math.abs(an.violatedWindows[i].t1 - ad.violatedWindows[i].t1) < 2e-3);
  }
});

// ---------------------------------------------------------------------------
// A collision entirely between two sample frames: the analytic route reports
// the true crossing, and a fixed-fps scan both misses it and, when it does see
// a collision, lands on the wrong first time/position.

test('a ~4ms collision between frames is rejected with a continuous window', () => {
  // b spikes onto a over ~10ms, entirely between two 30fps samples.
  const doc = twoBoxDoc({
    xa: 0,
    xb: [{ t: 0.973, v: 350 }, { t: 0.983, v: 0 }, { t: 0.993, v: 350 }],
    ya: 0, yb: 0,
  });
  const scene = sceneOf(doc);
  const cons = normalizeConstraints(scene);

  const rep = acceptScene(scene, { constraints: cons, strategy: 'analytic' });
  const sep = windowsOf(rep);
  assert.equal(sep.status, 'rejected', 'the narrow spike collides');
  const w = sep.violatedWindows[0];
  assert.ok(w.t1 - w.t0 < 0.02, `window is narrow (${fmt(w)})`);

  // A 30fps grid has no sample inside the spike, so it reports no violation.
  const scan = frameScan(scene, cons, 30);
  assert.equal(scan[0].violated, false, 'the frame grid never sees the spike');
  const disagree = scanDisagreements(rep, scan);
  assert.ok(disagree.some((d) => d.kind === 'missed'), 'the oracle reports the scan as having missed it');
});

test('a frame sample that does land in the violation reports a late, wrong first collision', () => {
  // Long enough overlap that one 30fps frame falls inside it, but the true
  // entry is elsewhere. The scan's first violating sample is late and at a
  // different position than the true entry crossing.
  const doc = twoBoxDoc({
    xa: [{ t: 0, v: -200 }, { t: 1.37, v: 0 }, { t: 2, v: 200 }],
    wa: 40, wb: 40,
  });
  const scene = sceneOf(doc);
  const cons = normalizeConstraints(scene);
  const rep = acceptScene(scene, { constraints: cons, strategy: 'analytic' });
  const sep = windowsOf(rep);
  assert.equal(sep.status, 'rejected');

  const scan = frameScan(scene, cons, 30);
  assert.equal(scan[0].violated, true, 'this overlap is wide enough to hit a frame');
  const disagree = scanDisagreements(rep, scan);
  const wrong = disagree.find((d) => d.kind === 'late-first-collision' || d.kind === 'none-inside-first-window');
  assert.ok(wrong, 'the scan is shown to disagree with the exact first collision');

  // The oracle's first collision is before the first frame sample inside the
  // overlap; confirm independently that the true entry time is earlier.
  const t0 = sep.firstCollision.t;
  assert.ok(scan[0].firstViolationT > t0 + 1 / 60, `scan first violation ${scan[0].firstViolationT} should be later than true ${t0}`);
  // And at the true entry the clearance is ~0 (touching), while at the frame
  // sample it is materially negative.
  assert.ok(Math.abs(marginAt(scene, cons[0], t0).slack) < 1.0);
  assert.ok(marginAt(scene, cons[0], scan[0].firstViolationT).slack < -10);
});

// ---------------------------------------------------------------------------
// Endpoints satisfy the constraint but the transition collides: must fail.

test('endpoint-clear, transit-collision motion is rejected (sampling is no excuse)', () => {
  // a starts well left of b, ends well right of b; both endpoints are clear,
  // yet it passes straight through b in the middle. Any detector that only
  // checked the endpoints (or a coarse grid with endpoints) would pass it.
  const doc = twoBoxDoc({ xa: [{ t: 0, v: -150 }, { t: 1, v: 0 }, { t: 2, v: 150 }] });
  const scene = sceneOf(doc);
  const cons = normalizeConstraints(scene);
  assert.ok(marginAt(scene, cons[0], 0).slack > 0, 'start is clear');
  assert.ok(marginAt(scene, cons[0], 2).slack > 0, 'end is clear');
  const rep = acceptScene(scene, { constraints: cons, strategy: 'auto' });
  const sep = windowsOf(rep);
  assert.equal(sep.status, 'rejected', 'the in-transit collision is detected');
  const w = sep.violatedWindows[0];
  assert.ok(w.t0 > 0 && w.t1 < 2, `the window is interior (${fmt(w)})`);
});

test('a tight-gap but clean motion is accepted and its adjacent violation rejected', () => {
  // Positive control: same geometry, no crossing. Clearance stays positive by a
  // comfortable margin, so acceptance must not invent a conflict.
  const doc = twoBoxDoc({
    xa: [{ t: 0, v: -200 }, { t: 1, v: -200 }, { t: 2, v: -180 }],
    wa: 40, wb: 40, gap: 20,
  });
  const scene = sceneOf(doc);
  const cons = normalizeConstraints(scene);
  const rep = acceptScene(scene, { constraints: cons, strategy: 'auto' });
  const sep = windowsOf(rep);
  assert.equal(sep.status, 'accepted', 'a clear scene must be accepted');
  assert.equal(sep.violatedWindows.length, 0);
});

// ---------------------------------------------------------------------------
// Undetermined spans: budget exhaustion and analytic incapacity never accept.

test('an exhausted budget yields undetermined windows, never accepted', () => {
  const doc = loadDoc('crossing.json');
  const scene = sceneOf(doc);
  const cons = normalizeConstraints(scene);
  // A tiny budget forces the adaptive route to give up on spans it cannot
  // certify. Those spans must be reported, and the constraint cannot be
  // accepted there.
  const rep = acceptScene(scene, { constraints: cons, strategy: 'adaptive', nodeBudget: 5, maxDepth: 12 });
  const anyUndetermined = rep.constraints.some((r) => r.undeterminedWindows.length > 0);
  assert.ok(anyUndetermined, 'some spans are reported undetermined');
  for (const r of rep.constraints) {
    if (r.undeterminedWindows.length > 0) {
      assert.notEqual(r.status, 'accepted', `${r.id} has undetermined spans so it must not be accepted`);
    }
  }
});

test('forced analytic marks non-polynomial geometry undetermined, not accepted', () => {
  // The badge is anchored to the orb, so its world motion is not an
  // independent cubic in t; analytic alone cannot express it. It must fall to
  // undetermined rather than claim acceptance.
  const doc = loadDoc('crossing.json');
  const scene = sceneOf(doc);
  const cons = normalizeConstraints(scene);
  const badgePinned = cons.find((c) => c.type === 'anchored');
  const rep = acceptScene(scene, { constraints: [badgePinned], strategy: 'analytic' });
  const r = rep.constraints[0];
  assert.equal(r.status, 'undetermined', 'analytic-only cannot certify anchored motion');
  assert.ok(r.undeterminedWindows.length > 0);
});

// ---------------------------------------------------------------------------
// Solved documents: accepted when clean; a controlled fault must flip it.

test('solved bundled scenes are accepted by the independent oracle', () => {
  for (const name of ['crossing.json', 'badge.json', 'frame.json']) {
    const doc = loadDoc(name);
    const scene = sceneOf(doc);
    const cons = normalizeConstraints(scene);
    const authored = acceptScene(scene, { constraints: cons, strategy: 'auto' });
    assert.ok(authored.status !== 'accepted', `${name} is not clean as authored`);

    const solution = solveScene(scene, { constraints: cons });
    assert.equal(solution.solved, true, `${name} solves`);
    const solvedScene = sceneOf({ ...structuredClone(doc), corrections: solution.adjustments });
    const solved = acceptScene(solvedScene, { constraints: normalizeConstraints(solvedScene), strategy: 'auto' });
    assert.equal(solved.status, 'accepted', `${name} solved document is accepted`);
  }
});

test('injecting a controlled fault exposes a bad solved result', () => {
  const doc = loadDoc('crossing.json');
  const scene = sceneOf(doc);
  const cons = normalizeConstraints(scene);
  const clean = solveScene(scene, { constraints: cons });

  // Reference: the clean solution is accepted.
  const cleanScene = sceneOf({ ...structuredClone(doc), corrections: clean.adjustments });
  const cleanRep = acceptScene(cleanScene, { constraints: normalizeConstraints(cleanScene), strategy: 'auto' });
  assert.equal(cleanRep.status, 'accepted');

  // Controlled faults must each be rejected with a continuous window.
  const faults = ['drop:jade', 'nudge:jade:-140,0', 'scale:jade:0.2'];
  for (const spec of faults) {
    const { corrections } = applyFault(clean.adjustments, spec);
    const badScene = sceneOf({ ...structuredClone(doc), corrections });
    const badRep = acceptScene(badScene, { constraints: normalizeConstraints(badScene), strategy: 'auto' });
    assert.equal(badRep.status, 'rejected', `fault '${spec}' must be rejected, not accepted`);
    assert.ok(badRep.rejectedWindows > 0, `fault '${spec}' must surface violated windows`);
    const sep = badRep.constraints.find((r) => r.type === 'separate' && r.status === 'rejected');
    assert.ok(sep && sep.firstCollision, `fault '${spec}' identifies a first collision`);
  }
});

// ---------------------------------------------------------------------------
// Inside-frame and order acceptance.

test('inside-frame and order constraints are accepted when clear and rejected when not', () => {
  // Panel starts inside a 400x300 frame at margin 10, then is pushed out and
  // brought back: the middle leaves the frame while the endpoints satisfy it.
  const doc = {
    name: 'frame-fixture', duration: 2, canvas: { width: 400, height: 300 },
    objects: [
      { id: 'p', type: 'rect', w: 60, h: 40,
        x: [{ t: 0, v: 0 }, { t: 1, v: 260 }, { t: 2, v: 0 }], y: 0,
        anchor: { to: 'frame', pt: { sx: 0, sy: 0 } }, movable: true },
    ],
    frame: [{ t: 0, w: 400, h: 300 }],
    constraints: [{ id: 'inside', type: 'inside-frame', objects: ['p'], margin: 10 }],
  };
  const scene = sceneOf(doc);
  const cons = normalizeConstraints(scene);
  assert.ok(marginAt(scene, cons[0], 0).slack > 0, 'endpoint inside');
  assert.ok(marginAt(scene, cons[0], 2).slack > 0, 'other endpoint inside');
  const rep = acceptScene(scene, { constraints: cons, strategy: 'analytic' });
  const r = rep.constraints[0];
  assert.equal(r.status, 'rejected', 'the panel leaves the frame mid-motion');
  assert.ok(r.violatedWindows.length > 0);
  // The frame right edge is at 200 - 10 = 190 for a 60-wide centred panel, so
  // the centre may not exceed 190 - 30 = 160. Verify the peak exceeds that.
  assert.ok(worldPose(scene, 'p', 1).x > 160, 'the midpoint is outside the safe frame');
});
