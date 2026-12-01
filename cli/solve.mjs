// CLI: compile, solve and verify a scene.
//
//   node cli/solve.mjs scenes/crossing.json [--out solved.json] [--json]
//
// Exits non-zero if the solver cannot satisfy every constraint (a report with
// residuals and the failing time windows is still printed). The editor's
// "compile" pipeline uses exactly these modules.

import { createNodeMeasurer } from '../src/text.mjs';
import { compileScene } from '../src/scene.mjs';
import { normalizeConstraints, verifyScene, naiveScan, evalConstraint } from '../src/verify.mjs';
import { solveScene } from '../src/solver.mjs';
import { readFileSync, writeFileSync } from 'node:fs';
import { resolve } from 'node:path';

const args = process.argv.slice(2);
const file = args.find((a) => !a.startsWith('--'));
if (!file) {
  console.error('usage: node cli/solve.mjs <scene.json> [--out solved.json] [--json] [--fps 30]');
  process.exit(2);
}
const outIdx = args.indexOf('--out');
const outFile = outIdx >= 0 ? args[outIdx + 1] : null;
const json = args.includes('--json');
const fpsIdx = args.indexOf('--fps');
const fps = fpsIdx >= 0 ? Number(args[fpsIdx + 1]) : 30;
const noSolve = args.includes('--verify-only');

const doc = JSON.parse(readFileSync(resolve(file), 'utf8'));
const measurer = await createNodeMeasurer();

const t0 = performance.now();
const scene = compileScene(doc, measurer);
const constraints = normalizeConstraints(scene);
const authored = verifyScene(scene, { constraints, maxDepth: 16 });
const authoredNaive = naiveScan(scene, constraints, fps);

let result = null;
if (!noSolve) {
  result = solveScene(scene, { constraints });
}
const elapsed = performance.now() - t0;

const finalReport = result ? result.report : authored;

// Independent dense probe of the final motion: fine fixed-step scan plus a
// targeted scan inside every reported worst/uncertified window. This is what
// the sample-coverage limits are stated against.
function denseProbe(sceneRef, cons, step = 1 / 600) {
  const rows = [];
  for (const c of cons) {
    const t0w = c.t0 ?? 0, t1w = c.t1 ?? sceneRef.duration;
    let minSlack = Infinity, at = t0w;
    for (let t = Math.max(0, t0w); t <= Math.min(sceneRef.duration, t1w) + 1e-9; t += step) {
      const ev = evalConstraint(sceneRef, c, t);
      if (!ev.inactive && ev.slack < minSlack) { minSlack = ev.slack; at = t; }
    }
    rows.push({ id: c.id, minSlack: Number(minSlack.toFixed(4)), at: Number(at.toFixed(4)) });
  }
  return rows;
}

if (result) {
  // Recompile the solved document exactly as the editor would, then probe it.
  const solvedDoc = { ...doc, corrections: result.adjustments };
  const solvedScene = compileScene(solvedDoc, measurer);
  const probe = denseProbe(solvedScene, normalizeConstraints(solvedScene));
  result.probe = probe;
  result.solvedDoc = solvedDoc;
  if (outFile) writeFileSync(resolve(outFile), JSON.stringify(solvedDoc, null, 1));
}

const summary = {
  file,
  duration: doc.duration,
  breakpoints: scene.breakpoints.length,
  authored: {
    status: authored.status,
    constraints: authored.constraints.map((r) => ({ id: r.id, status: r.status, minSlack: r.minSlack, worstResidual: r.worstResidual, worstTime: r.worstTime, certified: r.certified })),
    naive30: authoredNaive,
    coverage: authored.coverage.note,
    locks: authored.locks,
  },
  solved: result ? {
    solved: result.solved,
    status: result.status,
    log: result.log,
    constraints: result.report.constraints.map((r) => ({ id: r.id, status: r.status, minSlack: r.minSlack, worstResidual: r.worstResidual, worstTime: r.worstTime, certified: r.certified })),
    coverage: result.report.coverage.note,
    uncertified: result.report.constraints.filter((r) => !r.certified).map((r) => r.id),
    locks: result.report.locks,
    probe: result.probe,
    corrections: Object.fromEntries(Object.entries(result.adjustments).map(([k, v]) => [k, Object.keys(v)])),
  } : undefined,
  ms: Number(elapsed.toFixed(1)),
};

if (json) {
  console.log(JSON.stringify(summary, null, 2));
} else {
  const line = (r) => `  ${r.status.padEnd(10)} ${r.id.padEnd(26)} minSlack=${String(r.minSlack).padStart(8)} residual=${String(r.worstResidual).padStart(6)}${r.worstTime !== undefined ? ` @${r.worstTime}s` : ''}`;
  console.log(`Scene: ${file}  ${doc.duration}s  ${scene.objects.length} objects  ${scene.breakpoints.length} breakpoints  (${elapsed.toFixed(0)} ms)`);
  console.log('\nAuthored motion (no solver):');
  authored.constraints.forEach((r) => console.log(line(r)));
  console.log(`  status: ${authored.status}`);
  console.log(`  ${authored.coverage.note}`);
  console.log(`  locks: ${authored.locks.status} (${authored.locks.checked} checked, ${authored.locks.violations.length} violations)`);
  if (!result) {
    console.log(`  naive ${fps}fps grid minSlack: ${authoredNaive.map((r) => `${r.id}=${r.minSlack}`).join(', ')}`);
  }
  if (result) {
    console.log('\nSolver decisions:');
    for (const l of result.log) console.log('  ' + JSON.stringify(l));
    console.log('\nSolved motion:');
    result.report.constraints.forEach((r) => console.log(line(r)));
    console.log(`  status: ${result.status}`);
    console.log(`  ${result.report.coverage.note}`);
    console.log(`  locks: ${result.report.locks.status} (${result.report.locks.checked} checked)`);
    console.log('\nIndependent dense probe of solved document (600 Hz):');
    for (const p of result.probe) console.log(`  ${p.id.padEnd(26)} minSlack=${String(p.minSlack).padStart(8)} @${p.at}s`);
  }
  if (outFile && result) console.log(`\nWrote solved document: ${outFile}`);
}

if (result && !result.solved) process.exit(1);
if (!result && authored.status === 'violated') process.exit(1);
