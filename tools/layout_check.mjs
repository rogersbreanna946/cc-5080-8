// Dynamic layout inspection tool.
//
//   node tools/layout_check.mjs <scene.json> [flags]
//
// It is the inspection front-end for the independent time-domain acceptance
// oracle in src/accept.mjs. The editor is the graphical entry point (see README);
// this CLI only assists by printing the same numbers headlessly and by letting a
// reviewer inject controlled faults into a solved document to prove the oracle
// rejects a bad result instead of echoing the engine's verdict.
//
// What it reports per constraint:
//   - accepted / rejected / undetermined, chosen by the oracle alone
//   - the continuous violated windows, first crossing time and position
//   - the exceedance (how far past the requirement the motion goes)
//   - the undetermined windows when the analysis budget runs out
//   - disagreement with a fixed-fps frame scan: violations the scan misses and
//     a first-collision time/position later than the true one
//
// Flags:
//   --strategy analytic|adaptive|auto   (auto = per-interval best; analytic
//     forces exact-cubic checks and marks non-polynomial spans undetermined)
//   --fps <n>                           frame scan rate for the comparison
//   --node-budget <n>                   adaptive node budget (force undetermined)
//   --no-solve                          inspect the authored motion only
//   --inject drop:<id> | scale:<id>:<f> | nudge:<id>:<dx>,<dy>
//                                       corrupt the solved corrections, then
//                                       accept; proves bad results are caught
//   --json                              machine-readable output
//   --require-accepted                  exit nonzero if anything is not accepted

import { readFileSync } from 'node:fs';
import { resolve } from 'node:path';
import { createNodeMeasurer } from '../src/text.mjs';
import { compileScene } from '../src/scene.mjs';
import { normalizeConstraints } from '../src/verify.mjs';
import { solveScene } from '../src/solver.mjs';
import { acceptScene, frameScan, scanDisagreements } from '../src/accept.mjs';

const args = process.argv.slice(2);
const file = args.find((a) => !a.startsWith('--'));
if (!file) {
  console.error('usage: node tools/layout_check.mjs <scene.json> [--strategy auto|analytic|adaptive] [--fps 30] [--node-budget N] [--no-solve] [--inject drop:<id>|scale:<id>:<f>|nudge:<id>:<dx>,<dy>] [--json] [--require-accepted]');
  process.exit(2);
}
const flag = (name, dflt) => {
  const i = args.indexOf(name);
  return i >= 0 && i + 1 < args.length ? args[i + 1] : dflt;
};
const has = (name) => args.includes(name);
const strategy = flag('--strategy', 'auto');
const fps = Number(flag('--fps', '30'));
const nodeBudget = Number(flag('--node-budget', '200000'));
const noSolve = has('--no-solve');
const json = has('--json');
const requireAccepted = has('--require-accepted');

import { applyFault } from './layout_faults.mjs';
export { applyFault };

// ---------------------------------------------------------------------------

function summary(rep) {
  return rep.constraints.map((r) => ({
    id: r.id,
    type: r.type,
    status: r.status,
    strategy: r.strategy,
    violatedWindows: r.violatedWindows,
    undeterminedWindows: r.undeterminedWindows,
    firstCollision: r.firstCollision,
    maxExceedance: r.maxExceedance,
  }));
}

async function main() {
  const doc = JSON.parse(readFileSync(resolve(file), 'utf8'));
  const measurer = await createNodeMeasurer();

  const authoredScene = compileScene(structuredClone(doc), measurer);
  const authoredConstraints = normalizeConstraints(authoredScene);
  const authored = acceptScene(authoredScene, {
    constraints: authoredConstraints, strategy, eps: 1e-7,
    nodeBudget, maxDepth: 18,
  });
  const authoredScan = frameScan(authoredScene, authoredConstraints, fps);
  const authoredDisagree = scanDisagreements(authored, authoredScan);

  let solvedDoc = null, solved = null, solvedScan = null, solvedDisagree = null, fault = null, solution = null;
  if (!noSolve) {
    const sceneForSolve = compileScene(structuredClone(doc), measurer);
    solution = solveScene(sceneForSolve, { constraints: authoredConstraints });
    let corrections = solution.adjustments;
    if (has('--inject')) {
      fault = applyFault(corrections, flag('--inject', ''));
      corrections = fault.corrections;
    }
    solvedDoc = { ...structuredClone(doc), corrections };
    const solvedScene = compileScene(solvedDoc, measurer);
    const solvedConstraints = normalizeConstraints(solvedScene);
    solved = acceptScene(solvedScene, {
      constraints: solvedConstraints, strategy, eps: 1e-7,
      nodeBudget, maxDepth: 18,
    });
    solvedScan = frameScan(solvedScene, solvedConstraints, fps);
    solvedDisagree = scanDisagreements(solved, solvedScan);
  }

  const notAccepted = (rep) => rep && rep.constraints.some((r) => r.status !== 'accepted');

  if (json) {
    console.log(JSON.stringify({
      file, fps, strategy, nodeBudget, fault: fault?.note || null,
      solverStatus: solution?.status || null,
      authored: { status: authored.status, constraints: summary(authored), disagreements: authoredDisagree },
      solved: solved ? { status: solved.status, constraints: summary(solved), disagreements: solvedDisagree } : null,
    }, null, 2));
  } else {
    printReport('Authored motion', authored, authoredDisagree, fps);
    if (solved) {
      console.log(`\nSolver status: ${solution.status}${fault ? `  (injected fault: ${fault.note})` : ''}`);
      printReport('Solved document', solved, solvedDisagree, fps);
    }
  }

  if (requireAccepted && (notAccepted(authored) || (solved && notAccepted(solved)))) {
    process.exitCode = 1;
  }
}

function printReport(title, rep, disagree, fps) {
  console.log(`\n=== ${title} — acceptance: ${rep.status} ===`);
  console.log(`  window coverage: ${rep.coverage.samples} exact evaluations, ${rep.coverage.subdivisions} subdivisions, deepest ${rep.coverage.maxDepthReached}, budget exhausted ${rep.coverage.budgetExhausted}`);
  for (const r of rep.constraints) {
    const viol = r.violatedWindows.length ? `violated ${r.violatedWindows.map((w) => `[${w.t0},${w.t1}]`).join(' ')}` : 'clear';
    const undet = r.undeterminedWindows.length ? ` | undetermined ${r.undeterminedWindows.map((w) => `[${w.t0},${w.t1}]`).join(' ')}` : '';
    const first = r.firstCollision ? ` | first @${r.firstCollision.t}s pos=(${r.firstCollision.position.join(',')}) exceed=${r.firstCollision.residual}` : '';
    console.log(`  ${r.status.padEnd(12)} ${r.id.padEnd(26)} [${r.strategy}] ${viol}${undet}${first}`);
  }
  if (disagree.length) {
    console.log(`  frame scan (${fps} fps) disagreements:`);
    for (const d of disagree) {
      if (d.kind === 'missed') {
        console.log(`    MISSED ${d.id}: continuous violation @${d.trueT}s (pos ${d.truePos}) had no violating frame sample`);
      } else if (d.kind === 'none-inside-first-window') {
        console.log(`    no sample inside first window ${d.id}: true @${d.trueT}s pos ${d.truePos}, scan @${d.scanT}s pos ${d.scanPos}`);
      } else {
        console.log(`    LATE ${d.id}: true first collision @${d.trueT}s pos ${d.truePos}, scan @${d.scanT}s pos ${d.scanPos} (lag ${d.lag}s)`);
      }
    }
  } else {
    console.log('  frame scan agrees with the oracle on first-collision times.');
  }
}

if (import.meta.url === `file://${process.argv[1]}`) {
  main().catch((err) => { console.error(err); process.exit(1); });
}
