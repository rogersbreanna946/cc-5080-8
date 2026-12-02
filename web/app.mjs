// Editor controller. All motion comes from the kernel (src/scene.mjs,
// src/verify.mjs, src/solver.mjs); this file only wires UI events, playback
// timing and drag editing to it.
//
// Two states are kept side by side:
//   authoredDoc  - exactly what the user typed / dragged
//   solvedDoc    - authoredDoc + corrections produced by the solver
// Switching modes recompiles the corresponding document, so "Authored" always
// shows the target trajectory and "Solved" shows what the constraints did.

import { createBrowserMeasurer } from '../src/text.mjs';
import { compileScene, worldPose, intrinsicSize, anchorPointInRect, SceneError } from '../src/scene.mjs';
import { normalizeConstraints, verifyScene, evalConstraint } from '../src/verify.mjs';
import { solveScene } from '../src/solver.mjs';
import { acceptScene, frameScan, scanDisagreements } from '../src/accept.mjs';
import { makeRenderer, exportPng } from './render.mjs';

const $ = (sel) => document.querySelector(sel);
const el = {
  canvas: $('#canvas'), timeline: $('#timeline'),
  play: $('#btn-play'), replay: $('#btn-replay'), scrub: $('#scrub'), time: $('#time-label'),
  modeAuthored: $('#btn-mode-authored'), modeSolved: $('#btn-mode-solved'),
  solve: $('#btn-solve'), reset: $('#btn-reset'),
  statusPill: $('#status-pill'), solvePill: $('#solve-pill'),
  statStatus: $('#stat-status'), statViolated: $('#stat-violated'), statWorst: $('#stat-worst'), statFrames: $('#stat-frames'),
  resultCoverage: $('#result-coverage'), liveConstraints: $('#live-constraints'), conflicts: $('#conflicts'),
  solverLog: $('#solver-log'),
  composition: $('#composition'),
  coverageLimits: $('#coverage-limits'), playheadTime: $('#playhead-time'),
  acceptVerdict: $('#accept-verdict'), acceptance: $('#acceptance'),
  acceptCheck: $('#btn-accept-check'), acceptStrategy: $('#accept-strategy'),
  objectList: $('#object-list'), constraintList: $('#constraint-list'),
  sceneJson: $('#scene-json'), applyJson: $('#btn-apply-json'), sceneSelect: $('#scene-select'),
  jsonError: $('#json-error'), footStatus: $('#foot-status'), emptyHint: $('#empty-hint'),
  coverageNote: $('#coverage-note'),
};

const state = {
  authoredDoc: null,
  solvedDoc: null,
  scene: null,          // compiled document for the current mode
  constraints: [],
  authoredReport: null,
  solvedReport: null,
  solution: null,
  mode: 'solved',       // 'authored' | 'solved'
  t: 0,
  playing: false,
  lastRaf: 0,
  selected: null,
  drag: null,
  measurer: null,
  renderer: null,
  viewW: 900, viewH: 600,
  live: [],
  acceptance: null,
  error: null,
  lastSolveMs: null,
};

const SCENES = {
  'Crossing tokens': '/scenes/crossing.json',
  'Pinned badge': '/scenes/badge.json',
  'Dynamic frame': '/scenes/frame.json',
  'Irreconcilable (conflict evidence)': '/scenes/tension.json',
};

// ---------------------------------------------------------------------------
// boot

async function boot() {
  state.measurer = createBrowserMeasurer();
  await state.measurer.ready([
    { family: 'DejaVu Sans', weight: 400 }, { family: 'DejaVu Sans', weight: 700 },
  ]);
  state.renderer = makeRenderer(el.canvas, el.timeline);
  bindUI();
  populateSceneSelect();
  const first = Object.values(SCENES)[0];
  await loadScene(first);
  resize();
  requestAnimationFrame(loop);
}

function populateSceneSelect() {
  el.sceneSelect.innerHTML = '';
  for (const [name, path] of Object.entries(SCENES)) {
    const o = document.createElement('option');
    o.value = path; o.textContent = name;
    el.sceneSelect.appendChild(o);
  }
  el.sceneSelect.onchange = () => loadScene(el.sceneSelect.value);
}

async function loadScene(path) {
  try {
    const res = await fetch(path);
    if (!res.ok) throw new Error(`${res.status} loading ${path}`);
    const doc = await res.json();
    state.authoredDoc = doc;
    state.solvedDoc = null;
    state.solution = null;
    state.selected = null;
    state.acceptance = null;
    state.t = 0;
    state.playing = false;
    el.play.textContent = 'Play';
    await compileAll(true);
    syncSceneJson();
    el.jsonError.textContent = '';
    el.sceneSelect.value = path;
  } catch (err) {
    showError(err);
  }
}

// ---------------------------------------------------------------------------
// compile + solve

async function compileAll(autoSolve) {
  state.error = null;
  try {
    let authoredScene;
    try {
      authoredScene = compileScene(state.authoredDoc, state.measurer);
    } catch (err) {
      if (err instanceof SceneError) throw err;
      throw new SceneError(String(err.message || err));
    }
    state.constraints = normalizeConstraints(authoredScene);
    state.authoredReport = verifyScene(authoredScene, { constraints: state.constraints, maxDepth: 16 });
    state.authoredReport.constraintDefs = state.constraints;

    if (autoSolve || !state.solvedDoc) {
      const t0 = performance.now();
      const sceneForSolve = compileScene(structuredClone(state.authoredDoc), state.measurer);
      const solution = solveScene(sceneForSolve, { constraints: state.constraints });
      state.lastSolveMs = performance.now() - t0;
      state.solution = solution;
      state.solvedDoc = { ...structuredClone(state.authoredDoc), corrections: solution.adjustments };
    }
    const solvedScene = compileScene(state.solvedDoc, state.measurer);
    const solvedConstraints = normalizeConstraints(solvedScene);
    state.solvedReport = verifyScene(solvedScene, { constraints: solvedConstraints, maxDepth: 16 });
    state.solvedReport.constraintDefs = solvedConstraints;
    state.acceptance = null;

    el.footStatus.textContent = 'ready';
    state.scenes = { authored: { scene: authoredScene, report: state.authoredReport, defs: state.constraints },
                     solved: { scene: solvedScene, report: state.solvedReport, defs: solvedConstraints } };
    state.scene = state.scenes[state.mode].scene;
    state.report = state.scenes[state.mode].report;
    state.constraints = state.scenes[state.mode].defs;
    state.acceptance = null;
    updateAll();
  } catch (err) {
    showError(err);
  }
}

function showError(err) {
  state.error = err;
  state.scene = null;
  el.statusPill.textContent = 'compile failed';
  el.statusPill.className = 'pill bad';
  el.jsonError.textContent = (err && (err.message || String(err))) + (err && err.path ? `\n${err.path}` : '');
  el.emptyHint.classList.remove('hidden');
  el.emptyHint.textContent = 'Could not compile this scene: ' + (err && (err.message || err)) + '\n\nFix the JSON in the Scene tab and press "Compile JSON".';
  el.footStatus.textContent = 'compile error';
}

// ---------------------------------------------------------------------------
// rendering

function resize() {
  const holder = el.canvas.parentElement;
  const rect = holder.getBoundingClientRect();
  const pad = 24;
  const maxW = Math.max(320, rect.width - pad);
  const maxH = Math.max(240, rect.height - pad);
  const aspect = 16 / 9;
  let w = maxW, h = w / aspect;
  if (h > maxH) { h = maxH; w = h * aspect; }
  state.viewW = w; state.viewH = h;
  state.renderer.fitCanvas(w, h);
  el.emptyHint.style.cssText = `width:${w}px;height:${h}px;`;
}

let rafDirty = true;
function loop(now) {
  if (state.playing && state.scene) {
    const dt = Math.min(0.05, (now - state.lastRaf) / 1000 || 0);
    state.t += dt;
    if (state.t >= state.scene.duration) { state.t = state.scene.duration; setPlaying(false); }
  }
  state.lastRaf = now;
  if (rafDirty || state.playing) { render(); rafDirty = false; }
  requestAnimationFrame(loop);
}

function render() {
  if (!state.scene) return;
  const scene = state.scene;
  const t = Math.min(state.t, scene.duration);
  el.time.textContent = t.toFixed(2) + 's';
  el.scrub.value = String(Math.round((t / scene.duration) * 1000));
  const vt = state.renderer.drawScene({
    scene, t, viewW: state.viewW, viewH: state.viewH, sel: state.selected,
    report: state.report, mode: state.mode,
  });
  state.lastVt = vt;
  drawTimeline(t);
  updateLive(t);
  el.playheadTime.textContent = `@ ${t.toFixed(2)}s`;
}

function drawTimeline(t) {
  const report = state.report;
  if (report && state.scene) {
    // build status bands by sampling the report's witness/tight windows
    report.constraints.forEach((r) => {
      r.band = buildBands(state.scene, state.constraints.find((c) => c.id === r.id), r);
    });
  }
  state.renderer.drawTimeline({ scene: state.scene, t, report });
}

function buildBands(scene, c, r) {
  if (!c) return [{ t0: 0, t1: scene.duration, status: r.status }];
  const bands = [];
  const N = 30;
  const t0 = c.t0 ?? 0, t1 = c.t1 ?? scene.duration;
  for (let i = 0; i < N; i++) {
    const a = t0 + ((t1 - t0) * i) / N;
    const b = t0 + ((t1 - t0) * (i + 1)) / N;
    const ev = evalConstraint(scene, c, (a + b) / 2);
    let status = 'satisfied';
    if (ev.slack < 0) status = 'violated';
    bands.push({ t0: a, t1: b, status });
  }
  return bands;
}

// live constraints at the playhead
function updateLive(t) {
  const scene = state.scene;
  const rows = [];
  for (const c of state.constraints) {
    const ev = evalConstraint(scene, c, t);
    if (ev.inactive) continue;
    rows.push({ id: c.id, label: c.label || c.id, slack: ev.slack, type: c.type });
  }
  state.live = rows;
  const worst = rows.reduce((m, r) => (r.slack < m ? r.slack : m), Infinity);
  if (rows.length) {
    el.liveConstraints.innerHTML = rows.map((r) => {
      const ok = r.slack >= 0;
      const pct = Math.max(0, Math.min(100, 100 * (ok ? Math.min(1, r.slack / 40) : 1)));
      return `<div class="live-row ${ok ? 'ok' : 'bad'}">
        <span class="nm" title="${escapeAttr(r.id)}">${escapeHtml(r.label)}</span>
        <span class="sl">${fmtSlack(r.slack)}</span>
        <div class="bar ${ok ? '' : 'bad'}"><i style="width:${ok ? pct : 100}%"></i></div>
      </div>`;
    }).join('');
  }
}

// ---------------------------------------------------------------------------
// panels

function updateAll() {
  if (!state.scene) return;
  const report = state.report;
  const violated = report.constraints.filter((r) => r.status === 'violated');
  const unverified = report.constraints.filter((r) => r.status === 'unverified');
  const status = report.status;
  const pillFor = (s) => s === 'satisfied' ? 'ok' : s === 'violated' ? 'bad' : 'warn';

  el.statusPill.textContent = `${status}${state.mode === 'solved' ? ' · solved' : ' · authored'}`;
  el.statusPill.className = 'pill ' + pillFor(status);
  el.solvePill.textContent = state.lastSolveMs != null
    ? `solver ${state.solvedReport?.status || '?'} · ${state.lastSolveMs.toFixed(0)} ms`
    : 'solver idle';
  el.solvePill.className = 'pill ghost ' + (state.solvedReport ? pillFor(state.solvedReport.status) : '');

  el.statStatus.textContent = status;
  el.statViolated.textContent = String(violated.length);
  el.statWorst.textContent = report.worstResidual ? report.worstResidual.toFixed(1) : '0';
  el.statFrames.textContent = String(state.scene.breakpoints.length);

  el.resultCoverage.textContent = report.coverage.note;
  el.coverageNote.textContent = report.coverage.note.split(' A fixed-fps')[0];

  // conflicts panel: violated + unverified with evidence
  const cards = [];
  for (const r of report.constraints) {
    if (r.status === 'satisfied' || r.status === 'unverified') continue;
    const c = state.constraints.find((x) => x.id === r.id);
    const w = r.witness;
    const ev = w ? describeWitness(c, r) : 'no single witness; see coverage';
    cards.push(`<div class="card bad">
      <div class="hd"><span class="title">${escapeHtml(c?.label || r.id)}</span><span class="tag bad">violated</span></div>
      <div class="why">${escapeHtml(ev)}</div>
      <div class="meta">residual ${r.worstResidual.toFixed(2)} px @ ${fmtT(w?.t ?? r.worstTime)}${r.certified ? '' : ' · not certified'}</div>
    </div>`);
  }
  for (const r of report.constraints) {
    if (r.status !== 'unverified') continue;
    const c = state.constraints.find((x) => x.id === r.id);
    cards.push(`<div class="card warn">
      <div class="hd"><span class="title">${escapeHtml(c?.label || r.id)}</span><span class="tag warn">unverified</span></div>
      <div class="why">Slack did not exceed the motion bound over ${r.unverifiedIntervals} interval(s); narrow window needs denser checks.</div>
      <div class="meta">${(r.uncertifiedWindows || []).map((w) => `[${w.span[0]}–${w.span[1]}s]`).join(' ') || ''}</div>
    </div>`);
  }
  if (!cards.length) cards.push(`<div class="card"><div class="hd"><span class="title">No conflicts</span><span class="tag ok">clean</span></div><div class="why">Every constraint is certified satisfied in the current mode.</div></div>`);
  el.conflicts.innerHTML = cards.join('');

  renderComposition();
  renderSolverLog();

  el.coverageLimits.innerHTML = `
    <ul>
      <li>Intervals certified: <b>${report.coverage.intervals}</b>; evaluations <b>${report.coverage.samples}</b>.</li>
      <li>Adaptive subdivisions: <b>${report.coverage.subdivisions}</b>, deepest <b>${report.coverage.maxDepthReached}</b>.</li>
      <li>Uncertified intervals: <b>${report.coverage.uncertified}</b> — those are reported <i>unverified</i>, never satisfied.</li>
      <li>Samples alone are not a proof; an interval is only marked satisfied when its sampled slack exceeds the derivative bound over the whole interval.</li>
      <li>Text jumps between measured boxes instantaneously; each side of a change is checked.</li>
    </ul>`;

  renderObjects();
  renderConstraints();
  renderAcceptance();
  requestAnimationFrame(() => { rafDirty = true; });
}

// Show how the solved motion relates to the authored targets: per-object
// maximum displacement and time-warp, so the "as close as possible to the
// target trajectory" property is visible.
function renderComposition() {
  const sol = state.solution;
  const authored = state.scenes?.authored?.scene;
  const solved = state.scenes?.solved?.scene;
  if (!sol || !authored || !solved || !Object.keys(sol.adjustments || {}).length) {
    el.composition.innerHTML = '<div class="live-row ok"><span class="nm">Authored trajectories kept unchanged</span><span class="sl">0 px</span></div>';
    return;
  }
  const rows = [];
  for (const id of Object.keys(sol.adjustments)) {
    let maxDisp = 0;
    const N = 60;
    const dur = solved.duration;
    for (let i = 0; i <= N; i++) {
      const t = (dur * i) / N;
      let a, b;
      try { a = worldPose(authored, id, t); b = worldPose(solved, id, t); } catch { continue; }
      maxDisp = Math.max(maxDisp, Math.hypot(a.x - b.x, a.y - b.y));
    }
    const cor = sol.adjustments[id] || {};
    const kinds = Object.keys(cor).filter((k) => cor[k] && cor[k].length);
    const obj = state.scene.byId.get(id);
    rows.push(`<div class="live-row">
      <span class="nm" title="${escapeAttr(id)}">${escapeHtml(obj?.label || id)}</span>
      <span class="sl">${maxDisp.toFixed(1)} px peak drift</span>
      <div class="bar"><i style="width:${Math.max(2, Math.min(100, 100 * maxDisp / 200))}%"></i></div>
    </div>`);
    if (kinds.length) rows.push(`<div class="live-row ok"><span class="nm" style="padding-left:12px">↳ corrections</span><span class="sl">${escapeHtml(kinds.join(', '))}</span></div>`);
  }
  el.composition.innerHTML = rows.join('');
}

// Explain what the solver did, and — when it failed — why the requirement
// could not be met. This is the failure feedback flowing back from the kernel.
function renderSolverLog() {
  const sol = state.solution;
  if (!sol) { el.solverLog.innerHTML = '<div class="card"><div class="why">solver not run</div></div>'; return; }
  const applied = (sol.log || []).filter((e) => e.chosen || e.fallback);
  const rejected = (sol.log || []).filter((e) => e.rejected || e.skipped);
  const solvedRows = (state.solvedReport?.constraints || []);
  // One card per constraint the solver touched, reporting the FINAL certified
  // slack (not an intermediate pass that a later pass refined).
  const byConstraint = new Map();
  for (const e of applied) {
    const id = e.constraint || 'timeline';
    if (!byConstraint.has(id)) byConstraint.set(id, []);
    byConstraint.get(id).push(e);
  }
  const rows = [];
  for (const [id, entries] of byConstraint) {
    const last = entries[entries.length - 1];
    const kinds = entries.map((e) => e.fallback ? 'global retime' : e.chosen).filter((v, i, a) => a.indexOf(v) === i);
    const win = last.window ? ` over [${last.window[0]}–${last.window[1]}s]` : '';
    const fin = solvedRows.find((r) => r.id === id);
    const passes = entries.length > 1 ? ` (${entries.length} passes)` : '';
    const slack = fin && fin.minSlack != null ? ` Final certified slack ${fmtSlack(fin.minSlack)}.` : '';
    rows.push(`<div class="card ${fin && fin.status !== 'satisfied' ? 'warn' : 'ok'}">
      <div class="hd"><span class="title">${escapeHtml(id)}</span><span class="tag ${fin && fin.status !== 'satisfied' ? 'warn' : 'ok'}">${escapeHtml(kinds.join(' + '))}${passes}</span></div>
      <div class="why">Applied a ${last.fallback ? 'local time-warp' : 'path detour'}${win}.${slack}</div>
    </div>`);
  }
  for (const e of rejected) {
    const why = applySkipReason(e, state.constraints);
    rows.push(`<div class="card warn">
      <div class="hd"><span class="title">${escapeHtml(e.constraint)}</span><span class="tag warn">${escapeHtml(e.skipped || 'not improved')}</span></div>
      <div class="why">${escapeHtml(why)}</div>
    </div>`);
  }
  if (!rows.length) rows.push('<div class="card"><div class="why">No corrections were needed; the authored motion already satisfies every constraint.</div></div>');
  el.solverLog.innerHTML = rows.join('');
}

function applySkipReason(e, defs) {
  const c = defs.find((x) => x.id === e.constraint);
  if (e.skipped === 'object-declared-fixed') {
    return `The only side free to move is declared \`movable: false\` and its anchor keeps it attached, so its trajectory cannot be changed without breaking the pin. ` +
      (c?.label ? `The two requirements — "${c.label}" and the anchoring — are mutually exclusive.` : 'The two requirements are mutually exclusive.');
  }
  if (e.skipped === 'window-locked') {
    return 'The conflict falls inside a locked time window, so neither a detour nor a retime is permitted there. The locked endpoint and the constraint cannot both hold in that span.';
  }
  if (e.skipped === 'not-solvable-by-motion') {
    return 'This constraint involves an object that the solver is not allowed to move (anchored attachment); conflict evidence is shown above.';
  }
  return 'No candidate path change or local retime reduced the violation without introducing a new one; the requirement cannot be met alongside the anchoring.';
}

function describeWitness(c, r) {
  if (!c) return 'constraint definition missing';
  const w = r.witness;
  if (c.type === 'separate' || c.type === 'distance') {
    return `"${c.a}" and "${c.b}" overlap by ${(-(w?.info?.clearance ?? 0)).toFixed(1)} px (gap required ${c.gap ?? 0}). The two paths cross at ${fmtT(w?.t)}.`;
  }
  if (c.type === 'inside-frame') {
    return `"${w?.info?.object ?? ''}" leaves the ${c.margin ?? 0}px safe frame by ${(-(w?.slack ?? 0)).toFixed(1)} px at ${fmtT(w?.t)}.`;
  }
  if (c.type === 'order') {
    return `"${c.a}" must stay ${c.mode === 'before' ? 'before' : 'after'} "${c.b}" along ${c.axis.toUpperCase()} by ${c.gap ?? 0}px. At ${fmtT(w?.t)} it is off by ${(-(w?.slack ?? 0)).toFixed(1)} px.`;
  }
  if (c.type === 'anchored') {
    return `"${c.object}" attachment distance ${(w?.info?.distance ?? 0).toFixed(1)} px breaches ${c.mode} ${c.gap}px of "${c.to}".`;
  }
  return `residual ${(r.worstResidual || 0).toFixed(1)} px at ${fmtT(w?.t ?? r.worstTime)}`;
}

function renderObjects() {
  const scene = state.scene;
  el.objectList.innerHTML = scene.objects.map((o) => {
    const fill = o.style?.fill && o.style.fill[0] === '#' ? o.style.fill : '#8b98a9';
    return `<div class="object-row ${state.selected === o.id ? 'sel' : ''}" data-id="${escapeAttr(o.id)}">
      <span class="sw" style="background:${fill}"></span>
      <span class="nm">${escapeHtml(o.label)}</span>
      <span class="badge ${o.movable !== false ? 'movable' : ''}">${o.movable === false ? 'fixed' : 'draggable'} · ${o.type}</span>
    </div>`;
  }).join('');
  el.objectList.querySelectorAll('.object-row').forEach((row) => {
    row.onclick = () => { state.selected = row.dataset.id; rafDirty = true; updateAll(); };
  });
}

function renderConstraints() {
  el.constraintList.innerHTML = state.constraints.map((c) => {
    const r = state.report.constraints.find((x) => x.id === c.id);
    const st = r?.status || 'satisfied';
    return `<div class="card ${st === 'violated' ? 'bad' : st === 'unverified' ? 'warn' : ''}">
      <div class="hd"><span class="title">${escapeHtml(c.label || c.id)}</span><span class="tag ${st === 'violated' ? 'bad' : st === 'unverified' ? 'warn' : 'ok'}">${st}</span></div>
      <div class="why">${escapeHtml(describeConstraint(c))}</div>
      <div class="meta">min slack ${r?.minSlack ?? '—'}${r?.worstResidual ? ` · residual ${r.worstResidual}` : ''}</div>
    </div>`;
  }).join('');
}

function describeConstraint(c) {
  switch (c.type) {
    case 'separate': return `"${c.a}" and "${c.b}" must stay ≥ ${c.gap ?? 0}px apart for the whole motion.`;
    case 'distance': return `distance("${c.a}", "${c.b}") ≥ ${c.gap ?? 0}px.`;
    case 'inside-frame': return `(${c.objects || [c.object]}).join(', ') inside the frame by ${c.margin ?? 0}px.`;
    case 'order': return `"${c.a}" ${c.mode || 'before'} "${c.b}" along ${(c.axis || 'x').toUpperCase()} (gap ${c.gap ?? 0}px)${c.t0 !== undefined ? ` in [${c.t0},${c.t1}]s` : ''}.`;
    case 'anchored': return `"${c.object}" anchored to "${c.to}" ${c.mode || 'within'} ${c.gap}px.`;
    default: return c.type;
  }
}

// ---------------------------------------------------------------------------
// Independent time-domain acceptance (src/accept.mjs). This is the graphical
// entry point for the layout check: it re-decides the current mode from
// scratch, shows the continuous violated windows, first crossing, exceedance
// and undetermined spans, and flags where a fixed-fps scan disagrees.

function runAcceptance(strategy = 'auto') {
  if (!state.scene) return null;
  try {
    const report = acceptScene(state.scene, {
      constraints: state.constraints, strategy, eps: 1e-7, maxDepth: 18,
    });
    const scan = frameScan(state.scene, state.constraints, state.scene.fps || 30);
    const disagreements = scanDisagreements(report, scan);
    state.acceptance = { mode: state.mode, report, scan, disagreements };
    return state.acceptance;
  } catch (err) {
    state.acceptance = { error: String(err.message || err) };
    return state.acceptance;
  }
}

function renderAcceptance() {
  const acc = state.acceptance;
  if (!acc) {
    el.acceptVerdict.textContent = 'Not run yet. Press "Run acceptance check" to re-decide this mode independently.';
    el.acceptance.innerHTML = '';
    return;
  }
  if (acc.error) {
    el.acceptVerdict.textContent = 'Acceptance check failed: ' + acc.error;
    el.acceptance.innerHTML = '';
    return;
  }
  const { report, disagreements } = acc;
  const cls = report.status === 'accepted' ? 'ok' : report.status === 'rejected' ? 'bad' : 'warn';
  el.acceptVerdict.innerHTML = `<b>${escapeHtml(report.status)}</b> · ${acceptedCount(report)} accepted, ` +
    `${report.rejectedWindows} violated window(s), ${report.undeterminedWindows} undetermined · ` +
    `${report.coverage.samples} exact evaluations, ${report.coverage.subdivisions} subdivisions` +
    (report.coverage.budgetExhausted ? `, budget exhausted ${report.coverage.budgetExhausted}` : '');
  el.acceptVerdict.className = 'coverage';
  const cards = [];
  for (const r of report.constraints) {
    const tag = r.status === 'accepted' ? 'ok' : r.status === 'rejected' ? 'bad' : 'warn';
    let why;
    if (r.status === 'rejected' && r.firstCollision) {
      why = `First crossing @${r.firstCollision.t}s — ${r.firstCollision.end >= r.firstCollision.t ? `through ${r.firstCollision.end}s` : ''} ` +
        `at (${r.firstCollision.position[0]}, ${r.firstCollision.position[1]}), exceedance ${r.firstCollision.residual}px.`;
    } else if (r.status === 'undetermined') {
      why = `Not proven: ${r.undeterminedWindows.map((w) => `[${w.t0}–${w.t1}s]`).join(' ') || 'analysis budget exhausted'}.`;
    } else {
      why = 'Cleared over the whole declared window by exact-cubic or conservative analysis.';
    }
    cards.push(`<div class="card ${tag === 'ok' ? '' : tag}">
      <div class="hd"><span class="title">${escapeHtml(r.label || r.id)}</span><span class="tag ${tag}">${escapeHtml(r.status)} · ${escapeHtml(r.strategy)}</span></div>
      <div class="why">${escapeHtml(why)}</div>
    </div>`);
  }
  for (const d of disagreements) {
    const label = d.kind === 'missed' ? 'frame scan missed this violation'
      : d.kind === 'none-inside-first-window' ? 'frame scan has no sample inside the first window'
      : `frame scan is late by ${d.lag}s`;
    cards.push(`<div class="card warn">
      <div class="hd"><span class="title">${escapeHtml(d.id)}</span><span class="tag warn">${escapeHtml(label)}</span></div>
      <div class="why">True first collision @${d.trueT}s at (${d.truePos}); the ${escapeHtml(String(state.scene.fps || 30))}fps grid reports ${d.scanT != null ? `@${d.scanT}s at (${d.scanPos})` : 'no collision'}.</div>
    </div>`);
  }
  el.acceptance.innerHTML = cards.join('') ||
    '<div class="card"><div class="why">All constraints accepted.</div></div>';
}

function acceptedCount(report) {
  return report.constraints.filter((r) => r.status === 'accepted').length;
}

function hitTest(clientX, clientY) {
  if (!state.scene || !state.lastVt) return null;
  const rect = el.canvas.getBoundingClientRect();
  const sx = clientX - rect.left, sy = clientY - rect.top;
  const [wx, wy] = state.lastVt.toWorld(sx, sy);
  // check anchors first (closest within a screen radius)
  let best = null, bestD = 18 / state.lastVt.scale;
  for (const obj of [...state.scene.objects].reverse()) {
    const pose = worldPose(state.scene, obj.id, state.t);
    const [lx, ly] = anchorPointInRect(obj.anchor.pt, pose.w / 2, pose.h / 2);
    const c = Math.cos(pose.rot), s = Math.sin(pose.rot);
    const ax = pose.x + (lx * pose.sx) * c - (ly * pose.sy) * s;
    const ay = pose.y + (lx * pose.sx) * s + (ly * pose.sy) * c;
    const d = Math.hypot(wx - ax, wy - ay);
    if (d < bestD) { best = { obj: obj.id, kind: 'anchor', wx, wy }; bestD = d; }
  }
  if (best) return best;
  // else object body
  for (const obj of [...state.scene.objects].reverse()) {
    const pose = worldPose(state.scene, obj.id, state.t);
    const c = Math.cos(pose.rot), s = Math.sin(pose.rot);
    const dx = wx - pose.x, dy = wy - pose.y;
    const lx = (dx * c + dy * s) / (pose.sx || 1);
    const ly = (-dx * s + dy * c) / (pose.sy || 1);
    if (Math.abs(lx) <= pose.w / 2 && Math.abs(ly) <= pose.h / 2) {
      return { obj: obj.id, kind: 'body', wx, wy };
    }
  }
  return null;
}

function onPointerDown(ev) {
  if (!state.scene) return;
  const hit = hitTest(ev.clientX, ev.clientY);
  if (!hit) return;
  const obj = state.scene.objects.find((o) => o.id === hit.obj);
  state.selected = hit.obj;
  if (obj.movable === false) { updateAll(); rafDirty = true; return; }
  el.canvas.setPointerCapture(ev.pointerId);
  // object pose at click time, for delta computation
  const pose = worldPose(state.scene, obj.id, state.t);
  state.drag = {
    id: hit.obj, kind: hit.kind, startW: hit.wx, startWy: hit.wy,
    startPose: pose, t: state.t, pointerId: ev.pointerId,
    docSnapshot: structuredClone(state.authoredDoc),
  };
  updateAll(); rafDirty = true;
  ev.preventDefault();
}

function onPointerMove(ev) {
  if (!state.scene) return;
  if (!state.drag) {
    const h = hitTest(ev.clientX, ev.clientY);
    state.renderer.setHover(h ? h.obj : null);
    el.canvas.style.cursor = h ? 'grab' : 'default';
    rafDirty = true;
    return;
  }
  const rect = el.canvas.getBoundingClientRect();
  const sx = ev.clientX - rect.left, sy = ev.clientY - rect.top;
  const [wx, wy] = state.lastVt.toWorld(sx, sy);
  applyDrag(wx, wy);
  rafDirty = true;
}

function applyDrag(wx, wy) {
  const d = state.drag;
  if (!d) return;
  const objDoc = state.authoredDoc.objects.find((o) => o.id === d.id);
  const obj = state.scene.objects.find((o) => o.id === d.id);
  const dxw = wx - d.startW, dyw = wy - d.startWy;
  // Move the object's authored x/y at the playhead: insert/update a key
  // nearest the current time, so the drag edits the trajectory locally.
  if (d.kind === 'body' || d.kind === 'anchor') {
    const sign = obj.anchor.to === 'frame' && (obj.anchor.pt.sy ?? 0) < 0 ? -1 : 1;
    upsertKey(objDoc, 'x', d.t, channelValAt(obj.x, d.t) + dxw);
    upsertKey(objDoc, 'y', d.t, channelValAt(obj.y, d.t) + dyw);
    // For badges anchored to another object, dragging the badge moves its
    // attachment point within the host instead: adjust the anchor pt.
    if (obj.anchor.to !== 'frame' && d.kind === 'anchor') {
      const host = state.scene.objects.find((o) => o.id === obj.anchor.to);
      const pose = worldPose(state.scene, host.id, d.t);
      const c = Math.cos(-pose.rot), s = Math.sin(-pose.rot);
      const lx = (wx - pose.x) * c - (wy - pose.y) * s;
      const ly = (wx - pose.x) * s + (wy - pose.y) * c;
      const nx = clamp(lx / (pose.w * pose.sx / 2), -1, 1);
      const ny = clamp(ly / (pose.h * pose.sy / 2), -1, 1);
      objDoc.anchor = { ...(objDoc.anchor || {}), to: host.id, pt: { sx: round(nx, 2), sy: round(ny, 2) } };
      // detach authored x/y so the anchor is respected
      objDoc.x = 0; objDoc.y = 0;
    }
  }
  scheduleRecompile();
}

let recompileTimer = null;
function scheduleRecompile() {
  el.footStatus.textContent = 'editing…';
  clearTimeout(recompileTimer);
  recompileTimer = setTimeout(async () => {
    // Solve asynchronously but keep the UI responsive.
    await compileAll(true);
    syncSceneJson();
    el.footStatus.textContent = 'ready';
  }, 90);
}

function onPointerUp(ev) {
  if (state.drag) {
    state.drag = null;
    el.canvas.releasePointerCapture?.(ev.pointerId);
  }
}

// ---------------------------------------------------------------------------
// misc UI

function bindUI() {
  el.play.onclick = () => setPlaying(!state.playing);
  el.replay.onclick = () => { state.t = 0; rafDirty = true; };
  el.scrub.oninput = () => {
    if (!state.scene) return;
    state.t = (Number(el.scrub.value) / 1000) * state.scene.duration;
    rafDirty = true;
  };
  el.modeAuthored.onclick = () => setMode('authored');
  el.acceptCheck.onclick = () => { runAcceptance(el.acceptStrategy.value); renderAcceptance(); };
  el.modeSolved.onclick = () => setMode('solved');
  el.solve.onclick = async () => { await reSolve(); };
  el.reset.onclick = async () => {
    if (!state.authoredDoc) return;
    state.solvedDoc = null;
    await compileAll(true);
    syncSceneJson();
  };
  el.applyJson.onclick = async () => {
    try {
      const doc = JSON.parse(el.sceneJson.value);
      state.authoredDoc = doc;
      state.solvedDoc = null;
      el.jsonError.textContent = '';
      await compileAll(true);
      syncSceneJson();
    } catch (err) {
      el.jsonError.textContent = String(err.message || err);
    }
  };
  el.canvas.addEventListener('pointerdown', onPointerDown);
  el.canvas.addEventListener('pointermove', onPointerMove);
  el.canvas.addEventListener('pointerup', onPointerUp);
  el.canvas.addEventListener('pointercancel', onPointerUp);
  el.timeline.addEventListener('pointerdown', (ev) => {
    if (!state.scene) return;
    const rect = el.timeline.getBoundingClientRect();
    const f = clamp((ev.clientX - rect.left - 10) / (rect.width - 20), 0, 1);
    state.t = f * state.scene.duration;
    rafDirty = true;
    const move = (e2) => {
      const f2 = clamp((e2.clientX - rect.left - 10) / (rect.width - 20), 0, 1);
      state.t = f2 * state.scene.duration;
      rafDirty = true;
    };
    const up = () => { window.removeEventListener('pointermove', move); window.removeEventListener('pointerup', up); };
    window.addEventListener('pointermove', move);
    window.addEventListener('pointerup', up);
  });
  document.querySelectorAll('.tab').forEach((tab) => {
    tab.onclick = () => {
      document.querySelectorAll('.tab').forEach((x) => x.classList.toggle('active', x === tab));
      document.querySelectorAll('.tab-body').forEach((b) => b.classList.add('hidden'));
      $('#tab-' + tab.dataset.tab).classList.remove('hidden');
    };
  });
  window.addEventListener('keydown', (ev) => {
    if (ev.target && /INPUT|TEXTAREA|SELECT/.test(ev.target.tagName)) return;
    if (ev.code === 'Space') { ev.preventDefault(); setPlaying(!state.playing); }
    if (ev.code === 'ArrowRight') { state.t = Math.min(state.scene?.duration ?? 0, state.t + 1 / 30); rafDirty = true; }
    if (ev.code === 'ArrowLeft') { state.t = Math.max(0, state.t - 1 / 30); rafDirty = true; }
    if (ev.code === 'Home') { state.t = 0; rafDirty = true; }
  });
  window.addEventListener('resize', () => { resize(); rafDirty = true; });
  // debug/testing hooks
  window.__motionEditor = {
    state,
    getScene: () => state.scene,
    getReport: () => state.report,
    getSolvedReport: () => state.solvedReport,
    getAuthoredReport: () => state.authoredReport,
    getSolution: () => state.solution,
    setTime: (t) => { state.t = t; rafDirty = true; },
    play: () => setPlaying(true),
    pause: () => setPlaying(false),
    setMode,
    reSolve,
    loadScene,
    screenshot: () => exportPng(el.canvas),
    sampleConstraintAt: (id, t) => {
      const c = state.constraints.find((x) => x.id === id);
      return c ? evalConstraint(state.scene, c, t) : null;
    },
    worldPoseAt: (id, t) => worldPose(state.scene, id, t),
    runAcceptance: (strategy) => { const a = runAcceptance(strategy); renderAcceptance(); return a; },
    getAcceptance: () => state.acceptance,
  };
}

async function reSolve() {
  el.solvePill.textContent = 'solving…';
  el.solvePill.className = 'pill ghost warn';
  await new Promise((r) => setTimeout(r, 20));
  state.solvedDoc = null;
  await compileAll(true);
  syncSceneJson();
}

function setMode(mode) {
  if (!state.scenes || !state.scenes[mode]) return;
  state.mode = mode;
  state.scene = state.scenes[mode].scene;
  state.report = state.scenes[mode].report;
  state.constraints = state.scenes[mode].defs;
  el.modeAuthored.classList.toggle('active', mode === 'authored');
  el.modeSolved.classList.toggle('active', mode === 'solved');
  state.t = Math.min(state.t, state.scene.duration);
  updateAll();
  rafDirty = true;
}

function setPlaying(p) {
  if (!state.scene) return;
  if (p && state.t >= state.scene.duration) state.t = 0;
  state.playing = p;
  state.lastRaf = performance.now();
  el.play.textContent = p ? 'Pause' : 'Play';
}

function syncSceneJson() {
  const doc = state.mode === 'solved' ? state.solvedDoc : state.authoredDoc;
  el.sceneJson.value = JSON.stringify(state.authoredDoc, null, 2);
}

// ---------------------------------------------------------------------------

function upsertKey(objDoc, key, t, value) {
  if (!Array.isArray(objDoc[key])) {
    if (objDoc[key] === undefined) objDoc[key] = [{ t: 0, v: value }];
    else objDoc[key] = [{ t: 0, v: Number(objDoc[key]) || 0 }];
  }
  const arr = objDoc[key];
  arr.sort((a, b) => a.t - b.t);
  // find nearest key within a small time tolerance
  let nearest = -1, best = Infinity;
  for (let i = 0; i < arr.length; i++) {
    const d = Math.abs(arr[i].t - t);
    if (d < best) { best = d; nearest = i; }
  }
  if (nearest >= 0 && best < 1e-6) arr[nearest].v = value;
  else arr.push({ t: round(t, 3), v: value });
  arr.sort((a, b) => a.t - b.t);
}

function channelValAt(ch, t) {
  return ch.valueAt(t);
}

function fmtSlack(s) {
  if (!Number.isFinite(s)) return '—';
  return (s >= 0 ? '+' : '') + s.toFixed(1) + 'px';
}
function fmtT(t) { return t == null ? '—' : Number(t).toFixed(2) + 's'; }
function clamp(v, a, b) { return v < a ? a : v > b ? b : v; }
function round(v, n) { const f = 10 ** n; return Math.round(v * f) / f; }
function escapeHtml(s) { return String(s).replace(/[&<>"']/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;' }[c])); }
function escapeAttr(s) { return escapeHtml(s).replace(/"/g, '&quot;'); }

boot();
