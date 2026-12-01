// Browser UI tests. Run with `npm run test:ui`.
//
// Requires a headless Chromium. In a no-root container, run
//   bash tools/setup_browser.sh
// once, which downloads Chromium and extracts its shared libraries into .local/.
// This test launches the editor against the real static server and drives it
// the way a person would: load, inspect the results panel, drag a layout anchor,
// play, and read the conflict evidence.
import test from 'node:test';
import assert from 'node:assert/strict';
import { spawn } from 'node:child_process';
import { existsSync } from 'node:fs';
import { setTimeout as sleep } from 'node:timers/promises';

import { fileURLToPath } from 'node:url';
const LOCAL = fileURLToPath(new URL('../.local/', import.meta.url));
const EXE = fileURLToPath(new URL('../.local/chromium/chrome-headless-shell', import.meta.url));
const SYS = fileURLToPath(new URL('../.local/sysroot/', import.meta.url));
const LD = `${SYS}lib/aarch64-linux-gnu:${SYS}usr/lib/aarch64-linux-gnu:${SYS}usr/lib`;
const PORT = 5199;
const BASE = `http://127.0.0.1:${PORT}`;

let server, browser, page, pw;

test.before(async () => {
  if (!existsSync(EXE)) {
    throw new Error(`headless Chromium missing; run \`bash tools/setup_browser.sh\` first (looked for ${EXE})`);
  }
  pw = await import('playwright');
  server = spawn(process.execPath, [new URL('../server.mjs', import.meta.url).pathname], {
    env: { ...process.env, PORT: String(PORT), HOST: '127.0.0.1' },
    stdio: 'ignore',
  });
  await waitForServer();
  browser = await pw.chromium.launch({ executablePath: EXE, args: ['--no-sandbox'], env: { ...process.env, LD_LIBRARY_PATH: LD } });
  page = await browser.newPage({ viewport: { width: 1440, height: 900 } });
  await page.goto(BASE, { waitUntil: 'networkidle' });
  await page.waitForFunction(() => window.__motionEditor && window.__motionEditor.getScene());
});

test.after(async () => {
  if (browser) await browser.close();
  if (server) server.kill('SIGTERM');
});

test('editor boots, loads a scene, and renders the oriented geometry', async () => {
  const status = await page.textContent('#status-pill');
  assert.match(status, /satisfied|violated|unverified/, `status pill shows a verdict: "${status}"`);

  const scene = await page.evaluate(() => {
    const s = window.__motionEditor.getScene();
    return { n: s.objects.length, duration: s.duration, bps: s.breakpoints.length };
  });
  assert.ok(scene.n >= 4, 'crossing scene has four objects');
  assert.ok(scene.bps > 5, 'the scene carries many breakpoints');

  // The canvas must actually have drawn something (non-blank).
  const nonBlank = await page.evaluate(() => {
    const c = document.querySelector('#canvas');
    const ctx = c.getContext('2d');
    const d = ctx.getImageData(0, 0, c.width, c.height).data;
    let lit = 0;
    for (let i = 0; i < d.length; i += 4) if (d[i] > 20 || d[i + 1] > 20 || d[i + 2] > 20) lit++;
    return lit;
  });
  assert.ok(nonBlank > 1000, `canvas has rendered content (${nonBlank} lit pixels)`);
});

test('results panel presents the motion composition and constraint conflicts', async () => {
  // Solved mode is the default; the results tab must list constraints and a
  // conflicts section (clean card when nothing is violated).
  const conflictsText = await page.textContent('#conflicts');
  assert.ok(conflictsText.length > 0, 'conflicts section is populated');
  const live = await page.$$eval('#live-constraints .live-row', (rows) => rows.map((r) => r.textContent));
  assert.ok(live.length >= 3, 'live constraint rows at the playhead');

  const coverage = await page.textContent('#coverage-limits');
  assert.match(coverage, /Uncertified intervals|Samples alone are not a proof/i,
    'coverage limits are explained in the results area');
});

test('dragging a layout anchor moves the object and recompiles the kernel', async () => {
  await page.evaluate(() => window.__motionEditor.setTime(1.5));
  await sleep(120);

  const before = await page.evaluate(() => {
    const s = window.__motionEditor.getScene();
    const p = window.__motionEditor.worldPoseAt('orb', 1.5);
    return { x: p.x, y: p.y };
  });

  // Find the orb's anchor handle in screen space and drag it upward.
  const handle = await page.evaluate(() => {
    const s = window.__motionEditor.getScene();
    const obj = s.objects.find((o) => o.id === 'orb');
    const p = window.__motionEditor.worldPoseAt('orb', 1.5);
    // anchor pt is centre for the orb; canvas maps world->view.
    const c = document.querySelector('#canvas');
    const rect = c.getBoundingClientRect();
    // reproduce viewTransform: world centre at (viewW/2, viewH/2), scaled.
    const viewW = c.clientWidth, viewH = c.clientHeight;
    const f = s.frame.valueAt(1.5);
    const scale = Math.min((viewW - 56) / f.w, (viewH - 56) / f.h);
    const sx = viewW / 2 + p.x * scale;
    const sy = viewH / 2 + p.y * scale;
    return { sx: rect.left + sx, sy: rect.top + sy };
  });

  await page.mouse.move(handle.sx, handle.sy);
  await page.mouse.down();
  await page.mouse.move(handle.sx, handle.sy - 60, { steps: 8 });
  await page.mouse.up();
  await sleep(400);

  const after = await page.evaluate(() => {
    const s = window.__motionEditor.getScene();
    const p = window.__motionEditor.worldPoseAt('orb', 1.5);
    return { x: p.x, y: p.y, doc: s.doc };
  });
  assert.ok(Math.abs(after.y - before.y) > 5, `drag changed the orb y (${before.y.toFixed(1)} -> ${after.y.toFixed(1)})`);
  // The drag edits the authored document, so the scene JSON reflects a new key.
  const ykeys = after.doc.objects.find((o) => o.id === 'orb').y;
  assert.ok(Array.isArray(ykeys) && ykeys.length >= 2, 'drag inserted a key into the authored trajectory');
});

test('playback advances the playhead and the constraints stay evaluated', async () => {
  await page.evaluate(() => window.__motionEditor.setTime(0));
  await page.click('#btn-play');
  await sleep(500);
  const t = await page.evaluate(() => window.__motionEditor.state.t);
  assert.ok(t > 0.1, `playing advanced time (t=${t.toFixed(2)})`);
  await page.click('#btn-play'); // pause
  const slack = await page.evaluate(() => {
    const s = window.__motionEditor.getScene();
    return window.__motionEditor.sampleConstraintAt('separation:orb|jade', 2.2);
  });
  assert.ok(slack && typeof slack.slack === 'number', 'constraint sampling works during/after playback');
});

test('switching to the authored mode shows the original violation', async () => {
  await page.click('#btn-mode-authored');
  await sleep(200);
  const authored = await page.textContent('#status-pill');
  assert.match(authored, /authored/);
  // The crossing was violated as authored; the results panel must say so.
  const conflicts = await page.textContent('#conflicts');
  assert.match(conflicts, /violated|overlap|cross/i, 'authored mode surfaces the collision as a conflict');
});

test('the irreconcilable scene reports conflict evidence and never claims success', async () => {
  await page.evaluate(() => window.__motionEditor.loadScene('/scenes/tension.json'));
  await page.waitForFunction(() => {
    const s = window.__motionEditor.getScene();
    return s && s.doc.name && s.doc.name.includes('Irreconcilable');
  });
  await sleep(200);

  const status = await page.textContent('#status-pill');
  assert.match(status, /violated/, `tension scene reports violated, not satisfied (status "${status}")`);

  const conflicts = await page.textContent('#conflicts');
  assert.match(conflicts, /overlap|clear|residual|must/i, 'conflict evidence is shown');

  const log = await page.textContent('#solver-log');
  assert.ok(log.length > 0, 'solver decision/evidence panel is populated');

  // The solved report must not claim success.
  const solved = await page.evaluate(() => window.__motionEditor.getSolvedReport().status);
  assert.notEqual(solved, 'satisfied', 'solver failure is not reported as satisfaction');
});

// ---------------------------------------------------------------------------

async function waitForServer() {
  for (let i = 0; i < 60; i++) {
    try {
      const res = await fetch(BASE + '/');
      if (res.ok) return;
    } catch {}
    await sleep(100);
  }
  throw new Error('static server did not start');
}
