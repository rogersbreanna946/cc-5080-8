# Constraint Motion — layout-constrained motion engine + editor

A motion-design kernel and an interactive editor where vector objects and text
blocks obey **anchoring, frame boundaries, relative ordering, and declared
non-overlap for the entire duration of the animation** — not just at the
keyframes. When two components' authored trajectories would cross, the solver
either **changes the path** (a local detour) or **locally retimes** the motion,
keeping the locked endpoints and the declared minimum spacing. It stays as close
as it can to the trajectories you authored.

Nothing here nudges shapes frame-by-frame. Corrections are smooth *channels*
composed on top of the authored keyframes, so the result is a genuine, editable
animation and the solved document round-trips back into the editor.

## Run the editor

```bash
npm install
npm start            # serves the editor at http://127.0.0.1:5173/
```

Open **http://127.0.0.1:5173/** in a browser.

The editor loads straight from ES modules — no build step. The same `src/`
modules power the editor, the CLI, and the tests.

## Run the headless solver

```bash
node cli/solve.mjs scenes/crossing.json
```

It prints the authored verdict, a **naive fixed-fps scan** (to show what a
sample grid misses), the solver's decisions, the solved verdict, and then an
**independent dense probe (600 Hz)** of the recompiled solved document. Exits
non-zero if the solved document is not certified. Flags: `--out <file>`,
`--json`, `--fps <n>`, `--verify-only`.

## Tests

```bash
npm test             # kernel tests (node tests/core.test.mjs)
npm run test:ui      # browser UI tests (Playwright + headless Chromium)
```

The UI tests need a browser. In a container without root, first run the one-time
setup that downloads headless Chromium and extracts its shared libraries into
`.local/`:

```bash
bash tools/setup_browser.sh
npm run test:ui
```

## What the editor shows

- **Stage** — the true oriented rectangle of each object is the filled shape; a
  rotated object's **screen-axis-aligned bounding box** is drawn separately as an
  dashed amber outline, so oriented geometry is never confused with its AABB.
  Dotted grey lines are the authored target paths; pink squares are draggable
  layout anchors; saturated red marks mark conflicts at the playhead.
- **Timeline** — one status band per constraint across the whole duration
  (green certified / amber unverified / red violated), lock windows, and the
  playhead.
- **Result tab** — the verdict, per-constraint slack at the playhead, the motion
  composition, the **constraint conflicts** with witnesses, the solver's
  decisions, and the **verification coverage limits**.
- Drag a layout anchor or an object body and the kernel recompiles and re-solves
  immediately; a pinned badge rides its host because its anchor is re-derived.

## Bundled scenes

| scene | demonstrates |
| --- | --- |
| `scenes/crossing.json` | opposing shapes that would overlap, a **length-changing text label** whose measured box participates in occupancy, a badge pinned to a moving orb, and a **dynamic canvas** whose dimensions change over time. Solvable. |
| `scenes/badge.json` | an anchored badge and a growing title riding a card that must dodge a fixed pillar; the badge keeps riding the card edge. Solvable. |
| `scenes/frame.json` | a canvas whose aspect ratio changes; a panel is pushed inside the frame and a block sweeps past it. Solvable. |
| `scenes/tension.json` | **deliberately unsatisfiable**: a fixed object must stay 40px clear of a host it is simultaneously pinned to. The solver fails and reports conflict evidence — it is never shown as "satisfied". |

## How constraints act on the motion interval

Interpolation only *connects* two static layouts; that is not enough. The kernel
samples each constraint on **every breakpoint interval** and then bounds how far
the signed slack can change across that interval using per-channel derivative
bounds (translation speed + rotation radius·angular rate + size rate + frame
resize rate + time-warp shift). An interval is marked **satisfied** only when

```
sampled_slack − (Lipschitz bound) · half_interval  ≥  0
```

If that cannot be proven, the interval is subdivided; if it still cannot be
proven (a genuinely tight or narrow window), it is reported **unverified** —
never satisfied. A fixed-fps scan is not a proof: the tests include a ~4 ms
crossing that a 30 fps grid steps right over while interval verification catches
it. Those narrow windows are subdivided much more finely before the result is
accepted.

## Conflict evidence

When requirements cannot all hold, the report and the editor show the **witness**
(the time, the offending pair/object, the signed clearance or distance) and the
**residual** (how many pixels short of the requirement the motion is). The
solver's decision log explains why no path change or retime could help — for
example, the only movable side is declared `movable: false` and pinned by its
anchor, so the two requirements are mutually exclusive. A failed solve is never
described as full-interval satisfaction.

## Text metrics and AABB vs OBB

Text blocks are sized from **real glyph metrics** (`measureText` in the browser,
`opentype.js` in Node), so a label that grows during the animation occupies its
actual rendered box. Separation is evaluated with the **separating-axis theorem**
on the oriented rectangles; `metric: "aabb"` is available where an axis-aligned
test is what you want, and the renderer draws both so the difference is explicit.

## Repository map

```
src/geometry.mjs   oriented polygons, SAT, AABB helpers
src/motion.mjs     PCHIP channels, frames, warp composition
src/text.mjs       browser + Node glyph measurers
src/scene.mjs      compile a document into a scene; anchor composition; corrections import
src/verify.mjs     interval-certified verification, naive scan, locks
src/solver.mjs     detour / retime candidates, scoring, serialization
cli/solve.mjs      headless solver CLI
web/               editor (index.html, app.mjs, render.mjs, styles.css)
server.mjs         zero-dependency static server
scenes/            bundled demo documents
tests/             kernel + browser UI tests
tools/             headless-browser setup (no root required)
```

The solved document is the authored document plus a `corrections` map (smooth
`dx/dy/dsx/dsy/drot/warpOffset` channels). Recompiling it reproduces the solved
motion, and switching back to *Authored* in the editor shows the untouched
original.
