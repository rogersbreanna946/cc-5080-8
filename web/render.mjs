// Canvas renderer for the editor and static exports. Pure drawing: it reads
// poses from the compiled scene, never computes its own motion.
//
// Visual contract:
//   - the object's oriented rectangle (its true occupancy) is the filled shape
//   - the screen-axis-aligned bounding box is drawn separately as a dashed
//     outline, so rotated geometry is never confused with its AABB
//   - the authored target path (centreline) is a thin dotted line
//   - layout anchor handles are small squares at each object's attachment pt
//   - saturated red outlines mark conflicts at the current time

import { worldPose, worldPoly, textMetricsAt, textContentAt, anchorPointInRect, intrinsicSize } from '../src/scene.mjs';
import { textLineLayout } from '../src/text.mjs';

export function makeRenderer(canvas, timeline) {
  const ctx = canvas.getContext('2d');
  const tctx = timeline.getContext('2d');
  let hover = null;

  function fitCanvas(viewW, viewH) {
    const dpr = Math.min(2, window.devicePixelRatio || 1);
    canvas.width = Math.round(viewW * dpr);
    canvas.height = Math.round(viewH * dpr);
    canvas.style.width = viewW + 'px';
    canvas.style.height = viewH + 'px';
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  }

  function viewTransform(frameW, frameH, viewW, viewH, pad = 28) {
    const s = Math.min((viewW - pad * 2) / frameW, (viewH - pad * 2) / frameH);
    return {
      scale: s,
      ox: viewW / 2,
      oy: viewH / 2,
      toScreen: (x, y) => [viewW / 2 + x * s, viewH / 2 + y * s],
      toWorld: (sx, sy) => [(sx - viewW / 2) / s, (sy - viewH / 2) / s],
    };
  }

  function roundRect(p) {
    const [x0, y0] = p[0], [x1, y1] = p[1], [x2, y2] = p[2], [x3, y3] = p[3];
    this.moveTo((x0 + x3) / 2, (y0 + y3) / 2);
    this.lineTo((x0 + x1) / 2, (y0 + y1) / 2);
    this.lineTo((x1 + x2) / 2, (y1 + y2) / 2);
    this.lineTo((x2 + x3) / 2, (y2 + y3) / 2);
    this.closePath();
  }

  function drawScene(opts) {
    const { scene, t, viewW, viewH, sel, showAabb = true, showPaths = true, showAnchors = true, report, authored, mode } = opts;
    const f = scene.frame.valueAt(t);
    const vt = viewTransform(f.w, f.h, viewW, viewH);

    ctx.clearRect(0, 0, viewW, viewH);
    // backdrop
    ctx.save();
    const [fx0, fy0] = vt.toScreen(-f.w / 2, -f.h / 2);
    const [fx1, fy1] = vt.toScreen(f.w / 2, f.h / 2);
    ctx.fillStyle = '#12161c';
    ctx.fillRect(fx0, fy0, fx1 - fx0, fy1 - fy0);
    ctx.strokeStyle = mode === 'authored' ? '#3a475a' : '#2f6b3d';
    ctx.lineWidth = 1.5;
    ctx.strokeRect(fx0, fy0, fx1 - fx0, fy1 - fy0);
    // frame crop marks at thirds
    ctx.strokeStyle = 'rgba(255,255,255,0.045)';
    ctx.lineWidth = 1;
    for (let i = 1; i < 3; i++) {
      const x = fx0 + ((fx1 - fx0) * i) / 3;
      const y = fy0 + ((fy1 - fy0) * i) / 3;
      ctx.beginPath(); ctx.moveTo(x, fy0); ctx.lineTo(x, fy1); ctx.stroke();
      ctx.beginPath(); ctx.moveTo(fx0, y); ctx.lineTo(fx1, y); ctx.stroke();
    }
    ctx.restore();

    ctx.save();
    ctx.translate(vt.ox, vt.oy);
    ctx.scale(vt.scale, vt.scale);

    // authored target paths (thin dotted), drawn under objects
    if (showPaths) drawPaths(scene, t, mode);

    // objects
    for (const obj of scene.objects) {
      drawObject(ctx, scene, obj, t, { sel: sel === obj.id, hover: hover === obj.id, showAabb });
    }

    // anchor handles
    if (showAnchors) {
      for (const obj of scene.objects) drawAnchor(ctx, scene, obj, t, sel === obj.id);
    }

    // conflict overlays at the playhead
    if (report) drawConflicts(ctx, scene, report, t);

    ctx.restore();

    // legend note for view transform
    return vt;
  }

  function drawPaths(scene, t, mode) {
    for (const obj of scene.objects) {
      // sample the authored centre path over the whole duration
      const N = 80;
      ctx.beginPath();
      for (let i = 0; i <= N; i++) {
        const tt = (scene.duration * i) / N;
        let p;
        try { p = worldPose(scene, obj.id, tt); } catch { continue; }
        if (i === 0) ctx.moveTo(p.x, p.y); else ctx.lineTo(p.x, p.y);
      }
      ctx.setLineDash([2, 6]);
      ctx.lineWidth = 1.4;
      ctx.strokeStyle = obj.movable === false ? 'rgba(110,118,129,0.55)' : 'rgba(110,118,129,0.4)';
      ctx.stroke();
      ctx.setLineDash([]);
    }
  }

  function drawObject(ctx, scene, obj, t, o) {
    const pose = worldPose(scene, obj.id, t);
    const style = obj.style || {};
    const fill = style.fill || (obj.type === 'text' ? 'rgba(255,255,255,0.92)' : '#4a7fb5');
    const radius = Math.min(style.radius || 0, Math.min(pose.w, pose.h) / 3);
    const poly = worldPoly(scene, obj.id, t);

    ctx.save();
    // build the oriented rect path
    ctx.beginPath();
    if (radius > 0) {
      // rounded corners in local space
      const hw = pose.w / 2, hh = pose.h / 2;
      const local = roundedCorners(hw, hh, radius);
      const c = Math.cos(pose.rot), s = Math.sin(pose.rot);
      const pts = local.map(([x, y]) => {
        const sx = x * pose.sx, sy = y * pose.sy;
        return [pose.x + sx * c - sy * s, pose.y + sx * s + sy * c];
      });
      ctx.moveTo(pts[0][0], pts[0][1]);
      for (let i = 1; i < pts.length; i++) ctx.lineTo(pts[i][0], pts[i][1]);
      ctx.closePath();
    } else {
      polyLine(ctx, poly);
    }
    const grad = ctx.createLinearGradient(pose.x - pose.w / 4, pose.y - pose.h / 4, pose.x + pose.w / 4, pose.y + pose.h / 4);
    grad.addColorStop(0, shade(fill, 1.12));
    grad.addColorStop(1, shade(fill, 0.82));
    ctx.fillStyle = grad;
    ctx.fill();
    ctx.lineWidth = o.sel ? 2.5 : 1.2;
    ctx.strokeStyle = o.sel ? '#9cc4ff' : 'rgba(255,255,255,0.35)';
    ctx.stroke();

    // text glyphs, using measured layout
    if (obj.type === 'text') {
      const b = textMetricsAt(scene, obj, t);
      ctx.save();
      ctx.translate(pose.x, pose.y);
      ctx.rotate(pose.rot);
      ctx.scale(pose.sx, pose.sy);
      ctx.font = `${obj.font.weight} ${obj.font.size}px "${obj.font.family}"`;
      ctx.textAlign = obj.textAlign === 'left' ? 'left' : obj.textAlign === 'right' ? 'right' : 'center';
      ctx.fillStyle = style.ink || '#111';
      ctx.textBaseline = 'alphabetic';
      const step = (b.m.ascent + b.m.descent) * obj.font.lineHeight;
      let yy = -b.m.height / 2 + b.m.ascent;
      for (const line of b.m.lines) {
        ctx.fillText(line, 0, yy);
        yy += step;
      }
      ctx.restore();
    }
    ctx.restore();

    // screen AABB in a clearly different style
    if (o.showAabb && (Math.abs(pose.rot) > 1e-4)) {
      const bb = aabbOfPoly(poly);
      ctx.save();
      ctx.setLineDash([4, 4]);
      ctx.lineWidth = 1 / Math.max(1, 1);
      ctx.strokeStyle = 'rgba(210,153,34,0.85)';
      ctx.strokeRect(bb.x0, bb.y0, bb.x1 - bb.x0, bb.y1 - bb.y0);
      ctx.restore();
    }
  }

  function drawAnchor(ctx, scene, obj, t, selected) {
    const pose = worldPose(scene, obj.id, t);
    const [lx, ly] = anchorPointInRect(obj.anchor.pt, pose.w / 2, pose.h / 2);
    const c = Math.cos(pose.rot), s = Math.sin(pose.rot);
    const ax = lx * pose.sx, ay = ly * pose.sy;
    const x = pose.x + ax * c - ay * s;
    const y = pose.y + ax * s + ay * c;
    const r = selected ? 5 : 3.6;
    ctx.save();
    // tie line from anchor to centre
    ctx.strokeStyle = 'rgba(247,120,186,0.6)';
    ctx.lineWidth = 1.2;
    ctx.setLineDash([3, 3]);
    ctx.beginPath(); ctx.moveTo(x, y); ctx.lineTo(pose.x, pose.y); ctx.stroke();
    ctx.setLineDash([]);
    // handle
    ctx.fillStyle = '#f778ba';
    ctx.strokeStyle = '#2a0f1f';
    ctx.lineWidth = 1.2;
    ctx.beginPath();
    ctx.rect(x - r, y - r, r * 2, r * 2);
    ctx.fill();
    ctx.stroke();
    // if attached to another object, draw the connection
    if (obj.anchor.to !== 'frame') {
      const ap = worldPose(scene, obj.anchor.to, t);
      ctx.strokeStyle = 'rgba(247,120,186,0.35)';
      ctx.beginPath(); ctx.moveTo(x, y); ctx.lineTo(ap.x, ap.y); ctx.stroke();
    }
    ctx.restore();
    return { x, y, obj: obj.id };
  }

  function drawConflicts(ctx, scene, report, t) {
    const rows = report.constraints || [];
    for (const r of rows) {
      if (r.status !== 'violated') continue;
      const c = report.constraintDefs?.find((x) => x.id === r.id);
      if (!c) continue;
      // highlight objects that are violating at t (only when witness is near)
      if (r.witness && Math.abs(r.witness.t - t) > 0.06) continue;
      const ids = [c.a, c.b, c.object, ...(c.objects || [])].filter((x) => x && x !== 'frame');
      for (const id of new Set(ids)) {
        const poly = worldPoly(scene, id, t);
        ctx.save();
        ctx.strokeStyle = 'rgba(248,81,73,0.95)';
        ctx.lineWidth = 3;
        ctx.setLineDash([6, 4]);
        polyLine(ctx, poly);
        ctx.stroke();
        ctx.restore();
      }
      if (r.witness && Math.abs(r.witness.t - t) <= 0.06) {
        const p = r.witness.info?.point;
        if (p) {
          ctx.save();
          ctx.fillStyle = '#f85149';
          ctx.beginPath();
          ctx.arc(p[0], p[1], 4, 0, Math.PI * 2);
          ctx.fill();
          ctx.restore();
        }
      }
    }
  }

  function drawTimeline(opts) {
    const { scene, t, report, hoverT } = opts;
    const W = timeline.clientWidth || 800;
    const H = 64;
    const dpr = Math.min(2, window.devicePixelRatio || 1);
    if (timeline.width !== Math.round(W * dpr)) { timeline.width = Math.round(W * dpr); timeline.height = Math.round(H * dpr); }
    tctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    tctx.clearRect(0, 0, W, H);
    const padL = 10, padR = 10, trackY = 18, trackH = 22;
    const xOf = (tt) => padL + ((W - padL - padR) * tt) / scene.duration;

    // background
    tctx.fillStyle = '#0f1216';
    tctx.fillRect(0, 0, W, H);

    // breakpoints
    tctx.strokeStyle = 'rgba(91,157,255,0.16)';
    tctx.lineWidth = 1;
    for (const bp of scene.breakpoints) {
      const x = xOf(bp);
      tctx.beginPath(); tctx.moveTo(x, 6); tctx.lineTo(x, H - 6); tctx.stroke();
    }

    // constraint status bands per constraint (one row each)
    const rows = report?.constraints || [];
    const rowH = Math.max(3, Math.min(8, (H - 28) / Math.max(1, rows.length)));
    rows.forEach((r, i) => {
      const y = trackY + i * rowH;
      for (const seg of r.band || []) {
        tctx.fillStyle = seg.status === 'violated' ? 'rgba(248,81,73,0.85)'
          : seg.status === 'unverified' ? 'rgba(210,153,34,0.7)'
          : 'rgba(63,185,80,0.55)';
        const x0 = xOf(seg.t0), x1 = xOf(seg.t1);
        tctx.fillRect(x0, y, Math.max(1, x1 - x0), Math.max(2, rowH - 1.5));
      }
    });

    // locks
    for (const l of (scene.doc.locks || [])) {
      const x0 = xOf(l.t0 ?? 0), x1 = xOf(l.t1 ?? scene.duration);
      tctx.fillStyle = 'rgba(247,120,186,0.10)';
      tctx.fillRect(x0, trackY - 4, x1 - x0, trackH + 8);
      tctx.strokeStyle = 'rgba(247,120,186,0.5)';
      tctx.setLineDash([3, 3]);
      tctx.strokeRect(x0, trackY - 4, x1 - x0, trackH + 8);
      tctx.setLineDash([]);
    }

    // playhead
    const px = xOf(t);
    tctx.strokeStyle = '#e6edf3';
    tctx.lineWidth = 1.5;
    tctx.beginPath(); tctx.moveTo(px, 4); tctx.lineTo(px, H - 4); tctx.stroke();
    tctx.fillStyle = '#e6edf3';
    tctx.beginPath(); tctx.moveTo(px - 5, 2); tctx.lineTo(px + 5, 2); tctx.lineTo(px, 9); tctx.closePath(); tctx.fill();

    // hover
    if (hoverT != null) {
      const hx = xOf(hoverT);
      tctx.strokeStyle = 'rgba(230,237,243,0.25)';
      tctx.beginPath(); tctx.moveTo(hx, 10); tctx.lineTo(hx, H - 4); tctx.stroke();
    }

    // time ticks
    tctx.fillStyle = '#8b98a9';
    tctx.font = '10px ui-monospace, monospace';
    const step = scene.duration > 20 ? 5 : scene.duration > 8 ? 2 : 1;
    for (let s = 0; s <= scene.duration + 1e-9; s += step) {
      const x = xOf(s);
      tctx.fillRect(x, H - 8, 1, 4);
      tctx.fillText(`${s}s`, x + 2, H - 0.5);
    }
  }

  return {
    fitCanvas,
    viewTransform,
    drawScene,
    drawTimeline,
    setHover(id) { hover = id; },
    getHover() { return hover; },
    // exposed for hit-testing from app.mjs
    viewTransformFor: viewTransform,
  };
}

function polyLine(ctx, poly) {
  ctx.beginPath();
  ctx.moveTo(poly[0][0], poly[0][1]);
  for (let i = 1; i < poly.length; i++) ctx.lineTo(poly[i][0], poly[i][1]);
  ctx.closePath();
}

function aabbOfPoly(poly) {
  let x0 = Infinity, y0 = Infinity, x1 = -Infinity, y1 = -Infinity;
  for (const [x, y] of poly) { x0 = Math.min(x0, x); x1 = Math.max(x1, x); y0 = Math.min(y0, y); y1 = Math.max(y1, y); }
  return { x0, y0, x1, y1 };
}

function roundedCorners(hw, hh, r) {
  const p = [];
  const corners = [[-hw + r, -hh + r, -hw, -hh, Math.PI], [hw - r, -hh + r, hw, -hh, 1.5 * Math.PI], [hw - r, hh - r, hw, hh, 0], [-hw + r, hh - r, -hw, hh, 0.5 * Math.PI]];
  // Build octagon-ish rounded rect path
  const k = r * 0.5523;
  const push = (x, y) => p.push([x, y]);
  // top edge
  push(-hw + r, -hh); push(hw - r, -hh);
  // top-right corner
  for (let i = 1; i <= 4; i++) {
    const a = -Math.PI / 2 + (i / 4) * (Math.PI / 2);
    push(hw - r + Math.cos(a) * r, -hh + r + Math.sin(a) * r);
  }
  push(hw, hh - r);
  for (let i = 1; i <= 4; i++) {
    const a = (i / 4) * (Math.PI / 2);
    push(hw - r + Math.cos(a) * r, hh - r + Math.sin(a) * r);
  }
  push(-hw + r, hh);
  for (let i = 1; i <= 4; i++) {
    const a = Math.PI / 2 + (i / 4) * (Math.PI / 2);
    push(-hw + r + Math.cos(a) * r, hh - r + Math.sin(a) * r);
  }
  push(-hw, -hh + r);
  for (let i = 1; i <= 4; i++) {
    const a = Math.PI + (i / 4) * (Math.PI / 2);
    push(-hw + r + Math.cos(a) * r, -hh + r + Math.sin(a) * r);
  }
  return p;
}

function shade(color, f) {
  if (!color || color[0] === 'r' || color[0] === '#') {
    const m = /^#([0-9a-f]{6})$/i.exec(color || '');
    if (m) {
      const n = parseInt(m[1], 16);
      const r = Math.min(255, Math.round(((n >> 16) & 255) * f));
      const g = Math.min(255, Math.round(((n >> 8) & 255) * f));
      const b = Math.min(255, Math.round((n & 255) * f));
      return `rgb(${r},${g},${b})`;
    }
  }
  return color;
}

// Export a static PNG of the current frame (used by tests and "export").
export function exportPng(canvas) {
  return canvas.toDataURL('image/png');
}
