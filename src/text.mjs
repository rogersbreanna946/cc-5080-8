// Real text measurement. The same interface is used by the Node CLI/tests
// (opentype.js on the bundled DejaVu files) and by the browser UI (Canvas
// measureText on the @font-face'd same files). Text occupancy therefore comes
// from glyph advances, never from character-count heuristics.
//
// A measurer exposes measure(text, font) -> { width, height, ascent, descent,
// lines } in CSS pixels for the requested font size, before object padding.

const FONT_FILES = {
  'DejaVu Sans': { normal: 'DejaVuSans.ttf', bold: 'DejaVuSans-Bold.ttf' },
  'DejaVu Sans Mono': { normal: 'DejaVuSansMono.ttf', bold: 'DejaVuSansMono.ttf' },
};

function normFont(font = {}) {
  return {
    family: font.family || 'DejaVu Sans',
    weight: Number(font.weight ?? 400),
    style: font.style || 'normal',
    size: Number(font.size ?? 32),
    lineHeight: Number(font.lineHeight ?? 1.16),
  };
}

// Small LRU-ish cache keyed by the exact rendered string and font.
export function makeCache(limit = 4096) {
  const map = new Map();
  return {
    get(key, build) {
      if (map.has(key)) return map.get(key);
      const v = build();
      if (map.size >= limit) map.delete(map.keys().next().value);
      map.set(key, v);
      return v;
    },
  };
}

function layoutLines(lines, advanceOfLine, ascent, descent, lineHeight) {
  let width = 0;
  for (const line of lines) width = Math.max(width, advanceOfLine(line));
  const lineH = (ascent + descent) * lineHeight;
  return {
    width,
    height: Math.max(lineH, (ascent + descent) + (lines.length - 1) * lineH),
    ascent,
    descent,
    lines,
  };
}

// --- Browser ---------------------------------------------------------------

export function createBrowserMeasurer(doc = globalThis.document) {
  const canvas = doc.createElement('canvas');
  const ctx = canvas.getContext('2d');
  const cache = makeCache();
  return {
    kind: 'browser',
    measure(text, fontSpec) {
      const font = normFont(fontSpec);
      const key = `${font.weight}|${font.style}|${font.size}|${font.family}|${text}`;
      return cache.get(key, () => {
        ctx.font = `${font.style} ${font.weight} ${font.size}px "${font.family}"`;
        const str = String(text ?? '');
        const lines = str.split('\n');
        const m0 = ctx.measureText(lines[0] || ' ');
        const ascent = m0.fontBoundingBoxAscent ?? font.size * 0.8;
        const descent = m0.fontBoundingBoxDescent ?? font.size * 0.2;
        return layoutLines(lines, (line) => ctx.measureText(line || ' ').width, ascent, descent, font.lineHeight);
      });
    },
    async ready(fonts) {
      if (!doc.fonts) return;
      const wanted = new Set();
      for (const f of fonts) {
        const n = normFont(f);
        wanted.add(`${n.style} ${n.weight} ${n.size}px "${n.family}"`);
      }
      await Promise.all([...wanted].map((s) => doc.fonts.load(s).catch(() => null)));
      await doc.fonts.ready;
    },
  };
}

// --- Node ------------------------------------------------------------------

export async function createNodeMeasurer(fontDir = new URL('../assets/fonts/', import.meta.url)) {
  const { default: opentype } = await import('opentype.js');
  const { fileURLToPath } = await import('node:url');
  const path = await import('node:path');
  const dir = fileURLToPath(fontDir);
  const { readFileSync } = await import('node:fs');
  const fonts = new Map();
  const load = (family, weight) => {
    const spec = FONT_FILES[family] || FONT_FILES['DejaVu Sans'];
    const file = weight >= 600 ? spec.bold : spec.normal;
    const key = `${family}|${weight >= 600 ? 'bold' : 'normal'}`;
    if (!fonts.has(key)) {
      const buf = readFileSync(path.join(dir, file));
      const ab = buf.buffer.slice(buf.byteOffset, buf.byteOffset + buf.byteLength);
      const f = opentype.parse(ab);
      // opentype.js 2.0 cannot parse DejaVu's GSUB lookup 6/format 2; glyph
      // substitution is irrelevant for advance width, cmap + hmtx suffice.
      f.stringToGlyphs = function (s) { return [...s].map((ch) => this.charToGlyph(ch)); };
      fonts.set(key, f);
    }
    return fonts.get(key);
  };
  const cache = makeCache();
  return {
    kind: 'node',
    family: 'DejaVu Sans',
    measure(text, fontSpec) {
      const font = normFont(fontSpec);
      const f = load(font.family, font.weight);
      const key = `${font.family}|${font.weight}|${font.size}|${text}`;
      return cache.get(key, () => {
        const str = String(text ?? '');
        const lines = str.split('\n');
        const scale = font.size / f.unitsPerEm;
        const ascent = f.ascender * scale;
        const descent = -f.descender * scale;
        return layoutLines(
          lines,
          (line) => f.getAdvanceWidth(line || ' ', font.size, { kerning: false }),
          ascent,
          descent,
          font.lineHeight,
        );
      });
    },
    async ready() {},
  };
}

// Vertical geometry for drawing a measured line block centred on the object
// origin: line i is drawn at y = firstBaseline + i * lineStep.
export function textLineLayout(metrics, font) {
  const f = normFont(font);
  const lineStep = (metrics.ascent + metrics.descent) * f.lineHeight;
  const blockH = metrics.height;
  const top = -blockH / 2;
  return { lineStep, blockH, top, firstBaseline: top + metrics.ascent };
}
