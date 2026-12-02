// Controlled faults for the layout inspection tool. Kept separate from the CLI
// so tests can import the fault injector without running the command-line.
//
// Each fault returns a modified copy of the corrections map plus a note.

export function applyFault(corrections, spec) {
  const out = JSON.parse(JSON.stringify(corrections || {}));
  const parts = spec.split(':');
  const kind = parts[0];
  const id = parts[1];
  if (!id) throw new Error(`fault '${spec}' needs an object id`);
  if (kind === 'drop') {
    delete out[id];
    return { corrections: out, note: `dropped corrections for '${id}'` };
  }
  if (kind === 'scale') {
    const f = Number(parts[2] ?? 0);
    if (!Number.isFinite(f)) throw new Error(`fault '${spec}' needs a numeric factor`);
    const ch = out[id] || {};
    for (const k of Object.keys(ch)) ch[k] = ch[k].map((key) => ({ ...key, v: key.v * f }));
    out[id] = ch;
    return { corrections: out, note: `scaled corrections for '${id}' by ${f}` };
  }
  if (kind === 'nudge') {
    const d = parts[2] ?? '0,0';
    const [dx, dy] = d.split(',').map(Number);
    const ch = out[id] || {};
    const addTo = (key, amount) => {
      const arr = ch[key] || [];
      if (!arr.length) return [{ t: 0, v: amount }, { t: 1e9, v: amount }];
      return arr.map((k) => ({ ...k, v: k.v + amount }));
    };
    ch.dx = addTo('dx', dx || 0);
    if (dy) ch.dy = addTo('dy', dy);
    out[id] = ch;
    return { corrections: out, note: `nudged corrections for '${id}' by (${dx},${dy})` };
  }
  throw new Error(`unknown fault kind '${kind}' (use drop|scale|nudge)`);
}
