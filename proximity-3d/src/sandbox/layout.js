// layout.js - the sandbox scene layout: prop positions / headings, model variants and (optional)
// the sandbox settings, as a schema-versioned layout.json. Export (download), import (file
// input), localStorage, and the server copy (GET / POST /api/layout, tools/server.py).
//
// validateLayout() follows the same rules as tools/server.py validate_layout(), and
// validateSettings() mirrors validate_settings() (keys, types, enums, ranges; tools/test_sandbox.mjs
// checks the tables against `python tools/server.py --sp-vectors`). The server re-validates.
// Pure functions first (node-testable); the browser helpers touch DOM / storage only when called.
//
// layout.json (schema 2):
//   { "schema": 2, "kind": "px3d-layout", "saved": "2026-12-16T10:00:00Z", "scenario": "crossing",
//     "props": [ { "id": "pickup-0", "kind": "pickup", "x": 31.5, "y": 15, "heading": 1.69,
//                  "scenario": "crossing" },          // scene the prop was moved in (ids repeat
//                                                      // per scene; no scenario = every scene)
//                { "id": "tree-41", "kind": "tree", "x": 12, "y": 66, "heading": 0.4, "scenario": "crossing" },
//                { "id": "anchor-A1", "kind": "anchor", "x": 26, "y": 8, "heading": 0,
//                  "scenario": "three_tractors_map_anchored" } ],
//     "variants": { "tractor": "auto" | "green" | "orange", "worker": "auto" | "worker_a" | "worker_b" },
//     "sandbox": { ...settings for POST /api/run... }, "note": "..." }
// Trees: "tree-<k>" = env.treeList[k] (seeded, the same in every scene). Anchor poles:
// "anchor-<id>" = the export's anchor id; a Run of the map scenario sends them as `anchors`.
// Schema 1 files are migrated on load (migrateLayout): a prop without a scenario gets the file's
// `scenario`, and 'tree' / 'anchor' entries are dropped (v1 could not move those).

export const LAYOUT_SCHEMA = 2;
export const LAYOUT_KIND = 'px3d-layout';
export const STORAGE_KEY = 'px3d.sandbox.layout.v1';
export const PROP_KINDS = ['pickup', 'water_tank', 'straw', 'drums', 'shed', 'anchor', 'tree'];
export const VARIANT_VALUES = { tractor: ['auto', 'green', 'orange'], worker: ['auto', 'worker_a', 'worker_b'] };
export const BOUNDS = [-50, -50, 150, 110];
const TOP_KEYS = ['schema', 'kind', 'saved', 'scenario', 'props', 'variants', 'sandbox', 'note'];
const PROP_KEYS = ['id', 'kind', 'x', 'y', 'heading', 'scenario'];
const ID_RE = /^[A-Za-z0-9_.:#-]{1,48}$/;
const KIND_ID_RE = { tree: /^tree-\d{1,4}$/, anchor: /^anchor-[A-Za-z0-9_.:-]{1,24}$/ };
const MAX_PROPS = 200;
const MAX_BYTES = 64 * 1024;

/** schema 1 -> 2 (same rules as tools/server.py migrate_layout); other objects unchanged */
export function migrateLayout(o) {
  if (!o || typeof o !== 'object' || Array.isArray(o) || o.schema !== 1) return o;
  const out = { ...o, schema: 2 };
  if (Array.isArray(o.props)) {
    out.props = o.props
      .filter((p) => !(p && typeof p === 'object' && (p.kind === 'tree' || p.kind === 'anchor')))
      .map((p) => (p && typeof p === 'object' && (p.scenario === undefined || p.scenario === null) && typeof o.scenario === 'string' ? { ...p, scenario: o.scenario } : p));
  }
  return out;
}

export function emptyLayout() {
  return { schema: LAYOUT_SCHEMA, kind: LAYOUT_KIND, props: [], variants: { tractor: 'auto', worker: 'auto' } };
}

const isNum = (v) => typeof v === 'number' && Number.isFinite(v);

/**
 * Validate a parsed layout object. Returns {ok, errors: [string], value} where value is a clean
 * copy (unknown keys rejected, defaults filled) when ok.
 */
export function validateLayout(o, { bounds = BOUNDS } = {}) {
  const errors = [];
  if (!o || typeof o !== 'object' || Array.isArray(o)) return { ok: false, errors: ['layout: expected an object'], value: null };
  o = migrateLayout(o);
  for (const k of Object.keys(o)) if (!TOP_KEYS.includes(k)) errors.push(`layout: unknown field ${k}`);
  if (o.schema !== LAYOUT_SCHEMA) errors.push(`layout.schema: expected ${LAYOUT_SCHEMA} (or 1, migrated)`);
  if (o.kind !== LAYOUT_KIND) errors.push(`layout.kind: expected '${LAYOUT_KIND}'`);
  const props = o.props === undefined ? [] : o.props;
  const out = { schema: LAYOUT_SCHEMA, kind: LAYOUT_KIND, props: [], variants: { tractor: 'auto', worker: 'auto' } };
  if (!Array.isArray(props) || props.length > MAX_PROPS) errors.push(`layout.props: expected a list of at most ${MAX_PROPS} props`);
  else {
    const seen = new Set();
    props.forEach((p, i) => {
      const at = `layout.props[${i}]`;
      if (!p || typeof p !== 'object' || Array.isArray(p)) { errors.push(`${at}: expected an object`); return; }
      for (const k of Object.keys(p)) if (!PROP_KEYS.includes(k)) errors.push(`${at}: unknown field ${k}`);
      const scn = p.scenario === undefined || p.scenario === null ? null : p.scenario;
      if (scn !== null && (typeof scn !== 'string' || !ID_RE.test(scn))) errors.push(`${at}.scenario: 1-48 chars of A-Z a-z 0-9 _ . : # -`);
      const sk = (scn || '') + '\u0000' + p.id;
      if (typeof p.id !== 'string' || !ID_RE.test(p.id)) errors.push(`${at}.id: 1-48 chars of A-Z a-z 0-9 _ . : # -`);
      else if (seen.has(sk)) errors.push(`${at}.id: duplicate ${p.id}${scn ? ' in ' + scn : ''}`);
      else seen.add(sk);
      if (!PROP_KINDS.includes(p.kind)) errors.push(`${at}.kind: one of ${PROP_KINDS.join(', ')}`);
      else if (KIND_ID_RE[p.kind] && typeof p.id === 'string' && !KIND_ID_RE[p.kind].test(p.id)) errors.push(`${at}.id: a ${p.kind} id looks like ${p.kind === 'tree' ? "'tree-12'" : "'anchor-A1'"}`);
      if (!isNum(p.x) || p.x < bounds[0] || p.x > bounds[2]) errors.push(`${at}.x: a number in [${bounds[0]}, ${bounds[2]}]`);
      if (!isNum(p.y) || p.y < bounds[1] || p.y > bounds[3]) errors.push(`${at}.y: a number in [${bounds[1]}, ${bounds[3]}]`);
      const hd = p.heading === undefined ? 0 : p.heading;
      if (!isNum(hd) || hd < -7 || hd > 7) errors.push(`${at}.heading: radians in [-7, 7]`);
      const q = { id: p.id, kind: p.kind, x: p.x, y: p.y, heading: hd };
      if (scn !== null) q.scenario = scn;
      out.props.push(q);
    });
  }
  const v = o.variants === undefined || o.variants === null ? {} : o.variants;
  if (typeof v !== 'object' || Array.isArray(v)) errors.push('layout.variants: expected an object');
  else {
    for (const k of Object.keys(v)) if (!(k in VARIANT_VALUES)) errors.push(`layout.variants: unknown field ${k}`);
    for (const [k, vals] of Object.entries(VARIANT_VALUES)) {
      const val = v[k] === undefined ? 'auto' : v[k];
      if (!vals.includes(val)) errors.push(`layout.variants.${k}: one of ${vals.join(', ')}`);
      out.variants[k] = val;
    }
  }
  for (const k of ['saved', 'scenario', 'note']) {
    if (o[k] === undefined || o[k] === null) continue;
    if (typeof o[k] !== 'string' || o[k].length > 200) errors.push(`layout.${k}: a string of at most 200 chars`);
    else out[k] = o[k];
  }
  if (o.sandbox !== undefined && o.sandbox !== null) {
    const sv = validateSettings(o.sandbox, { bounds });
    if (!sv.ok) for (const e of sv.errors) errors.push('layout.sandbox.' + e);
    else out.sandbox = JSON.parse(JSON.stringify(o.sandbox));
  }
  return errors.length ? { ok: false, errors, value: null } : { ok: true, errors: [], value: out };
}

/** parse + validate JSON text (size-limited) */
export function parseLayout(text, opts) {
  if (typeof text !== 'string') return { ok: false, errors: ['layout: expected JSON text'], value: null };
  if (text.length > MAX_BYTES) return { ok: false, errors: [`layout: file over ${MAX_BYTES} bytes`], value: null };
  let o;
  try { o = JSON.parse(text); } catch (e) { return { ok: false, errors: ['layout: invalid JSON (' + e.message + ')'], value: null }; }
  return validateLayout(o, opts);
}

/** JSON text of a validated layout (stamped with the save time) */
export function serializeLayout(layout, now = new Date()) {
  const r = validateLayout({ ...layout, saved: now.toISOString().replace(/\.\d+Z$/, 'Z') });
  if (!r.ok) throw new Error(r.errors.join('; '));
  return JSON.stringify(r.value, null, 1);
}

/** moved anchor poles of one scene -> the `anchors` field of POST /api/run ([{id, x, y}]) */
export function anchorsFor(layout, sceneKey) {
  return Object.values(propsFor(layout, sceneKey)).filter((p) => p.kind === 'anchor')
    .map((p) => ({ id: p.id.slice('anchor-'.length), x: p.x, y: p.y })).sort((a, b) => (a.id < b.id ? -1 : 1));
}

/** canonical string of one scene's moved objects ('' = nothing moved): the ground rebuild key */
export function editKey(layout, sceneKey) {
  const ps = Object.values(propsFor(layout, sceneKey)).sort((a, b) => (a.id < b.id ? -1 : a.id > b.id ? 1 : 0));
  return ps.length ? ps.map((p) => `${p.id}@${+p.x.toFixed(3)},${+p.y.toFixed(3)},${+(p.heading || 0).toFixed(4)}`).join(';') : '';
}

/** set / replace one prop entry, keyed by (scenario, id) (immutable) */
export function upsertProp(layout, prop) {
  const scn = prop.scenario || null;
  const q = { id: prop.id, kind: prop.kind, x: prop.x, y: prop.y, heading: prop.heading || 0 };
  if (scn) q.scenario = scn;
  const props = layout.props.filter((p) => !(p.id === prop.id && (p.scenario || null) === scn)).concat([q]);
  return { ...layout, props };
}

/**
 * The prop entries that apply to one scene: {id: prop}. An entry with a scenario applies only
 * there (prop ids like pickup-0 name a different object in every scene); an entry without one
 * (older files) applies to layout.scenario when that is set, else to every scene.
 */
export function propsFor(layout, sceneKey) {
  const out = {};
  for (const p of (layout && layout.props) || []) {
    const scn = p.scenario || layout.scenario || null;
    if (scn !== null && scn !== sceneKey) continue;
    if (!p.scenario && out[p.id]) continue;          // a scene-specific entry wins
    out[p.id] = p;
  }
  return out;
}

// ------------------------------------------------------------------ sandbox settings (mirror)
// The tables of tools/server.py (RANGES, ENUMS, BASES variants, key sets). Checked against the
// server by tools/test_sandbox.mjs; pass `ranges` from GET /api/scenarios when online.
export const SETTINGS_SCHEMA = 1;
export const SETTINGS_BASES = {
  crossing: ['occluded'], crossing_heat: ['occluded'], body_block_nlos: ['occluded'], fall_in_path: [], panic_run: [],
  radio_dropout: [], pendulum_load: [], cooling_robot_approach: [], three_tractors_map: ['mode'], jos3_shift: ['occluded', 't0_min'],
};
export const SETTINGS_RANGES = {
  seed: [0, 2 ** 31 - 1], duration: [1, 180], speed_kmh: [0.2, 30], brake_decel: [0.3, 10], receivers: [1, 3], load_length: [0, 5],
  walk_speed: [0.3, 3], sprint_duration: [0.2, 10], sprint_speed: [0.5, 6], core: [35, 42.5], psi: [0, 10], alertness: [0, 1], hr: [40, 220],
  t0_min: [0, 1440], index: [0, 15], last_s: [5, 1800],
};
export const SETTINGS_ENUMS = {
  tech: ['uwb_twr', 'wifi_ftm', 'ble_rssi'], brake_policy: ['spec', 'best'], health: ['scenario', 'healthy', 'caution', 'warning', 'danger', 'impaired', 'custom'],
  risk: ['ok', 'caution', 'warning', 'danger', 'unknown'], armband_side: ['left', 'right'], facing: ['auto', 'toward', 'away'], timing: ['collide', 'keep'],
  sprint_direction: ['toward_machine', 'path'], fall_dir: ['toward_lane', 'random', 'scenario'], mode: ['anchored', 'relative'],
};
export const HEALTH_SOURCES = ['preset', 'hub_snapshot', 'hub_recording'];
export const MAX_ANCHORS = 16;
const DEV_RE = /^[A-Za-z0-9_.:-]{1,23}$/;
const ANCHOR_ID_RE = /^[A-Za-z0-9_.:-]{1,24}$/;
export const SETTINGS_KEYS = {
  top: ['anchors', 'base', 'brake_policy', 'duration', 'machine', 'safety', 'schema', 'seed', 'tech', 'variant', 'worker'],
  machine: ['brake_decel', 'index', 'lane_end', 'lane_start', 'load_length', 'receivers', 'speed_kmh'],
  worker: ['armband_side', 'cross', 'facing', 'fall', 'health', 'index', 'sprint', 'start', 'timing', 'walk_speed'],
};

/** validate POST /api/run settings like tools/server.py validate_settings -> {ok, errors} */
export function validateSettings(s, { ranges = SETTINGS_RANGES, bounds = BOUNDS } = {}) {
  const errors = [];
  const isObj = (v) => v && typeof v === 'object' && !Array.isArray(v);
  const keys = (v, name, allowed) => { if (!isObj(v)) { errors.push(`${name}: expected an object`); return false; } for (const k of Object.keys(v)) if (!allowed.includes(k)) errors.push(`${name}: unknown field ${k}`); return true; };
  const num = (v, name, [lo, hi], integer = false) => {
    if (typeof v !== 'number' || !Number.isFinite(v)) errors.push(`${name}: expected a finite number`);
    else if (integer && !Number.isInteger(v)) errors.push(`${name}: expected an integer`);
    else if (v < lo || v > hi) errors.push(`${name}: ${v} is outside [${lo}, ${hi}]`);
  };
  const en = (v, name, allowed) => { if (!allowed.includes(v)) errors.push(`${name}: expected one of ${allowed.join(', ')}`); };
  const pt = (v, name) => { if (!Array.isArray(v) || v.length !== 2) errors.push(`${name}: expected [x, y]`); else { num(v[0], name + '[0]', [bounds[0], bounds[2]]); num(v[1], name + '[1]', [bounds[1], bounds[3]]); } };
  const set = (v) => v !== undefined && v !== null;
  if (!keys(s, 'settings', SETTINGS_KEYS.top)) return { ok: false, errors };
  if (set(s.schema) && s.schema !== SETTINGS_SCHEMA) errors.push(`schema: expected ${SETTINGS_SCHEMA}`);
  if (!(s.base in SETTINGS_BASES)) errors.push('base: required, one of ' + Object.keys(SETTINGS_BASES).join(', '));
  if (s.seed !== undefined) num(s.seed, 'seed', ranges.seed, true);
  if (set(s.tech)) en(s.tech, 'tech', SETTINGS_ENUMS.tech);
  if (s.safety !== undefined && typeof s.safety !== 'boolean') errors.push('safety: expected true or false');
  if (set(s.duration)) num(s.duration, 'duration', ranges.duration);
  if (set(s.brake_policy)) en(s.brake_policy, 'brake_policy', SETTINGS_ENUMS.brake_policy);
  if (set(s.variant) && keys(s.variant, 'variant', SETTINGS_BASES[s.base] || [])) {
    if ('occluded' in s.variant && typeof s.variant.occluded !== 'boolean') errors.push('variant.occluded: expected true or false');
    if ('mode' in s.variant) en(s.variant.mode, 'variant.mode', SETTINGS_ENUMS.mode);
    if ('t0_min' in s.variant) num(s.variant.t0_min, 'variant.t0_min', ranges.t0_min);
  }
  const m = s.machine;
  if (set(m) && keys(m, 'machine', SETTINGS_KEYS.machine)) {
    if (m.index !== undefined) num(m.index, 'machine.index', ranges.index, true);
    for (const k of ['speed_kmh', 'brake_decel', 'load_length']) if (set(m[k])) num(m[k], 'machine.' + k, ranges[k]);
    if (set(m.receivers)) num(m.receivers, 'machine.receivers', ranges.receivers, true);
    for (const k of ['lane_start', 'lane_end']) if (set(m[k])) pt(m[k], 'machine.' + k);
  }
  const w = s.worker;
  if (set(w) && keys(w, 'worker', SETTINGS_KEYS.worker)) {
    if (w.index !== undefined) num(w.index, 'worker.index', ranges.index, true);
    if (set(w.health)) {
      const h = w.health;
      if (typeof h === 'string') en(h, 'worker.health', SETTINGS_ENUMS.health.filter((x) => x !== 'custom'));
      else if (keys(h, 'worker.health', ['source', 'preset', 'core', 'psi', 'alertness', 'hr', 'risk', 'dev', 'last_s'])) {
        const src = set(h.source) ? h.source : 'preset';
        if (!HEALTH_SOURCES.includes(src)) errors.push(`worker.health.source: expected one of ${HEALTH_SOURCES.join(', ')}`);
        else if (src !== 'preset') {                    // live hub: hub_snapshot / hub_recording
          const allowed = src === 'hub_recording' ? ['source', 'dev', 'last_s'] : ['source', 'dev'];
          for (const k of Object.keys(h)) if (!allowed.includes(k)) errors.push(`worker.health.${k}: not used with source '${src}'`);
          if (typeof h.dev !== 'string' || !DEV_RE.test(h.dev)) errors.push('worker.health.dev: a hub device id (e.g. arm-02)');
          if (src === 'hub_recording' && h.last_s !== undefined) num(h.last_s, 'worker.health.last_s', ranges.last_s || SETTINGS_RANGES.last_s);
        } else {
          const preset = h.preset === undefined ? 'custom' : h.preset;
          en(preset, 'worker.health.preset', SETTINGS_ENUMS.health);
          for (const k of ['dev', 'last_s']) if (k in h) errors.push(`worker.health.${k}: only used with a hub source`);
          if (preset !== 'custom') { if (Object.keys(h).some((k) => !['source', 'preset'].includes(k))) errors.push("worker.health: core / psi / alertness / hr / risk need preset 'custom'"); }
          else {
            if (!set(h.core)) errors.push("worker.health.core: required for preset 'custom'"); else num(h.core, 'worker.health.core', ranges.core);
            for (const k of ['psi', 'alertness', 'hr']) if (set(h[k])) num(h[k], 'worker.health.' + k, ranges[k]);
            if (h.risk !== undefined) en(h.risk, 'worker.health.risk', SETTINGS_ENUMS.risk);
          }
        }
      }
    }
    if (set(w.armband_side)) en(w.armband_side, 'worker.armband_side', SETTINGS_ENUMS.armband_side);
    if (set(w.facing)) en(w.facing, 'worker.facing', SETTINGS_ENUMS.facing);
    if (set(w.walk_speed)) num(w.walk_speed, 'worker.walk_speed', ranges.walk_speed);
    for (const k of ['start', 'cross']) if (set(w[k])) pt(w[k], 'worker.' + k);
    if (set(w.timing)) en(w.timing, 'worker.timing', SETTINGS_ENUMS.timing);
    const maxT = [0, ranges.duration[1]];
    if (set(w.sprint) && keys(w.sprint, 'worker.sprint', ['t', 'duration', 'speed', 'direction'])) {
      if (!set(w.sprint.t)) errors.push('worker.sprint.t: required (s)'); else num(w.sprint.t, 'worker.sprint.t', maxT);
      if (w.sprint.duration !== undefined) num(w.sprint.duration, 'worker.sprint.duration', ranges.sprint_duration);
      if (set(w.sprint.speed)) num(w.sprint.speed, 'worker.sprint.speed', ranges.sprint_speed);
      if (w.sprint.direction !== undefined) en(w.sprint.direction, 'worker.sprint.direction', SETTINGS_ENUMS.sprint_direction);
    }
    if (set(w.fall) && keys(w.fall, 'worker.fall', ['t', 'dir'])) {
      if (!set(w.fall.t)) errors.push('worker.fall.t: required (s)'); else num(w.fall.t, 'worker.fall.t', maxT);
      if (w.fall.dir !== undefined) en(w.fall.dir, 'worker.fall.dir', SETTINGS_ENUMS.fall_dir);
    }
  }
  if (set(s.anchors)) {
    if (!Array.isArray(s.anchors) || s.anchors.length > MAX_ANCHORS) errors.push(`anchors: a list of at most ${MAX_ANCHORS} {id, x, y}`);
    else {
      const seen = new Set();
      s.anchors.forEach((a, i) => {
        if (!keys(a, `anchors[${i}]`, ['id', 'x', 'y'])) return;
        if (typeof a.id !== 'string' || !ANCHOR_ID_RE.test(a.id)) errors.push(`anchors[${i}].id: 1-24 chars of A-Z a-z 0-9 _ . : -`);
        else if (seen.has(a.id)) errors.push(`anchors[${i}].id: duplicate ${a.id}`);
        else seen.add(a.id);
        num(a.x, `anchors[${i}].x`, [bounds[0], bounds[2]]); num(a.y, `anchors[${i}].y`, [bounds[1], bounds[3]]);
      });
    }
  }
  return { ok: errors.length === 0, errors };
}

/** stable prop ids for a list of kinds in scene order: pickup-0, straw-0, straw-1, ... */
export function propIds(kinds) {
  const n = {};
  return kinds.map((k) => { const i = n[k] || 0; n[k] = i + 1; return `${k}-${i}`; });
}

/** apply model variants to a run export (meta.vehicles[i].paint, meta.workers[j].variant); returns true if changed */
export function applyVariants(data, variants) {
  if (!data || !data.meta || !variants) return false;
  let changed = false;
  if (variants.tractor && variants.tractor !== 'auto') {
    for (const v of data.meta.vehicles || []) if (v.kind !== 'robot' && v.paint !== variants.tractor) { v._paint0 = v._paint0 || v.paint; v.paint = variants.tractor; changed = true; }
  } else {
    for (const v of data.meta.vehicles || []) if (v._paint0) { v.paint = v._paint0; delete v._paint0; changed = true; }
  }
  if (variants.worker && variants.worker !== 'auto') {
    for (const w of data.meta.workers || []) if (w.variant !== variants.worker) { w._variant0 = w._variant0 || w.variant; w.variant = variants.worker; changed = true; }
  } else {
    for (const w of data.meta.workers || []) if (w._variant0) { w.variant = w._variant0; delete w._variant0; changed = true; }
  }
  return changed;
}

// ------------------------------------------------------------------ browser helpers

export function saveLocal(layout, storage = globalThis.localStorage) {
  if (!storage) return false;
  try { storage.setItem(STORAGE_KEY, serializeLayout(layout)); return true; } catch (_) { return false; }
}

export function loadLocal(storage = globalThis.localStorage) {
  if (!storage) return null;
  let text = null;
  try { text = storage.getItem(STORAGE_KEY); } catch (_) { return null; }
  if (!text) return null;
  const r = parseLayout(text);
  return r.ok ? r.value : null;
}

/** download layout.json (Blob + temporary link) */
export function downloadLayout(layout, filename = 'layout.json') {
  const blob = new Blob([serializeLayout(layout)], { type: 'application/json' });
  const a = document.createElement('a');
  a.href = URL.createObjectURL(blob);
  a.download = filename;
  document.body.appendChild(a);
  a.click();
  setTimeout(() => { URL.revokeObjectURL(a.href); a.remove(); }, 0);
}

/** let the user pick a layout file; resolves {ok, errors, value} */
export function pickLayoutFile() {
  return new Promise((resolve) => {
    const inp = document.createElement('input');
    inp.type = 'file';
    inp.accept = '.json,application/json';
    inp.addEventListener('change', () => {
      const f = inp.files && inp.files[0];
      if (!f) return resolve({ ok: false, errors: ['no file chosen'], value: null });
      if (f.size > MAX_BYTES) return resolve({ ok: false, errors: [`layout: file over ${MAX_BYTES} bytes`], value: null });
      f.text().then((t) => resolve(parseLayout(t)), (e) => resolve({ ok: false, errors: [String(e)], value: null }));
    });
    inp.click();
  });
}

/** server copy (tools/server.py): POST /api/layout */
export async function saveServer(layout, base = '') {
  const r = await fetch(base + '/api/layout', { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: serializeLayout(layout) });
  const j = await r.json().catch(() => ({ ok: false, error: 'bad response' }));
  if (!r.ok) throw new Error(j.error || 'HTTP ' + r.status);
  return j;
}

/** server copy: GET /api/layout (null when none is saved) */
export async function loadServer(base = '') {
  const r = await fetch(base + '/api/layout', { headers: { Accept: 'application/json' } });
  if (r.status === 404) return null;
  const j = await r.json();
  if (!r.ok) throw new Error(j.error || 'HTTP ' + r.status);
  const v = validateLayout(j);
  if (!v.ok) throw new Error(v.errors.join('; '));
  return v.value;
}
