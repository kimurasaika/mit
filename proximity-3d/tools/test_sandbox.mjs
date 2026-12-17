// test_sandbox.mjs - node tests for src/sandbox/ (pure parts): the S_p / health-envelope preview
// against proxsim's own numbers, layout.json validation (v2 + v1 migration), drag math, the panel's
// health source / live hub states (DOM stub), dragging trees / anchor poles on a stub app and the
// LIVE DATA / SIMULATION switch (mode.js: pure helpers, ModeBar on the DOM stub, LiveSwitch with stub
// deps and a fake clock, and installSandbox with a fake fetch: no network, no real hub), the
// construction drive (LIVE DATA with drive_bases, its request, toSim back to the site) and the help
// walk texts (assist.js: labels, the drive card line).
//
//   cd proximity-3d
//   node tools/test_sandbox.mjs            (needs python + ../proximity-sim for the live vectors)
//
// Vectors: (1) data/params.js (PX_PARAMS.envelope_vectors / sp_vectors, written by
// proxsim.export3d), (2) `python tools/server.py --sp-vectors`: S_p by proxsim for edited
// machines (speed, brake, receivers, hanging load), 7 health states and 3 techs. Tolerance 1e-6
// relative (data/params.js rounds to 6 decimals, so those use 2e-6 on rounded inputs).
// Exit code 1 on any failure.

import { execFileSync } from 'node:child_process';
import { readFileSync } from 'node:fs';
import { pathToFileURL, fileURLToPath } from 'node:url';
import path from 'node:path';

const HERE = path.dirname(fileURLToPath(import.meta.url));
const ROOT = path.dirname(HERE);
const imp = (p) => import(pathToFileURL(path.join(ROOT, p)).href);

globalThis.window = {};
await imp('data/params.js');
const PV = await imp('src/sandbox/preview.js');
const LAY = await imp('src/sandbox/layout.js');
const DR = await imp('src/sandbox/drag.js');

// minimal DOM stub (enough for SandboxPanel: values, classes, listeners; innerHTML is not parsed)
function stubEl(tag = 'div') {
  const cls = new Set(); const kids = []; const q = {}; const ls = {};
  const e = {
    tagName: tag.toUpperCase(), value: '', textContent: '', title: '', dataset: {}, style: {}, min: '', max: '', step: '', type: '', placeholder: '', disabled: false,
    set className(v) { cls.clear(); for (const c of String(v).split(/\s+/)) if (c) cls.add(c); }, get className() { return [...cls].join(' '); },
    set innerHTML(v) { this._html = v; }, get innerHTML() { return this._html || ''; },
    classList: { add: (c) => cls.add(c), remove: (c) => cls.delete(c), contains: (c) => cls.has(c), toggle: (c, on) => { const v = on === undefined ? !cls.has(c) : !!on; if (v) cls.add(c); else cls.delete(c); return v; } },
    appendChild: (k) => { kids.push(k); return k; }, remove() {}, addEventListener: (t, f) => { (ls[t] = ls[t] || []).push(f); },
    querySelector: (sel) => (q[sel] = q[sel] || stubEl()), fire: (t) => (ls[t] || []).forEach((f) => f({ target: e })),
  };
  return e;
}
globalThis.document = { createElement: stubEl, getElementById: () => null, head: stubEl(), body: stubEl() };
const PN = await imp('src/sandbox/panel.js');
const IX = await imp('src/sandbox/index.js');
const MDX = await imp('src/sandbox/mode.js');

let pass = 0, fail = 0;
const failures = [];
function check(name, cond, info = '') {
  if (cond) pass++;
  else { fail++; failures.push(name + (info ? ' :: ' + info : '')); }
}
const close = (a, b, tol) => PV.relErr(a, b) <= tol;

// ------------------------------------------------------------------ 1. data/params.js vectors
const PX = window.PX_PARAMS;
const K = PV.makeConstants(PX);
const TOL_ROUNDED = 2e-6;
for (const ev of PX.envelope_vectors) {
  const e = PV.envelope(ev.state, K);
  for (const k of ['v_h', 'a_h', 't_react_h', 'q_scale', 'extra_margin', 'k_total']) check(`envelope ${ev.name} ${k}`, close(e[k], ev.envelope[k], TOL_ROUNDED), `${e[k]} vs ${ev.envelope[k]}`);
  check(`envelope ${ev.name} can_self_evade`, e.can_self_evade === ev.envelope.can_self_evade);
  check(`envelope ${ev.name} tag_on_body`, e.tag_on_body === ev.envelope.tag_on_body);
  const s = PV.severities(ev.state, K);
  for (const k of ['s_risk', 's_psi', 's_core', 's_hr', 's_heat', 's_alert']) check(`severity ${ev.name} ${k}`, close(s[k], ev.severities[k], TOL_ROUNDED));
}
// machine geometry of the three preset machines (from the constants, nothing retyped)
const C = PX.constants, VC = PX.vehicle_classes;
const geo = {
  'lane tractor': { kind: 'tractor', a_brake: C.TRACTOR_A_BRAKE, length: VC.tractor.length, width: VC.tractor.width, receivers: PV.receiverMounts('tractor', 3, VC.tractor.length, VC.tractor.width, C.TRACTOR_RX_INSET) },
  'cooling robot': { kind: 'cooling_robot', a_brake: VC.cooling_robot.a_brake, length: VC.cooling_robot.length, width: VC.cooling_robot.width, receivers: PV.receiverMounts('cooling_robot', 1, VC.cooling_robot.length, VC.cooling_robot.width, C.TRACTOR_RX_INSET) },
};
const presets = PV.presetStates(PX);
let nSp = 0;
for (const sv of PX.sp_vectors) {
  const env = PV.envelope(presets[sv.health], K);
  let facts;
  if (geo[sv.machine]) {
    facts = PV.machineFacts(geo[sv.machine], K, { tech: sv.tech });
    for (const k of ['a', 'a_eff', 'T_r', 'C_static', 'body_reach', 'swing']) check(`facts ${sv.machine} ${sv.tech} ${k}`, close(facts[k], sv.machine_facts[k], TOL_ROUNDED), `${facts[k]} vs ${sv.machine_facts[k]}`);
  } else {
    facts = PV.machineFacts({ kind: 'tractor', a_brake: C.PENDULUM_A_BRAKE, length: VC.tractor.length, width: VC.tractor.width, receivers: [], pendulum_L: C.PENDULUM_L }, K, { tech: sv.tech, facts: sv.machine_facts });
    check(`facts ${sv.machine} T_r`, close(facts.T_r, sv.machine_facts.T_r, TOL_ROUNDED));
  }
  const r = PV.protectiveDistance(sv.parts.v, env, facts, K, { tech: sv.tech });
  check(`S_p ${sv.machine} ${sv.tech} ${sv.health} v=${sv.parts.v}`, close(r.S_p, sv.S_p, TOL_ROUNDED), `${r.S_p} vs ${sv.S_p}`);
  for (const k of ['S_m', 'S_h', 'C', 'Z']) check(`S_p part ${k} ${sv.machine} ${sv.tech} ${sv.health}`, Math.abs(r.parts[k] - sv.parts[k]) <= 2e-6 * Math.max(1, Math.abs(sv.parts[k])));
  nSp++;
}

// ------------------------------------------------------------------ 2. live proxsim vectors (python)
let live = null;
try {
  const out = execFileSync('python', ['-B', path.join(HERE, 'server.py'), '--sp-vectors'], { cwd: ROOT, encoding: 'utf8', maxBuffer: 64 * 1024 * 1024, timeout: 120000 });
  live = JSON.parse(out);
} catch (e) {
  check('python tools/server.py --sp-vectors runs', false, String(e.message).slice(0, 300));
}
let nLive = 0;
if (live) {
  const KL = PV.makeConstants(live.constants);      // /api/constants payload (derived tables)
  const TOL = 1e-6;
  for (const c of live.cases) {
    const m = c.machine;
    const machine = { kind: m.kind, a_brake: m.a_brake, length: m.length, width: m.width, receivers: m.receivers, pendulum_L: m.pendulum_L };
    const facts = PV.machineFacts(machine, KL, { tech: c.tech, facts: m.pendulum_L > 0 ? m : null });
    const tag = `${c.base} ${c.tech} ${JSON.stringify(c.machine_edit)} ${typeof c.health === 'string' ? c.health : 'custom ' + c.health.core}`;
    for (const k of ['a', 'T_r', 'C_static', 'body_reach']) check(`live facts ${k} ${tag}`, close(facts[k], m[k], TOL), `${facts[k]} vs ${m[k]}`);
    // the JS receiver rule equals the server's
    const n = m.receivers.length;
    const mounts = PV.receiverMounts(m.kind, n, m.length, m.width, KL.C.TRACTOR_RX_INSET);
    check(`live receivers ${tag}`, mounts.length === n && mounts.every((p, i) => Math.abs(p[0] - m.receivers[i][0]) < 1e-12 && Math.abs(p[1] - m.receivers[i][1]) < 1e-12), JSON.stringify(mounts) + ' vs ' + JSON.stringify(m.receivers));
    const env = PV.envelope(c.state, KL, { height: c.height });
    const r = PV.protectiveDistance(m.v_cruise, env, facts, KL, { tech: c.tech });
    check(`live S_p ${tag}`, close(r.S_p, c.S_p, TOL), `${r.S_p} vs ${c.S_p}`);
    const rh = PV.protectiveDistance(m.v_cruise, PV.envelope(KL.presets.healthy, KL, { height: c.height }), facts, KL, { tech: c.tech });
    check(`live S_p healthy ${tag}`, close(rh.S_p, c.S_p_healthy, TOL), `${rh.S_p} vs ${c.S_p_healthy}`);
    // stateFor() builds the same custom state the server builds
    if (typeof c.health === 'object') {
      const st = PV.stateFor(c.health, KL);
      const e2 = PV.envelope(st, KL, { height: c.height });
      check(`stateFor custom ${tag}`, close(PV.protectiveDistance(m.v_cruise, e2, facts, KL, { tech: c.tech }).S_p, c.S_p, TOL));
    }
    nLive++;
  }
  check('at least 12 live cases', nLive >= 12, String(nLive));
  const kinds = new Set(live.cases.map((c) => c.tech));
  check('live cases cover 3 techs', kinds.size === 3);
  // layout.js validateSettings tables == tools/server.py
  const st = live.settings, eq = (a, b) => JSON.stringify(a) === JSON.stringify(b);
  check('settings bases == server', eq(st.bases, LAY.SETTINGS_BASES), JSON.stringify(st.bases));
  check('settings ranges == server', eq(Object.keys(st.ranges).sort().map((k) => [k, st.ranges[k]]), Object.keys(LAY.SETTINGS_RANGES).sort().map((k) => [k, LAY.SETTINGS_RANGES[k]])));
  check('settings enums == server', eq(Object.keys(st.enums).sort().map((k) => [k, st.enums[k]]), Object.keys(LAY.SETTINGS_ENUMS).sort().map((k) => [k, LAY.SETTINGS_ENUMS[k]])));
  check('settings keys == server', eq(st.top, LAY.SETTINGS_KEYS.top) && eq(st.machine, LAY.SETTINGS_KEYS.machine) && eq(st.worker, LAY.SETTINGS_KEYS.worker));
  check('settings bounds == server', eq(st.bounds, LAY.BOUNDS));
}

// previewSp end to end (healthy reference k = 1)
{
  const m = { ...geo['lane tractor'], v_cruise: C.TRACTOR_V_CRUISE };
  const p = PV.previewSp({ machine: m, state: presets.healthy, tech: 'uwb_twr' }, K);
  check('previewSp healthy k = 1', Math.abs(p.k - 1) < 1e-12);
  check('previewSp label', p.label === 'preview' && !p.approx);
  const p2 = PV.previewSp({ machine: { ...m, pendulum_L: 2 }, state: presets.danger, tech: 'uwb_twr' }, K);
  check('previewSp load without facts is approx', p2.approx === true);
  const p3 = PV.previewSp({ machine: m, state: presets.healthy, tech: 'uwb_twr', turning: true }, K);
  check('previewSp turning path is approx (S_rot left out)', p3.approx === true);
}

// ring outline
{
  const o = PV.ringOutline([[10, 5]], 3, [10, 5], 36);
  check('ring single receiver radius', o.every((p) => Math.abs(Math.hypot(p[0] - 10, p[1] - 5) - 3) < 1e-9));
  const o2 = PV.ringOutline([[1, 0], [-1, 0]], 2, [0, 0], 4);       // rays +x, +y, -x, -y
  check('ring union +x', Math.abs(o2[0][0] - 3) < 1e-9 && Math.abs(o2[0][1]) < 1e-9);
  check('ring union +y', Math.abs(o2[1][1] - Math.sqrt(3)) < 1e-9);
  const w = PV.receiversToWorld([[1, 0]], { x: 5, y: 5, heading: Math.PI / 2 });
  check('receiversToWorld rotation', Math.abs(w[0][0] - 5) < 1e-12 && Math.abs(w[0][1] - 6) < 1e-12);
}

// ------------------------------------------------------------------ 3. layout validation
{
  const good = { schema: 1, kind: 'px3d-layout', scenario: 'crossing', props: [{ id: 'pickup-0', kind: 'pickup', x: 30.5, y: 14, heading: 1.2 }, { id: 'straw-1', kind: 'straw', x: -4, y: 60 }], variants: { tractor: 'orange' } };
  const r = LAY.validateLayout(good);
  check('layout valid', r.ok, r.errors.join('; '));
  check('layout defaults', r.ok && r.value.props[1].heading === 0 && r.value.variants.worker === 'auto');
  const bads = [
    ['not object', [1, 2]], ['schema', { ...good, schema: 3 }], ['kind', { ...good, kind: 'x' }],
    ['unknown top', { ...good, path: '../x' }], ['bad id', { ...good, props: [{ id: '../evil', kind: 'pickup', x: 0, y: 0 }] }],
    ['dup id', { ...good, props: [good.props[0], good.props[0]] }], ['bad kind', { ...good, props: [{ id: 'a', kind: 'rocket', x: 0, y: 0 }] }],
    ['x out', { ...good, props: [{ id: 'a', kind: 'pickup', x: 999, y: 0 }] }], ['y NaN', { ...good, props: [{ id: 'a', kind: 'pickup', x: 0, y: NaN }] }],
    ['heading', { ...good, props: [{ id: 'a', kind: 'pickup', x: 0, y: 0, heading: 20 }] }], ['prop field', { ...good, props: [{ id: 'a', kind: 'pickup', x: 0, y: 0, z: 1 }] }],
    ['variant', { ...good, variants: { tractor: 'pink' } }], ['variant key', { ...good, variants: { cow: 'auto' } }],
    ['too many', { ...good, props: Array.from({ length: 201 }, (_, i) => ({ id: 'p' + i, kind: 'pickup', x: 0, y: 0 })) }],
    ['long note', { ...good, note: 'x'.repeat(201) }], ['sandbox array', { ...good, sandbox: [1] }],
  ];
  for (const [n, o] of bads) check('layout rejects ' + n, !LAY.validateLayout(o).ok);
  const text = LAY.serializeLayout(r.value, new Date('2026-12-16T10:00:00.123Z'));
  const back = LAY.parseLayout(text);
  check('layout round trip', back.ok && back.value.saved === '2026-12-16T10:00:00Z' && back.value.props.length === 2);
  check('layout parse bad json', !LAY.parseLayout('{nope').ok);
  check('layout parse too big', !LAY.parseLayout(' '.repeat(70000)).ok);
  const up = LAY.upsertProp(r.value, { id: 'pickup-0', kind: 'pickup', x: 1, y: 2, heading: 0.5, scenario: 'crossing' });   // v1 file: props got its scenario
  check('upsertProp replaces', up.props.length === 2 && up.props.find((p) => p.id === 'pickup-0').x === 1 && r.value.props[0].x === 30.5);
  check('propIds', JSON.stringify(LAY.propIds(['pickup', 'straw', 'straw', 'drums'])) === JSON.stringify(['pickup-0', 'straw-0', 'straw-1', 'drums-0']));
  const data = { meta: { vehicles: [{ kind: 'tractor', paint: 'green' }, { kind: 'robot', paint: 'white' }], workers: [{ variant: 'worker_a' }] } };
  check('applyVariants sets', LAY.applyVariants(data, { tractor: 'orange', worker: 'worker_b' }) && data.meta.vehicles[0].paint === 'orange' && data.meta.vehicles[1].paint === 'white' && data.meta.workers[0].variant === 'worker_b');
  check('applyVariants restores', LAY.applyVariants(data, { tractor: 'auto', worker: 'auto' }) && data.meta.vehicles[0].paint === 'green' && data.meta.workers[0].variant === 'worker_a');
  const store = new Map(); const fake = { setItem: (k, v) => store.set(k, v), getItem: (k) => store.get(k) ?? null };
  check('localStorage save/load', LAY.saveLocal(r.value, fake) && LAY.loadLocal(fake).props.length === 2);
  fake.setItem(LAY.STORAGE_KEY, '{"schema":9}');
  check('localStorage ignores invalid', LAY.loadLocal(fake) === null);
}

// ------------------------------------------------------------------ 3b. review regressions (layout / settings / panel)
{
  // model F2: props are per scene (ids such as pickup-0 repeat in every scene)
  let l = LAY.emptyLayout();
  l = LAY.upsertProp(l, { id: 'pickup-0', kind: 'pickup', x: 1, y: 2, scenario: 'crossing' });
  l = LAY.upsertProp(l, { id: 'pickup-0', kind: 'pickup', x: 5, y: 6, scenario: 'three_tractors_map_anchored' });
  l = LAY.upsertProp(l, { id: 'pickup-0', kind: 'pickup', x: 9, y: 9, scenario: 'crossing' });
  check('props per scene: upsert keyed by (scenario, id)', l.props.length === 2);
  check('props per scene: crossing', LAY.propsFor(l, 'crossing')['pickup-0'].x === 9);
  check('props per scene: map', LAY.propsFor(l, 'three_tractors_map_anchored')['pickup-0'].x === 5);
  check('props per scene: other scene untouched', Object.keys(LAY.propsFor(l, 'panic_run')).length === 0);
  check('props per scene: validates', LAY.validateLayout(l).ok);
  const legacy = { ...LAY.emptyLayout(), scenario: 'crossing', props: [{ id: 'straw-0', kind: 'straw', x: 0, y: 0, heading: 0 }] };
  check('legacy props apply to layout.scenario only', LAY.propsFor(legacy, 'crossing')['straw-0'] && !LAY.propsFor(legacy, 'panic_run')['straw-0']);
  check('props without any scenario apply everywhere', !!LAY.propsFor({ props: [{ id: 'a', kind: 'pickup', x: 0, y: 0 }] }, 'x').a);
  check('dup id in one scene rejected', !LAY.validateLayout({ ...LAY.emptyLayout(), props: [{ id: 'a', kind: 'pickup', x: 0, y: 0, scenario: 'c' }, { id: 'a', kind: 'pickup', x: 1, y: 0, scenario: 'c' }] }).ok);
  check('bad prop scenario rejected', !LAY.validateLayout({ ...LAY.emptyLayout(), props: [{ id: 'a', kind: 'pickup', x: 0, y: 0, scenario: '../x' }] }).ok);

  // model F3: the sandbox settings inside a layout are validated like the server does
  const ex = JSON.parse(readFileSync(path.join(ROOT, 'layouts', 'example-layout.json'), 'utf8'));
  check('example-layout.json valid', LAY.validateLayout(ex).ok, LAY.validateLayout(ex).errors.join('; '));
  check('layout sandbox {foo:1} rejected', !LAY.validateLayout({ ...LAY.emptyLayout(), sandbox: { foo: 1 } }).ok);
  const sgood = [ex.sandbox, { base: 'crossing' }, { base: 'three_tractors_map', variant: { mode: 'relative' }, duration: 60 },
    { base: 'crossing', worker: { health: { preset: 'custom', core: 39, psi: 6, alertness: 0.5, hr: null, risk: 'ok' }, sprint: { t: 3, duration: 2 }, fall: null, start: [45, 2], cross: [45, 30] }, machine: { lane_start: [0, 30], lane_end: [90, 30], receivers: 2 } }];
  for (const [i, g] of sgood.entries()) check('settings valid #' + i, LAY.validateSettings(g).ok, LAY.validateSettings(g).errors.join('; '));
  const sbad = [{ foo: 1 }, {}, { base: 'nope' }, { base: 'crossing', machine: { speed_kmh: 99 } }, { base: 'crossing', machine: { speed_kmh: '5' } }, { base: 'crossing', machine: { receivers: 2.5 } },
    { base: 'crossing', variant: { mode: 'anchored' } }, { base: 'crossing', worker: { health: 'zombie' } }, { base: 'crossing', worker: { health: { preset: 'custom' } } },
    { base: 'crossing', worker: { health: { preset: 'danger', core: 39 } } }, { base: 'crossing', worker: { health: { source: 'hub_recording', file: 'x.jsonl' } } },
    { base: 'crossing', worker: { start: [500, 0] } }, { base: 'crossing', worker: { sprint: { duration: 2 } } }, { base: 'crossing', seed: -1 }, { base: 'crossing', safety: 'yes' },
    { base: 'crossing', machine: { index: null } }, { base: 'crossing', worker: { fall: { t: 3, dir: null } } }, { base: 'crossing', duration: 500 }, { base: 'crossing', worker: { hack: 1 } }];
  for (const [i, b] of sbad.entries()) check('settings rejects #' + i + ' ' + JSON.stringify(b), !LAY.validateSettings(b).ok);

  // model F3: Load / Import puts layout.sandbox into the panel; Run sends the same settings
  const pn = new PN.SandboxPanel({});
  const off = IX.basesFromData(window.PX_DATA || {});
  const api = { bases: [
    { key: 'crossing', title: 'c', duration: 32, tech: 'uwb_twr', variants: ['occluded'], machines: [{ kind: 'tractor', speed_kmh: 12, brake_decel: 2.5, receivers: 3, lane_start: [5, 30], lane_end: [95, 30], path_points: 2, load_length: 0 }], workers: [{ start: [45, 1.6], cross: [45, 30], walk_speed: 1.3, armband_side: 'left', height: 1.7 }] },
    { key: 'three_tractors_map', title: 'm', duration: 36, tech: 'uwb_twr', map_mode: true, variants: ['mode'], machines: [{ kind: 'tractor', speed_kmh: 12, brake_decel: 2.5, receivers: 3, lane_start: [0, 0], lane_end: [10, 10], path_points: 12, load_length: 0 }], workers: [{ start: [1, 1], cross: null, walk_speed: null, armband_side: 'left', height: 1.7 }] }],
    ranges: { duration: [1, 180], speed_kmh: [0.2, 30], brake_decel: [0.3, 10], walk_speed: [0.3, 3], load_length: [0, 5], sprint_duration: [0.2, 10], core: [35, 42.5], psi: [0, 10], alertness: [0, 1] },
    limits: { max_duration: 180, max_map_duration: 60 } };
  pn.setBases(api);
  const ins = [ex.sandbox, sgood[3], { schema: 1, base: 'crossing', seed: 7, safety: false, tech: 'ble_rssi', duration: 40, variant: { occluded: false }, machine: { brake_decel: 1.5, load_length: 1 }, worker: { health: 'impaired', armband_side: 'right', walk_speed: 1.1, timing: 'keep', fall: { t: 9, dir: 'random' }, sprint: null } }];
  const norm = (o) => JSON.stringify(o, Object.keys(o).sort());
  for (const [i, s0] of ins.entries()) {
    const r = pn.applySettings(s0);
    const out = pn.settings();
    const exp = JSON.parse(JSON.stringify({ schema: 1, seed: 0, safety: true, ...s0 }));
    // the panel sends custom health with hr null / risk ok and drops a null fall it never had
    const deep = (o) => JSON.stringify(o, (k, v) => (v && typeof v === 'object' && !Array.isArray(v) ? Object.fromEntries(Object.entries(v).sort()) : v));
    check('applySettings round trip #' + i, r.ok && r.ignored.length === 0 && deep(out) === deep(exp), deep(out) + ' vs ' + deep(exp) + ' ignored ' + r.ignored);
  }
  const rIg = pn.applySettings({ base: 'crossing', brake_policy: 'best', machine: { index: 0 }, worker: { sprint: { t: 1, speed: 4 } } });
  check('applySettings lists unsupported fields', rIg.ok && rIg.ignored.includes('brake_policy') && rIg.ignored.includes('worker.sprint.speed'));
  check('applySettings unknown base', !pn.applySettings({ base: 'nope' }).ok);
  check('applySettings: custom psi null is listed', pn.applySettings({ base: 'crossing', worker: { health: { preset: 'custom', core: 38, psi: null } } }).ignored.includes('worker.health.psi'));
  // model F10: duration limited to the map limit; inputs use the server ranges
  pn.selectBase('three_tractors_map'); pn.ctl.duration.inp.value = '120'; pn.touched.add('duration');
  check('map duration clamped to max_map_duration', pn.settings().duration === 60);
  check('slider range from api.ranges', +pn.ctl.speed_kmh.inp.min === 0.2 && +pn.ctl.brake_decel.inp.max === 10);
  // model F5: a multi-point path is flagged approx in the preview inputs
  check('previewInputs turning for path_points > 2', pn.previewInputs().turning === true);
  pn.selectBase('crossing');
  check('previewInputs straight lane not turning', pn.previewInputs().turning === false);
  // model F7: S_p range is labelled when the safety layer is off
  pn.setResult({ meta: { safety: false }, metrics: {}, sandbox: { result: { S_p_min: 5.88, S_p_max: 13.24 } } });
  check('result card: S_p not used with safety off', pn.res.innerHTML.includes('not used') && !pn.res.innerHTML.includes('13.2'));
  pn.setResult({ meta: { safety: true }, metrics: {}, sandbox: { result: { S_p_min: 7.44, S_p_max: 17.1 } } });
  check('result card: S_p range with safety on', pn.res.innerHTML.includes('7.4-17.1'));
  // model F10: the documented hint is the real one
  const doc = readFileSync(path.join(ROOT, 'SANDBOX.md'), 'utf8');
  check('SANDBOX.md quotes OFFLINE_HINT', doc.includes(PN.OFFLINE_HINT));
  // model F1: no sandbox for captures / presentations
  check('sandboxWanted default', IX.sandboxWanted(''));
  check('sandboxWanted capture play=0', !IX.sandboxWanted('?play=0'));
  check('sandboxWanted present=1', !IX.sandboxWanted('?present=1&cam=top'));
  check('sandboxWanted sandbox=0', !IX.sandboxWanted('?sandbox=0'));
  check('sandboxWanted sandbox=1 wins', IX.sandboxWanted('?play=0&sandbox=1'));
  check('sandboxWanted force', IX.sandboxWanted('?sandbox=0', true));
  check('basesFromData marks map + path points', off.bases.length === 0 || off.bases.every((b) => b.machines.every((m) => m.path_points >= 2)));
}

// ------------------------------------------------------------------ 4. drag math
{
  const g = DR.rayGround({ x: 0, y: 10, z: 0 }, { x: 0.6, y: -0.8, z: -0 }, 0);
  check('rayGround hit', g && Math.abs(g.x - 7.5) < 1e-12 && Math.abs(g.y) < 1e-12);
  const g2 = DR.rayGround({ x: 1, y: 10, z: -2 }, { x: 0, y: -1, z: 0 });
  check('rayGround sim y = -three z', g2 && g2.x === 1 && g2.y === 2);
  check('rayGround parallel', DR.rayGround({ x: 0, y: 10, z: 0 }, { x: 1, y: 0, z: 0 }) === null);
  check('rayGround away', DR.rayGround({ x: 0, y: 10, z: 0 }, { x: 0, y: 1, z: 0 }) === null);
  check('snap', DR.snap(1.26, 0.5) === 1.5 && DR.snap(1.24, 0.5) === 1 && DR.snap(1.234, 0) === 1.234);
  check('snapAngle', Math.abs(DR.snapAngle(0.27) - Math.PI / 12) < 1e-12 && Math.abs(DR.snapAngle(Math.PI * 2 + 0.01)) < 1e-12);
  const cp = DR.clampPoint(500, -500, [-50, -50, 150, 110]);
  check('clampPoint', cp.x === 150 && cp.y === -50);
  const mv = DR.dragValue({ x: 10, y: 10, heading: 0.3 }, { x: 11, y: 11 }, { x: 13.3, y: 12.1 }, { mode: 'move', step: 0.5 });
  check('dragValue move keeps grab offset + snaps', mv.x === 12.5 && mv.y === 11 && mv.heading === 0.3);
  const mv2 = DR.dragValue({ x: 140, y: 0 }, { x: 140, y: 0 }, { x: 400, y: 0 }, { mode: 'move' });
  check('dragValue bounds', mv2.x === 150);
  const rt = DR.dragValue({ x: 0, y: 0, heading: 0 }, { x: 1, y: 0 }, { x: 0, y: 1 }, { mode: 'rotate' });
  check('dragValue rotate 90 deg', Math.abs(rt.heading - Math.PI / 2) < 1e-12 && rt.x === 0);
  const rt2 = DR.dragValue({ x: 0, y: 0, heading: 3 }, { x: 1, y: 0 }, { x: -1, y: 0.1 }, { mode: 'rotate', angleStep: 0 });
  check('dragValue rotate wraps', rt2.heading > -Math.PI && rt2.heading <= Math.PI);
  const hs = [{ id: 'a' }, { id: 'b', radiusPx: 40 }, { id: 'c' }];
  const pr = [{ x: 100, y: 100 }, { x: 200, y: 200 }, { x: 105, y: 100, visible: false }];
  check('pickHandle nearest', DR.pickHandle(hs, pr, 104, 100) === 0);
  check('pickHandle radius', DR.pickHandle(hs, pr, 230, 200) === 1 && DR.pickHandle(hs, pr, 160, 160) === -1);
  const ka = DR.keepApart({ x: 0, y: 0 }, { x: 1, y: 0 }, 5);
  check('keepApart', Math.abs(ka.x - 5) < 1e-12 && ka.y === 0);
  // model F6: lane ends stay >= 5 m apart AND inside the bounds
  const B = [-50, -50, 150, 110], inB = (q) => q.x >= B[0] && q.x <= B[2] && q.y >= B[1] && q.y <= B[3];
  for (const [o, q] of [[{ x: 148, y: 0 }, { x: 148, y: 0 }], [{ x: 149, y: 109 }, { x: 150, y: 110 }], [{ x: 150, y: 110 }, { x: 150, y: 110 }], [{ x: -50, y: -50 }, { x: -49, y: -50 }], [{ x: 10, y: 10 }, { x: 11, y: 10 }]]) {
    const r = DR.laneEnd(o, q, 5, B);
    check(`laneEnd ${JSON.stringify(o)} ${JSON.stringify(q)}`, inB(r) && Math.hypot(r.x - o.x, r.y - o.y) >= 5 - 1e-9, JSON.stringify(r));
  }
  const far = DR.laneEnd({ x: 0, y: 0 }, { x: 200, y: 0 }, 5, B);
  check('laneEnd clamps a far point', far.x === 150 && far.y === 0);
  check('wrapAngle range [-pi, pi)', DR.wrapAngle(Math.PI) === -Math.PI && Math.abs(DR.wrapAngle(-Math.PI) + Math.PI) < 1e-15);
  const nd = DR.toNdc(150, 50, { left: 100, top: 0, width: 100, height: 100 });
  check('toNdc', nd.x === 0 && nd.y === 0);
  const t3 = DR.simToThree(3, 4, 1), s3 = DR.threeToSim(t3);
  check('sim <-> three', t3.z === -4 && t3.y === 1 && s3.x === 3 && s3.y === 4);
}

// ------------------------------------------------------------------ 5. layout v2 (trees, anchor poles, v1 migration)
{
  const v1 = { schema: 1, kind: 'px3d-layout', scenario: 'crossing', props: [{ id: 'pickup-0', kind: 'pickup', x: 1, y: 2 }, { id: 'straw-0', kind: 'straw', x: 3, y: 4, scenario: 'panic_run' }, { id: 'old-tree', kind: 'tree', x: 0, y: 0 }, { id: 'anchor-A1', kind: 'anchor', x: 5, y: 5 }] };
  const m = LAY.migrateLayout(v1);
  check('migrate v1 -> v2 schema', m.schema === 2 && v1.schema === 1);
  check('migrate v1: prop without scenario gets the file scenario', m.props[0].scenario === 'crossing' && m.props[1].scenario === 'panic_run');
  check('migrate v1: tree / anchor entries dropped', m.props.length === 2);
  check('migrate leaves v2 alone', LAY.migrateLayout(m) === m);
  const r1 = LAY.validateLayout(v1);
  check('validateLayout migrates v1', r1.ok && r1.value.schema === 2 && r1.value.props.length === 2, r1.errors.join('; '));
  const v2 = { schema: 2, kind: 'px3d-layout', props: [{ id: 'tree-41', kind: 'tree', x: 12, y: 66, heading: 0.4, scenario: 'crossing' }, { id: 'anchor-A1', kind: 'anchor', x: 26, y: 8, scenario: 'three_tractors_map_anchored' }, { id: 'anchor-A3', kind: 'anchor', x: 51, y: 49, scenario: 'three_tractors_map_anchored' }] };
  const r2 = LAY.validateLayout(v2);
  check('layout v2 with trees + anchors valid', r2.ok, r2.errors.join('; '));
  for (const [n, p] of [['tree id', { id: 'tree-x', kind: 'tree', x: 0, y: 0 }], ['anchor id', { id: 'A1', kind: 'anchor', x: 0, y: 0 }], ['tree as pickup id', { id: 'pickup-0', kind: 'tree', x: 0, y: 0 }]]) check('layout v2 rejects ' + n, !LAY.validateLayout({ ...v2, props: [p] }).ok);
  check('layout rejects schema 3', !LAY.validateLayout({ ...v2, schema: 3 }).ok);
  check('anchorsFor map scene', JSON.stringify(LAY.anchorsFor(r2.value, 'three_tractors_map_anchored')) === JSON.stringify([{ id: 'A1', x: 26, y: 8 }, { id: 'A3', x: 51, y: 49 }]));
  check('anchorsFor other scene empty', LAY.anchorsFor(r2.value, 'crossing').length === 0);
  check('editKey empty for an untouched scene', LAY.editKey(r2.value, 'panic_run') === '');
  check('editKey names the moved objects', LAY.editKey(r2.value, 'crossing') === 'tree-41@12,66,0.4');
  check('storage key unchanged (v1 data migrates on load)', LAY.STORAGE_KEY === 'px3d.sandbox.layout.v1');
  // settings: hub health sources + anchors (mirror of tools/server.py)
  const okS = [{ base: 'crossing', worker: { health: { source: 'hub_snapshot', dev: 'arm-02' } } }, { base: 'crossing', worker: { health: { source: 'hub_recording', dev: 'arm-02', last_s: 60 } } }, { base: 'three_tractors_map', anchors: [{ id: 'A1', x: 26, y: 8 }] }];
  for (const [i, g] of okS.entries()) check('settings v2 valid #' + i, LAY.validateSettings(g).ok, LAY.validateSettings(g).errors.join('; '));
  const badS = [{ base: 'crossing', worker: { health: { source: 'hub_snapshot' } } }, { base: 'crossing', worker: { health: { source: 'hub_snapshot', dev: '../x' } } }, { base: 'crossing', worker: { health: { source: 'hub_snapshot', dev: 'a', last_s: 9 } } },
    { base: 'crossing', worker: { health: { source: 'hub_recording', dev: 'a', last_s: 1 } } }, { base: 'crossing', worker: { health: { source: 'mqtt', dev: 'a' } } }, { base: 'crossing', worker: { health: { preset: 'danger', dev: 'a' } } },
    { base: 'three_tractors_map', anchors: [{ id: 'A1', x: 999, y: 0 }] }, { base: 'three_tractors_map', anchors: [{ id: 'A1', x: 1, y: 1 }, { id: 'A1', x: 2, y: 2 }] }, { base: 'three_tractors_map', anchors: { A1: [1, 1] } }, { base: 'three_tractors_map', anchors: [{ id: 'A1', x: 1, y: 1, z: 0 }] }];
  for (const [i, b] of badS.entries()) check('settings v2 rejects #' + i + ' ' + JSON.stringify(b), !LAY.validateSettings(b).ok);
}

// ------------------------------------------------------------------ 6. panel: health source + live hub states (DOM stub)
{
  const pn = new PN.SandboxPanel({});
  pn.setBases({ bases: [{ key: 'crossing', title: 'c', duration: 32, tech: 'uwb_twr', variants: ['occluded'], machines: [{ kind: 'tractor', speed_kmh: 12, brake_decel: 2.5, receivers: 3, lane_start: [5, 30], lane_end: [95, 30], path_points: 2, load_length: 0 }], workers: [{ start: [45, 1.6], cross: [45, 30], walk_speed: 1.3, armband_side: 'left', height: 1.7 }] }] });
  // offline (file:// or no server): the hub section is disabled with the hint, Run is disabled
  pn.setOnline(false); pn.setHubAvailable(false, PN.HUB_OFFLINE_HINT);
  check('hub offline: Live hub button disabled', pn.segBtns.hub.disabled === true && pn.segBtns.hub.title === PN.HUB_OFFLINE_HINT);
  check('hub offline: section greyed + hint', pn.hubEl.classList.contains('off') && pn.hubHint.textContent === PN.HUB_OFFLINE_HINT);
  check('hub offline: hint visible outside the hub block (any mode)', pn.hubOffLine.textContent === PN.HUB_OFFLINE_HINT && !pn.hubOffLine.classList.contains('hide') && pn.healthMode === 'preset');
  check('hub offline: Run disabled', pn.btnRun.disabled === true);
  pn.setHealthMode('hub', { user: true });
  check('hub offline: picking Live hub does nothing', pn.healthMode === 'hub' ? pn.btnRun.disabled : true);
  pn.setHealthMode('preset');
  // online, hub not connected
  pn.setOnline(true); pn.setHubAvailable(true);
  check('hub online: Live hub enabled', !pn.segBtns.hub.disabled && !pn.hubEl.classList.contains('off'));
  check('hub online: offline hint line hidden', pn.hubOffLine.classList.contains('hide'));
  check('preset mode: hub block hidden', pn.hubEl.classList.contains('hide') && !pn.ctl.health.row.classList.contains('hide'));
  pn.setHealthMode('custom', { user: true });
  check('custom mode: custom rows shown', !pn.ctl.core.row.classList.contains('hide') && pn.ctl.health.inp.value === 'custom' && pn.settings().worker.health.preset === 'custom');
  pn.setHealthMode('hub', { user: true });
  check('hub mode: block shown, preset select hidden', !pn.hubEl.classList.contains('hide') && pn.ctl.health.row.classList.contains('hide') && pn.ctl.core.row.classList.contains('hide'));
  check('hub mode, not connected: Run + Live run disabled', pn.btnRun.disabled && pn.btnLive.disabled && pn.btnHubDis.disabled && !pn.btnHubConn.disabled);
  check('hub mode, not connected: no health sent', !(pn.settings().worker && pn.settings().worker.health));
  check('hub URL default', pn.hubUrl.value === 'http://127.0.0.1:8080');
  const st = { ok: true, session: true, connected: true, url: 'http://127.0.0.1:8080', msgs: 42, reconnects: 0, last_error: null, armbands: {
    'arm-03': { risk: 'ok', psi: 1.2, core: 37.2, hr: 92, state: 'working', fall: false, stale_s: null, stale: true, k_total: 1.6, reasons: ['stale'], state_full: { risk: 'ok', psi: 1.2, core: 37.2, stale_s: 1e9, state: 'working' } },
    'arm-02': { risk: 'warning', psi: 5.5, core: 38.6, hr: 131, state: 'working', fall: false, stale_s: 0.4, stale: false, k_total: 1.42, reasons: ['psi'], state_full: { t: 0, risk: 'warning', psi: 5.5, core: 38.6, core_var: 0.03, hr: 131, hr_ok: true, act_lvl: 'moderate', state: 'working', fall: false, alertness: null, stale_s: 0.4 } } } };
  pn.setHubStatus(st);
  check('hub status: arm-02 picked first', pn.hub.dev === 'arm-02');
  check('hub status: readout rows', pn.hubTable.innerHTML.includes('arm-02') && pn.hubTable.innerHTML.includes('risk warning') && pn.hubTable.innerHTML.includes('5.5'));
  check('hub status: stale armband labelled (short cell, unknown-health floor, never "worst-case")', pn.hubTable.innerHTML.includes('>STALE</span>') && pn.hubTable.innerHTML.includes('unknown-health floor') && !pn.hubTable.innerHTML.includes('worst-case'));
  check('hub status: line', pn.hubLine.textContent.includes('Connected to http://127.0.0.1:8080') && pn.hubLine.className.includes('ok'));
  check('hub connected: Run + Live run enabled', !pn.btnRun.disabled && !pn.btnLive.disabled && pn.btnLiveCancel.disabled);
  pn.setHubBusy(true);
  check('hub request in flight: Connect + Disconnect + URL locked', pn.btnHubConn.disabled && pn.btnHubDis.disabled && pn.hubUrl.disabled);
  pn.setHubBusy(false);
  check('hub request done: Connect + Disconnect back', !pn.btnHubConn.disabled && !pn.btnHubDis.disabled);
  pn.setResult({ metrics: { first_stop: 7.1, min_clearance: 3.2, collision: false }, meta: { workers: [{ id: 'worker-1', health_source: 'sandbox: hub snapshot of arm-02 at 09:49:46, frozen for the whole run: risk warning' }] }, sandbox: { worker_index: 0, result: {}, timing: { total_s: 1 } } });
  check('result card names the health source (hub snapshot, frozen)', pn.res.innerHTML.includes('<b>Health:</b> hub snapshot of arm-02 at 09:49:46, frozen'));
  pn.setResult(null);
  check('hub run source: snapshot', JSON.stringify(pn.settings().worker.health) === JSON.stringify({ source: 'hub_snapshot', dev: 'arm-02' }));
  pn.selHubSrc.value = 'rec120'; pn.selHubSrc.fire('change');
  check('hub run source: recording last 2 min', JSON.stringify(pn.settings().worker.health) === JSON.stringify({ source: 'hub_recording', dev: 'arm-02', last_s: 120 }));
  check('hub settings validate', LAY.validateSettings(pn.settings()).ok);
  const pi = pn.previewInputs();
  check('preview follows the live state', pi.health.hub === true && pi.health.state.psi === 5.5);
  pn.selDev.value = 'arm-03'; pn.selDev.fire('change');
  check('armband pick', pn.hub.dev === 'arm-03' && pn.previewInputs().health.state.stale_s === 1e9);
  check('stale armband picked: hint says unknown-health floor, not worst case', pn.hubHint.textContent.includes('unknown-health floor') && !pn.hubHint.textContent.includes('worst'), pn.hubHint.textContent);
  // live run: one at a time, progress + warnings
  let lr = null; pn.h.onLiveRun = (o) => { lr = o; };
  pn.selDev.value = 'arm-02'; pn.selDev.fire('change');
  pn.btnLive.fire('click');
  check('Live run sends settings without worker.health + dev + warn', lr && lr.dev === 'arm-02' && lr.warn === true && !(lr.settings.worker && lr.settings.worker.health) && lr.settings.base === 'crossing');
  pn.setLiveStatus({ ok: true, running: true, done: false, t: 7.3, duration: 32, cmds: { 'tractor-1': 'SLOW' }, warnings: { sent: 1, failed: 0 } });
  check('live running: Run, Live run, Connect locked; Cancel on', pn.btnRun.disabled && pn.btnLive.disabled && pn.btnHubConn.disabled && !pn.btnLiveCancel.disabled);
  check('live running: progress + cmd + buzz count', pn.liveLine.innerHTML.includes('<b>7.3</b> / 32') && pn.liveLine.innerHTML.includes('cmd SLOW') && pn.liveLine.innerHTML.includes('buzzes <b>1</b> sent'));
  pn.setLiveStatus({ ok: true, running: false, done: true, cancelled: true, t: 9.1, duration: 32, cmds: { 'tractor-1': 'STOP' }, warnings: { sent: 2, failed: 1 } });
  check('live done: cancelled + failed shown, buttons back', pn.liveLine.innerHTML.includes('cancelled') && pn.liveLine.innerHTML.includes('<b>1</b> failed') && !pn.btnRun.disabled && pn.btnLiveCancel.disabled);
  pn.setLiveStatus({ ok: true, none: true });
  check('live none: line cleared', pn.liveLine.innerHTML === '');
  // settings round trip with a hub source, then a plain file switches back to preset
  const rH = pn.applySettings({ base: 'crossing', worker: { health: { source: 'hub_recording', dev: 'arm-03', last_s: 600 } } });
  check('applySettings hub source', rH.ok && rH.ignored.length === 0 && pn.healthMode === 'hub' && JSON.stringify(pn.settings().worker.health) === JSON.stringify({ source: 'hub_recording', dev: 'arm-03', last_s: 600 }));
  const rP = pn.applySettings({ base: 'crossing', worker: { health: 'danger' } });
  check('applySettings preset leaves hub mode', rP.ok && pn.healthMode === 'preset' && pn.settings().worker.health === 'danger' && pn.hubEl.classList.contains('hide'));
  pn.setHubAvailable(false, PN.HUB_OFFLINE_HINT);
  const rO = pn.applySettings({ base: 'crossing', worker: { health: { source: 'hub_snapshot', dev: 'arm-02' } } });
  check('applySettings hub source offline: listed, not applied', rO.ok && rO.ignored.some((x) => x.includes('live hub')) && pn.healthMode !== 'hub');
  pn.setHubStatus({ ok: true, session: false, connected: false });
  check('disconnected: no armbands', pn.hubTable.innerHTML === '');
}

// ------------------------------------------------------------------ 7. drag trees + anchor poles (installSandbox on a stub app)
{
  const THREE = await imp('vendor/three.module.min.js');
  globalThis.location = { protocol: 'file:', search: '' };
  globalThis.requestAnimationFrame = () => 0; globalThis.cancelAnimationFrame = () => {};
  globalThis.window.addEventListener = () => {}; globalThis.window.removeEventListener = () => {};
  globalThis.localStorage = { _m: {}, getItem(k) { return this._m[k] ?? null; }, setItem(k, v) { this._m[k] = String(v); }, removeItem(k) { delete this._m[k]; } };
  const dyn = new THREE.Group();
  const dressing = new THREE.Group(); dressing.name = 'dressing'; dyn.add(dressing);
  for (const [k, x, y] of [['pickup', 31, 15], ['straw', -4, 60], ['straw', -8, 62]]) { const o = new THREE.Group(); o.userData.kind = k; o.position.set(x, 0, -y); dressing.add(o); }
  const anchorGroup = new THREE.Group(); anchorGroup.name = 'anchors'; dyn.add(anchorGroup);
  for (const [id, x, y] of [['A1', 30, 10], ['A2', 70, 10], ['A3', 50, 50]]) { const o = new THREE.Group(); o.userData.anchorId = id; o.position.set(x, 0, -y); anchorGroup.add(o); }
  const treeList = [{ sp: 'oak', x: 10, y: 66, rot: 0.2, s: 1, near: true }, { sp: 'palm', x: 400, y: 400, rot: 0, s: 1, near: true }, { sp: 'oak', x: 20, y: 70, rot: 0, s: 1, near: false }];
  for (const it of treeList) { it.hx = it.x; it.hy = it.y; it.hrot = it.rot; it.inst = [[null, 0]]; }
  const calls = { pose: [], ground: [] };
  const env = { dyn, anchorGroup, treeList, layout: { obstacles: [], sig: 'map' }, groundKey: '',
    setTreePose(k, x, y, r) { const it = treeList[k]; calls.pose.push([k, x, y, r]); it.x = x; it.y = y; it.rot = r; it.moved = x !== it.hx || y !== it.hy || r !== it.hrot; return true; },
    rebuildGround(key) { calls.ground.push(key); if (key === this.groundKey) return 0; this.groundKey = key; return 12; } };
  const app = { scene: new THREE.Scene(), camera: new THREE.PerspectiveCamera(), renderer: { domElement: Object.assign(stubEl('canvas'), { getBoundingClientRect: () => ({ left: 0, top: 0, width: 100, height: 100 }) }) },
    env, data: {}, key: 'three_tractors_map_anchored', views: [], director: { active: false, stop() {} }, hasScenario: () => true, setScenario() {}, loadRun() {}, playback: {} };
  localStorage.setItem(LAY.STORAGE_KEY, JSON.stringify({ schema: 1, kind: 'px3d-layout', scenario: 'crossing', props: [{ id: 'pickup-0', kind: 'pickup', x: 1, y: 2 }] }));
  const sb = IX.installSandbox(app, { force: true });
  check('install on stub app', !!sb);
  check('v1 layout in localStorage migrated on load', sb.layout().schema === 2 && sb.layout().props[0].scenario === 'crossing');
  check('env.onLayout hook set (no adapters)', typeof env.onLayout === 'function' && !('_buildDressing' in env));
  const ids = sb.sceneProps().map((p) => p.id);
  check('scene objects: props from userData.kind', ids.includes('pickup-0') && ids.includes('straw-1'));
  check('scene objects: anchor poles', ids.includes('anchor-A1') && ids.includes('anchor-A3'));
  check('scene objects: near trees in bounds only', ids.includes('tree-0') && !ids.includes('tree-1') && !ids.includes('tree-2'));
  check('hub offline hint from file://', sb.panel.segBtns.hub.disabled && sb.panel.hubHint.textContent.startsWith(PN.HUB_OFFLINE_HINT));
  check('Run disabled from file://', sb.panel.btnRun.disabled);
  sb.panel.setOpen(true); sb.panel.btnEdit.fire('click');
  const hs = sb.drag.o.getHandles();
  const ht = hs.find((h) => h.id === 'tree-0'), ha = hs.find((h) => h.id === 'anchor-A1');
  check('handles: tree rotatable, anchor not', ht && ht.rotatable === true && ha && ha.rotatable === false);
  // drag a tree: instance moved, saved per scene, ground re-planned with the edit key
  const nG0 = calls.ground.length;
  sb.drag.o.onChange({ kind: 'prop', id: 'tree-0', x: 14, y: 64, heading: 1.0, phase: 'move' });
  const nG = calls.ground.length;
  check('tree move: instance pose set, no ground work while moving', JSON.stringify(calls.pose.at(-1)) === JSON.stringify([0, 14, 64, 1.0]) && nG === nG0, nG + ' vs ' + nG0);
  sb.drag.o.onChange({ kind: 'prop', id: 'tree-0', x: 14, y: 64, heading: 1.0, phase: 'end' });
  const tp = sb.layout().props.find((p) => p.id === 'tree-0');
  check('tree drop: saved for this scene', tp && tp.kind === 'tree' && tp.scenario === 'three_tractors_map_anchored' && tp.x === 14);
  check('tree drop: ground rebuilt with the edit key', calls.ground.at(-1) === 'tree-0@14,64,1');
  // drag an anchor pole: heading kept, sent with Run of the anchored map only
  sb.drag.o.onChange({ kind: 'prop', id: 'anchor-A1', x: 26, y: 8, heading: 2.0, phase: 'end' });
  const a1 = anchorGroup.children[0];
  check('anchor drop: pole moved, not turned', a1.position.x === 26 && a1.position.z === -8 && a1.rotation.y === 0);
  check('anchor drop: in the layout', sb.layout().props.some((p) => p.id === 'anchor-A1' && p.kind === 'anchor' && p.heading === 0));
  check('anchor drop: ground key has both', calls.ground.at(-1).includes('anchor-A1@26,8,0') && calls.ground.at(-1).includes('tree-0@'));
  check('Run settings get anchors (anchored map)', JSON.stringify(sb.withAnchors({ base: 'three_tractors_map' }).anchors) === JSON.stringify([{ id: 'A1', x: 26, y: 8 }]));
  check('Run settings: relative map has none', !sb.withAnchors({ base: 'three_tractors_map', variant: { mode: 'relative' } }).anchors);
  check('Run settings: other base has none', !sb.withAnchors({ base: 'crossing' }).anchors);
  check('Run settings with anchors validate', LAY.validateSettings(sb.withAnchors({ base: 'three_tractors_map' })).ok);
  // a layout rebuild (scene switch) re-applies the saved places; another scene gets home places
  a1.position.x = 30; a1.position.z = -10;           // a rebuild puts the pole back at its export place
  env.onLayout(env.layout, true);
  check('rebuild: saved anchor place re-applied', a1.position.x === 26);
  app.key = 'crossing'; env.onLayout(env.layout, true);
  check('other scene: tree + anchor at home', treeList[0].x === 10 && treeList[0].rot === 0.2 && a1.position.x === 30);
  check('other scene: its saved prop applied, ground key', dressing.children[0].position.x === 1 && calls.ground.at(-1) === 'pickup-0@1,2,0');
  // presentation: everything at home, ground back to the layout's own plan
  app.key = 'three_tractors_map_anchored'; env.onLayout(env.layout, true);
  check('back: edits again', treeList[0].x === 14 && a1.position.x === 26);
  app.director.active = true; sb.syncDirector();
  check('presenting: trees + poles + props home, ground plan ""', treeList[0].x === 10 && a1.position.x === 30 && dressing.children[0].position.x === 31 && calls.ground.at(-1) === '');
  check('presenting: panel hidden', sb.panel.root.classList.contains('sbx-off'));
  app.director.active = false; sb.syncDirector();
  check('after presenting: edits back', treeList[0].x === 14 && a1.position.x === 26);
  // clear props of this scene
  sb.panel.h.onLayout('clear');
  check('clear: this scene home', treeList[0].x === 10 && a1.position.x === 30 && calls.ground.at(-1) === '' && !sb.withAnchors({ base: 'three_tractors_map' }).anchors);
  // F5: the panel's base follows the scene on screen while the panel is untouched
  const mB = (k) => ({ key: k, title: k, duration: 30, tech: 'uwb_twr', variants: k === 'three_tractors_map' ? ['mode'] : ['occluded'], machines: [{ kind: 'tractor', speed_kmh: 12, brake_decel: 2.5, receivers: 3, lane_start: [5, 30], lane_end: [95, 30], path_points: 2, load_length: 0 }], workers: [{ start: [45, 1.6], cross: k === 'crossing' ? [45, 30] : null, walk_speed: 1.3, armband_side: 'left', height: 1.7 }] });
  sb.panel.setOpen(true);
  sb.panel.setBases({ bases: [mB('crossing'), mB('three_tractors_map')] });
  sb.panel.selectBase('crossing');
  app.key = 'three_tractors_map_anchored'; sb.followScene();
  check('follow: map scene -> map base, anchored', sb.panel.base.key === 'three_tractors_map' && sb.panel.selVar.value === 'anchored');
  app.key = 'three_tractors_map_relative'; sb.followScene();
  check('follow: relative map variant', sb.panel.base.key === 'three_tractors_map' && sb.panel.selVar.value === 'relative' && sb.panel.settings().variant.mode === 'relative');
  app.key = 'sandbox'; sb.followScene();
  check('follow: a sandbox run on screen keeps the panel', sb.panel.base.key === 'three_tractors_map');
  app.key = 'crossing'; env.onLayout(env.layout, true);             // menu switch while the panel is open
  check('follow: via env.onLayout (Scenarios menu)', sb.panel.base.key === 'crossing');
  sb.panel.ctl.speed_kmh.inp.value = '20'; sb.panel.ctl.speed_kmh.inp.fire('input');
  app.key = 'three_tractors_map_anchored'; env.onLayout(env.layout, true);
  check('follow: an edited panel is left alone', sb.panel.base.key === 'crossing' && sb.panel.settings().machine.speed_kmh === 20);
  sb.drag.o.onChange({ kind: 'prop', id: 'anchor-A2', x: 66, y: 12, heading: 0, phase: 'end' });
  check('anchor moved while the panel base differs: status says how to run it', sb.panel.status.textContent.includes('pick the three-tractor map'), sb.panel.status.textContent);
  // the construction site (theme 'construction'): pre-computed, the panel keeps its base and says so;
  // LIVE DATA is off there without a usable server (file:// here: the file reason, as on the farm
  // scenes; 12c: with drive_bases and an older server without);
  // toSim never lands on it after a farm scene (app.defaultScenes minus the site)
  app.data.construction_site = { meta: { scenario_meta: { theme: 'construction' } } };
  const baseSite = sb.panel.base.key;
  app.key = 'construction_site'; sb.followScene();
  check('construction: panel base kept, status = the What-if note', sb.panel.base.key === baseSite && sb.panel.status.textContent === IX.WHATIF_SITE_NOTE, sb.panel.status.textContent);
  check('construction: the What-if note names LIVE DATA', IX.WHATIF_SITE_NOTE === 'This scene is pre-computed. What-if runs use the farm scenes; LIVE DATA drives a worker here.');
  check('construction opened as a file: LIVE DATA off with the file reason (not the site reason)', sb.mode.available().ok === false && sb.mode.available().kind === 'file', JSON.stringify(sb.mode.available()));
  app.director.active = true;
  check('construction: presenting does not report the site reason', sb.mode.available().kind !== 'construction');
  app.director.active = false;
  app.key = 'crossing'; sb.followScene();
  check('construction -> farm scene: the site note is cleared', sb.panel.status.textContent !== IX.WHATIF_SITE_NOTE, sb.panel.status.textContent);
  {
    const to = [], keep = { set: app.setScenario, has: app.hasScenario, base: sb.panel.base };
    app.setScenario = (k) => to.push(k);
    app.hasScenario = (k) => k === 'construction_site' || k === 'crossing';
    app.defaultScenes = ['construction_site', 'crossing'];
    sb.panel.base = null;
    sb.mode.toSim();
    check('toSim fallback: the default scenes minus the construction site', to[0] === 'crossing', to);
    app.setScenario = keep.set; app.hasScenario = keep.has; sb.panel.base = keep.base; delete app.defaultScenes;
  }
  delete app.data.construction_site;
  sb.dispose();
  check('dispose restores env.onLayout', env.onLayout === null);
  // F3: the stored layout's edited scenes get their edit masks drawn at install (then restored)
  const seen = [];
  const app2 = { ...app, key: 'three_tractors_map_anchored', frame() {}, lastT: 0, playback: { t: 3.5, playing: true, seek(t) { this.t = t; } },
    setScenario(k) { seen.push(k); app2.key = k; env.onLayout && env.onLayout(env.layout, true); return true; } };
  const sb2 = IX.installSandbox(app2, { force: true });
  check('warm-up: edited scenes visited, scene + time restored', sb2.warmed() >= 1 && seen[0] === 'crossing' && seen.at(-1) === 'three_tractors_map_anchored' && app2.key === 'three_tractors_map_anchored' && app2.playback.t === 3.5 && app2.playback.playing === true, JSON.stringify(seen));
  sb2.dispose();
}

// ------------------------------------------------------------------ 8. Timeline.append (live runs) + several falls
const TL = await imp('src/timeline.js');
{
  const mkMeta = () => ({ duration: 120, t0: 0.05, frame_dt: 0.05,
    workers: [{ id: 'w0', tag_side: 'left', height: 1.7, path: [[0, 10, 5]], fall: null }],
    vehicles: [{ id: 'tractor-1', kind: 'tractor', v_cruise: 3.3, receivers: [{ id: 'r0', idx: 0, x: 1.65, y: 0.9 }], path: [[0, 20], [90, 20]] }],
    receivers: [{ id: 'r0', vehicle: 0, x: 1.65, y: 0.9 }], bbox: [0, 0, 100, 60] });
  const mkFrame = (k) => ({ t: +(0.05 * (k + 1)).toFixed(2),
    w: [[10 + 0.065 * k, 5 + 0.03 * k + 0.01 * (k % 3), 0.3 + 0.01 * k, 1.3, 0, 0, 10.1, 5.1, k > 4 ? 1 : 0, 1 + 0.01 * k, 1, 0]],
    v: [[30 - 0.16 * k, 20 + 0.002 * k * k, Math.PI - 0.03 * k * (k % 2 ? 1 : -0.5), 3.3 - 0.1 * k, k > 5 ? 2 : k > 2 ? 1 : 0, k > 6 ? 2 : 0, 12 - 0.1 * k, k > 3 ? 9 - k : null, k > 2 ? 1 : 0, 0, 0, 14 - 0.2 * k, k > 2 ? 0 : -1]],
    ...(k % 2 ? { links: [[0, 0, 12.3, 0, 1]] } : {}) });
  const hrow = (t, fall) => [t, 'ok', 1.1, 37.2, 92, 'working', null, fall];
  const allFrames = Array.from({ length: 8 }, (_, k) => mkFrame(k));
  const ev0 = [[0.05, 'tractor-1', 'GO', 'baseline', 0]], ev1 = [[0.2, 'tractor-1', 'SLOW', 'r1', 1], [0.3, 'tractor-1', 'STOP', 'r2', 2]];
  const rs0 = [['baseline: no safety layer, vehicle keeps GO']], rs1 = [['range 10.0 m < slow 12 m'], ['range 8.0 m < S_p 9 m']];
  const live = new TL.Timeline({ meta: mkMeta(), frames: allFrames.slice(0, 3), events: ev0.slice(), reasons: rs0.slice(), health: { cols: [], workers: [[hrow(0.05, 0)]] } });
  check('append: Infinity firstStop before the STOP event', live.firstStop[0] === Infinity);
  const added = live.append({ frames: allFrames.slice(3), events: ev1, reasons: rs1, health: [[0, hrow(0.3, 1)]] });
  const fresh = new TL.Timeline({ meta: mkMeta(), frames: allFrames.slice(), events: [...ev0, ...ev1], reasons: [...rs0, ...rs1], health: { cols: [], workers: [[hrow(0.05, 0), hrow(0.3, 1)]] } });
  check('append: returns frames added, n / tEnd', added === 5 && live.n === 8 && Math.abs(live.tEnd - fresh.tEnd) < 1e-12 && live.duration === 120, `${added} ${live.n} ${live.tEnd}`);
  let maxD = 0;
  for (let k = 0; k < 8; k++) {
    maxD = Math.max(maxD, Math.abs(live.wDist[0][k] - fresh.wDist[0][k]), Math.abs(live.vDist[0][k] - fresh.vDist[0][k]), Math.abs(live.vRate[0][k] - fresh.vRate[0][k]));
  }
  check('append: wDist / vDist / vRate equal a fresh timeline (1e-9)', maxD < 1e-9, String(maxD));
  check('append: events / reasons / health appended', live.events.length === 3 && live.reasons.length === 3 && live.healthRows[0].length === 2 && live.reasonText(2)[0].startsWith('range 8.0'));
  check('append: firstStop updated', live.firstStop[0] === 0.3 && fresh.firstStop[0] === 0.3);
  let maxS = 0;
  for (const t of [0.05, 0.12, 0.23, 0.31, 0.38, 0.4, 0.5]) {
    const a = live.sample(t), aw = { ...a.workers[0], health: { ...a.workers[0].health } }, av = { ...a.vehicles[0] };
    const b = fresh.sample(t), bw = b.workers[0], bv = b.vehicles[0];
    for (const k of ['x', 'y', 'facing', 'speed', 'dist', 'kTotal']) maxS = Math.max(maxS, Math.abs(aw[k] - bw[k]));
    for (const k of ['x', 'y', 'heading', 'headingRate', 'v', 'dist', 'Sp']) maxS = Math.max(maxS, Math.abs(av[k] - bv[k]));
    if (aw.health.fall !== bw.health.fall || av.cmd !== bv.cmd || av.reasonIdx !== bv.reasonIdx || av.worst !== bv.worst) maxS = 1;
  }
  check('append: sample() equals the fresh timeline', maxS < 1e-9, String(maxS));
  check('append: frames are the data array (dict keeps growing)', live.frames === live.data.frames && live.data.frames.length === 8);
  check('append: nothing appended is a no-op', live.append({}) === 0 && live.n === 8);
  // capacity growth
  const big = Array.from({ length: 3000 }, (_, i) => mkFrame(8 + i));
  live.append({ frames: big });
  const ref = new TL.Timeline({ meta: mkMeta(), frames: live.frames.slice(), events: live.events.slice(), reasons: live.reasons.slice() });
  check('append: 3000 frames grow the tables', live.n === 3008 && live.wDist[0].length >= 3008 && live.vRate[0].length >= 3008);
  check('append: grown tables equal a fresh timeline', [7, 8, 9, 1500, 3006, 3007].every((k) => Math.abs(live.wDist[0][k] - ref.wDist[0][k]) < 1e-9 && Math.abs(live.vDist[0][k] - ref.vDist[0][k]) < 1e-9 && live.vRate[0][k] === ref.vRate[0][k]));
  check('append: locate reaches the new end', live.locate(live.tEnd)[0] === 3007);
  // several falls
  const F = [{ t: 1, duration: 0.8, dir: 0.5, dist: 0.4, tag_down: false, t_clear: 3 }, { t: 5, duration: 0.8, dir: 1, dist: 0.3, tag_down: true, t_clear: null }];
  const af = (t) => TL.activeFall(F, t);
  check('activeFall 0.5 none', af(0.5) === null);
  check('activeFall 1 first', af(1) === F[0]);
  check('activeFall 2.9 first', af(2.9) === F[0]);
  check('activeFall 3 cleared', af(3) === null);
  check('activeFall 5.1 second', af(5.1) === F[1]);
  check('activeFall 100 second (never cleared)', af(100) === F[1]);
  check('activeFall no list', TL.activeFall(null, 4) === null && TL.activeFall([], 4) === null);
  const m2 = mkMeta(); m2.workers[0].falls = [{ t: 0.1, duration: 0.8, dir: 1, dist: 0.3, tag_down: false, t_clear: 0.3 }];
  const tl2 = new TL.Timeline({ meta: m2, frames: allFrames.slice() });
  const s1 = tl2.sample(0.2);
  check('sample sets spec.fall from spec.falls', s1.workers[0].spec.fall === m2.workers[0].falls[0] && s1.workers[0].fallT > 0.1);
  const s2 = tl2.sample(0.35);
  check('sample clears spec.fall after t_clear', s2.workers[0].spec.fall === null && s2.workers[0].fallT === 0);
  const m3 = mkMeta(); m3.workers[0].fall = { t: 0.1, duration: 0.8, dir: 0, dist: 0.2, tag_down: false };
  const tl3 = new TL.Timeline({ meta: m3, frames: allFrames.slice() });
  check('old data without falls: spec.fall unchanged', tl3.sample(0.35).workers[0].spec.fall === m3.workers[0].fall);
}

// ------------------------------------------------------------------ 9. drive.js: keys, pad, camera basis, key capture, overlay
const DV = await imp('src/sandbox/drive.js');
{
  const near = (a, b, tol = 1e-9) => Array.isArray(a) && Array.isArray(b) && a.length === b.length && a.every((x, i) => Math.abs(x - b[i]) <= tol);
  const H = Math.SQRT1_2;
  check('keys W', near(DV.keysToVector(['w']), [0, 1]));
  check('keys W+D diagonal normalised', near(DV.keysToVector(new Set(['KeyW', 'KeyD'])), [H, H]));
  check('keys W+S cancel', near(DV.keysToVector(['w', 's']), [0, 0]));
  check('keys arrows up+left', near(DV.keysToVector(['ArrowUp', 'ArrowLeft']), [-H, H]));
  check('keys S back', near(DV.keysToVector(['KeyS']), [0, -1]) && near(DV.keysToVector(['ArrowDown']), [0, -1]));
  check('keys A+D cancel, D right', near(DV.keysToVector(['a', 'd']), [0, 0]) && near(DV.keysToVector(['ArrowRight']), [1, 0]));
  check('keys unknown ignored', near(DV.keysToVector(['x', 'KeyQ', 'Space']), [0, 0]) && near(DV.keysToVector(null), [0, 0]));
  check('driveKeyName: physical key first (Thai layout W)', DV.driveKeyName({ code: 'KeyW', key: 'ไ' }) === 'fwd');
  check('driveKeyName: key fallback', DV.driveKeyName({ key: 'd' }) === 'right' && DV.driveKeyName({ code: 'KeyQ', key: 'q' }) === null);
  check('isDriveKey: arrows yes, Ctrl+S / Alt+D no', DV.isDriveKey({ key: 'ArrowLeft', code: 'ArrowLeft' }) && !DV.isDriveKey({ code: 'KeyS', key: 's', ctrlKey: true }) && !DV.isDriveKey({ code: 'KeyD', key: 'd', altKey: true }) && !DV.isDriveKey({ code: 'Space', key: ' ' }));
  check('pad up = forward', near(DV.padToVector(0, -50, 50), [0, 1]));
  check('pad down = backward', near(DV.padToVector(0, 50, 50), [0, -1]));
  check('pad deadzone', near(DV.padToVector(3, 0, 50), [0, 0]) && near(DV.padToVector(0, -5.9, 50), [0, 0]));
  check('pad clamps at the rim', near(DV.padToVector(100, 0, 50), [1, 0]));
  check('pad half tilt', near(DV.padToVector(25, 0, 50), [(0.5 - 0.12) / 0.88, 0], 1e-12));
  let padMax = 0;
  for (let i = 0; i < 200; i++) { const v = DV.padToVector(Math.sin(i * 1.7) * 90, Math.cos(i * 2.3) * 90, 50); padMax = Math.max(padMax, Math.hypot(v[0], v[1])); }
  check('pad |v| <= 1', padMax <= 1 + 1e-12, String(padMax));
  check('pad bad radius', near(DV.padToVector(10, 10, 0), [0, 0]) && near(DV.padToVector(NaN, 1, 50), [0, 0]));
  const north = DV.groundBasis({ x: 0, y: -0.5, z: -0.866 }, { x: 0, y: 0.866, z: -0.5 });
  check('groundBasis: camera looking north', near(north.fwd, [0, 1], 1e-9) && near(north.right, [1, 0], 1e-9));
  const east = DV.groundBasis({ x: 0.95, y: -0.31, z: 0 }, null);
  check('groundBasis: camera looking east', near(east.fwd, [1, 0], 1e-9) && near(east.right, [0, -1], 1e-9));
  const top = DV.groundBasis({ x: 0, y: -1, z: 0 }, { x: 0, y: 0, z: -1 });
  check('groundBasis: top-down uses screen up (north)', near(top.fwd, [0, 1], 1e-9));
  const top2 = DV.groundBasis({ x: 0.05, y: -0.998, z: 0.02 }, { x: 1, y: 0.05, z: 0 });
  check('groundBasis: nearly top-down, screen up east', near(top2.fwd, [1, 0], 1e-9));
  check('groundBasis: fallback north', near(DV.groundBasis(null, null).fwd, [0, 1]) && near(DV.groundBasis({ x: 0, y: -1, z: 0 }, null).fwd, [0, 1]));
  check('toSimDir forward north', near(DV.toSimDir([0, 1], north), [0, 1], 1e-3));
  check('toSimDir right of north = east', near(DV.toSimDir([1, 0], north), [1, 0], 1e-3));
  check('toSimDir W+D facing east = south-east', near(DV.toSimDir([H, H], east), [H, -H], 1e-3));
  check('toSimDir zero -> null', DV.toSimDir([0, 0], north) === null && DV.toSimDir([0.0001, 0], north) === null);
  check('toSimDir clamps |dir| to 1', near(DV.toSimDir([2, 0], north), [1, 0], 1e-3));
  check('toSimDir keeps the magnitude (half tilt = half speed)', Math.abs(Math.hypot(...DV.toSimDir([0, 0.5], east)) - 0.5) < 1e-3);
  // key capture: capture phase, never in the constructor, skips text fields, blur clears
  const added = [], removed = [];
  const saveA = window.addEventListener, saveR = window.removeEventListener;
  window.addEventListener = (t, f, c) => added.push([t, f, c]); window.removeEventListener = (t, f, c) => removed.push([t, f, c]);
  let changes = 0;
  const kc = new DV.KeyCapture({ onChange: () => changes++ });
  check('KeyCapture binds nothing in the constructor', added.length === 0);
  check('KeyCapture install', kc.install() === true && added.some(([t, , c]) => t === 'keydown' && c === true) && added.some(([t, , c]) => t === 'keyup' && c === true) && added.some(([t]) => t === 'blur'));
  const fireK = (type, o) => { const e = { ...o, def: false, stopped: false, preventDefault() { this.def = true; }, stopImmediatePropagation() { this.stopped = true; } }; added.filter(([t]) => t === type).forEach(([, f]) => f(e)); return e; };
  const eW = fireK('keydown', { code: 'KeyW', key: 'w', target: { tagName: 'BODY' } });
  check('KeyCapture: W captured, propagation stopped', kc.keys.has('fwd') && eW.def && eW.stopped && changes === 1);
  const eL = fireK('keydown', { code: 'ArrowLeft', key: 'ArrowLeft', target: { tagName: 'CANVAS' } });
  check('KeyCapture: ArrowLeft never reaches the seek handler', eL.stopped && near(kc.vector(), [-H, H]));
  const eT = fireK('keydown', { code: 'KeyD', key: 'd', target: { tagName: 'INPUT', type: 'text' } });
  const eSel = fireK('keydown', { code: 'ArrowDown', key: 'ArrowDown', target: { tagName: 'SELECT' } });
  check('KeyCapture: text input / select keep their keys', !eT.stopped && !eSel.stopped && !kc.keys.has('right') && !kc.keys.has('back'));
  const eC = fireK('keydown', { code: 'KeyD', key: 'd', target: { tagName: 'INPUT', type: 'checkbox' } });
  check('KeyCapture: a focused checkbox does not block driving', eC.stopped && kc.keys.has('right'));
  const eCtl = fireK('keydown', { code: 'KeyS', key: 's', ctrlKey: true, target: { tagName: 'BODY' } });
  check('KeyCapture: Ctrl+S left to the browser', !eCtl.stopped && !kc.keys.has('back'));
  const eSp = fireK('keydown', { code: 'Space', key: ' ', target: { tagName: 'BODY' } });
  check('KeyCapture: Space not taken (play / pause)', !eSp.stopped);
  fireK('keyup', { code: 'KeyW', key: 'w', target: { tagName: 'BODY' } });
  check('KeyCapture: keyup releases', !kc.keys.has('fwd') && kc.keys.has('left'));
  added.filter(([t]) => t === 'blur').forEach(([, f]) => f({}));
  check('KeyCapture: window blur clears the keys (no stuck walk)', kc.keys.size === 0);
  kc.uninstall();
  check('KeyCapture uninstall removes the capture listeners', removed.some(([t, , c]) => t === 'keydown' && c === true) && removed.some(([t, , c]) => t === 'keyup' && c === true) && !kc.installed);
  window.addEventListener = saveA; window.removeEventListener = saveR;
  // overlay (DOM stub)
  let stops = 0, ovCh = 0;
  const ov = new DV.DriveOverlay({ onStop: () => stops++, onChange: () => ovCh++ });
  check('overlay builds nothing before show (ctrl still well formed)', ov.root === null && JSON.stringify(ov.ctrl(null)) === JSON.stringify({ dir: null, mode: 'keys', speed: null, fall_test: false }));
  ov.show('keys');
  check('overlay: the exact sentence', ov.simLine.textContent === 'Position is simulated; speed comes from the band.' && DV.DRIVE_SENTENCE === 'Position is simulated; speed comes from the band.');
  check('overlay: shown, keys mode, pad visible', ov.isShown() && ov.mode === 'keys' && !ov.pad.classList.contains('hide') && ov.pathEl.classList.contains('hide'));
  check('overlay: lag note', ov.lagEl.textContent === DV.DRIVE_LAG_NOTE && DV.DRIVE_LAG_NOTE.includes('2-6 s'));
  check('overlay ctrl: band speed, no fall', JSON.stringify(ov.ctrl([0.6, 0.8])) === JSON.stringify({ dir: [0.6, 0.8], mode: 'keys', speed: null, fall_test: false }));
  ov.chkManual.checked = true; ov.rngManual.value = '2.04'; ov.rngManual.fire('input');
  check('overlay ctrl: manual speed', ov.ctrl(null).speed === 2 && ovCh >= 1);
  ov.rngManual.value = '9'; check('overlay ctrl: manual speed capped at 2.5', ov.ctrl(null).speed === 2.5);
  ov.btnFall.fire('click');
  check('overlay ctrl: fall test on', ov.ctrl(null).fall_test === true);
  ov.btnFall.fire('click');
  check('overlay ctrl: fall test off', ov.ctrl(null).fall_test === false);
  ov.btnStop.fire('click');
  check('overlay Stop -> onStop', stops === 1);
  ov.pad.getBoundingClientRect = () => ({ left: 100, top: 100, width: 100, height: 100 });
  ov._padDown({ pointerId: 7, clientX: 150, clientY: 100 });
  check('overlay pad: up = forward', near(ov.padVector(), [0, 1], 1e-9));
  ov._padMove({ pointerId: 7, clientX: 400, clientY: 150 });
  check('overlay pad: beyond the rim clamps to 1', near(ov.padVector(), [1, 0], 1e-9));
  ov._padMove({ pointerId: 8, clientX: 150, clientY: 200 });
  check('overlay pad: other pointers ignored', near(ov.padVector(), [1, 0], 1e-9));
  ov._padUp({ pointerId: 7 });
  check('overlay pad: release = no direction', ov.padVector() === null);
  ov.btnPath.fire('click');
  check('overlay path mode: pad hidden, path text, dir null', ov.mode === 'path' && ov.pad.classList.contains('hide') && !ov.pathEl.classList.contains('hide') && ov.ctrl([1, 0]).dir === null && ov.ctrl([1, 0]).mode === 'path');
  ov._padDown({ pointerId: 9, clientX: 150, clientY: 100 });
  check('overlay path mode: pad does nothing', ov.padVector() === null);
  ov.update({ dev: 'arm-fab0', mode: 'path', speed: 1.27, target: 1.3, source: 'band', act: 0.051, act_est: 0.083, act_lvl: 'light', band_state: 'working', band_age_s: 1.2, fall_st: 'countdown', fall_left_s: 12, fallen: true, fall_test: false, path_s: 12.4, path_len: 41 },
    { running: true, t: 12.34, duration: 120, cmds: { 'tractor-1': 'SLOW' }, warnings: { sent: 1, failed: 0 } });
  check('overlay update: speed, source, band line', ov.speedEl.textContent === '1.3' && ov.srcEl.textContent.includes('activity') && ov.bandEl.textContent.includes('act 0.051 g') && ov.bandEl.textContent.includes('trend 0.083') && ov.bandEl.textContent.includes('light') && ov.bandEl.textContent.includes('1.2 s ago'));
  check('overlay update: fallen + fall_st countdown', ov.fallEl.textContent.startsWith('FALLEN') && ov.fallEl.textContent.includes('countdown 12 s') && ov.fallEl.classList.contains('down'));
  check('overlay update: run line + path progress', ov.runEl.textContent.includes('12.3 / 120 s') && ov.runEl.textContent.includes('SLOW') && ov.pathEl.textContent.includes('12 / 41 m'));
  ov.update({ speed: 0, source: 'stale', act: null, band_age_s: null, fallen: false }, null);
  check('overlay update: stale + no data, fall cleared', ov.srcEl.textContent.includes('stale') && ov.bandEl.textContent.includes('no data') && !ov.fallEl.classList.contains('down'));
  // the 2026-12-16 band fields: fall_st / fall_left_s, demo, task, check (server band_info)
  check('demoText: off', DV.demoText(null) === '' && DV.demoText(undefined) === '' && DV.demoText([]) === '' && DV.demoText('on') === '');
  check('demoText: the card label', DV.demoText({ left_s: 742, sim: ['hr', 'skin', 'core'], scn: ['fever', 'heatstroke'] }) === 'band demo: fever, heatstroke (sim hr, skin, core) 742 s left');
  check('demoText: no scenario / unknown left / junk entries', DV.demoText({ left_s: null, sim: ['core', 5], scn: [] }) === 'band demo: no scenario (sim core)' && DV.demoText({ sim: 'hr', scn: null }) === 'band demo: no scenario (sim no field)');
  check('fallText: none / null / countdown / help', DV.fallText({ fall_st: 'none', fall_left_s: null }) === 'fall: none' && DV.fallText({ fall_st: null }) === 'fall: -' && DV.fallText(null) === 'fall: -'
    && DV.fallText({ fall_st: 'countdown', fall_left_s: 7 }) === 'fall: countdown 7 s' && DV.fallText({ fall_st: 'help', fall_left_s: null }) === 'fall: help (help alarm raised)');
  check('fallText: check is not fallen', DV.fallText({ fall_st: 'check', fall_left_s: 4 }).startsWith('fall: check 4 s') && DV.fallText({ fall_st: 'check', fall_left_s: 4 }).includes('NOT fallen'));
  check('taskText / checkText', DV.taskText('walking') === 'task: walking (experimental, display only)' && DV.taskText(null) === 'task: - (experimental, display only)'
    && DV.checkText([]) === '' && DV.checkText(null) === '' && DV.checkText(['hr_stuck', 'imu_stuck']) === 'sensor check: hr_stuck, imu_stuck');
  ov.update({ dev: 'arm-fab0', speed: 1.0, source: 'manual', act: 0.1, band_age_s: 0.4, fallen: false, fall_st: 'check', fall_left_s: 3,
    demo: { left_s: 742, sim: ['hr', 'skin', 'core'], scn: ['fever', 'heatstroke'] }, task: 'still', check: ['imu_stuck'], x_future: { a: 1 } }, null);
  check('overlay: check is not FALLEN', ov.fallEl.textContent.startsWith('fall: check 3 s') && !ov.fallEl.classList.contains('down'));
  check('overlay: demo label shown', ov.demoEl.textContent === 'band demo: fever, heatstroke (sim hr, skin, core) 742 s left' && !ov.demoEl.classList.contains('hide'));
  check('overlay: task (experimental) + check flags', ov.taskEl.textContent === 'task: still (experimental, display only)' && ov.checkEl.textContent === 'sensor check: imu_stuck' && !ov.checkEl.classList.contains('hide'));
  ov.update({ dev: 'arm-fab0', speed: 0, source: 'fallen', fallen: true, fall_test: false, fall_st: 'countdown', fall_left_s: 7, demo: null, task: null, check: [] }, null);
  check('overlay: countdown 7 s, FALLEN (band)', ov.fallEl.textContent === 'FALLEN (band) · fall: countdown 7 s' && ov.fallEl.classList.contains('down'));
  check('overlay: demo off hides the label, no check flags', ov.demoEl.textContent === '' && ov.demoEl.classList.contains('hide') && ov.checkEl.classList.contains('hide') && ov.taskEl.textContent.startsWith('task: -'));
  ov.update({ dev: 'arm-fab0', speed: 0, source: 'fallen', fallen: true, fall_st: 'help', fall_left_s: null }, null);
  check('overlay: help stays FALLEN', ov.fallEl.textContent === 'FALLEN (band) · fall: help (help alarm raised)' && ov.fallEl.classList.contains('down'));
  ov.show('keys');
  check('overlay show: band lines reset', ov.demoEl.textContent === '' && ov.demoEl.classList.contains('hide') && ov.taskEl.textContent === '' && ov.checkEl.classList.contains('hide'));
  ov.hide();
  check('overlay hide', !ov.isShown());
  ov.dispose();
  check('overlay dispose', ov.root === null);
}

// ------------------------------------------------------------------ 10. panel: "Drive with band (live)" block
{
  const pn = new PN.SandboxPanel({});
  pn.setBases({ bases: [{ key: 'crossing', title: 'c', duration: 32, tech: 'uwb_twr', variants: ['occluded'], machines: [{ kind: 'tractor', speed_kmh: 12, brake_decel: 2.5, receivers: 3, lane_start: [5, 30], lane_end: [95, 30], path_points: 2, load_length: 0 }],
    workers: [{ id: 'arm-02', start: [45, 1.6], cross: [45, 30], walk_speed: 1.3, armband_side: 'left', height: 1.7 }, { id: 'arm-03', start: [60, 2], cross: null, walk_speed: 1.1, armband_side: 'right', height: 1.8 }] }] });
  check('drive block hidden before the server says drive', pn.driveEl.classList.contains('hide'));
  pn.setOnline(true); pn.setHubAvailable(true);
  check('drive: old server -> hint, block hidden', pn.driveEl.classList.contains('hide') && !pn.driveOff.classList.contains('hide') && pn.driveOff.textContent === PN.DRIVE_OFF_HINT);
  pn.setDriveAvailable(true);
  check('drive: available -> block shown, hint hidden', !pn.driveEl.classList.contains('hide') && pn.driveOff.classList.contains('hide'));
  check('drive: disabled until connected + armband', pn.btnDrive.disabled === true);
  check('drive: the exact sentence in the panel', pn.driveHint.textContent === 'Position is simulated; speed comes from the band.');
  check('drive: lag note in the panel', pn.driveLag.textContent.includes('2-6 s'));
  check('drive: worker options "<i>: <id>"', pn.selDriveWorker.innerHTML.includes('>0: arm-02<') && pn.selDriveWorker.innerHTML.includes('>1: arm-03<'));
  check('drive: mode options', pn.selDriveMode.innerHTML.includes('Keys / pad (WASD, arrows)') && pn.selDriveMode.innerHTML.includes('Follow the scenario walk (start -&gt; crossing point -&gt; beyond)') && pn.selDriveMode.value === 'keys');
  pn.setHealthMode('hub', { user: true });
  pn.setHubStatus({ ok: true, session: true, connected: true, url: 'http://127.0.0.1:8081', msgs: 5, armbands: { 'arm-fab0': { risk: 'ok', stale: false, stale_s: 0.5, state_full: { risk: 'ok' } } } });
  check('hub table: no band block (older server) -> no DEMO tag', !pn.hubTable.innerHTML.includes('DEMO'));
  pn.setHubStatus({ ok: true, session: true, connected: true, url: 'http://127.0.0.1:8081', msgs: 6, armbands: { 'arm-fab0': { risk: 'warning', psi: 4.1, core: 38.41, hr: 131, k_total: 1.2, stale: false, stale_s: 0.5, fall: false, state_full: { risk: 'warning' },
    band: { demo: { left_s: 742, sim: ['hr', 'skin', 'core'], scn: ['fever'] }, task: 'walking', check: [], fall_st: 'check', fall_left_s: 3, x_future: 1 } } } });
  check('hub table: band in demo mode -> DEMO tag + hint', pn.hubTable.innerHTML.includes('>DEMO<') && pn.hubTable.innerHTML.includes('band demo: fever (sim hr, skin, core) 742 s left') && pn.hubHint.textContent.includes('band demo: fever') && pn.hubHint.textContent.includes('not from a measurement'));
  pn.setLiveStatus({ running: true, t: 3, duration: 120, cmds: {}, drive: { worker: 'arm-02', speed: 1.1, source: 'band', act: 0.1, fallen: false, demo: { left_s: 700, sim: ['core'], scn: [] } } });
  check('panel live line: band DEMO', pn.liveLine.innerHTML.includes('band DEMO'));
  pn.setLiveStatus(null);
  pn.setHubStatus({ ok: true, session: true, connected: true, url: 'http://127.0.0.1:8081', msgs: 7, armbands: { 'arm-fab0': { risk: 'ok', stale: false, stale_s: 0.5, state_full: { risk: 'ok' }, band: { demo: null, task: null, check: null, fall_st: null, fall_left_s: null } } } });
  check('hub table: demo off -> no DEMO tag', !pn.hubTable.innerHTML.includes('DEMO') && !pn.hubHint.textContent.includes('band demo'));
  check('drive: enabled when connected with an armband', pn.btnDrive.disabled === false && pn.hub.dev === 'arm-fab0');
  let dr = null; pn.h.onDriveRun = (o) => { dr = o; };
  // edits a driven worker must not carry: scripted health / sprint / fall / timing
  pn.ctl.sprint_t.inp.value = '5'; pn.ctl.sprint_t.inp.fire('change');
  pn.ctl.fall_t.inp.value = '9'; pn.ctl.fall_t.inp.fire('change');
  pn.ctl.timing.inp.value = 'keep'; pn.ctl.timing.inp.fire('change');
  pn.ctl.walk_speed.inp.value = '1.6'; pn.ctl.walk_speed.inp.fire('input');
  pn.setPoint('start', [44, 3]);
  pn.btnDrive.fire('click');
  const w0 = dr && dr.settings.worker;
  check('drive click: worker 0 payload', dr && w0.index === 0 && !('health' in w0) && !('sprint' in w0) && !('fall' in w0) && !('timing' in w0) && JSON.stringify(w0.start) === '[44,3]' && w0.walk_speed === 1.6, JSON.stringify(dr));
  check('drive click: dev, warn, mode, follow', dr.dev === 'arm-fab0' && dr.warn === true && JSON.stringify(dr.drive) === '{"mode":"keys"}' && dr.follow === true);
  check('drive click: settings validate', LAY.validateSettings(dr.settings).ok, LAY.validateSettings(dr.settings).errors.join('; '));
  pn.selDriveWorker.value = '1'; pn.selDriveMode.value = 'path'; pn.chkDriveFollow.checked = false;
  pn.btnDrive.fire('click');
  const w1 = dr.settings.worker;
  check('drive click: worker 1 drops the worker-0 edits', w1.index === 1 && !('start' in w1) && !('walk_speed' in w1) && !('cross' in w1) && !('sprint' in w1) && !('fall' in w1), JSON.stringify(w1));
  check('drive click: path mode, no follow', dr.drive.mode === 'path' && dr.follow === false);
  check('Run / Live run settings unchanged (no worker.index)', !('index' in (pn.settings().worker || {})) && pn.settings().worker.sprint.t === 5);
  // driveRequest (LIVE DATA builds the same payload without touching the panel's controls)
  const deep = (o) => JSON.stringify(o, (k, v) => (v && typeof v === 'object' && !Array.isArray(v) ? Object.fromEntries(Object.entries(v).sort()) : v));
  pn.selDriveWorker.value = '0'; pn.selDriveMode.value = 'path'; pn.chkDriveFollow.checked = true; pn.chkWarn.checked = true;
  const ret = pn._driveClick();
  const req = pn.driveRequest({ dev: 'arm-fab0', mode: 'path', follow: true, warn: true, workerIndex: 0 });
  check('driveRequest == what Drive with band sends (same controls)', deep(req) === deep(dr), deep(req) + ' vs ' + deep(dr));
  check('driveRequest leaves the controls alone', pn.selDriveWorker.value === '0' && pn.selDriveMode.value === 'path' && pn.chkDriveFollow.checked === true);
  check('driveRequest worker 9 clamped to the last worker, keys mode by default', (() => { const q = pn.driveRequest({ dev: 'arm-fab0', workerIndex: 9 }); return q.settings.worker.index === 1 && q.drive.mode === 'keys' && q.follow === true && q.warn === true && !('start' in q.settings.worker); })());
  pn.h.onDriveRun = () => 'sent';
  check('_driveClick returns onDriveRun\'s value', pn._driveClick() === 'sent' && ret === undefined);
  const pnU = new PN.SandboxPanel({});
  pnU.setBases({ bases: [{ key: 'crossing', title: 'c', duration: 32, tech: 'uwb_twr', variants: ['occluded'], machines: [{ kind: 'tractor', speed_kmh: 12, brake_decel: 2.5, receivers: 3, lane_start: [5, 30], lane_end: [95, 30], path_points: 2, load_length: 0 }], workers: [{ id: 'w', start: [45, 1.6], cross: [45, 30], walk_speed: 1.3, armband_side: 'left', height: 1.7 }] }] });
  const qU = pnU.driveRequest({ dev: 'arm-fab0', mode: 'path', follow: true, warn: true, workerIndex: 0 });
  check('driveRequest on an untouched panel', deep(qU.settings) === deep({ schema: 1, base: 'crossing', safety: true, seed: 0, worker: { index: 0 } }) && qU.dev === 'arm-fab0' && deep(qU.drive) === '{"mode":"path"}', deep(qU));
  check('driveRequest settings validate', LAY.validateSettings(qU.settings).ok, LAY.validateSettings(qU.settings).errors.join('; '));
  check('driveRequest on an untouched panel leaves health preset', pnU.healthMode === 'preset' && pnU.touched.size === 0);
  pnU.setHubStatus({ ok: true, session: true, connected: true, url: 'http://127.0.0.1:9001', msgs: 1, armbands: { 'arm-02': { stale: false, stale_s: 0.4, sim: true }, 'arm-fab0': { stale: false, stale_s: 0.5, sim: false } } });
  check('selectArmband: picks a listed band', pnU.hub.dev === 'arm-02' && pnU.selectArmband('arm-fab0') === true && pnU.hub.dev === 'arm-fab0');
  check('selectArmband: unknown dev changes nothing', pnU.selectArmband('arm-99') === false && pnU.selectArmband(null) === false && pnU.hub.dev === 'arm-fab0');
  pn.setLiveStatus({ ok: true, running: true, done: false, t: 4.2, duration: 120, dev: 'arm-fab0', cmds: { 'tractor-1': 'GO' }, warnings: { sent: 0, failed: 0 }, drive: { worker_index: 0, worker: 'arm-02', speed: 1.27, source: 'band', act: 0.05, fallen: false } });
  check('drive running: button locked, status shows the drive', pn.btnDrive.disabled && pn.liveLine.innerHTML.startsWith('Drive <b>4.2</b> / 120 s') && pn.liveLine.innerHTML.includes('<b>1.3</b> m/s (band, act 0.050 g)'), pn.liveLine.innerHTML);
  pn.setLiveStatus({ ok: true, none: true });
  check('drive done: button back', !pn.btnDrive.disabled);
  pn.setBases({ bases: [{ key: 'crossing', title: 'c', duration: 32, tech: 'uwb_twr', variants: [], machines: [{ kind: 'tractor', speed_kmh: 12, brake_decel: 2.5, receivers: 3, lane_start: [5, 30], lane_end: [95, 30], path_points: 2, load_length: 0 }], workers: [{ id: 'solo', start: [45, 1.6], cross: [45, 30], walk_speed: 1.3, armband_side: 'left', height: 1.7 }] }] });
  check('drive: worker options follow the base', pn.selDriveWorker.innerHTML.includes('>0: solo<') && !pn.selDriveWorker.innerHTML.includes('arm-03') && pn.selDriveWorker.value === '0');
  pn.setDriveAvailable(false);
  check('drive: unavailable again hides the block', pn.driveEl.classList.contains('hide') && pn.btnDrive.disabled);
}

// ------------------------------------------------------------------ 11. live.js: reply -> run dict, cursors, the live view loop
const LV = await imp('src/sandbox/live.js');
{
  const meta = () => ({ key: 'sandbox', title: 'Drive with band: c', live: true, n_frames: null, duration: 120, t0: 0.05, frame_dt: 0.05, bbox: [0, 0, 100, 60],
    workers: [{ id: 'arm-02', tag_side: 'left', height: 1.7, path: [[0, 45, 2], [22, 45, 30]], fall: null, falls: [] }, { id: 'arm-03', tag_side: 'left', height: 1.7, path: [[0, 60, 2]], fall: { t: 50, duration: 0.8, dir: 0, dist: 0.3, tag_down: false } }],
    vehicles: [{ id: 'tractor-1', kind: 'tractor', v_cruise: 3.3, receivers: [{ id: 'r0', idx: 0, x: 1.65, y: 0.9 }], path: [[5, 30], [95, 30]] }],
    receivers: [{ id: 'r0', vehicle: 0, x: 1.65, y: 0.9 }], drive: { worker_index: 0, mode: 'keys', path: [[45, 2], [45, 30]] } });
  const fr = (k) => ({ t: +(0.05 * (k + 1)).toFixed(2), w: [[45, 2 + 0.065 * k, 1.57, 1.3, 0, 0, 44.8, 2, 0, 1, 1, 0], [60, 2, 0, 0, 0, 0, 60, 2, 0, 1, 1, 0]], v: [[5 + 0.16 * k, 30, 0, 3.3, 0, 0, 12, null, 0, 0, 0, null, -1]] });
  const hc = ['t', 'risk', 'psi', 'core', 'hr', 'state', 'alertness', 'fall'];
  const st = (o) => ({ ok: true, running: true, done: false, t: 0.15, duration: 120, dev: 'arm-fab0', cmds: { 'tractor-1': 'GO' }, warnings: { sent: 0, failed: 0 }, run_id: 'abc', n_frames: 3, drive: { worker_index: 0, speed: 0 }, ...o });
  const r1 = { ok: true, run_id: 'abc', running: true, done: false, status: st({}), k0: 0, n: 3, frames: [fr(0), fr(1), fr(2)],
    events_from: 0, events: [[0.05, 'tractor-1', 'GO', 'baseline', 0]], reasons_from: 0, reasons: [['baseline: no safety layer, vehicle keeps GO']],
    health_from: 0, health: [[0, [0.05, 'ok', 1, 37, 90, 'working', null, 0]], [1, [0.05, 'ok', 1, 37, 90, 'working', null, 0]]],
    falls: [{ worker: 0, t: 0.12, duration: 0.8, dir: 1.57, dist: 0.4, tag_down: false, t_clear: null, source: 'band' }, { worker: 7, t: 1 }, { worker: 0, t: NaN }],
    drive: { worker_index: 0, worker: 'arm-02', dev: 'arm-fab0', mode: 'keys', speed: 0, source: 'no_dir' }, meta: meta(), metrics: { min_pair: ['tractor-1', 'arm-02'] }, health_cols: hc };
  const d = LV.buildLiveDict(r1, r1.frames.slice());
  check('buildLiveDict: meta / frames / events / reasons', d.meta === r1.meta && d.frames.length === 3 && d.events.length === 1 && d.events !== r1.events && d.reasons[0][0].startsWith('baseline') && d.metrics.min_pair[1] === 'arm-02');
  check('buildLiveDict: health per worker', JSON.stringify(d.health.cols) === JSON.stringify(hc) && d.health.workers.length === 2 && d.health.workers[0].length === 1 && d.health.workers[1].length === 1);
  check('buildLiveDict: falls into meta.workers[j].falls (bad entries dropped)', d.meta.workers[0].falls.length === 1 && d.meta.workers[0].falls[0].t_clear === null && !('worker' in d.meta.workers[0].falls[0]) && !('source' in d.meta.workers[0].falls[0]));
  check('buildLiveDict: another worker keeps its scripted fall', !('falls' in d.meta.workers[1]) && d.meta.workers[1].fall.t === 50);
  const tl = new TL.Timeline(d);
  check('live dict is a Timeline', tl.n === 3 && tl.duration === 120 && tl.sample(0.5).workers[0].spec.fall === d.meta.workers[0].falls[0]);
  const c1 = LV.nextCursor(LV.emptyCursor(), r1);
  check('nextCursor first reply', JSON.stringify(c1) === JSON.stringify({ run_id: 'abc', since: 3, events_from: 1, reasons_from: 1, health_from: 2, meta: false }), JSON.stringify(c1));
  const r2 = { ok: true, run_id: 'abc', k0: 3, n: 5, frames: [fr(3), fr(4)], events_from: 1, events: [], reasons_from: 1, reasons: [['r']], health_from: 2, health: [[0, [0.2, 'ok', 1, 37, 90, 'working', null, 1]]], falls: [] };
  const c2 = LV.nextCursor(c1, r2);
  check('nextCursor paging', c2.since === 5 && c2.events_from === 1 && c2.reasons_from === 2 && c2.health_from === 3 && c2.meta === false && c2.run_id === 'abc');
  const c3 = LV.nextCursor(c2, { ...r2, run_id: 'xyz' });
  check('nextCursor: run_id change resets every cursor + asks for meta', c3.reset === true && c3.run_id === 'xyz' && c3.since === 0 && c3.events_from === 0 && c3.reasons_from === 0 && c3.health_from === 0 && c3.meta === true);
  check('nextCursor: none keeps the cursor', JSON.stringify(LV.nextCursor(c2, { ok: true, none: true })) === JSON.stringify(c2));
  check('nextCursor: meta stays wanted until a reply has it', LV.nextCursor(LV.emptyCursor(), { run_id: 'a', k0: 0, frames: [] }).meta === true);
  check('applyFalls: unchanged list -> false', LV.applyFalls(d.meta, r1.falls) === false);
  check('applyFalls: clear -> true + t_clear', LV.applyFalls(d.meta, [{ ...r1.falls[0], t_clear: 3.2 }]) === true && d.meta.workers[0].falls[0].t_clear === 3.2);
  check('fallsByWorker drops junk', LV.fallsByWorker([null, { worker: 'x', t: 1 }, { worker: 0, t: 'a' }, { worker: 0, t: 2 }], 1)[0].length === 1);

  // the live view loop on a stub app (no timers: polls are run by hand)
  const mkApp = () => {
    const app = { data: {}, views: [], playback: new TL.Playback(), deterministic: true, director: { active: false, stop() {} }, cams: [], marks: 0, loads: [],
      loadRun(dd, key, opts) { this.loads.push([key, opts]); this.data[key] = dd; const t = new TL.Timeline(dd); this.views = [{ data: dd, timeline: t, focusW: 0 }]; this.playback.seek(0); this.playback.setRange(0, t.duration); return true; },
      setCam(c) { this.cams.push(c); }, hud: { refreshEvents() { app.marks++; } } };
    app.playback.speed = 0.5;
    return app;
  };
  const app = mkApp();
  const queue = [], bodies = [];
  const post = async (pth, body) => { bodies.push([pth, JSON.parse(JSON.stringify(body))]); const r = queue.shift(); if (r instanceof Error) throw r; return r; };
  const calls = { show: [], hide: 0, upd: 0, install: 0, uninstall: 0, done: [], status: [], live: [] };
  const overlay = { show: (m) => calls.show.push(m), hide: () => calls.hide++, update: () => calls.upd++ };
  const keys = { install: () => calls.install++, uninstall: () => calls.uninstall++ };
  const panelStub = { setLiveStatus: (s) => calls.live.push(s) };
  let tNow = 1000;
  const lv = new LV.LiveView({ app, post, overlay, keys, panel: panelStub, getCtrl: () => ({ dir: [0, 1], mode: 'keys', speed: null, fall_test: false }),
    onDone: (s, o) => calls.done.push([s, o]), onStatus: (s, e) => calls.status.push([s, e]), applyVariants: (dd) => { dd.meta.workers[0].variant = 'worker_b'; },
    setTimeout: () => 1, clearTimeout: () => {}, now: () => tNow });
  document.body.classList.remove('sbx-drive');
  lv.start({ workerIndex: 0, mode: 'keys', follow: true, drive: true });
  check('LiveView start: drive UI on', lv.active && calls.show[0] === 'keys' && calls.install === 1 && document.body.classList.contains('sbx-drive'));
  queue.push({ ok: true, status: 200, json: { ok: true, run_id: 'abc', running: true, done: false, status: st({ t: 0 }), k0: 0, n: 0, frames: [], events_from: 0, events: [], reasons_from: 0, reasons: [], health_from: 0, health: [], falls: [], drive: null, meta: meta() } });
  await lv._poll();
  check('LiveView: header without frames waits (no load, cursor kept)', app.loads.length === 0 && lv.cur.since === 0 && lv.cur.meta === true && lv.cur.run_id === 'abc');
  check('LiveView: first post asks for meta, carries ctrl', bodies[0][0] === '/api/hub/live_frames' && bodies[0][1].meta === true && bodies[0][1].since === 0 && JSON.stringify(bodies[0][1].ctrl) === JSON.stringify({ dir: [0, 1], mode: 'keys', speed: null, fall_test: false }));
  const r1b = JSON.parse(JSON.stringify({ ...r1, meta: meta() }));
  queue.push({ ok: true, status: 200, json: r1b });
  await lv._poll();
  const v0 = app.views[0];
  check('LiveView: first frames -> loadRun once, live layout', app.loads.length === 1 && app.loads[0][0] === 'sandbox' && app.loads[0][1].live === true && app.data.sandbox.frames.length === 3);
  check('LiveView: variants applied, focus = driven worker, follow cam', app.data.sandbox.meta.workers[0].variant === 'worker_b' && v0.focusW === 0 && app.cams[0] === 'follow');
  check('LiveView: playback live (no loop, 1x, playing, at the lagged edge)', app.playback.loop === false && app.playback.speed === 1 && app.playback.playing === true && app.deterministic === false && Math.abs(app.playback.tMax - 0.05) < 1e-9);
  check('LiveView: status + overlay + panel each reply', calls.upd === 2 && calls.live.length === 2 && calls.status.length === 2);
  const many = Array.from({ length: 30 }, (_, i) => fr(3 + i));
  queue.push({ ok: true, status: 200, json: { ok: true, run_id: 'abc', running: true, done: false, status: st({ t: 1.6 }), k0: 3, n: 33, frames: many, events_from: 1, events: [[1.2, 'tractor-1', 'SLOW', 'r1', 1]], reasons_from: 1, reasons: [['range 9 m < slow 12 m']], health_from: 2, health: [[0, [1.2, 'ok', 1, 37, 90, 'working', null, 1]]],
    falls: [{ worker: 0, t: 0.12, duration: 0.8, dir: 1.57, dist: 0.4, tag_down: false, t_clear: 1.4, source: 'band' }], drive: { speed: 1.3 } } });
  tNow += 2000;
  await lv._poll();
  check('LiveView: second post pages (since 3, no meta)', bodies[2][1].since === 3 && bodies[2][1].meta === false && bodies[2][1].events_from === 1 && bodies[2][1].health_from === 2);
  check('LiveView: frames appended to the same timeline', v0.timeline.n === 33 && app.data.sandbox.frames.length === 33 && v0.timeline.events.length === 2 && v0.timeline.reasons.length === 2 && v0.timeline.healthRows[0].length === 2);
  check('LiveView: playback range follows the edge', Math.abs(app.playback.tMax - (v0.timeline.tEnd - LV.LIVE_LAG_S)) < 1e-9);
  check('LiveView: falls refreshed (cleared)', app.data.sandbox.meta.workers[0].falls[0].t_clear === 1.4 && v0.timeline.sample(1.5).workers[0].spec.fall === null);
  check('LiveView: HUD markers refreshed on new events', app.marks === 1);
  // duplicate frames (k0 below n) are skipped
  queue.push({ ok: true, status: 200, json: { ok: true, run_id: 'abc', running: true, done: false, status: st({}), k0: 31, n: 34, frames: [fr(31), fr(32), fr(33)], events_from: 2, events: [], reasons_from: 2, reasons: [], health_from: 3, health: [], falls: [] } });
  await lv._poll();
  check('LiveView: overlap with frames it has is not appended twice', v0.timeline.n === 34 && lv.cur.since === 34);
  // network error: retried, nothing lost
  queue.push(new Error('boom'));
  await lv._poll();
  check('LiveView: network error -> status, retry, still active', lv.active && calls.status.at(-1)[1].includes('does not answer') && lv.cur.since === 34);
  // done: drive UI off, playback restored, live_result path
  queue.push({ ok: true, status: 200, json: { ok: true, run_id: 'abc', running: false, done: true, status: st({ running: false, done: true, cancelled: true, t: 1.7 }), k0: 34, n: 34, frames: [], events_from: 2, events: [], reasons_from: 2, reasons: [], health_from: 3, health: [], falls: [] } });
  await lv._poll();
  check('LiveView done: onDone(status), drive UI off, playback restored', !lv.active && calls.done.length === 1 && calls.done[0][0].cancelled === true && !calls.done[0][1].none && calls.uninstall >= 1 && calls.hide >= 1 && !document.body.classList.contains('sbx-drive') && app.playback.loop === true && app.playback.speed === 0.5);
  // run_id change: start over; none: stop
  const app2 = mkApp();
  const lv2 = new LV.LiveView({ app: app2, post, overlay, keys, panel: panelStub, getCtrl: () => null, onDone: (s, o) => calls.done.push([s, o]), setTimeout: () => 1, clearTimeout: () => {}, now: () => tNow });
  lv2.start({ workerIndex: 1, drive: false });
  queue.push({ ok: true, status: 200, json: JSON.parse(JSON.stringify(r1)) });
  await lv2._poll();
  check('LiveView frames only (not a drive run): no ctrl, no follow cam, focus worker 1', !('ctrl' in bodies.at(-1)[1]) && app2.cams.length === 0 && app2.views[0].focusW === 1);
  queue.push({ ok: true, status: 200, json: { ...JSON.parse(JSON.stringify(r1)), run_id: 'new', k0: 3, frames: [fr(9)] } });
  await lv2._poll();
  check('LiveView: run_id change resets the cursors (data dropped)', lv2.loaded === false && lv2.cur.since === 0 && lv2.cur.meta === true && lv2.cur.run_id === 'new' && app2.views[0].timeline.n === 3);
  queue.push({ ok: true, status: 200, json: { ok: true, none: true, running: false, done: false } });
  await lv2._poll();
  check('LiveView: none -> stop + onDone(none)', !lv2.active && calls.done.at(-1)[1].none === true);
  // 409 (not a drive run): keep the frames, stop sending ctrl
  const lv3 = new LV.LiveView({ app: mkApp(), post, overlay, keys, panel: panelStub, getCtrl: () => ({ dir: null, mode: 'keys', speed: null, fall_test: false }), onStatus: (s, e) => calls.status.push([s, e]), setTimeout: () => 1, clearTimeout: () => {}, now: () => tNow });
  lv3.start({ drive: true });
  queue.push({ ok: false, status: 409, json: { ok: false, error: 'the live run is not a drive run' } });
  await lv3._poll();
  queue.push({ ok: true, status: 200, json: { ok: true, none: true } });
  await lv3._poll();
  check('LiveView: 409 drops ctrl on the next poll', 'ctrl' in bodies.at(-2)[1] && !('ctrl' in bodies.at(-1)[1]) && calls.status.some(([, e]) => e && e.includes('not a drive run')));
  check('LiveView: kick when idle schedules a poll', (() => { let n = 0; const l = new LV.LiveView({ app: mkApp(), post, setTimeout: () => { n++; return 1; }, clearTimeout: () => {}, now: () => 0 }); l.start({ drive: false }); l.kick(); l.stop(); return n === 2; })());
}

// ------------------------------------------------------------------ 12. installSandbox exposes the drive parts (stub app)
{
  const THREE = await imp('vendor/three.module.min.js');
  const dyn = new THREE.Group();
  const env = { dyn, treeList: [], layout: { obstacles: [] }, rebuildGround: () => 0 };
  const app = { scene: new THREE.Scene(), camera: new THREE.PerspectiveCamera(), renderer: { domElement: Object.assign(stubEl('canvas'), { getBoundingClientRect: () => ({ left: 0, top: 0, width: 100, height: 100 }) }) },
    env, data: {}, key: 'crossing', views: [], director: { active: false, stop() {} }, hasScenario: () => true, setScenario() {}, loadRun() {}, playback: {} };
  const fetchCalls = [], saveFetch = globalThis.fetch;
  globalThis.fetch = (...a) => { fetchCalls.push(a); return Promise.reject(new Error('no network in tests')); };
  const sb = IX.installSandbox(app, { force: true });
  check('install: drive parts exposed, nothing bound', !!sb.liveView && !!sb.keys && !sb.keys.installed && typeof sb.driveRun === 'function' && sb.overlay.root === null);
  app.camera.position.set(0, 10, 10); app.camera.lookAt(0, 0, 0); app.camera.updateMatrixWorld();
  sb.overlay.show('keys');
  sb.keys.keys.add('fwd');
  const c = sb.getCtrl();
  check('getCtrl: W with a camera looking north = north', c.mode === 'keys' && c.dir && Math.abs(c.dir[0]) < 1e-3 && Math.abs(c.dir[1] - 1) < 1e-3 && c.speed === null && c.fall_test === false, JSON.stringify(c));
  app.camera.position.set(-10, 10, 0); app.camera.lookAt(0, 0, 0); app.camera.updateMatrixWorld();
  sb.keys.keys.clear(); sb.keys.keys.add('right');
  const c2 = sb.getCtrl();
  check('getCtrl: D with a camera looking east = south', c2.dir && Math.abs(c2.dir[0]) < 1e-3 && Math.abs(c2.dir[1] + 1) < 1e-3, JSON.stringify(c2));
  sb.keys.keys.clear();
  check('getCtrl: no key = no direction', sb.getCtrl().dir === null);
  // the LIVE DATA / SIMULATION bar from file://: live data is off, a click says why, no network call
  check('mode: bar + switch exposed, body.px-mode-on', !!sb.mode && !!sb.mode.bar && !!sb.mode.sw && document.body.classList.contains('px-mode-on'));
  check('mode: screen SIMULATION (scripted)', sb.mode.screen().text === 'SIMULATION (scripted)' && sb.mode.screen().kind === 'sim');
  check('mode: hub field starts at 8081 (empty localStorage)', sb.panel.hubUrl.value === 'http://127.0.0.1:8081' && sb.mode.sw.target() === 'http://127.0.0.1:8081');
  await new Promise((r) => setTimeout(r, 0));
  sb.mode.syncMode();
  check('mode file://: LIVE DATA dimmed with the reason', sb.mode.bar.btnLive.classList.contains('off') && sb.mode.bar.btnLive.title.includes('opened as a file'));
  sb.mode.bar.btnLive.fire('click');
  await new Promise((r) => setTimeout(r, 0));
  sb.mode.syncMode();
  check('mode file://: LIVE click -> off + reason card', sb.mode.sw.state === 'off' && sb.mode.bar.msg.textContent.includes('opened as a file') && !sb.mode.bar.card.classList.contains('hide'));
  check('mode file://: no network call', fetchCalls.length === 0, String(fetchCalls.length));
  sb.mode.bar.btnSim.fire('click');
  check('mode: SIMULATION closes the off card (no menu toggle)', sb.mode.sw.state === 'idle' && sb.mode.sw.card === null);
  app.key = 'sandbox'; app.data.sandbox = { meta: {}, sandbox: { live: {} } };
  check('mode: a live result on screen = REPLAY', sb.mode.screen().kind === 'replay' && sb.mode.screen().text === 'REPLAY of a live run (not live)');
  sb.mode.syncMode();
  check('mode: replay -> amber frame class, badge', document.body.classList.contains('px-mode-replay') && !document.body.classList.contains('px-mode-live') && sb.mode.bar.badgeText.textContent === 'REPLAY of a live run (not live)');
  app.key = 'crossing';
  sb.dispose();
  check('dispose: overlay gone', sb.overlay.root === null && !sb.liveView.active);
  check('dispose: mode classes removed', !document.body.classList.contains('px-mode-on') && !document.body.classList.contains('px-mode-replay'));
  globalThis.fetch = saveFetch;
}

// ------------------------------------------------------------------ 12b. LIVE DATA through installSandbox (stub app, routed fake fetch: no network)
{
  const THREE = await imp('vendor/three.module.min.js');
  const HUB = 'http://127.0.0.1:9150';                   // a fake address: fetch is stubbed, nothing listens there
  const saveLoc = globalThis.location, saveFetch = globalThis.fetch;
  globalThis.location = { protocol: 'http:', search: '?hub=' + encodeURIComponent(HUB) };
  localStorage.removeItem('px3d.hub.url.v1');
  const bases = { bases: [{ key: 'crossing', title: 'c', duration: 32, tech: 'uwb_twr', variants: ['occluded'], machines: [{ kind: 'tractor', speed_kmh: 12, brake_decel: 2.5, receivers: 3, lane_start: [5, 30], lane_end: [95, 30], path_points: 2, load_length: 0 }], workers: [{ id: 'w', start: [45, 1.6], cross: [45, 30], walk_speed: 1.3, armband_side: 'left', height: 1.7 }] }] };
  const liveDict = { meta: { title: 'Drive with band: arm-fab0', workers: [], vehicles: [] }, frames: [{ t: 0 }], sandbox: { live: { drive: { mode: 'path' } } } };
  const pb = { t: 0, tMin: 0, tMax: 10, loop: true, playing: true, speed: 1, seek(t) { this.t = Math.min(Math.max(t, this.tMin), this.tMax); } };
  const app = { scene: new THREE.Scene(), camera: new THREE.PerspectiveCamera(), renderer: { domElement: Object.assign(stubEl('canvas'), { getBoundingClientRect: () => ({ left: 0, top: 0, width: 100, height: 100 }) }) },
    env: { dyn: new THREE.Group(), treeList: [], layout: { obstacles: [] }, rebuildGround: () => 0 }, data: {}, key: 'crossing', views: [], director: { active: false, stop() {} },
    hasScenario: (k) => k === 'crossing' || !!app.data[k], setScenario(k) { app.key = k; }, loadRun(d, k) { app.data[k] = d; app.key = k; }, playback: pb };
  const log = [];
  let liveRunLoop = null, statusN = 0;
  const reply = (status, json) => Promise.resolve({ status, ok: status >= 200 && status < 300, json: async () => json });
  globalThis.fetch = (url, opts = {}) => {
    const body = opts.body ? JSON.parse(opts.body) : null;
    log.push([String(url), body]);
    const u = String(url);
    if (u === '/api/ping') return reply(200, { ok: true, proxsim: { ok: true }, hub: { session: false, connected: false, url: null, default_url: 'http://127.0.0.1:8080', live_running: true, drive: true } });
    if (u === '/api/scenarios') return reply(200, bases);
    if (u === '/api/hub/live_status') return reply(200, { ok: true, running: false, done: true, cancelled: true, t: 12, duration: 120, dev: 'arm-fab0', warnings: { sent: 2, failed: 0 }, drive: { mode: 'path', worker_index: 0 } });
    if (u === '/api/hub/live_result') return reply(200, liveDict);
    if (u === '/api/hub/status') { statusN++; return reply(200, { ok: true, session: false, connected: false, url: null, default_url: 'http://127.0.0.1:8080', armbands: {} }); }
    if (u === '/api/hub/connect') return reply(200, { ok: true, session: true, connected: true, url: body && body.url, msgs: 3, last_error: null, armbands: { 'arm-fab0': { risk: 'ok', stale: false, stale_s: 0.5, sim: false }, 'arm-02': { risk: 'ok', stale: false, stale_s: 0.4, sim: true } } });
    if (u === '/api/hub/live_run') { liveRunLoop = pb.loop; return reply(429, { ok: false, error: 'busy: a run is in progress' }); }
    return reply(404, { ok: false, error: 'not found' });
  };
  const sb = IX.installSandbox(app, { force: true });
  const wait = (ms) => new Promise((r) => setTimeout(r, ms));
  await wait(700);                                       // connect() re-attaches the running live run, the 300 ms poll sees it done
  sb.mode.syncMode();
  const sw = sb.mode.sw, bar = sb.mode.bar;
  check('12b: a finished drive (re-attached) loads PAUSED at its last frame, loop off', app.key === 'sandbox' && pb.loop === false && pb.playing === false && pb.t === 10, JSON.stringify({ key: app.key, loop: pb.loop, playing: pb.playing, t: pb.t }));
  check('12b: REPLAY badge + amber frame + the ended card', sb.mode.screen().kind === 'replay' && document.body.classList.contains('px-mode-replay') && sw.state === 'ended' && bar.msg.textContent.startsWith('Live run stopped at 12.0 s · 2 buzzes sent'), sw.state + ' / ' + bar.msg.textContent);
  check('12b: the hub field = ?hub= (not the server\'s 8080 default)', sb.panel.hubUrl.value === HUB && sw.target() === HUB);
  bar.cardBtns[1].fire('click');
  check('12b: Watch the replay plays once from the start (loop stays off)', pb.t === 0 && pb.playing === true && pb.loop === false);
  sb.mode.syncMode();
  check('12b: still the ended card while the replay plays', sw.state === 'ended');
  bar.btnLive.fire('click');
  await wait(50);
  sb.mode.syncMode();
  const conn = log.filter(([u]) => u === '/api/hub/connect');
  check('12b: LIVE DATA connects to the ?hub= URL once (sse)', conn.length === 1 && conn[0][1].url === HUB && conn[0][1].transport === 'sse', JSON.stringify(conn));
  check('12b: the health source stays Preset (no expert mode switch)', sb.panel.healthMode === 'preset');
  const lr = log.filter(([u]) => u === '/api/hub/live_run');
  const lb = lr.length ? lr[0][1] : {};
  check('12b: auto-pick the real board, drive payload: path, buzz on, realtime 1', lr.length === 1 && lb.dev === 'arm-fab0' && lb.warn === true && lb.realtime === 1 && JSON.stringify(lb.drive) === '{"mode":"path"}' && lb.settings.worker.index === 0 && lb.settings.base === 'crossing', JSON.stringify(lb));
  check('12b: drive settings validate', LAY.validateSettings(lb.settings || {}).ok);
  check('12b: restoreLoop ran before the drive starts (loop back on at live_run)', liveRunLoop === true, String(liveRunLoop));
  check('12b: 429 -> the busy text on the card', sw.state === 'error' && bar.msg.textContent === 'Another run is in progress (another tab, or Run simulation). Wait for it to end, then press LIVE DATA.', sw.state + ' / ' + bar.msg.textContent);
  check('12b: the connected URL is remembered', localStorage.getItem('px3d.hub.url.v1') === HUB);
  check('12b: panel picked arm-fab0', sb.panel.hub.dev === 'arm-fab0');
  bar.btnSim.fire('click');
  sb.mode.syncMode();
  check('12b: SIMULATION (replay on screen) closes the card, back to the last scene, loop restored', sw.state === 'idle' && bar.card.classList.contains('hide') && app.key === 'crossing' && pb.loop === true && pb.playing === true
    && !document.body.classList.contains('px-mode-replay') && bar.btnSim.classList.contains('on') && bar.badgeText.textContent === 'SIMULATION (scripted)', JSON.stringify({ st: sw.state, key: app.key, loop: pb.loop }));
  bar.btnSim.fire('click');
  check('12b: SIMULATION again (no hud menu on the stub) does not throw', sw.state === 'idle');
  check('12b: no request ever names 8080 / 8081 as the hub', !log.some(([u, b]) => /:(8080|8081)\b/.test(u) || (b && /:(8080|8081)\b/.test(JSON.stringify(b)))), JSON.stringify(log.map(([u, b]) => u + (b ? ' ' + JSON.stringify(b).slice(0, 60) : ''))));
  sb.dispose();
  check('12b: dispose', !document.body.classList.contains('px-mode-on'));
  await wait(20);
  localStorage.removeItem('px3d.hub.url.v1');
  globalThis.location = saveLoc; globalThis.fetch = saveFetch;
}

// ------------------------------------------------------------------ 12c. construction site: LIVE DATA drives a crew member (drive_bases), help walk card, back to the site
{
  const THREE = await imp('vendor/three.module.min.js');
  const HUB = 'http://127.0.0.1:9151';                   // fake: fetch is stubbed, nothing listens there
  const saveLoc = globalThis.location, saveFetch = globalThis.fetch;
  globalThis.location = { protocol: 'http:', search: '?hub=' + encodeURIComponent(HUB) };
  localStorage.removeItem('px3d.hub.url.v1');
  const farm = { key: 'crossing', title: 'c', duration: 32, tech: 'uwb_twr', variants: ['occluded'], machines: [{ kind: 'tractor', speed_kmh: 12, brake_decel: 2.5, receivers: 3, lane_start: [5, 30], lane_end: [95, 30], path_points: 2, load_length: 0 }], workers: [{ id: 'w', start: [45, 1.6], cross: [45, 30], walk_speed: 1.3, armband_side: 'left', height: 1.7 }] };
  const ASSIST_META = { radius_m: 40.0, n: 2, hurry_mps: 1.6, stop_m: 1.2, cell_m: 0.5, pad_m: 0.4, states: ['going', 'arrived', 'returning'], cols: ['worker', 'state', 'rem_m', 'dist_m', 'eta_s'], note: 'Simulated: the crew walk the site plan; a real system would use UWB positions.' };
  const drvBase = { key: 'construction_site', title: 'Construction site (live drive)', group: 'construction', duration: 120, max_duration: 180, realtime_max: 2, default_worker: 'arm-09', default_worker_index: 8,
    workers: Array.from({ length: 16 }, (_, j) => ({ id: 'arm-' + String(j + 1).padStart(2, '0'), role: 'crew' })), assist: { radius_m: 40, n: 2, hurry_mps: 1.6, stop_m: 1.2 } };
  const siteMeta = (o = {}) => ({ key: 'sandbox', title: 'Drive with band: Construction site (live drive)', live: true, duration: 120, t0: 0.05, frame_dt: 0.05, scenario_meta: { theme: 'construction' },
    workers: drvBase.workers.map((w) => ({ id: w.id, role: w.role, path: [[0, 10, 10]] })), vehicles: [{ id: 'backhoe-1' }, { id: 'crane-1' }], receivers: [], assist: ASSIST_META, ...o });
  const block = { ep: 1, to: 8, x: 45.5, y: 19.94, down: 1, h: [[0, 1, 0, 1.2, 0], [10, 0, 10.94, 11.3, 6.8]] };
  const dAssist = { ep: 1, down: true, radius_m: 40.0, why: null, target: { worker: 'arm-09', x: 45.5, y: 19.94 },
    helpers: [{ worker: 'arm-11', index: 10, state: 'going', rem_m: 10.94, dist_m: 11.3, eta_s: 6.8 }, { worker: 'arm-01', index: 0, state: 'arrived', rem_m: 0, dist_m: 1.2, eta_s: 0 }] };
  const drv = (o = {}) => ({ worker_index: 8, worker: 'arm-09', dev: 'arm-fab0', mode: 'path', speed: 0, source: 'fallen', fallen: true, fall_test: true, fall_st: 'none', assist: dAssist, ...o });
  const stat = (o = {}) => ({ ok: true, running: true, done: false, t: 6.0, duration: 120, dev: 'arm-fab0', worker: 'arm-09', base: 'construction_site', cmds: { 'backhoe-1': 'GO', 'crane-1': 'SLOW' }, worst: { 'backhoe-1': 'arm-03', 'crane-1': 'arm-09' }, warnings: { sent: 1, failed: 0 }, run_id: 'c1', drive: drv(), ...o });
  const R1 = { ok: true, run_id: 'c1', running: true, done: false, status: stat(), k0: 0, n: 2, frames: [{ t: 0.05, w: [], v: [] }, { t: 0.1, w: [], v: [], assist: block }],
    events_from: 0, events: [], reasons_from: 0, reasons: [['baseline']], health_from: 0, health: [], falls: [], drive: drv(), meta: siteMeta(), metrics: {} };
  const R2 = { ok: true, run_id: 'c1', running: false, done: true, status: stat({ running: false, done: true, cancelled: true, t: 6.1 }), k0: 2, n: 2, frames: [], events_from: 0, events: [], reasons_from: 1, reasons: [], health_from: 0, health: [], falls: [], drive: drv({ assist: null }) };
  const finalDict = { meta: siteMeta({ live: false, sitemap: {} }), frames: [{ t: 0.05 }, { t: 0.1, assist: block }], sandbox: { live: { drive: { mode: 'path' }, assist: [] } } };
  const pb = { t: 0, tMin: 0, tMax: 10, loop: true, playing: true, speed: 1, seek(t) { this.t = Math.min(Math.max(t, this.tMin), this.tMax); }, setRange(a, b) { this.tMin = a; this.tMax = b; } };
  const loads = [], mapCalls = [];
  const hud = { mapBig: true, setMapBig(on) { this.mapBig = !!on; mapCalls.push(!!on); } };
  const app = { scene: new THREE.Scene(), camera: new THREE.PerspectiveCamera(), renderer: { domElement: Object.assign(stubEl('canvas'), { getBoundingClientRect: () => ({ left: 0, top: 0, width: 100, height: 100 }) }) },
    env: { dyn: new THREE.Group(), treeList: [], layout: { obstacles: [] }, rebuildGround: () => 0 }, data: { construction_site: { meta: { scenario_meta: { theme: 'construction' } } } }, key: 'construction_site', views: [],
    director: { active: false, stop() {} }, hud, hasScenario: (k) => k === 'crossing' || !!app.data[k], setScenario(k) { app.key = k; }, setCam() {}, loadRun(d, k, opts) { loads.push([k, opts || null]); app.data[k] = d; app.key = k; }, playback: pb };
  const log = [];
  let framesN = 0, gate = null, pingDrive = true;
  const reply = (status, json) => Promise.resolve({ status, ok: status >= 200 && status < 300, json: async () => json });
  globalThis.fetch = (url, opts = {}) => {
    const body = opts.body ? JSON.parse(opts.body) : null;
    const u = String(url);
    log.push([u, body]);
    if (u === '/api/ping') return reply(200, { ok: true, proxsim: { ok: true }, hub: { session: false, connected: false, url: null, live_running: false, drive: true, ...(pingDrive ? { drive_bases: ['construction_site'] } : {}) } });
    if (u === '/api/scenarios') return reply(200, { bases: [farm], ...(pingDrive ? { drive_bases: [drvBase] } : {}) });
    if (u === '/api/hub/status') return reply(200, { ok: true, session: false, connected: false, url: null, armbands: {} });
    if (u === '/api/hub/connect') return reply(200, { ok: true, session: true, connected: true, url: body && body.url, msgs: 3, last_error: null, armbands: { 'arm-fab0': { risk: 'ok', stale: false, stale_s: 0.5, sim: false } } });
    if (u === '/api/hub/live_run') return reply(200, { ok: true, run_id: 'c1', running: true, drive: { worker_index: 8, mode: 'path' } });
    if (u === '/api/hub/live_frames') { framesN++; if (framesN === 1) return reply(200, JSON.parse(JSON.stringify(R1))); return new Promise((res) => { gate = () => res({ status: 200, ok: true, json: async () => JSON.parse(JSON.stringify(R2)) }); }); }
    if (u === '/api/hub/live_result') return reply(200, finalDict);
    if (u === '/api/hub/live_cancel') return reply(200, { ok: true });
    return reply(404, { ok: false, error: 'not found' });
  };
  const wait = (ms) => new Promise((r) => setTimeout(r, ms));
  const until = async (f, ms = 3000) => { const t0 = Date.now(); while (!f()) { if (Date.now() - t0 > ms) return false; await wait(10); } return true; };
  const sb = IX.installSandbox(app, { force: true });
  check('12c: before the server answered, LIVE DATA is not dimmed on the site (a click waits for the answer)', sb.mode.available().ok === true, JSON.stringify(sb.mode.available()));
  await wait(30);
  const sw = sb.mode.sw, bar = sb.mode.bar;
  check('12c: ping hub.drive_bases has construction_site -> LIVE DATA on here', sb.mode.available().ok === true, JSON.stringify(sb.mode.available()));
  check('12c: the bar was refreshed after connect (LIVE not dimmed, no site reason)', !bar.btnLive.classList.contains('off') && bar.btnLive.title !== MDX.LIVE_OFF_CONSTRUCTION, bar.btnLive.className + ' / ' + bar.btnLive.title);
  check('12c: siteOnScreen on the pre-computed site', sb.mode.siteOnScreen() === true);
  const want = { settings: { schema: 1, base: 'construction_site', seed: 0, safety: true, duration: 120, worker: { index: 8 } }, dev: 'arm-fab0', warn: true, drive: { mode: 'path' }, follow: true };
  check('12c: siteDriveRequest = the construction request (drive_bases defaults)', JSON.stringify(sb.mode.siteDriveRequest('arm-fab0')) === JSON.stringify(want), JSON.stringify(sb.mode.siteDriveRequest('arm-fab0')));
  bar.btnLive.fire('click');
  await until(() => log.some(([u]) => u === '/api/hub/live_run'));
  await wait(5);
  const lr = log.filter(([u]) => u === '/api/hub/live_run');
  check('12c: one click -> one live_run, the exact construction body (no anchors, worker 8, path, buzz, realtime 1)', lr.length === 1 && JSON.stringify(lr[0][1]) === JSON.stringify({ settings: want.settings, dev: 'arm-fab0', warn: true, realtime: 1, drive: { mode: 'path' } }), JSON.stringify(lr.map((x) => x[1])));
  check('12c: the starting card names arm-09 and the help walk', sw.state === 'starting' && sw.card && sw.card.msg === 'Starting: arm-fab0 walks arm-09 on the construction site (camera follows, buzz on). On a fall the 2 nearest crew walk over to help (simulated).', sw.state + ' / ' + (sw.card && sw.card.msg));
  await until(() => framesN >= 2 && !!gate);
  check('12c: the live view loads with keepSiteLayout (the site on screen stays)', loads.length === 1 && loads[0][0] === 'sandbox' && JSON.stringify(loads[0][1]) === '{"live":true,"keepSiteLayout":true}', JSON.stringify(loads));
  check('12c: big site map off while live (it was on)', JSON.stringify(mapCalls) === '[false]' && hud.mapBig === false, JSON.stringify(mapCalls));
  const ov = sb.overlay;
  check('12c: drive card help line (going + arrived, rounded, simulated)', ov.helpEl.textContent === 'Help: arm-11 11 m (7 s), arm-01 with you · simulated' && !ov.helpEl.classList.contains('hide') && !ov.helpEl.classList.contains('all'), ov.helpEl.textContent);
  check('12c: drive card path line names the site walk, not the farm crossing', !ov.pathEl.textContent.includes('crossing point') && ov.btnPath.title === "Walk arm-09's scripted work walk at the band speed", ov.pathEl.textContent + ' / ' + ov.btnPath.title);
  {
    // the live view on screen: the card's help line comes from the frame the 3D labels show
    // (0.4 s behind the newest tick), not from the server's newest drive.assist
    const v0 = { data: null, state: { frame: { t: 0.1, assist: { ep: 1, to: 8, x: 45.5, y: 19.94, down: 1, h: [[0, 0, 4.2, 5.0, 2.7], [10, 0, 13.6, 14.1, 8.5]] } } }, timeline: { meta: siteMeta() } };
    const ld = app.data.sandbox;
    v0.data = ld; app.views = [v0];
    sb.syncHelp();
    check('12c: live view on screen -> the card help line = the displayed frame (as the labels)', ov.helpEl.textContent === 'Help: arm-01 4 m (3 s), arm-11 14 m (9 s) · simulated', ov.helpEl.textContent);
    ov.update(drv(), stat());
    check('12c: ... a newer server tick does not overwrite it', ov.helpEl.textContent === 'Help: arm-01 4 m (3 s), arm-11 14 m (9 s) · simulated', ov.helpEl.textContent);
    v0.state.frame = { t: 0.15 };
    sb.syncHelp();
    check('12c: ... the displayed frame without a block hides it', ov.helpEl.textContent === '' && ov.helpEl.classList.contains('hide'), ov.helpEl.textContent);
    app.views = [];
    sb.syncHelp();
    check('12c: no live view on screen -> the server\'s newest drive.assist again', ov.helpEl.textContent === 'Help: arm-11 11 m (7 s), arm-01 with you · simulated', ov.helpEl.textContent);
  }
  check('12c: drive card machine = the worst command on the driven worker (crane SLOW)', ov.runEl.textContent.includes('machine SLOW (crane-1)'), ov.runEl.textContent);
  check('12c: drive card keeps the exact sentence', ov.simLine.textContent === 'Position is simulated; speed comes from the band.');
  check('12c: HUD labels keep off the shown drive card (hud.extraAvoid -> [the card])', typeof hud.extraAvoid === 'function' && !!ov.root && hud.extraAvoid()[0] === ov.root);
  check('12c: the status line names the crane too', sb.panel.status.textContent.includes('SLOW (crane-1)') && sb.panel.status.textContent.includes('Position is simulated; speed comes from the band.'), sb.panel.status.textContent);
  sb.mode.syncMode();
  check('12c: LIVE badge on the construction drive', sb.mode.screen().kind === 'live' && sw.state === 'running', sb.mode.screen().text + ' / ' + sw.state);
  gate();
  await until(() => sw.state === 'ended');
  check('12c: end -> the replay loads with keepSiteLayout, big map back on', loads.length === 2 && JSON.stringify(loads[1][1]) === '{"keepSiteLayout":true}' && hud.mapBig === true && JSON.stringify(mapCalls) === '[false,true]', JSON.stringify({ loads, mapCalls }));
  check('12c: the drive card help line is hidden once nobody is down', ov.helpEl.textContent === '' && ov.helpEl.classList.contains('hide'), ov.helpEl.textContent);
  sb.mode.syncMode();
  check('12c: REPLAY of the construction drive; LIVE DATA still on there', sb.mode.screen().kind === 'replay' && sb.mode.available().ok === true && sb.mode.siteOnScreen() === true);
  bar.btnSim.fire('click');
  check('12c: SIMULATION after the construction drive -> construction_site (not the farm)', app.key === 'construction_site', app.key);
  check('12c: no request names 8080 / 8081', !log.some(([u, b]) => /:(8080|8081)\b/.test(u) || (b && /:(8080|8081)\b/.test(JSON.stringify(b)))));
  // a farm live run after the construction drive (started on a farm scene): SIMULATION during it
  // goes back to that farm scene, not to the site of the earlier drive
  app.key = 'crossing'; sb.mode.syncMode();
  await sb.liveRun({ settings: { schema: 1, base: 'crossing', seed: 0 }, dev: 'arm-fab0', warn: false });
  check('12c: a farm live run after the drive was posted', log.filter(([u]) => u === '/api/hub/live_run').length === 2, JSON.stringify(log.filter(([u]) => u === '/api/hub/live_run').map((x) => x[1].settings.base)));
  sb.mode.toSim();
  check('12c: SIMULATION during that farm live run -> crossing (not the construction site)', app.key === 'crossing', app.key);
  sb.dispose();
  check('12c: dispose drops hud.extraAvoid', hud.extraAvoid === null);
  await wait(20);
  // an older server (no drive_bases): LIVE DATA stays off on the construction site
  pingDrive = false;
  app.key = 'construction_site'; log.length = 0;
  const sbOld = IX.installSandbox(app, { force: true });
  await wait(30);
  check('12c: a server without drive_bases -> LIVE DATA off on the site (kind construction), on for farm scenes', sbOld.mode.available().kind === 'construction' && (() => { app.key = 'crossing'; const ok = sbOld.mode.available().ok === true; app.key = 'construction_site'; return ok; })());
  sbOld.mode.bar.btnLive.fire('click');
  await wait(20);
  check('12c: ... a click shows the site reason, no hub contacted', sbOld.mode.sw.state === 'off' && sbOld.mode.sw.card.msg === MDX.LIVE_OFF_CONSTRUCTION && !log.some(([u]) => /hub\/(connect|live_run)/.test(u)), sbOld.mode.sw.state);
  sbOld.dispose();
  await wait(20);
  localStorage.removeItem('px3d.hub.url.v1');
  globalThis.location = saveLoc; globalThis.fetch = saveFetch;
}

// ------------------------------------------------------------------ 13. mode bar (mode.js): LIVE DATA / SIMULATION
const MD = await imp('src/sandbox/mode.js');
{
  const SENT = 'Position is simulated; speed comes from the band.', DISC = 'Simulation only. Not safety-certified.';
  check('mode constants', MD.LIVE_DEFAULT_HUB_URL === 'http://127.0.0.1:8081' && MD.HUB_URL_KEY === 'px3d.hub.url.v1' && MD.DRIVE_SENTENCE === SENT && MD.DISCLAIMER === DISC && MD.ONLINE_MAX_S === 10);
  // resolveHubUrl / cleanHubUrl (pure: never probes)
  const rp = MD.resolveHubUrl('?hub=http://127.0.0.1:9001', 'http://127.0.0.1:9002');
  check('resolveHubUrl: ?hub= beats a saved value', rp.url === 'http://127.0.0.1:9001' && rp.from === 'param' && rp.badParam === null);
  const rs = MD.resolveHubUrl('?scenario=crossing', 'http://192.168.1.20:8080');
  check('resolveHubUrl: saved beats the default', rs.url === 'http://192.168.1.20:8080' && rs.from === 'saved' && rs.badParam === null);
  const rd = MD.resolveHubUrl('', null);
  check('resolveHubUrl: nothing -> http://127.0.0.1:8081', rd.url === 'http://127.0.0.1:8081' && rd.from === 'default' && rd.badParam === null);
  check('resolveHubUrl: junk saved value ignored', MD.resolveHubUrl('', 'javascript:alert(1)').url === 'http://127.0.0.1:8081');
  check('cleanHubUrl: lowercase host, trailing / dropped', MD.cleanHubUrl('http://LOCALHOST:9001/') === 'http://localhost:9001');
  check('cleanHubUrl: port 80 when missing', MD.cleanHubUrl('http://127.0.0.1') === 'http://127.0.0.1:80');
  check('cleanHubUrl: [::1] and LAN', MD.cleanHubUrl('http://[::1]:8081') === 'http://[::1]:8081' && MD.cleanHubUrl(' http://192.168.4.1:8080 ') === 'http://192.168.4.1:8080');
  const bads = ['https://127.0.0.1:8081', 'http://evil.example:80', 'http://user@127.0.0.1:8081', 'http://127.0.0.1:8081?q=1', 'http://127.0.0.1:8081/%41', 'http://127.0.0.1:8081/api',
    'http://127.0.0.1 :8081', 'http://127.0.0.1:8081/' + 'a'.repeat(90), 'http://127.0.0.1:0', 'http://127.0.0.1:70000', 'http://999.1.1.1:80', 'http://127.01.0.1:80', 'ftp://127.0.0.1', 'http://127.0.0.1:8081#x', 'http://127.0.0.1:8081\\', ''];
  for (const b of bads) {
    const r = MD.resolveHubUrl('?hub=' + encodeURIComponent(b), 'http://127.0.0.1:9002');
    check('resolveHubUrl: bad ?hub= ' + JSON.stringify(b.slice(0, 40)), MD.cleanHubUrl(b) === null && r.badParam === b && r.url === 'http://127.0.0.1:9002' && r.from === 'saved', JSON.stringify(r));
  }
  check('resolveHubUrl: bad ?hub= falls back to the default', MD.resolveHubUrl('?hub=https://x', null).url === 'http://127.0.0.1:8081');
  const mem = new Map();
  const hs = MD.hubStore({ getItem: (k) => (mem.has(k) ? mem.get(k) : null), setItem: (k, v) => mem.set(k, String(v)) });
  check('hubStore: empty -> null', hs.get() === null);
  check('hubStore: stores only valid URLs', hs.set('https://x:1') === false && hs.set('http://evil.example:80') === false && mem.size === 0);
  check('hubStore: set cleans + get', hs.set('http://LOCALHOST:8081/') === true && mem.get('px3d.hub.url.v1') === 'http://localhost:8081' && hs.get() === 'http://localhost:8081');
  mem.set('px3d.hub.url.v1', 'http://x.example:1');
  check('hubStore: junk in storage -> null', hs.get() === null);
  const thr = MD.hubStore({ getItem() { throw new Error('denied'); }, setItem() { throw new Error('denied'); } });
  check('hubStore: storage errors swallowed', thr.get() === null && thr.set('http://127.0.0.1:8081') === false && MD.hubStore(null).get() === null);

  // pickArmband
  const A = (sim, stale_s, o = {}) => ({ risk: 'ok', stale: false, stale_s, ...(sim === undefined ? {} : { sim }), ...o });
  let pk = MD.pickArmband({ 'arm-02': A(true, 0.4), 'arm-fab0': A(false, 0.5) });
  check('pickArmband: the real board over a simulated one', pk.dev === 'arm-fab0' && pk.why === 'real');
  check('pickArmband: list real first, carries sim', pk.list.map((x) => x.dev).join() === 'arm-fab0,arm-02' && pk.list[0].sim === false && pk.list[1].sim === true && pk.list[0].online && pk.list[0].stale_s === 0.5);
  pk = MD.pickArmband({ 'arm-02': A(true, 0.4) });
  check('pickArmband: one simulated band -> it (only)', pk.dev === 'arm-02' && pk.why === 'only');
  pk = MD.pickArmband({ 'arm-02': A(true, 0.4), 'arm-03': A(true, 0.5) });
  check('pickArmband: two simulated -> ask (many)', pk.dev === null && pk.why === 'many');
  pk = MD.pickArmband({ 'arm-fab0': A(false, 0.4), 'arm-fab1': A(false, 0.5) });
  check('pickArmband: two real -> ask (many)', pk.dev === null && pk.why === 'many');
  pk = MD.pickArmband({ 'arm-07': A(undefined, 1) });
  check('pickArmband: old server (no sim) -> the single band', pk.dev === 'arm-07' && pk.why === 'only' && pk.list[0].sim === null);
  check('pickArmband: sim null -> the single band', MD.pickArmband({ 'arm-07': A(null, 1) }).dev === 'arm-07');
  pk = MD.pickArmband({ a: A(false, 0.5, { stale: true }), b: A(false, null), c: A(true, 12) });
  check('pickArmband: stale / no data / 12 s old = offline -> none', pk.dev === null && pk.why === 'none' && pk.list.every((x) => !x.online));
  pk = MD.pickArmband({ 'arm-fab0': A(false, 0.5), 'arm-fab1': A(false, 30), 'arm-02': A(true, 0.3) });
  check('pickArmband: one online real board + a stale one -> it', pk.dev === 'arm-fab0' && pk.why === 'real');
  check('pickArmband: demo flag, null input', MD.pickArmband({ a: A(true, 0.4, { band: { demo: { left_s: 9 } } }) }).list[0].demo === true && MD.pickArmband(null).why === 'none');
  check('chipText', MD.chipText({ dev: 'arm-fab0', sim: false }) === 'arm-fab0 · real board' && MD.chipText({ dev: 'arm-02', sim: true, demo: true }) === 'arm-02 · simulated · DEMO' && MD.chipText({ dev: 'arm-07', sim: null }) === 'arm-07');

  // screenMode
  const LIVE = MD.screenMode({ driving: true, loaded: true, dev: 'arm-fab0', simBand: false });
  check('screenMode: driving + loaded = LIVE from the band', LIVE.kind === 'live' && LIVE.text === 'LIVE - speed from arm-fab0' && LIVE.cls === 'live');
  check('screenMode: simulated armband', MD.screenMode({ driving: true, loaded: true, dev: 'arm-02', simBand: true }).text === 'LIVE - speed from arm-02 (simulated armband)');
  check('screenMode: manual speed', MD.screenMode({ driving: true, loaded: true, dev: 'arm-fab0', manual: true }).text === 'LIVE - manual speed (test, not the band)');
  const notYet = MD.screenMode({ driving: true, loaded: false, dev: 'arm-fab0', appKey: 'crossing', dict: { meta: {} } });
  check('screenMode: driving before the first frames = SIMULATION (the old scene)', notYet.kind === 'sim' && notYet.text === 'SIMULATION (scripted)' && notYet.cls === 'sim');
  const LR = MD.screenMode({ liveRun: true, dev: 'arm-02' });
  check('screenMode: the panel Live run', LR.kind === 'live-run' && LR.text === 'LIVE RUN - health from arm-02' && LR.cls === 'live');
  const REP = MD.screenMode({ appKey: 'sandbox', dict: { meta: {}, sandbox: { live: {} } } });
  check('screenMode: live result = REPLAY', REP.kind === 'replay' && REP.text === 'REPLAY of a live run (not live)' && REP.cls === 'replay');
  check('screenMode: partial live dict (meta.live) = REPLAY', MD.screenMode({ appKey: 'sandbox', dict: { meta: { live: true } } }).kind === 'replay');
  check('screenMode: a Run simulation result / an exported scene = SIMULATION', MD.screenMode({ appKey: 'sandbox', dict: { meta: {}, sandbox: { result: {} } } }).kind === 'sim' && MD.screenMode({ appKey: 'crossing', dict: { meta: {} } }).kind === 'sim');
  const SIM = MD.screenMode({});

  // text helpers
  const U = 'http://127.0.0.1:8081';
  check('hubErrorText: refused', MD.hubErrorText(U, 'ConnectionRefusedError: [WinError 10061] No connection could be made because the target machine actively refused it') === 'No hub is running at http://127.0.0.1:8081. Start the hub, then press Connect.');
  check('hubErrorText: timed out', MD.hubErrorText(U, 'TimeoutError: timed out') === 'The hub at http://127.0.0.1:8081 does not answer (timed out). Start the hub, then press Connect.');
  check('hubErrorText: not a SafeDor hub', MD.hubErrorText(U, "ConnectionError: bad HTTP status line 'SSH-2.0'") === 'http://127.0.0.1:8081 answers, but it is not a SafeDor hub. Check the address (Change hub URL).'
    && MD.hubErrorText(U, 'ConnectionError: GET /api/stream -> HTTP 404').includes('not a SafeDor hub') && MD.hubErrorText(U, 'ConnectionError: not an event stream (Content-Type text/html)').includes('not a SafeDor hub'));
  check('hubErrorText: unknown -> cannot reach', MD.hubErrorText(U, null) === 'Cannot reach the hub at http://127.0.0.1:8081. Start the hub, then press Connect.');
  check('hubErrorText: 400', MD.hubErrorText(U, null, { status: 400, error: 'url: 8.8.8.8 is not on this machine' }) === 'That hub address is not allowed: url: 8.8.8.8 is not on this machine');
  check('hubErrorText: 429 busy', MD.hubErrorText(U, null, { status: 429 }) === 'Another run is in progress (another tab, or Run simulation). Wait for it to end, then press LIVE DATA.');
  const e1 = MD.endedText({ t: 42, duration: 120, cancelled: true, warnings: { sent: 3, failed: 0 } });
  check('endedText: cancelled', e1 === 'Live run stopped at 42.0 s · 3 buzzes sent. You are watching a REPLAY: nothing on screen is live now.', e1);
  const e2 = MD.endedText({ t: 120, duration: 120, cancelled: false, warnings: { sent: 1 } });
  check('endedText: time limit, 1 buzz', e2.includes('time limit (120 s)') && e2.includes('1 buzz sent') && e2.includes('REPLAY'), e2);
  check('endedText: no buzz / failed', MD.endedText({ t: 5, cancelled: true, warnings: null }).includes('stopped at 5.0 s · no buzz.') && MD.endedText({ t: 5, cancelled: true, warnings: { sent: 2, failed: 1 } }).includes('2 buzzes sent, 1 failed'));
  check('offlineReason construction (exact LIVE tooltip)', MD.offlineReason('construction') === 'Live data runs on the farm scenes. The construction site is simulation only for now.' && MD.LIVE_OFF_CONSTRUCTION === MD.offlineReason('construction'));
  check('offlineReason', MD.offlineReason('file').includes('opened as a file') && MD.offlineReason('noserver').includes('start-demo.cmd') && MD.offlineReason('proxsim', 'boom').endsWith('simulator: boom') && MD.offlineReason('nohub').includes('Update tools/server.py'));

  // ModeBar on the DOM stub (no setAttribute, getBoundingClientRect or style.setProperty)
  const calls = [];
  const bar = new MD.ModeBar({ onLive: () => calls.push('live'), onSim: () => calls.push('sim'), onStop: () => calls.push('stop'), onPick: (d) => calls.push('pick:' + d), onAgain: () => calls.push('again'),
    onWatch: () => calls.push('watch'), onCancel: () => calls.push('cancel'), onClose: () => calls.push('close'), onConnect: (u) => calls.push('connect:' + u), onAdvanced: () => calls.push('adv') });
  check('ModeBar: nothing built before mount', bar.root === null && !document.body.classList.contains('px-mode-on'));
  bar.mount(document.body);
  check('ModeBar mount: body.px-mode-on', document.body.classList.contains('px-mode-on') && !!bar.root);
  check('ModeBar buttons', bar.btnLive.textContent === 'LIVE DATA' && bar.btnSim.textContent === 'SIMULATION' && bar.btnStop.textContent === '■ Stop');
  const idleV = { state: 'idle', sel: 'sim', pending: false, stop: false, card: null };
  check('ModeBar render: the first render writes', bar.render(SIM, idleV, { ok: true }) === true);
  check('ModeBar sim/idle: badge, SIM lit, Stop hidden, no card', bar.badgeText.textContent === 'SIMULATION (scripted)' && bar.badge.classList.contains('sim') && bar.btnSim.classList.contains('on') && !bar.btnLive.classList.contains('on')
    && bar.btnStop.classList.contains('hide') && bar.card.classList.contains('hide'));
  bar.render(LIVE, { state: 'running', sel: 'live', pending: false, stop: true, card: null }, { ok: true });
  check('ModeBar live/running: LIVE lit, Stop shown, red badge', bar.btnLive.classList.contains('on') && !bar.btnSim.classList.contains('on') && !bar.btnStop.classList.contains('hide') && bar.badge.classList.contains('live') && bar.badgeText.textContent === 'LIVE - speed from arm-fab0');
  const swE = new MD.LiveSwitch({});
  swE.want = 'live';
  swE.onLiveEnded({ t: 42, duration: 120, cancelled: true, warnings: { sent: 3 } }, { shown: true });
  swE.frame(REP);
  const endV = swE.view();
  bar.render(REP, endV, { ok: true });
  check('ModeBar replay/ended: neither lit, amber badge', !bar.btnLive.classList.contains('on') && !bar.btnSim.classList.contains('on') && bar.badge.classList.contains('replay') && bar.btnStop.classList.contains('hide'));
  check('ModeBar ended card: Start live again + Watch the replay', bar.cardBtns.map((b) => b.textContent).join('|') === '▶ Start live again|▶ Watch the replay' && bar.msg.textContent.startsWith('Live run stopped at 42.0 s'));
  check('ModeBar ended card: the exact sentence + the disclaimer shown', bar.simLine.textContent === SENT && !bar.simLine.classList.contains('hide') && bar.discText.textContent === DISC && !bar.disc.classList.contains('hide'));
  let writes = 0;
  for (const e of [bar.badgeText, bar.msg]) { let v = e.textContent; Object.defineProperty(e, 'textContent', { get: () => v, set: (x) => { writes++; v = x; }, configurable: true }); }
  const again = bar.render(REP, JSON.parse(JSON.stringify(endV)), { ok: true });
  check('ModeBar: a second identical render writes nothing', again === false && writes === 0, String(writes));
  bar.cardBtns[0].fire('click'); bar.cardBtns[1].fire('click');
  bar.render(SIM, { state: 'connecting', sel: null, pending: true, stop: false, card: null }, { ok: true });
  check('ModeBar pending: LIVE amber, SIM not lit', bar.btnLive.classList.contains('pending') && !bar.btnLive.classList.contains('on') && !bar.btnSim.classList.contains('on'));
  bar.render(SIM, idleV, { ok: false, kind: 'file' });
  check('ModeBar offline: LIVE dimmed, title = the reason', bar.btnLive.classList.contains('off') && bar.btnLive.title.includes('opened as a file'));
  bar.btnLive.fire('click'); bar.btnSim.fire('click'); bar.btnStop.fire('click');
  const pickV = { state: 'pick', sel: null, pending: true, stop: false, card: { kind: 'pick', msg: 'Which armband does the worker wear?', cls: '', details: '', note: '', chips: [{ dev: 'arm-fab0', text: 'arm-fab0 · real board' }, { dev: 'arm-fab1', text: 'arm-fab1 · real board' }], btns: [{ id: 'cancel', text: 'Cancel' }], url: false, urlValue: U } };
  bar.render(SIM, pickV, { ok: true });
  check('ModeBar pick card: chips', bar.chipBtns.length === 2 && bar.chipBtns[1].textContent === 'arm-fab1 · real board' && bar.urlRow.classList.contains('hide'));
  bar.chipBtns[0].fire('click'); bar.cardBtns[0].fire('click');
  bar.linkUrl.fire('click');
  check('ModeBar: Change hub URL opens the URL row, prefilled', !bar.urlRow.classList.contains('hide') && bar.urlInp.value === U);
  bar.urlInp.value = 'http://127.0.0.1:9005';
  bar.btnUrlGo.fire('click');
  bar.linkAdv.fire('click');
  check('ModeBar clicks -> handlers', calls.join(',') === 'again,watch,live,sim,stop,pick:arm-fab0,cancel,connect:http://127.0.0.1:9005,adv', calls.join(','));
  check('ModeBar: no crash without getBoundingClientRect / style.setProperty', bar.measure() === null);
  bar.dispose();
  check('ModeBar dispose: px-mode-on removed', !document.body.classList.contains('px-mode-on') && bar.root === null);

  // LiveSwitch: stub deps, manual timers and a fake clock (no network)
  const settle = async () => { for (let i = 0; i < 3; i++) await new Promise((r) => setImmediate(r)); };
  const cards = [];
  const mkSw = (o = {}) => {
    const log = { connect: [], getStatus: 0, start: [], cancel: 0, attach: 0, prepare: 0, toSim: 0, menu: 0, watch: 0, status: 0, showLive: 0, bad: [] };
    const timers = new Map(); let tid = 0;
    const clock = { t: 1000 };
    const smem = new Map(); if (o.saved) smem.set('px3d.hub.url.v1', o.saved);
    const store = MD.hubStore({ getItem: (k) => (smem.has(k) ? smem.get(k) : null), setItem: (k, v) => smem.set(k, String(v)) });
    const H = { status: o.status || (() => ({ ok: true, session: false, connected: false, url: null, armbands: {} })), connect: o.connect || null, start: o.start || null };
    const deps = {
      ready: () => Promise.resolve(false),
      available: () => o.avail || { ok: true },
      getStatus: async () => { log.getStatus++; return { ok: true, status: 200, json: H.status(log.getStatus) }; },
      connect: (url) => {
        log.connect.push(url);
        if (/:(8080|8081)$/.test(url)) log.bad.push(url);          // never the real hubs in tests
        return H.connect ? H.connect(url) : Promise.resolve({ ok: true, status: 200, json: H.status(0) });
      },
      onStatus: () => log.status++,
      attach: () => log.attach++,
      startDrive: (dev) => { log.start.push(dev); return H.start ? H.start(dev) : Promise.resolve({ ok: true }); },
      cancel: () => log.cancel++, prepare: () => log.prepare++, toSim: () => log.toSim++, toggleMenu: () => log.menu++, watchReplay: () => log.watch++, openPanel: () => {}, showLive: () => log.showLive++,
      store, search: o.search || '',
      now: () => clock.t,
      setTimeout: (f, ms) => { const id = ++tid; timers.set(id, { f, at: clock.t + ms }); return id; },
      clearTimeout: (id) => { timers.delete(id); },
    };
    const sw = new MD.LiveSwitch(deps);
    const run = async (ms = 0) => {
      clock.t += ms;
      for (let guard = 0; guard < 50; guard++) {
        const due = [...timers].filter(([, x]) => x.at <= clock.t).sort((a, b) => a[1].at - b[1].at);
        if (!due.length) break;
        for (const [id, x] of due) { if (!timers.has(id)) continue; timers.delete(id); x.f(); }
        await settle();
      }
      await settle();
      if (sw.card) cards.push(sw.card);
    };
    return { sw, log, timers, clock, smem, H, run };
  };
  const P1 = 'http://127.0.0.1:9101';
  const conn = (url, armbands, o = {}) => ({ ok: true, session: true, connected: true, url, msgs: 5, last_error: null, armbands, ...o });
  const BANDS2 = { 'arm-fab0': A(false, 0.5), 'arm-02': A(true, 0.4) };
  const NOSESSION = { ok: true, session: false, connected: false, url: null, armbands: {} };
  const allBad = [];

  // (a) ?hub= param, empty store: connect(param), auto-pick the real board, start the drive
  const a = mkSw({ search: '?hub=' + P1, status: (n) => (n ? NOSESSION : conn(P1, BANDS2)) });
  check('switch: target() = the param, no call', a.sw.target() === P1 && a.log.getStatus === 0 && a.log.connect.length === 0);
  a.sw.goLive(); await a.run();
  check('switch (a): connect(param) once, prepare, start arm-fab0', JSON.stringify(a.log.connect) === JSON.stringify([P1]) && a.log.prepare === 1 && JSON.stringify(a.log.start) === '["arm-fab0"]', JSON.stringify(a.log));
  check('switch (a): starting, LIVE pending, store = param', a.sw.state === 'starting' && a.sw.view().pending === true && a.sw.view().sel === null && a.smem.get('px3d.hub.url.v1') === P1 && a.sw.dev === 'arm-fab0');
  check('switch (a): starting card text', a.sw.card.msg === 'Starting: arm-fab0 walks the worker along the scenario walk (camera follows, buzz on)…');
  check('startingText: farm (unchanged) / construction (driven crew member + help walk)', MD.startingText('arm-fab0') === a.sw.card.msg
    && MD.startingText('arm-fab0', { worker: 'arm-09', n: 2 }) === 'Starting: arm-fab0 walks arm-09 on the construction site (camera follows, buzz on). On a fall the 2 nearest crew walk over to help (simulated).');
  a.sw.goLive(); await a.run();
  check('switch: a second LIVE click while starting changes nothing', a.log.connect.length === 1 && a.log.start.length === 1 && a.sw.state === 'starting');
  await a.run(20000);
  check('switch: still starting after 20 s', a.sw.card.msg === 'Still starting… the server is preparing the live run.');
  // (j) frame(live) -> running; Stop -> stopping -> ended -> sim -> idle
  a.sw.frame(LIVE);
  check('switch (j): frame(live) -> running with Stop, LIVE lit, no card', a.sw.state === 'running' && a.sw.view().stop === true && a.sw.view().sel === 'live' && a.sw.card === null && a.sw.want === 'live');
  a.sw.stop();
  check('switch (j): stop -> stopping + cancel', a.sw.state === 'stopping' && a.log.cancel === 1 && a.sw.view().stop === false && a.sw.card.msg === 'Stopping… saving the live run.');
  cards.push(a.sw.card);
  a.sw.frame(REP);
  a.sw.onLiveEnded({ t: 42, duration: 120, cancelled: true, warnings: { sent: 3 } }, { shown: true });
  check('switch (j): onLiveEnded shown -> ended card', a.sw.state === 'ended' && a.sw.card.msg.startsWith('Live run stopped at 42.0 s · 3 buzzes sent') && a.sw.card.btns.map((b) => b.id).join() === 'again,watch' && a.sw.view().sel === null);
  cards.push(a.sw.card);
  a.sw.frame(REP);
  check('switch: ended stays while the replay is on screen', a.sw.state === 'ended');
  a.sw.frame(SIM);
  check('switch (j): frame(sim) -> idle (Scenarios menu / Run)', a.sw.state === 'idle' && a.sw.card === null && a.sw.view().sel === 'sim');
  allBad.push(...a.log.bad);

  // (b) saved URL, the server session already uses it: no POST, start at once
  const P2 = 'http://127.0.0.1:9102';
  const b = mkSw({ saved: P2, status: () => conn(P2, { 'arm-fab0': A(false, 0.5) }) });
  check('switch (b): target() = the saved URL', b.sw.target() === P2);
  b.sw.goLive(); await b.run();
  check('switch (b): session up -> connect NOT called, start', b.log.connect.length === 0 && b.log.getStatus === 1 && JSON.stringify(b.log.start) === '["arm-fab0"]' && b.sw.state === 'starting');

  // (c) nothing saved, no param: the 8081 default, no call at all
  const c = mkSw();
  check('switch (c): target() = http://127.0.0.1:8081, no call, no timer', c.sw.target() === 'http://127.0.0.1:8081' && c.log.getStatus === 0 && c.log.connect.length === 0 && c.timers.size === 0);

  // (d) the hub is not running: error after 6 s, keeps polling, continues by itself
  const P3 = 'http://127.0.0.1:9103';
  let hubUp = false;
  const refused = 'ConnectionRefusedError: [WinError 10061] No connection could be made because the target machine actively refused it';
  const d = mkSw({ search: '?hub=' + P3, status: (n) => (n === 1 ? NOSESSION : hubUp ? conn(P3, { 'arm-fab0': A(false, 0.5) }) : { ok: true, session: true, connected: false, url: P3, last_error: refused, armbands: {} }) });
  d.sw.goLive(); await d.run();
  check('switch (d): connect reply not connected -> connecting, polling', d.sw.state === 'connecting' && d.log.connect.length === 1 && d.timers.size === 1 && d.sw.view().pending === true);
  await d.run(500);
  check('switch (d): still connecting before 6 s', d.sw.state === 'connecting' && d.log.getStatus >= 2);
  await d.run(6000);
  check('switch (d): error after 6 s, plain words + details', d.sw.state === 'error' && d.sw.card.msg === 'No hub is running at http://127.0.0.1:9103. Start the hub, then press Connect.' && d.sw.card.details.startsWith('Details: ConnectionRefusedError') && d.sw.card.btns.map((x) => x.id).join() === 'connect,url,cancel');
  check('switch (d): store untouched, LIVE not pending, SIM not lit', !d.smem.has('px3d.hub.url.v1') && d.sw.view().pending === false && d.sw.view().sel === null);
  const nPoll = d.log.getStatus;
  await d.run(1000);
  check('switch (d): the error card keeps polling (1 Hz)', d.log.getStatus === nPoll + 1 && d.sw.state === 'error');
  check('switch: retry with a bad URL -> the "Type the hub as" text', d.sw.retry('127.0.0.1') === false && d.sw.card.msg === 'Type the hub as http://<ip>:<port>, for example http://127.0.0.1:8081.' && d.sw.state === 'error');
  hubUp = true;
  await d.run(1000);
  check('switch (d): a later connected poll continues by itself -> starting', d.sw.state === 'starting' && JSON.stringify(d.log.start) === '["arm-fab0"]' && d.smem.get('px3d.hub.url.v1') === P3 && d.log.connect.length === 1);
  allBad.push(...d.log.bad);

  // (e) two simulated bands: ask; a chip starts that band
  const e = mkSw({ search: '?hub=' + P1, status: (n) => (n ? NOSESSION : conn(P1, { 'arm-03': A(true, 0.6), 'arm-02': A(true, 0.4) })) });
  e.sw.goLive(); await e.run();
  check('switch (e): pick card, 2 simulated chips + the note', e.sw.state === 'pick' && e.sw.card.chips.length === 2 && e.sw.card.chips.every((x) => x.text.includes('· simulated')) && e.sw.card.note === 'No real board found: these are simulated armbands.' && e.log.start.length === 0);
  e.H.status = () => conn(P1, { 'arm-03': A(true, 0.6), 'arm-02': A(true, 0.4) });
  await e.run(500);
  check('switch (e): pick keeps asking on each poll', e.sw.state === 'pick' && e.log.start.length === 0 && e.log.getStatus === 2);
  e.sw.pick('arm-03'); await e.run();
  check('switch (e): pick(arm-03) -> startDrive(arm-03)', JSON.stringify(e.log.start) === '["arm-03"]' && e.sw.state === 'starting');

  // (f) no band online: waiting, the hint after 10 s
  const f = mkSw({ search: '?hub=' + P1, status: (n) => (n === 1 ? NOSESSION : conn(P1, { 'arm-03': A(false, null, { stale: true }) })) });
  f.sw.goLive(); await f.run();
  check('switch (f): waiting + who is not sending', f.sw.state === 'waiting' && f.sw.card.msg === 'Hub connected. Waiting for an armband to send data…' && f.sw.card.note === 'Not sending now: arm-03');
  await f.run(11000);
  check('switch (f): after 10 s the "switched on?" hint', f.sw.state === 'waiting' && f.sw.card.cls === 'warn' && f.sw.card.msg.includes('no armband is sending data') && f.sw.card.msg.includes('same Wi-Fi'));
  f.H.status = () => ({ ok: true, session: true, connected: false, url: P1, last_error: 'TimeoutError: timed out', armbands: {} });
  await f.run(500); await f.run(7000);
  check('switch: connected false > 6 s while waiting -> "stopped answering"', f.sw.state === 'error' && f.sw.card.msg === `The hub at ${P1} stopped answering. Start the hub, then press Connect.`);

  // (g) SIMULATION while the connect is pending: never starts
  let relG;
  const g = mkSw({ search: '?hub=' + P1, connect: () => new Promise((r) => { relG = r; }) });
  g.sw.goLive(); await g.run();
  check('switch (g): connecting', g.sw.state === 'connecting' && g.log.connect.length === 1);
  g.sw.goSim();
  check('switch (g): SIMULATION -> idle, no menu toggle', g.sw.state === 'idle' && g.sw.card === null && g.log.menu === 0);
  relG({ ok: true, status: 200, json: conn(P1, { 'arm-fab0': A(false, 0.5) }) }); await g.run(); await g.run(1000);
  check('switch (g): the late connect reply starts nothing', g.log.start.length === 0 && g.sw.state === 'idle' && g.timers.size === 0);

  // (h) SIMULATION while starting; the drive reply comes later -> cancel once, never shown
  let relH;
  const h = mkSw({ search: '?hub=' + P1, start: () => new Promise((r) => { relH = r; }), status: (n) => (n ? NOSESSION : conn(P1, { 'arm-fab0': A(false, 0.5) })) });
  h.sw.goLive(); await h.run();
  check('switch (h): starting', h.sw.state === 'starting' && h.log.start.length === 1);
  h.sw.goSim();
  relH({ ok: true }); await h.run();
  check('switch (h): late ok -> cancel() once, discarded', h.log.cancel === 1 && h.sw.state === 'idle' && h.sw.discarding() === true);
  h.sw.frame(LIVE);
  check('switch (h): its frames never light LIVE', h.sw.state === 'stopping' && h.sw.view().stop === false);
  h.sw.onLiveEnded({ t: 1, cancelled: true }, { discarded: true });
  check('switch (h): discarded end -> idle', h.sw.state === 'idle' && h.sw.want === 'sim');

  // (h2) SIMULATION while starting AFTER the drive reply (ok; its first frames are not here yet):
  // the run is on the server, so it is cancelled at once and never lights LIVE
  const h2 = mkSw({ search: '?hub=' + P1, status: (n) => (n ? NOSESSION : conn(P1, { 'arm-fab0': A(false, 0.5) })) });
  h2.sw.goLive(); await h2.run();
  check('switch (h2): starting, the drive reply was ok, nothing cancelled', h2.sw.state === 'starting' && h2.log.start.length === 1 && h2.log.cancel === 0);
  h2.sw.goSim();
  check('switch (h2): SIMULATION -> cancel() once, discarded, Stop hidden', h2.log.cancel === 1 && h2.sw.discarding() && h2.sw.state === 'stopping' && h2.sw.view().stop === false && h2.sw.want === 'sim');
  h2.sw.frame(LIVE);
  check('switch (h2): its first frames never make it running', h2.sw.state === 'stopping' && h2.sw.want === 'sim');
  h2.sw.onLiveEnded({ t: 0.5, cancelled: true }, { discarded: true });
  check('switch (h2): discarded end -> idle, no card', h2.sw.state === 'idle' && h2.sw.card === null);
  const h3 = mkSw({ search: '?hub=' + P1, connect: () => Promise.resolve({ ok: false, status: 409, json: { ok: false, error: 'a live run is in progress; cancel it first' } }) });
  h3.sw.goLive(); await h3.run();
  h3.sw.goSim();
  check('switch: Cancel while attaching to a run in progress -> cancel(), discarded', h3.log.attach === 1 && h3.log.cancel === 1 && h3.sw.discarding() && h3.sw.state === 'stopping');
  // the 30 s fallback (no end ever came) must not leave the discard flag on for a later run
  const h4 = mkSw();
  h4.sw.frame(LIVE); h4.sw.goSim();
  await h4.run(30000);
  check('switch: no end 30 s after SIMULATION -> toSim, idle, discard cleared', h4.sw.state === 'idle' && h4.log.toSim === 1 && h4.sw.discard === false);
  h4.sw.want = 'live';                                   // a run started from the panel (index.js liveWanted)
  h4.sw.frame(LIVE);
  check('switch: ... a later run is followed, not discarded', h4.sw.state === 'running' && !h4.sw.discarding());

  // (p) a drive runs while another scene is on screen (Scenarios menu / Compare during a drive)
  const p = mkSw();
  p.sw.frame(LIVE, { driving: true });
  p.sw.frame(SIM, { driving: true });
  check('switch (p): drive off screen -> still running with Stop, neither segment lit', p.sw.state === 'running' && p.sw.view().stop === true && p.sw.view().sel === null);
  p.sw.goLive(); await p.run();
  check('switch (p): LIVE DATA -> showLive(), no status / connect / start', p.log.showLive === 1 && p.log.getStatus === 0 && p.log.connect.length === 0 && p.log.start.length === 0 && p.sw.state === 'running');
  p.sw.frame(LIVE, { driving: true });
  p.sw.goLive(); await p.run();
  check('switch (p): LIVE DATA with the live view on screen changes nothing', p.log.showLive === 1 && p.sw.state === 'running' && p.log.getStatus === 0);
  p.sw.frame(SIM, { driving: false });
  check('switch (p): the drive ended (not driving any more) -> stopping', p.sw.state === 'stopping');

  // (i) offline (file://): off card, no getStatus / connect
  const i = mkSw({ avail: { ok: false, kind: 'file' } });
  i.sw.goLive(); await i.run();
  check('switch (i): off + "opened as a file", no network', i.sw.state === 'off' && i.sw.card.msg.includes('opened as a file') && i.log.getStatus === 0 && i.log.connect.length === 0 && i.sw.view().sel === 'sim');
  const barI = new MD.ModeBar({}); barI.mount(document.body); barI.render(SIM, i.sw.view(), { ok: false, kind: 'file' });
  check('switch (i): the off card has no live lines, only Close', barI.simLine.classList.contains('hide') && barI.cardBtns.map((x) => x.textContent).join() === 'Close');
  barI.dispose();
  i.sw.goSim();
  check('switch: SIMULATION closes the off card (no menu)', i.sw.state === 'idle' && i.log.menu === 0);

  // (k) a drive started from the panel (or a reload mid-drive): LIVE lit, running
  const k = mkSw();
  k.sw.frame(LIVE);
  check('switch (k): frame(live) in idle -> running, want live', k.sw.state === 'running' && k.sw.want === 'live' && k.sw.view().stop === true);
  k.sw.frame(REP);
  check('switch: the live view ends by itself -> stopping', k.sw.state === 'stopping');
  await k.run(30000);
  check('switch: no end within 30 s -> idle', k.sw.state === 'idle');
  const k2 = mkSw();
  k2.sw.frame(LR);
  check('switch: panel Live run -> running + its note card', k2.sw.state === 'running' && k2.sw.card.msg === 'The 3D view shows this run when it ends.');
  cards.push(k2.sw.card);
  k2.sw.goSim();
  check('switch: SIMULATION during a run -> cancel, discard', k2.log.cancel === 1 && k2.sw.want === 'sim' && k2.sw.discarding() && k2.sw.state === 'stopping');
  k2.sw.onLiveEnded({ t: 3 }, { discarded: true });
  check('switch: ... then idle (no ended card)', k2.sw.state === 'idle' && k2.sw.card === null);

  // (l) an invalid ?hub=: badparam, the URL row open, no connect
  const l = mkSw({ search: '?hub=' + encodeURIComponent('https://127.0.0.1:9000') });
  l.sw.goLive(); await l.run();
  check('switch (l): badparam, no getStatus / connect', l.sw.state === 'badparam' && l.sw.card.url === true && l.sw.card.msg === 'The hub address in the page link (?hub=) is not valid: "https://127.0.0.1:9000". Use http://<ip>:<port>, for example http://127.0.0.1:8081.' && l.log.getStatus === 0 && l.log.connect.length === 0);
  const badCard = l.sw.card;
  l.H.status = () => conn('http://127.0.0.1:9106', { 'arm-fab0': A(false, 0.5) });
  l.sw.retry('http://127.0.0.1:9106'); await l.run();
  check('switch (l): Connect with a typed URL -> that URL, remembered when connected', l.sw.target() === 'http://127.0.0.1:9106' && l.sw.state === 'starting' && l.smem.get('px3d.hub.url.v1') === 'http://127.0.0.1:9106');

  // (m) refused starts
  const m = mkSw({ search: '?hub=' + P1, start: () => Promise.resolve({ ok: false, status: 429, error: 'busy' }), status: (n) => (n ? NOSESSION : conn(P1, { 'arm-fab0': A(false, 0.5) })) });
  m.sw.goLive(); await m.run();
  check('switch (m): 429 -> the busy text, no timer', m.sw.state === 'error' && m.sw.card.msg === 'Another run is in progress (another tab, or Run simulation). Wait for it to end, then press LIVE DATA.' && m.timers.size === 0);
  const m2 = mkSw({ search: '?hub=' + P1, connect: () => Promise.resolve({ ok: false, status: 400, json: { ok: false, error: 'url: 8.8.8.8 is not on this machine' } }) });
  m2.sw.goLive(); await m2.run();
  check('switch: connect 400 -> "not allowed"', m2.sw.state === 'error' && m2.sw.card.msg === 'That hub address is not allowed: url: 8.8.8.8 is not on this machine');
  const m3 = mkSw({ search: '?hub=' + P1, connect: () => Promise.resolve({ ok: false, status: 409, json: { ok: false, error: 'a live run is in progress; cancel it first' } }) });
  m3.sw.goLive(); await m3.run();
  check('switch: connect 409 (a run in progress) -> attach, no new start', m3.log.attach === 1 && m3.sw.state === 'starting' && m3.log.start.length === 0);
  m3.sw.frame(LR);
  check('switch: ... frame(live-run) -> running', m3.sw.state === 'running');
  const m4 = mkSw({ search: '?hub=' + P1, start: () => Promise.resolve({ ok: false, status: 400, error: 'settings: bad' }), status: (n) => (n ? NOSESSION : conn(P1, { 'arm-fab0': A(false, 0.5) })) });
  m4.sw.goLive(); await m4.run();
  check('switch: other start failure -> "Could not start live"', m4.sw.state === 'error' && m4.sw.card.msg === 'Could not start live: settings: bad');
  const m5 = mkSw();
  m5.sw.frame(LIVE);
  m5.sw.onLiveEnded({ error: 'proxsim crashed' }, { error: 'proxsim crashed' });
  check('switch: a failed run -> "The live run failed"', m5.sw.state === 'error' && m5.sw.card.msg === 'The live run failed: proxsim crashed');
  const m6 = mkSw(); m6.sw.frame(LIVE); m6.sw.onLiveEnded(null, { none: true });
  check('switch: the run is gone -> its text', m6.sw.state === 'error' && m6.sw.card.msg === 'The live run is gone (the server restarted?). Press LIVE DATA to start again.');

  // (n) SIMULATION in idle with no card: the Scenarios menu; on the replay: back to the scenes
  const n = mkSw();
  n.sw.goSim();
  check('switch (n): SIMULATION in idle toggles the Scenarios menu', n.log.menu === 1 && n.sw.state === 'idle' && n.log.toSim === 0);
  n.sw.want = 'live'; n.sw.onLiveEnded({ t: 9, cancelled: true }, { shown: true }); n.sw.frame(REP);
  n.sw.goSim();
  check('switch: SIMULATION on the replay -> toSim, idle', n.log.toSim === 1 && n.sw.state === 'idle' && n.log.menu === 1);

  // (o) dispose clears the timers; a disposed switch does nothing
  const o = mkSw({ search: '?hub=' + P1, status: () => ({ ok: true, session: true, connected: false, url: P1, armbands: {} }) });
  o.sw.goLive(); await o.run();
  check('switch (o): session on that URL -> no POST, a poll timer is pending', o.timers.size === 1 && o.sw.state === 'connecting' && o.log.connect.length === 0);
  o.sw.dispose();
  check('switch (o): dispose clears the timers', o.timers.size === 0 && o.sw.state === 'idle');
  o.sw.goLive(); await o.run();
  check('switch (o): disposed -> goLive does nothing', o.log.getStatus === 1 && o.sw.state === 'idle');
  // reset (a presentation starts)
  const r = mkSw({ search: '?hub=' + P1, status: () => ({ ok: true, session: true, connected: false, url: P1, armbands: {} }) });
  r.sw.goLive(); await r.run(); r.sw.reset();
  check('switch: reset -> idle, no card, no timers', r.sw.state === 'idle' && r.sw.card === null && r.timers.size === 0);
  for (const x of [b, e, f, g, h, h2, h3, h4, i, k, k2, l, m, m2, m3, m4, n, o, p, r]) allBad.push(...x.log.bad);
  check('switch: no test ever connect()s to 8080 / 8081', allBad.length === 0, allBad.join());

  // every card but "off" shows the exact sentence + the disclaimer (rendered); the panel's non-drive
  // Live run (scripted motion, health from the band) shows the disclaimer but not the drive sentence
  const barC = new MD.ModeBar({}); barC.mount(document.body);
  const nd = mkSw(); nd.sw.want = 'live'; nd.sw.onLiveEnded({ t: 5, cancelled: true }, { shown: true, drive: false });
  cards.push(nd.sw.card);
  const live = cards.filter((cd) => cd && cd.kind !== 'off');
  let okCards = 0, okRun = 0;
  for (const cd of live) {
    barC.render(SIM, { state: cd.kind, sel: null, pending: false, stop: false, card: cd }, { ok: true });
    const disc = barC.discText.textContent === DISC && !barC.disc.classList.contains('hide') && barC.msg.textContent === cd.msg;
    if (cd.drive === false) { if (disc && barC.simLine.classList.contains('hide')) okRun++; continue; }
    if (barC.simLine.textContent === SENT && !barC.simLine.classList.contains('hide') && disc) okCards++;
  }
  const kinds = new Set(live.map((cd) => cd.kind));
  const nDrive = live.filter((cd) => cd.drive !== false).length, nRun = live.length - nDrive;
  check('every live card: the exact sentence + "Simulation only. Not safety-certified."', okCards === nDrive && okCards >= 9, okCards + ' / ' + nDrive);
  check('non-drive Live run cards (running note, its ended card): the disclaimer, no drive sentence', okRun === nRun && nRun >= 2 && live.some((cd) => cd.kind === 'ended' && cd.drive === false), okRun + ' / ' + nRun);
  check('cards covered: connecting, waiting, pick, starting, stopping, ended, error, badparam, running', ['connecting', 'waiting', 'pick', 'starting', 'stopping', 'ended', 'error', 'badparam', 'running'].every((x) => kinds.has(x)), [...kinds].join());
  barC.render(SIM, { state: 'badparam', sel: null, pending: false, stop: false, card: badCard }, { ok: true });
  check('badparam card: the URL row is open, prefilled', !barC.urlRow.classList.contains('hide') && barC.urlInp.value === 'http://127.0.0.1:8081');
  // the error card has its own [Change hub URL] button: the small link under it is hidden there only
  const errCard = live.find((cd) => cd.kind === 'error' && (cd.btns || []).some((x) => x.id === 'url'));
  const pickCard = live.find((cd) => cd.kind === 'pick');
  barC.render(SIM, { state: 'error', sel: null, pending: false, stop: false, card: errCard }, { ok: true });
  const linkHiddenOnError = barC.linkUrl.classList.contains('hide');
  barC.render(SIM, { state: 'pick', sel: null, pending: true, stop: false, card: pickCard }, { ok: true });
  check('error card: no second "Change hub URL" link; the pick card keeps it', !!errCard && !!pickCard && linkHiddenOnError && !barC.linkUrl.classList.contains('hide'));
  barC.dispose();
}

// ------------------------------------------------------------------ 14. assist.js: the help walk texts + the drive card line
const AS = await imp('src/sandbox/assist.js');
{
  const meta = { assist: { radius_m: 40.0, n: 2, stop_m: 1.2, states: ['going', 'arrived', 'returning'], cols: ['worker', 'state', 'rem_m', 'dist_m', 'eta_s'] },
    workers: Array.from({ length: 16 }, (_, j) => ({ id: 'arm-' + String(j + 1).padStart(2, '0') })) };
  check('assistOf: no block / farm frame / no frame -> null', AS.assistOf({ t: 1 }, meta) === null && AS.assistOf(null, meta) === null && AS.assistOf({ assist: null }, meta) === null);
  const fr = { t: 15.05, assist: { ep: 1, to: 8, x: 45.5, y: 19.94, down: 1, h: [[6, 0, 12.4, 13.1, 7.6], [10, 1, 0, 1.2, 0], [12, 2, 9.0, 20.0, 6.9]] } };
  const a = AS.assistOf(fr, meta);
  check('assistOf: episode keys', a.ep === 1 && a.to === 8 && a.x === 45.5 && a.y === 19.94 && a.down === true && a.why === null && a.helpers.length === 3);
  check('assistOf: helper rows (index, id from meta, state name, numbers), server order', JSON.stringify(a.helpers) === JSON.stringify([
    { j: 6, id: 'arm-07', state: 'going', rem: 12.4, dist: 13.1, eta: 7.6 }, { j: 10, id: 'arm-11', state: 'arrived', rem: 0, dist: 1.2, eta: 0 }, { j: 12, id: 'arm-13', state: 'returning', rem: 9, dist: 20, eta: 6.9 }]), JSON.stringify(a.helpers));
  check('assistOf: cached per frame block (same object)', AS.assistOf(fr, meta) === a);
  const colsMeta = { ...meta, assist: { ...meta.assist, cols: ['state', 'worker', 'eta_s', 'rem_m', 'dist_m'] } };
  const b = AS.assistOf({ assist: { ep: 2, to: 8, x: 1, y: 2, down: 1, h: [[0, 6, 7.6, 12.4, 13.1]] } }, colsMeta);
  check('assistOf: columns follow meta.assist.cols', b.helpers[0].j === 6 && b.helpers[0].state === 'going' && b.helpers[0].rem === 12.4 && b.helpers[0].eta === 7.6 && b.helpers[0].dist === 13.1);
  check('assistOf: junk rows dropped (bad index, unknown state)', AS.assistOf({ assist: { ep: 1, to: 8, x: 0, y: 0, down: 1, h: [null, ['x', 0, 1, 1, 1], [3, 9, 1, 1, 1], [3, 0, 1, 1, 1]] } }, meta).helpers.length === 1);
  check('assistOf: without meta.assist (defaults) / without workers (fallback id)', AS.assistOf({ assist: { ep: 1, to: 0, x: 0, y: 0, down: 0, h: [[2, 2, 3, 4, 5]] } }, {}).helpers[0].id === 'worker 3' && AS.assistOf({ assist: { ep: 1, to: 0, x: 0, y: 0, down: 0, h: [[2, 2, 3, 4, 5]] } }, {}).helpers[0].state === 'returning');
  // helper labels (metres Math.round, seconds Math.ceil)
  check('helperLabel: going', AS.helperLabel(a.helpers[0]) === 'arm-07 coming to help · 12 m · 8 s', AS.helperLabel(a.helpers[0]));
  check('helperLabel: rounding 12.5 m -> 13, 7.01 s -> 8, 0.4 m -> 1 (going: at least 1 m)', AS.helperLabel({ id: 'arm-02', state: 'going', rem: 12.5, eta: 7.01 }) === 'arm-02 coming to help · 13 m · 8 s' && AS.helperLabel({ id: 'arm-02', state: 'going', rem: 0.4, eta: 0.2 }) === 'arm-02 coming to help · 1 m · 1 s');
  check('helperLabel: the last ticks before "with you" (0 m, 0 s) still read 1 m · 1 s', AS.helperLabel({ id: 'arm-02', state: 'going', rem: 0, eta: 0 }) === 'arm-02 coming to help · 1 m · 1 s' && AS.helperLabel({ worker: 'arm-02', state: 'going', rem_m: 0.1, eta_s: 0.04 }) === 'arm-02 coming to help · 1 m · 1 s');
  check('helperLabel: arrived "with you", returning null (normal badge)', AS.helperLabel(a.helpers[1]) === 'arm-11 with you' && AS.helperLabel(a.helpers[2]) === null && AS.helperLabel(null) === null);
  check('helperLabel: drive.assist shape too', AS.helperLabel({ worker: 'arm-05', state: 'going', rem_m: 3.2, eta_s: 2.1 }) === 'arm-05 coming to help · 3 m · 3 s');
  // fallen labels
  const ep = (h, o = {}) => ({ ep: 1, to: 8, x: 0, y: 0, down: true, why: null, helpers: h, ...o });
  const G = (id) => ({ id, state: 'going', rem: 10, eta: 6 }), Ar = (id) => ({ id, state: 'arrived', rem: 0, eta: 0 }), Rt = (id) => ({ id, state: 'returning', rem: 5, eta: 4 });
  check('fallenLabel: 2 going -> "FALL: 2 coming"', AS.fallenLabel(ep([G('arm-07'), G('arm-11')]), 40) === 'FALL: 2 coming');
  check('fallenLabel: 1 arrived + 1 going -> "HELP: arm-07 with you · 1 coming"', AS.fallenLabel(ep([Ar('arm-07'), G('arm-11')]), 40) === 'HELP: arm-07 with you · 1 coming');
  check('fallenLabel: 2 arrived -> "HELP: arm-07, arm-11 with you"', AS.fallenLabel(ep([Ar('arm-07'), Ar('arm-11')]), 40) === 'HELP: arm-07, arm-11 with you');
  check('fallenLabel: nobody (radius) -> "FALL: no one within 40 m"', AS.fallenLabel(ep([], { why: 'radius' }), 40) === 'FALL: no one within 40 m' && AS.fallenLabel(ep([], { why: 'radius' }), 35.4) === 'FALL: no one within 35 m');
  check('fallenLabel: no route -> "FALL: no walking route"', AS.fallenLabel(ep([], { why: 'route' }), 40) === 'FALL: no walking route');
  check('fallenLabel: up again (down 0, helpers returning) -> null', AS.fallenLabel(ep([Rt('arm-07')], { down: false }), 40) === null && AS.fallenLabel(null) === null);
  check('fallenLabel: from a frame block (assistOf)', AS.fallenLabel(a, AS.assistRadius(meta)) === 'HELP: arm-11 with you · 1 coming');
  check('assistRadius: meta.assist.radius_m, else 40', AS.assistRadius(meta) === 40 && AS.assistRadius({ assist: { radius_m: 25 } }) === 25 && AS.assistRadius({}) === 40 && AS.assistRadius(null) === 40);
  // drive card line (drive.assist, SPEC 5.3)
  const da = (h, o = {}) => ({ ep: 1, down: true, radius_m: 40.0, why: null, target: { worker: 'arm-09', x: 45.5, y: 19.94 }, helpers: h, ...o });
  const dG = (w, rem, eta) => ({ worker: w, index: 6, state: 'going', rem_m: rem, dist_m: rem, eta_s: eta });
  check('cardLine: two going (rounded, server order)', AS.cardLine(da([dG('arm-07', 12.4, 7.6), dG('arm-11', 18.2, 11.4)]), 40) === 'Help: arm-07 12 m (8 s), arm-11 18 m (12 s) · simulated');
  check('cardLine: arrived "with you"', AS.cardLine(da([{ worker: 'arm-07', index: 6, state: 'arrived', rem_m: 0, dist_m: 1.2, eta_s: 0 }, dG('arm-11', 3.5, 2.2)]), 40) === 'Help: arm-07 with you, arm-11 4 m (3 s) · simulated');
  check('cardLine: nobody within the radius / no route', AS.cardLine(da([], { why: 'radius' }), 40) === 'Help: no one within 40 m · simulated' && AS.cardLine(da([], { why: 'route' }), 40) === 'Help: no walking route · simulated');
  check('cardLine: the radius of the block wins', AS.cardLine(da([], { why: 'radius', radius_m: 30 }), 40) === 'Help: no one within 30 m · simulated');
  check('cardLine: null / up again -> ""', AS.cardLine(null) === '' && AS.cardLine(da([{ worker: 'arm-07', state: 'returning', rem_m: 5, eta_s: 4 }], { down: false })) === '');
  check('cardLine says simulated', AS.ASSIST_SIM === 'simulated' && AS.cardLine(da([dG('arm-07', 1, 1)])).endsWith(' · simulated'));
  check('cardLine: a going helper shows at least 1 m (1 s)', AS.cardLine(da([dG('arm-07', 0.3, 0.04), dG('arm-11', 0, 0)]), 40) === 'Help: arm-07 1 m (1 s), arm-11 1 m (1 s) · simulated');
  check('cardLine: the frame shape (assistOf) too', AS.cardLine(a, 40) === 'Help: arm-07 12 m (8 s), arm-11 with you · simulated', AS.cardLine(a, 40));
  check('cardGoing: someone on the way / all arrived', AS.cardGoing(da([dG('arm-07', 1, 1)])) === true && AS.cardGoing(da([{ worker: 'arm-07', state: 'arrived' }])) === false && AS.cardGoing(null) === false);
  check('ASSIST_CSS: one amber rule for the helper badge', /\.badge\.assist \{[^}]*background: #78350f; color: #fde68a;/.test(AS.ASSIST_CSS));
  // the drive card (DOM stub): help line shown / hidden, colour class, disclaimer elsewhere unchanged
  const ov = new DV.DriveOverlay({});
  ov.show('path');
  check('drive card: help line hidden at start', ov.helpEl.textContent === '' && ov.helpEl.classList.contains('hide'));
  ov.update({ speed: 0, source: 'fallen', fallen: true, fall_test: true, assist: da([dG('arm-07', 12.4, 7.6), dG('arm-11', 18.2, 11.4)]) }, { running: true, t: 16, duration: 120, cmds: { 'backhoe-1': 'GO', 'crane-1': 'STOP' }, worst: { 'backhoe-1': 'arm-09', 'crane-1': 'arm-11' }, worker: 'arm-09', warnings: { sent: 0, failed: 0 } });
  check('drive card: help line while going (amber)', ov.helpEl.textContent === 'Help: arm-07 12 m (8 s), arm-11 18 m (12 s) · simulated' && !ov.helpEl.classList.contains('hide') && !ov.helpEl.classList.contains('all'));
  check('drive card: machine = the command on the driven worker only (crane STOP is for arm-11)', ov.runEl.textContent.includes('machine GO (backhoe-1)'), ov.runEl.textContent);
  ov.update({ speed: 0, source: 'fallen', fallen: true, assist: da([{ worker: 'arm-07', state: 'arrived', rem_m: 0, eta_s: 0 }, { worker: 'arm-11', state: 'arrived', rem_m: 0, eta_s: 0 }]) }, null);
  check('drive card: all with the worker (green)', ov.helpEl.textContent === 'Help: arm-07 with you, arm-11 with you · simulated' && ov.helpEl.classList.contains('all'));
  ov.update({ speed: 0, source: 'fallen', fallen: true, assist: da([], { why: 'radius' }) }, null);
  check('drive card: "no one within 40 m" (amber)', ov.helpEl.textContent === 'Help: no one within 40 m · simulated' && !ov.helpEl.classList.contains('all'));
  ov.update({ speed: 1.3, source: 'band', fallen: false, assist: da([{ worker: 'arm-07', state: 'returning', rem_m: 5, eta_s: 4 }], { down: false }) }, null);
  check('drive card: hidden after the clear (helpers walking back)', ov.helpEl.textContent === '' && ov.helpEl.classList.contains('hide'));
  ov.update({ speed: 1.3, source: 'band', fallen: false }, null);
  check('drive card: hidden on a farm drive (no assist key)', ov.helpEl.classList.contains('hide') && ov.simLine.textContent === DV.DRIVE_SENTENCE);
  check('machineCmd: one machine (farm) unchanged; none on the worker -> GO', JSON.stringify(DV.machineCmd({ cmds: { 'tractor-1': 'SLOW' } })) === '{"cmd":"SLOW","vid":null}'
    && JSON.stringify(DV.machineCmd({ cmds: { a: 'STOP', b: 'SLOW' }, worst: { a: 'arm-01', b: 'arm-02' }, worker: 'arm-09' })) === '{"cmd":"GO","vid":null}'
    && JSON.stringify(DV.machineCmd({ cmds: { a: 'SLOW', b: 'STOP' }, worst: { a: 'arm-09', b: 'arm-09' }, worker: 'arm-09' })) === '{"cmd":"STOP","vid":"b"}'
    && JSON.stringify(DV.machineCmd(null)) === '{"cmd":"-","vid":null}');
  ov.update(null, { running: true, t: 1, duration: 120, cmds: { 'tractor-1': 'SLOW' }, warnings: null });
  check('drive card: farm machine text unchanged', ov.runEl.textContent === 'live 1.0 / 120 s · machine SLOW · no buzz', ov.runEl.textContent);
  // the path line: the farm crossing walk / the site's scripted work walk
  check('pathText: farm = the crossing walk (unchanged)', DV.pathText({ mode: 'path' }, { cmds: {} }) === DV.DRIVE_PATH_TEXT && DV.DRIVE_PATH_TEXT === 'Following the scenario walk: start -> crossing point -> beyond');
  check('pathText: construction site (status base or the assist key) = the scripted work walk', DV.pathText({ worker: 'arm-09', assist: null }, null) === "Following arm-09's scripted work walk" && DV.pathText({ worker: 'arm-03' }, { base: 'construction_site' }) === "Following arm-03's scripted work walk");
  ov.update({ mode: 'path', worker: 'arm-09', path_s: 12.4, path_len: 80.2, assist: null, speed: 1.2, source: 'band' }, { base: 'construction_site', running: true, t: 9, duration: 120, cmds: {}, warnings: null });
  check('drive card: path line on the site', ov.pathEl.textContent === "Following arm-09's scripted work walk (12 / 80 m)" && ov.btnPath.title === "Walk arm-09's scripted work walk at the band speed", ov.pathEl.textContent);
  ov.show('path');
  ov.update({ mode: 'path', worker: 'w', path_s: 3, path_len: 60, speed: 1.2, source: 'band' }, { running: true, t: 2, duration: 32, cmds: { 'tractor-1': 'GO' }, warnings: null });
  check('drive card: a farm drive after it shows the crossing walk again', ov.pathEl.textContent === `${DV.DRIVE_PATH_TEXT} (3 / 60 m)` && ov.btnPath.title.includes('crossing point'), ov.pathEl.textContent + ' / ' + ov.btnPath.title);
  // helpFrom: the frame on screen drives the line; undefined = back to the newest drive.assist
  ov.update({ speed: 0, source: 'fallen', fallen: true, assist: da([dG('arm-07', 12.4, 7.6)]) }, null);
  ov.helpFrom(a, 40);
  check('drive card helpFrom: the displayed frame wins', ov.helpEl.textContent === 'Help: arm-07 12 m (8 s), arm-11 with you · simulated', ov.helpEl.textContent);
  ov.update({ speed: 0, source: 'fallen', fallen: true, assist: da([dG('arm-07', 2.1, 1.3)]) }, null);
  check('drive card helpFrom: kept over a newer server tick', ov.helpEl.textContent === 'Help: arm-07 12 m (8 s), arm-11 with you · simulated', ov.helpEl.textContent);
  ov.helpFrom(undefined);
  check('drive card helpFrom(undefined): the newest drive.assist', ov.helpEl.textContent === 'Help: arm-07 2 m (2 s) · simulated', ov.helpEl.textContent);
  ov.dispose();
  // live.js: construction meta test
  check('isSiteMeta', LV.isSiteMeta({ scenario_meta: { theme: 'construction' } }) === true && LV.isSiteMeta({ scenario_meta: {} }) === false && LV.isSiteMeta(null) === false);
}

console.log(`test_sandbox: ${pass} passed, ${fail} failed (${PX.envelope_vectors.length} envelope vectors, ${nSp} PX_PARAMS S_p vectors, ${nLive} live proxsim S_p cases)`);
if (fail) { for (const f of failures.slice(0, 40)) console.log('FAIL ' + f); process.exit(1); }
