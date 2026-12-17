// lead/status.js - the site-lead view of the 3D construction site (?lead=1): one status row per
// worker from the state the app already has, the filter, the counts and the texts. Pure (no DOM, no
// three.js), node-tested in tools/test_lead.mjs.
//
//   const rows = leadRows(state, meta);          // state = Timeline.sample(t), meta = data.meta
//   const n = countRows(rows);                   // {on_site, ok, break, fell, close, walking, ...}
//   rows.filter((r) => matches(r, filter));      // filter = {status, activity, zone}
//   cardLine(row) -> "Worker 9 · Labourer · Site office · Close call · Walking · near Crane CR1 (SLOW, 7 m)"
//
// Status mapping (the same four words and colours as the team's site lead, judge-view/README.md
// "Snapshot"; worst first: fell > break > close > ok):
//   fell  "Fell down"     the proxsim fall flag of the worker (w.fallen / w.falling): a scripted fall,
//                         or with LIVE DATA the band's fall flow at countdown / help and Fall (test) on
//                         the driven worker; also the fallen worker of a help walk while down
//                         (frames[k].assist.to, sandbox/assist.js)
//   break "Needs a break" the worker's heat-strain risk is warning or danger (w.risk >= 2): the hub
//                         band's risk on the driven worker with LIVE DATA, the scripted health
//                         elsewhere. caution stays OK (the band warns the worker first), as in the
//                         team's site lead
//   close "Close call"    a machine issues SLOW or STOP because this worker is near: the worker is the
//                         one the machine's decision acts on (vehicles[i].worst === j, cmd >= 1)
//   ok    "OK"            none of the above
// Activity (filter: Walking / Working / Resting): Down (fallen), Walking (>= 0.35 m/s; a helper of
// a help walk counts as Walking), Resting (standing in the rest area = the workers' camp, except the
// camp's own staff), Working (standing anywhere else: at the work spot).
// Zone: the site's zone rectangles (scenario_meta.site.zones), else "Open site".
// Machine on the card: the machine acting on this worker "near Backhoe BH1 (SLOW, 7 m)"; any other
// machine within NEAR_M only by distance "near Crane CR1, 17 m" (its SLOW / STOP is for someone else).
// Live band (LIVE DATA): the crew member the band drives (arm-09 by default) takes the band's number
// on the team's site lead (BAND_WORKER = judge-view/team-bridge.js ALIAS: arm-fab0 -> Worker 26), so
// the same real person has one name in every tab; a band without an alias keeps the crew name.
// Privacy (same as the site lead): status, zone, activity and the machine nearby only. No core
// temperature, heart rate, skin or PSI is read or shown here (those stay on the worker's own phone).

import { CMDS } from '../timeline.js';
import { shortMachine } from '../sitemap.js';
import { assistOf } from '../sandbox/assist.js';

export const STATUS = ['ok', 'break', 'fell', 'close'];
/** the team's site-lead colours (views/site-lead.html C: ok, rest, fall; close call = its white dot) */
export const STATUS_HEX = { ok: '#2FE0B5', break: '#FF8A1F', fell: '#FF3B4E', close: '#E8EAEE' };
export const STATUS_WORD = { ok: 'OK', break: 'Needs a break', fell: 'Fell down', close: 'Close call' };
const RANK = { ok: 0, close: 1, break: 2, fell: 3 };
export const ACTIVITIES = ['walking', 'working', 'resting'];
export const ACTIVITY_WORD = { walking: 'Walking', working: 'Working', resting: 'Resting', down: 'Down', helping: 'Walking to help' };
export const WALK_MPS = 0.35;
/** a machine farther than this is not named on the card */
export const NEAR_M = 25;
const MACHINE_WORD = { backhoe_loader: 'Backhoe', wrecking_crane: 'Crane', tractor: 'Tractor', tractor_loader: 'Loader tractor', robot: 'Cooling robot' };
const ZONE_WORD = { camp: 'Rest area (camp)' };
export const OPEN_ZONE = { id: 'open', name: 'Open site' };
/** real band -> the worker it is on the team's site lead (same table as judge-view/team-bridge.js ALIAS) */
export const BAND_WORKER = { 'arm-fab0': 'arm-26' };

const site = (meta) => (((meta && meta.scenario_meta) || {}).site) || {};

/** "arm-09" -> 9 (the worker number on the site lead); null when the id has no number */
export function workerNum(id) {
  // "arm-09" / "worker-12" -> 9 / 12; "arm-fab0" (a band name, not a crew number) -> null
  const m = String(id || '').trim().match(/^[A-Za-z]+[-_ ]?0*(\d+)$/);
  return m ? +m[1] : null;
}

/** "Worker 9" (or the id when it has no number) */
export function workerName(id) {
  const n = workerNum(id);
  return n == null ? String(id || 'Worker') : `Worker ${n}`;
}

/** the name of the worker a band drives: "arm-fab0" -> "Worker 26"; null when the band has no alias */
export function bandName(dev) {
  const a = dev && Object.prototype.hasOwnProperty.call(BAND_WORKER, dev) ? BAND_WORKER[dev] : null;
  return a ? workerName(a) : null;
}

/** machine name on the card: "Backhoe BH1", "Crane CR1" */
export function machineName(v) {
  return `${MACHINE_WORD[v.kind] || 'Machine'} ${shortMachine(v)}`;
}

/** the zones of the site: [{id, name, rect}] (labels from the data; the camp is the rest area) */
export function siteZones(meta) {
  return (site(meta).zones || []).filter((z) => Array.isArray(z.rect) && z.rect.length === 4)
    .map((z) => ({ id: z.id, name: ZONE_WORD[z.id] || z.label || z.id, rect: z.rect }));
}

/** the zone at sim point (x, y): the first rectangle that holds it, else Open site */
export function zoneAt(zones, x, y) {
  for (const z of zones) { const r = z.rect; if (x >= r[0] && x <= r[2] && y >= r[1] && y <= r[3]) return z; }
  return OPEN_ZONE;
}

/** the machine nearest worker w within NEAR_M: {i, name, cmd, r, acts} (r = the decision's range when
 *  the machine acts on this worker, else the distance to its nearest receiver); null when none */
export function nearMachine(s, j, meta) {
  const w = s.workers[j];
  if (!w) return null;
  const safety = !meta || meta.safety !== false;
  let best = null;
  s.vehicles.forEach((v, i) => {
    let d = Math.hypot(v.x - w.x, v.y - w.y);
    for (const r of v.rx || []) d = Math.min(d, Math.hypot(r[0] - w.x, r[1] - w.y));
    const acts = safety && v.worst === j && v.cmd >= 1;
    const D = v.dec || {};
    const r = acts && Number.isFinite(D.range) ? D.range : d;
    // the machine that acts on the worker wins over a nearer one that does not
    const key = acts ? -1e6 + r : r;
    if (r <= NEAR_M && (!best || key < best.key)) best = { i, key, name: machineName(v), cmd: !safety ? 'NO SHIELD' : v.failsafe ? 'STOP' : CMDS[v.cmd] || 'GO', r, acts };
  });
  if (best) delete best.key;
  return best;
}

/**
 * One row per worker: {j, id, num, name, role, status, reason, activity, act (filter class),
 * zone, zoneName, machine, live, x, y}. opts.liveIndex: the worker the real band drives (LIVE DATA);
 * opts.liveDev: that band ("arm-fab0"): the row takes its team name (bandName), id stays the crew id.
 */
export function leadRows(s, meta, opts = {}) {
  if (!s || !Array.isArray(s.workers)) return [];
  const zones = opts.zones || siteZones(meta);
  const crews = ((meta && meta.scenario_meta) || {}).crews || {};
  const as = s.frame ? assistOf(s.frame, meta) : null;
  const helping = new Set(as && as.down ? as.helpers.filter((h) => h.state !== 'returning').map((h) => h.j) : []);
  const safety = !meta || meta.safety !== false;
  const acted = new Map();
  if (safety) s.vehicles.forEach((v, i) => { if (v.worst >= 0 && v.cmd >= 1 && !acted.has(v.worst)) acted.set(v.worst, i); });
  const liveAs = opts.liveIndex >= 0 ? BAND_WORKER[opts.liveDev] || null : null;
  return s.workers.map((w, j) => {
    const id = w.id || (w.spec && w.spec.id) || `worker-${j + 1}`;
    const nameId = liveAs && opts.liveIndex === j ? liveAs : id;
    const z = zoneAt(zones, w.x, w.y);
    let status = 'ok', reason = '';
    if (w.fallen || w.falling || (as && as.down && as.to === j)) { status = 'fell'; reason = 'fall reported by the band'; }
    else if (w.risk === 2 || w.risk === 3) { status = 'break'; reason = w.risk === 3 ? 'heat strain: danger' : 'heat strain: warning'; }
    else if (acted.has(j)) { const v = s.vehicles[acted.get(j)]; status = 'close'; reason = `${machineName(v)} ${v.failsafe ? 'STOP' : CMDS[v.cmd]}`; }
    let activity;
    if (status === 'fell') activity = 'down';
    else if (helping.has(j)) activity = 'helping';
    else if ((w.speed || 0) >= WALK_MPS) activity = 'walking';
    else if (z.id === 'camp' && crews[id] !== 'camp') activity = 'resting';
    else if (w.health && /rest|break/i.test(String(w.health.state || ''))) activity = 'resting';
    else activity = 'working';
    const act = activity === 'helping' ? 'walking' : activity;
    return {
      j, id, num: workerNum(nameId), name: workerName(nameId), role: (w.spec && w.spec.role) || '',
      status, reason, activity, act, zone: z.id, zoneName: z.name,
      machine: nearMachine(s, j, meta), live: opts.liveIndex === j, x: w.x, y: w.y,
    };
  });
}

/** worst status first, then worker number */
export function byUrgency(a, b) { return RANK[b.status] - RANK[a.status] || (a.num ?? 1e9) - (b.num ?? 1e9) || a.j - b.j; }

/** counts for the summary strip and the filter chips */
export function countRows(rows) {
  const n = { on_site: rows.length, ok: 0, break: 0, fell: 0, close: 0, walking: 0, working: 0, resting: 0, down: 0, zones: {} };
  for (const r of rows) {
    n[r.status]++;
    if (r.act in n) n[r.act]++;
    n.zones[r.zone] = (n.zones[r.zone] || 0) + 1;
  }
  return n;
}

/** filter = {status: 'all' | ok | break | fell | close, activity: null | walking | working | resting, zone: null | id} */
export function matches(row, f) {
  if (!f) return true;
  if (f.status && f.status !== 'all' && row.status !== f.status) return false;
  if (f.activity && row.act !== f.activity) return false;
  if (f.zone && row.zone !== f.zone) return false;
  return true;
}

/** is any filter set? */
export const filterOn = (f) => !!(f && ((f.status && f.status !== 'all') || f.activity || f.zone));

/** "near Backhoe BH1 (SLOW, 7 m)" when it acts on this worker, else "near Crane CR1, 17 m"; "" (whole metres, at least 1) */
export function machineText(m) {
  if (!m) return '';
  const r = Math.max(1, Math.round(m.r));
  return m.acts ? `near ${m.name} (${m.cmd}, ${r} m)` : `near ${m.name}, ${r} m`;
}

/** the one-line card: "Worker 12 · Labourer · Excavation · Close call · Working · near Backhoe BH1 (SLOW, 7 m)" */
export function cardLine(r) {
  return [r.name, r.role, r.zoneName, STATUS_WORD[r.status], ACTIVITY_WORD[r.activity], machineText(r.machine)].filter(Boolean).join(' · ');
}

/** the headline like the site lead's: the worst thing on site now, else "All N workers are OK".
 *  sub = the rest from the same counts as the summary strip ("14 OK · 1 close call"), never on_site - k */
export function headline(rows, s = null, meta = null) {
  const n = countRows(rows);
  const list = (st) => rows.filter((r) => r.status === st).sort(byUrgency);
  const pl = (k, one, many) => `${k} ${k === 1 ? one : many}`;
  const others = (skip) => [
    `${n.ok} OK`,
    skip !== 'break' && n.break ? `${n.break} need${n.break === 1 ? 's' : ''} a break` : '',
    skip !== 'close' && n.close ? pl(n.close, 'close call', 'close calls') : '',
  ].filter(Boolean).join(' · ');
  if (n.fell) {
    const f = list('fell');
    const as = s && s.frame ? assistOf(s.frame, meta) : null;
    const coming = as && as.down ? as.helpers.filter((h) => h.state === 'going').length : 0;
    const there = as && as.down ? as.helpers.filter((h) => h.state === 'arrived').length : 0;
    const help = there ? ` · ${there} with them` : coming ? ` · ${coming} coming to help` : '';
    return { status: 'fell', text: f.length === 1 ? `${f[0].name} fell down${help}` : `${f.length} workers fell down${help}`, sub: others('fell') };
  }
  if (n.break) {
    const b = list('break');
    if (b.length === 1) return { status: 'break', text: `${b[0].name} needs a break now`, sub: others('break') };
    return { status: 'break', text: `${b.length} workers need a break now`, sub: others('break') };
  }
  if (n.close) {
    const c = list('close');
    if (c.length === 1) return { status: 'close', text: `Close call: ${c[0].name}${c[0].machine ? ' ' + machineText(c[0].machine) : ''}`, sub: others('close') };
    return { status: 'close', text: `${c.length} close calls near machines`, sub: others('close') };
  }
  return { status: 'ok', text: n.on_site ? `All ${n.on_site} workers are OK` : 'No workers on site' };
}

/** the machines for the panel: [{i, id, name, kind, cmd, task, for: row | null, r}] */
export function machineRows(s, meta, rows) {
  const safety = !meta || meta.safety !== false;
  return s.vehicles.map((v, i) => {
    const cmd = !safety ? 'NO SHIELD' : v.failsafe ? 'STOP' : CMDS[v.cmd] || 'GO';
    const w = safety && v.worst >= 0 && v.cmd >= 1 ? rows.find((r) => r.j === v.worst) || null : null;
    const D = v.dec || {};
    const task = v.kind === 'wrecking_crane' ? 'swinging the load' : v.task === 'dig' ? 'digging' : v.task === 'drive' ? 'driving' : v.v > 0.2 ? 'moving' : 'parked';
    return { i, id: v.id, name: machineName(v), kind: v.kind, cmd, task, for: w, r: w && Number.isFinite(D.range) ? D.range : null };
  });
}
