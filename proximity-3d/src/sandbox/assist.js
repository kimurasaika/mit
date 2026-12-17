// assist.js - the construction drive's help walk (ASSIST) in the browser: when the driven worker
// is down, the nearest sim crew walk over (tools/server.py + tools/site_assist.py decide who, the
// path and the numbers). This file only reads what the server wrote (DATA-SCHEMA.md "Construction
// drive and help (ASSIST)") and turns it into the label / card texts.
//
//   assistOf(frame, meta) -> null | {ep, to, x, y, down, why, helpers: [{j, id, state, rem, dist, eta}]}
//   helperLabel(h), fallenLabel(a, radius), cardLine(driveAssist, radius), assistRadius(meta)
//   ensureAssistCss()                                    (one <style> for the HUD badge, DOM guarded)
//
// Pure (node-tested in tools/test_sandbox.mjs), no three.js import. Used by fx.js (dashed lines),
// hud.js (labels) and drive.js (the LIVE DRIVE card). Distances are between SIMULATED positions
// (a real system would use UWB positions), so the card says "simulated".
// Simulation only. Not safety-certified.

export const ASSIST_SIM = 'simulated';
export const ASSIST_STATES = ['going', 'arrived', 'returning'];
export const ASSIST_COLS = ['worker', 'state', 'rem_m', 'dist_m', 'eta_s'];
export const ASSIST_RADIUS_M = 40;
export const ASSIST_STOP_M = 1.2;

const num = (v) => (v == null || v === '' || !Number.isFinite(+v) ? null : +v);
const m0 = (v) => Math.round(v);
const s0 = (v) => Math.ceil(v);
// a helper still on its way shows at least 1 m and 1 s (the last ticks before "with you" round
// to 0 m / 0 s on the server: "coming · 0 m · 0 s" would read as already there)
const m1 = (v) => Math.max(1, m0(v));
const s1 = (v) => Math.max(1, s0(v));

/** meta.assist.radius_m (the search radius, m), else 40 */
export function assistRadius(meta) {
  const r = num(meta && meta.assist && meta.assist.radius_m);
  return r != null && r > 0 ? r : ASSIST_RADIUS_M;
}

// frames never change once appended (timeline rows), so the parsed block is cached per frame block
const CACHE = new WeakMap();

/**
 * frames[k].assist (+ meta.assist.cols / states / meta.workers) -> the episode at that frame, or
 * null (no block: no episode, a farm run or the pre-computed scene). helpers keep the server's order.
 */
export function assistOf(frame, meta) {
  const b = frame && frame.assist;
  if (!b || typeof b !== 'object') return null;
  const hit = CACHE.get(b);
  if (hit && hit.meta === meta) return hit.a;
  const ma = (meta && meta.assist) || {};
  const cols = Array.isArray(ma.cols) && ma.cols.length ? ma.cols : ASSIST_COLS;
  const states = Array.isArray(ma.states) && ma.states.length ? ma.states : ASSIST_STATES;
  const ci = (k, d) => { const i = cols.indexOf(k); return i >= 0 ? i : d; };
  const iW = ci('worker', 0), iS = ci('state', 1), iR = ci('rem_m', 2), iD = ci('dist_m', 3), iE = ci('eta_s', 4);
  const ws = (meta && Array.isArray(meta.workers)) ? meta.workers : [];
  const helpers = [];
  for (const r of Array.isArray(b.h) ? b.h : []) {
    if (!Array.isArray(r) || !Number.isInteger(r[iW])) continue;
    const j = r[iW];
    const st = typeof r[iS] === 'string' ? r[iS] : states[r[iS]];
    if (!ASSIST_STATES.includes(st)) continue;
    helpers.push({ j, id: (ws[j] && ws[j].id) || `worker ${j + 1}`, state: st, rem: num(r[iR]), dist: num(r[iD]), eta: num(r[iE]) });
  }
  const a = {
    ep: Number.isInteger(b.ep) ? b.ep : null,
    to: Number.isInteger(b.to) ? b.to : -1,
    x: num(b.x), y: num(b.y),
    down: !!b.down,
    why: typeof b.why === 'string' ? b.why : null,
    helpers,
  };
  CACHE.set(b, { meta, a });
  return a;
}

/**
 * the label over a helper: going "arm-07 coming to help · 12 m · 8 s" (at least 1 m and 1 s),
 * arrived "arm-07 with you", returning null
 */
export function helperLabel(h) {
  if (!h) return null;
  const id = h.id != null ? h.id : h.worker;
  if (h.state === 'arrived') return `${id} with you`;
  if (h.state !== 'going') return null;
  const rem = num(h.rem != null ? h.rem : h.rem_m), eta = num(h.eta != null ? h.eta : h.eta_s);
  return `${id} coming to help` + (rem != null ? ` · ${m1(rem)} m` : '') + (eta != null ? ` · ${s1(eta)} s` : '');
}

/** going / arrived helpers of an episode (assistOf or drive.assist shape) */
function split(a) {
  const hs = (a && Array.isArray(a.helpers)) ? a.helpers : [];
  const id = (h) => (h.id != null ? h.id : h.worker);
  return { going: hs.filter((h) => h && h.state === 'going'), arrived: hs.filter((h) => h && h.state === 'arrived').map(id) };
}

/** nobody can come: why 'route' -> no walking route; else (radius) no one within the radius */
const nobody = (why, radius) => (why === 'route' ? 'no walking route' : `no one within ${m0(radius)} m`);

/**
 * the label over the fallen (driven) worker while down: "FALL: 2 coming", "HELP: arm-07 with you"
 * (+ " · 1 coming"), "FALL: no one within 40 m", "FALL: no walking route"; null when not down
 */
export function fallenLabel(a, radius = ASSIST_RADIUS_M) {
  if (!a || !a.down) return null;
  const { going, arrived } = split(a);
  if (!going.length && !arrived.length) return `FALL: ${nobody(a.why, radius)}`;
  if (arrived.length) return `HELP: ${arrived.join(', ')} with you` + (going.length ? ` · ${going.length} coming` : '');
  return `FALL: ${going.length} coming`;
}

/**
 * the LIVE DRIVE card line from drive.assist (POST /api/hub/live_frames `drive.assist`) or
 * assistOf(the frame on screen) (both shapes; going helpers at least 1 m and 1 s):
 * "Help: arm-07 12 m (8 s), arm-11 with you · simulated", "Help: no one within 40 m · simulated",
 * "Help: no walking route · simulated"; '' when there is no episode or the worker is up again
 */
export function cardLine(a, radius = ASSIST_RADIUS_M) {
  if (!a || !a.down) return '';
  const hs = Array.isArray(a.helpers) ? a.helpers : [];
  const parts = [];
  for (const h of hs) {
    if (!h) continue;
    const id = h.worker != null ? h.worker : h.id;
    if (h.state === 'arrived') { parts.push(`${id} with you`); continue; }
    if (h.state !== 'going') continue;
    const rem = num(h.rem_m != null ? h.rem_m : h.rem), eta = num(h.eta_s != null ? h.eta_s : h.eta);
    parts.push(`${id}` + (rem != null ? ` ${m1(rem)} m` : '') + (eta != null ? ` (${s1(eta)} s)` : ''));
  }
  const r = num(a.radius_m) || radius;
  return `Help: ${parts.length ? parts.join(', ') : nobody(a.why, r)} · ${ASSIST_SIM}`;
}

/** true while someone is still on the way (the card line is amber), false when all are with the worker */
export function cardGoing(a) {
  return !!(a && a.down && split(a).going.length);
}

// the HUD badge of a helper on its way / with the worker (amber); the fallen worker uses
// 'badge danger alert' (style.css)
export const ASSIST_CSS = '.lbl .badge.assist { background: #78350f; color: #fde68a; border-color: #f59e0b; }';

let cssDone = false;
/** inject ASSIST_CSS once (no-op without a DOM) */
export function ensureAssistCss() {
  if (cssDone || typeof document === 'undefined' || !document.createElement) return false;
  cssDone = true;
  if (document.getElementById && document.getElementById('px-assist-css')) return false;
  const st = document.createElement('style');
  st.id = 'px-assist-css';
  st.textContent = ASSIST_CSS;
  if (document.head && document.head.appendChild) document.head.appendChild(st);
  return true;
}
