// drive.js - "Drive with band (live)": the browser side of the direction control. The real
// armband sets the driven worker's SPEED on the server (tools/server.py, from its activity
// telemetry); the browser only sends a DIRECTION (keys / on-screen pad, turned into the sim frame
// with the camera) or asks the worker to follow the scenario's own walk path. Position is
// simulated by proxsim on the server; nothing here moves an actor.
//
//   keysToVector(keys) -> [right, fwd]          padToVector(dx, dy, radius) -> [right, fwd]
//   groundBasis(viewDir, screenUp) -> {fwd, right}   (sim frame: x east, y north)
//   toSimDir([right, fwd], basis) -> [dx, dy] | null
//   new KeyCapture({onChange}).install() / uninstall()     (window keydown/keyup, capture phase)
//   new DriveOverlay({onStop, onChange}).show(mode) / update(drive, status) / ctrl(dir) / hide()
//   demoText(demo), fallText(drive), taskText(task), checkText(check)   (card lines, pure)
//   machineCmd(status) -> {cmd, vid}   (the command that concerns the driven worker, pure)
//   pathText(drive, status)            (the path-mode line: farm crossing walk / site work walk)
//   the help line (construction drive, ASSIST): assist.js cardLine of the frame on screen
//   (overlay.helpFrom, every animation frame from index.js), else of drive.assist
//
// No three.js import: the camera vectors are passed in as plain {x, y, z}. The DOM is built with
// document.createElement (never innerHTML for controls). Nothing binds at import or in a
// constructor (tools/test_sandbox.mjs runs this with a DOM stub).
// Simulation only. Not safety-certified.

import { cardLine, cardGoing, ASSIST_RADIUS_M } from './assist.js';

/** the sentence the drive UI always shows (exact text, required) */
export const DRIVE_SENTENCE = 'Position is simulated; speed comes from the band.';
export const DRIVE_LAG_NOTE = 'Speed lags the band: about 2-6 s to start or stop (10 s activity mean, sent every 2 s).';
export const DRIVE_PATH_TEXT = 'Following the scenario walk: start -> crossing point -> beyond';
const PATH_TITLE = 'Walk the scenario path: start -> crossing point -> beyond, at the band speed';
export const DRIVE_MAX_SPEED = 2.5;           // m/s, manual override cap (server DRIVE_MAX_SPEED)
export const PAD_DEADZONE = 0.12;

// ------------------------------------------------------------------ band lines of the card
// The band's 2026-12-16 fields (armband-system/docs/DATA-CONTRACT.md lines 71-72 and 87-89), as the
// server's drive block passes them (tools/server.py band_info): fall_st / fall_left_s, demo, task,
// check. Display only: the server decides fallen (countdown / help) and the speed (act).
const FALL_NOTE = {
  none: '',
  check: ' (fall candidate: NOT fallen, the band waits to see if the worker moves)',
  countdown: '',
  help: ' (help alarm raised)',
};
const names = (a) => (Array.isArray(a) ? a.filter((x) => typeof x === 'string' && x) : []);

/** the demo line, e.g. "band demo: fever, heatstroke (sim hr, skin, core) 742 s left"; '' = off */
export function demoText(demo) {
  if (!demo || typeof demo !== 'object' || Array.isArray(demo)) return '';
  const scn = names(demo.scn).join(', ') || 'no scenario';
  const sim = names(demo.sim).join(', ') || 'no field';
  const left = Number.isFinite(demo.left_s) ? ` ${Math.round(demo.left_s)} s left` : '';
  return `band demo: ${scn} (sim ${sim})${left}`;
}

/** the fall line from the drive block, e.g. "fall: countdown 7 s" (no fall_st: "fall: -") */
export function fallText(d) {
  const st = d && typeof d.fall_st === 'string' ? d.fall_st : null;
  if (!st) return 'fall: -';
  const left = Number.isFinite(d.fall_left_s) && (st === 'check' || st === 'countdown') ? ` ${d.fall_left_s} s` : '';
  return `fall: ${st}${left}${FALL_NOTE[st] || ''}`;
}

/** the task label (experimental teammate model, never used for speed or risk) */
export function taskText(task) {
  return `task: ${typeof task === 'string' && task ? task : '-'} (experimental, display only)`;
}

/** the sensor check flags, '' when none (or not sent) */
export function checkText(check) {
  const c = names(check);
  return c.length ? `sensor check: ${c.join(', ')}` : '';
}

/** a drive on the construction site (status base, or the drive block's assist key: site only) */
function siteDrive(d, st) {
  return !!((st && st.base === 'construction_site') || (d && typeof d === 'object' && 'assist' in d));
}

/**
 * the path-mode line: farm "Following the scenario walk: start -> crossing point -> beyond";
 * construction site "Following arm-09's scripted work walk" (no crossing point there)
 */
export function pathText(d, st) {
  return siteDrive(d, st) ? `Following ${(d && d.worker) || (st && st.worker) || 'the worker'}'s scripted work walk` : DRIVE_PATH_TEXT;
}

const CMD_RANK = { GO: 0, SLOW: 1, STOP: 2 };
/**
 * live status {cmds, worst, worker} -> the machine command shown on the card: one machine (farm):
 * its command, vid null. Several machines (construction site): the worst command (STOP > SLOW > GO)
 * among the machines that act on the driven worker (worst[vid] === worker), with that vid; none:
 * GO, vid null.
 */
export function machineCmd(st) {
  const cmds = (st && st.cmds) || {};
  const vids = Object.keys(cmds);
  if (vids.length <= 1) return { cmd: vids.length ? cmds[vids[0]] : '-', vid: null };
  let best = null;
  for (const vid of vids) {
    if (!st.worst || st.worker == null || st.worst[vid] !== st.worker) continue;
    const c = cmds[vid];
    if (!best || (CMD_RANK[c] ?? 0) > (CMD_RANK[best.cmd] ?? 0)) best = { cmd: c, vid };
  }
  return best || { cmd: 'GO', vid: null };
}

// keyboard: physical key (e.code, layout independent: a Thai layout still drives with W A S D)
// first, the character (e.key) as the fallback
const KEY_DIR = {
  KeyW: 'fwd', ArrowUp: 'fwd', w: 'fwd', W: 'fwd',
  KeyS: 'back', ArrowDown: 'back', s: 'back', S: 'back',
  KeyA: 'left', ArrowLeft: 'left', a: 'left', A: 'left',
  KeyD: 'right', ArrowRight: 'right', d: 'right', D: 'right',
};
const DIRS = ['fwd', 'back', 'left', 'right'];

/** direction name ('fwd' | 'back' | 'left' | 'right') of a key event or key name, or null */
export function driveKeyName(e) {
  if (e == null) return null;
  if (typeof e === 'string') return KEY_DIR[e] || (DIRS.includes(e) ? e : null);
  return (e.code && KEY_DIR[e.code]) || (e.key && KEY_DIR[e.key]) || null;
}

/** a drive key without Ctrl / Alt / Meta (browser shortcuts stay theirs) */
export function isDriveKey(e) {
  return !!(e && driveKeyName(e) && !e.ctrlKey && !e.metaKey && !e.altKey);
}

/** held keys (names or directions) -> [right, fwd], |v| <= 1 (diagonals normalised) */
export function keysToVector(keys) {
  const on = new Set();
  for (const k of keys || []) { const d = driveKeyName(k); if (d) on.add(d); }
  const fwd = (on.has('fwd') ? 1 : 0) - (on.has('back') ? 1 : 0);
  const right = (on.has('right') ? 1 : 0) - (on.has('left') ? 1 : 0);
  const m = Math.hypot(right, fwd);
  return m > 1 ? [right / m, fwd / m] : [right, fwd];
}

/**
 * pad offset (screen px from the pad centre, y down) -> [right, fwd] with |v| <= 1. Inside the
 * dead zone (PAD_DEADZONE of the radius) it is [0, 0]; outside it grows from 0 to 1 at the rim.
 */
export function padToVector(dx, dy, radius, deadzone = PAD_DEADZONE) {
  if (!(radius > 0) || !Number.isFinite(dx) || !Number.isFinite(dy)) return [0, 0];
  const r = Math.hypot(dx, dy) / radius;
  if (r <= deadzone) return [0, 0];
  const mag = (Math.min(1, r) - deadzone) / (1 - deadzone);
  return [(dx / radius / r) * mag, (-dy / radius / r) * mag];
}

/**
 * Ground basis in the sim frame (x east, y north) from the camera: fwd = the view direction on the
 * ground (three (x, y, z) -> sim (x, -z)); for a (nearly) top-down camera the screen-up vector is
 * used instead; fallback north. right = fwd turned 90 deg clockwise.
 */
export function groundBasis(viewDir, screenUp) {
  let fx = viewDir ? +viewDir.x || 0 : 0, fy = viewDir ? -(+viewDir.z || 0) : 0;
  let L = Math.hypot(fx, fy);
  if (!(L >= 0.2) && screenUp) { fx = +screenUp.x || 0; fy = -(+screenUp.z || 0); L = Math.hypot(fx, fy); }
  if (!(L > 1e-6)) { fx = 0; fy = 1; L = 1; }
  fx /= L; fy /= L;
  return { fwd: [fx, fy], right: [fy, -fx] };
}

/** [right, fwd] in the camera's ground basis -> sim direction [dx, dy] (|.| <= 1), null if ~0 */
export function toSimDir(vec, basis) {
  if (!vec || !basis) return null;
  const [r, f] = vec;
  const dx = r * basis.right[0] + f * basis.fwd[0], dy = r * basis.right[1] + f * basis.fwd[1];
  const m = Math.hypot(dx, dy);
  if (!(m >= 1e-3)) return null;
  const k = m > 1 ? 1 / m : 1;
  return [Math.round(dx * k * 1000) / 1000, Math.round(dy * k * 1000) / 1000];
}

/** key events on these targets belong to them (text fields, selects, sliders) */
function ownsKeys(t) {
  if (!t || !t.tagName) return false;
  if (t.isContentEditable) return true;
  const tag = String(t.tagName).toUpperCase();
  if (tag === 'TEXTAREA' || tag === 'SELECT') return true;
  if (tag === 'INPUT') return !['checkbox', 'radio', 'button', 'submit', 'reset'].includes(String(t.type || 'text').toLowerCase());
  return false;
}

/**
 * Held drive keys while driving. install() adds window keydown / keyup listeners in the CAPTURE
 * phase, so a drive key never reaches App.key_ (arrows would seek the replay) or a focused button;
 * keys typed into text fields, selects and sliders are left alone. Blur / tab hidden clears the
 * keys (no stuck walk). Never binds in the constructor.
 */
export class KeyCapture {
  constructor({ onChange } = {}) {
    this.keys = new Set();
    this.onChange = onChange || null;
    this.installed = false;
    this._down = (e) => {
      if (ownsKeys(e.target) || !isDriveKey(e)) return;
      e.preventDefault(); e.stopImmediatePropagation();
      const d = driveKeyName(e);
      if (!this.keys.has(d)) { this.keys.add(d); this._changed(); }
    };
    this._up = (e) => {
      const d = driveKeyName(e);
      if (!d) return;
      if (!ownsKeys(e.target)) { e.preventDefault(); e.stopImmediatePropagation(); }
      if (this.keys.delete(d)) this._changed();
    };
    this._blur = () => this.clear();
    this._vis = () => { if (typeof document !== 'undefined' && document.hidden) this.clear(); };
  }

  install() {
    if (this.installed || typeof window === 'undefined' || typeof window.addEventListener !== 'function') return false;
    window.addEventListener('keydown', this._down, true);
    window.addEventListener('keyup', this._up, true);
    window.addEventListener('blur', this._blur);
    if (typeof document !== 'undefined' && typeof document.addEventListener === 'function') document.addEventListener('visibilitychange', this._vis);
    this.installed = true;
    return true;
  }

  uninstall() {
    if (this.installed && typeof window !== 'undefined' && typeof window.removeEventListener === 'function') {
      window.removeEventListener('keydown', this._down, true);
      window.removeEventListener('keyup', this._up, true);
      window.removeEventListener('blur', this._blur);
      if (typeof document !== 'undefined' && typeof document.removeEventListener === 'function') document.removeEventListener('visibilitychange', this._vis);
    }
    this.installed = false;
    this.keys.clear();
  }

  clear() { if (this.keys.size) { this.keys.clear(); this._changed(); } }
  vector() { return keysToVector(this.keys); }
  _changed() { if (this.onChange) try { this.onChange(this.vector()); } catch (_) { /* caller's problem */ } }
}

// ------------------------------------------------------------------ overlay
const CSS = `
.sbx-drive-ov { display: none; position: fixed; left: 50%; top: 6.6rem; transform: translateX(-50%); z-index: 29; width: clamp(24rem, calc(100vw - 56rem), 40rem); box-sizing: border-box;
  padding: 0.5rem 0.75rem 0.55rem; border-radius: var(--radius, 0.6rem); border: 2px solid #22d3ee; background: rgba(8, 47, 73, 0.93); color: var(--text, #f1f5f9);
  font-size: 1rem; line-height: 1.3; grid-template-columns: 1fr auto; gap: 0.25rem 0.8rem; align-items: center; box-shadow: 0 0.4rem 1.4rem rgba(0,0,0,0.35); }
body.sbx-drive .sbx-drive-ov.on { display: grid; }
body.sbx-open .sbx-drive-ov { left: calc(min(30rem, 42vw) + 1.5rem); transform: none; width: clamp(22rem, calc(100vw - min(30rem, 42vw) - 30rem), 40rem); }
body.px-presenting .sbx-drive-ov { display: none !important; }
.sbx-drive-ov .dv-info { display: flex; flex-direction: column; gap: 0.12rem; min-width: 0; }
.sbx-drive-ov .dv-head, .sbx-drive-ov .dv-speed, .sbx-drive-ov .dv-state { display: flex; align-items: baseline; gap: 0.2rem 0.6rem; flex-wrap: wrap; }
.sbx-drive-ov .dv-title { font-weight: 800; letter-spacing: 0.08em; color: #67e8f9; font-size: 1.1rem; }
.sbx-drive-ov .dv-sim { font-weight: 700; color: #fde68a; }
.sbx-drive-ov .dv-speed b { font-size: 2rem; font-variant-numeric: tabular-nums; }
.sbx-drive-ov .dv-src, .sbx-drive-ov .dv-band, .sbx-drive-ov .dv-run, .sbx-drive-ov .dv-lag, .sbx-drive-ov .dv-path { font-size: 0.92rem; color: #cbd5e1; font-variant-numeric: tabular-nums; }
.sbx-drive-ov .dv-help { font-size: 0.92rem; font-weight: 700; color: #fde68a; font-variant-numeric: tabular-nums; }
.sbx-drive-ov .dv-help.all { color: #86efac; }
.sbx-drive-ov .dv-fall { font-weight: 700; }
.sbx-drive-ov .dv-demo { font-weight: 800; color: #1c1917; background: #fbbf24; border-radius: 0.3rem; padding: 0 0.4rem; align-self: flex-start; }
.sbx-drive-ov .dv-extra { font-size: 0.92rem; color: #cbd5e1; display: flex; gap: 0.2rem 0.6rem; flex-wrap: wrap; }
.sbx-drive-ov .dv-chk { color: #fca5a5; font-weight: 700; }
.sbx-drive-ov .dv-fall.down { color: #fca5a5; }
.sbx-drive-ov .dv-side { display: flex; flex-direction: column; align-items: center; justify-content: center; gap: 0.35rem; }
.sbx-drive-ov .dv-path { width: 7.5rem; text-align: center; }
.sbx-drive-ov .dv-pad { width: 7.5rem; height: 7.5rem; border-radius: 50%; position: relative; touch-action: none; cursor: grab;
  background: radial-gradient(circle, rgba(34,211,238,0.10) 0 30%, rgba(255,255,255,0.06) 31% 100%); border: 2px solid rgba(34,211,238,0.75); user-select: none; }
.sbx-drive-ov .dv-pad.hide, .sbx-drive-ov .hide { display: none; }
.sbx-drive-ov .dv-knob { position: absolute; left: 50%; top: 50%; width: 2.8rem; height: 2.8rem; margin: -1.4rem 0 0 -1.4rem; border-radius: 50%;
  background: #22d3ee; box-shadow: 0 0 0.6rem rgba(34,211,238,0.7); pointer-events: none; }
.sbx-drive-ov .dv-row { display: flex; align-items: center; gap: 0.35rem 0.45rem; flex-wrap: wrap; font-size: 0.92rem; margin-top: 0.2rem; }
.sbx-drive-ov .dv-row input[type=range] { width: 5.5rem; accent-color: #22d3ee; }
.sbx-drive-ov .dv-row label { display: inline-flex; align-items: center; gap: 0.25rem; }
.sbx-drive-ov button { font: inherit; font-size: 0.95rem; color: var(--text, #f1f5f9); background: rgba(255,255,255,0.08); border: 1px solid rgba(255,255,255,0.2);
  border-radius: 0.4rem; padding: 0.2rem 0.55rem; cursor: pointer; }
.sbx-drive-ov button.on { background: rgba(34,211,238,0.25); border-color: #22d3ee; }
.sbx-drive-ov button.stop { background: #b91c1c; border-color: #fca5a5; font-weight: 800; }
.sbx-drive-ov .dv-seg { display: flex; gap: 0; }
.sbx-drive-ov .dv-seg button:first-child { border-radius: 0.4rem 0 0 0.4rem; } .sbx-drive-ov .dv-seg button:last-child { border-radius: 0 0.4rem 0.4rem 0; }
.sbx-drive-ov .dv-ctl { grid-column: 1 / -1; margin-top: 0.1rem; }
/* narrow / short windows (a laptop at 125-150 % scaling): the card sits between the sandbox panel
   and the machine card and must stay above the followed worker, so it gets compact */
@media (max-width: 1500px), (max-height: 860px) {
  .sbx-drive-ov { font-size: 0.82rem; line-height: 1.22; top: 6.4rem; padding: 0.35rem 0.55rem 0.4rem; gap: 0.15rem 0.5rem; }
  .sbx-drive-ov .dv-title { font-size: 0.92rem; }
  .sbx-drive-ov .dv-speed b { font-size: 1.45rem; }
  .sbx-drive-ov .dv-src, .sbx-drive-ov .dv-band, .sbx-drive-ov .dv-run, .sbx-drive-ov .dv-lag, .sbx-drive-ov .dv-path, .sbx-drive-ov .dv-row, .sbx-drive-ov .dv-extra, .sbx-drive-ov .dv-help { font-size: 0.76rem; }
  .sbx-drive-ov .dv-pad { width: 5.6rem; height: 5.6rem; }
  .sbx-drive-ov .dv-knob { width: 2.1rem; height: 2.1rem; margin: -1.05rem 0 0 -1.05rem; }
  .sbx-drive-ov .dv-path { width: 5.6rem; }
  .sbx-drive-ov button { font-size: 0.78rem; padding: 0.12rem 0.45rem; }
  .sbx-drive-ov .dv-row input[type=range] { width: 4.5rem; }
}
`;

const SOURCE_TEXT = {
  fallen: 'fallen: holding still',
  deadman: 'no direction input: hold W A S D / arrows or the pad',
  no_dir: 'no direction: W A S D / arrows or the pad',
  end_of_path: 'end of the walk path',
  manual: 'manual speed (test)',
  no_band: 'no band activity data yet',
  stale: 'band data stale (> 6 s): stopped',
  removed: 'band removed: stopped',
  band: 'from the band activity (act)',
  band_lvl: 'from the band activity level (60 s mean)',
};

const fmt = (v, d = 1) => (v == null || !Number.isFinite(+v) ? '-' : (+v).toFixed(d));

function mk(tag, cls, text) {
  const e = document.createElement(tag);
  if (cls) e.className = cls;
  if (text != null) e.textContent = text;
  return e;
}

/**
 * The on-screen drive panel: fixed near the top, below the banner, between the health card (or the
 * sandbox panel when it is open) and the machine cards. That keeps it off the driven worker (the
 * follow camera keeps the worker low in the middle), the toolbar and the minimap; the pad sits on
 * its right. Shown only while driving (body class 'sbx-drive'), never in a presentation. The pad
 * is its own element with pointer capture and touch-action: none, so the camera and the Edit-in-3D
 * drag never see its pointer events.
 */
export class DriveOverlay {
  constructor({ onStop, onChange } = {}) {
    this.onStop = onStop || null;
    this.onChange = onChange || null;
    this.mode = 'keys';
    this.root = null;
    this.padVec = null;
    this._ptr = null;
  }

  _build() {
    if (this.root) return;
    if (!document.getElementById || !document.getElementById('sbx-drive-css')) {
      const st = document.createElement('style'); st.id = 'sbx-drive-css'; st.textContent = CSS;
      if (document.head && document.head.appendChild) document.head.appendChild(st);
    }
    const R = (this.root = mk('div', 'sbx-drive-ov'));
    const info = mk('div', 'dv-info');
    const head = info.appendChild(mk('div', 'dv-head'));
    head.appendChild(mk('span', 'dv-title', 'LIVE DRIVE'));
    this.simLine = head.appendChild(mk('span', 'dv-sim', DRIVE_SENTENCE));
    // demo mode: the band's hr / skin / core come from its virtual worker (never read as real)
    this.demoEl = info.appendChild(mk('div', 'dv-demo hide', ''));
    this.demoEl.title = "The band is in demo mode: the listed fields come from the band's virtual worker, not from a measurement";
    const sp = mk('div', 'dv-speed');
    const spv = sp.appendChild(mk('span'));
    this.speedEl = spv.appendChild(mk('b', null, '-'));
    spv.appendChild(mk('span', null, ' m/s'));
    this.srcEl = sp.appendChild(mk('span', 'dv-src', ''));
    info.appendChild(sp);
    this.bandEl = info.appendChild(mk('div', 'dv-band', ''));
    const ex = info.appendChild(mk('div', 'dv-extra'));
    this.taskEl = ex.appendChild(mk('span', 'dv-task', ''));
    this.taskEl.title = "The band's experimental task model (teammate's tree): shown only, never used for speed or risk";
    this.checkEl = ex.appendChild(mk('span', 'dv-chk hide', ''));
    this.checkEl.title = "The band's sensor sanity flags (report only: the band does not change hr, skin or risk)";
    const stl = info.appendChild(mk('div', 'dv-state'));
    this.fallEl = stl.appendChild(mk('span', 'dv-fall', ''));
    this.runEl = stl.appendChild(mk('span', 'dv-run', ''));
    // construction drive: who is coming to help while the worker is down (simulated positions)
    this.helpEl = info.appendChild(mk('div', 'dv-help hide', ''));
    this.helpEl.title = 'Help is coming: the nearest crew walk to the fallen worker. Distances are between simulated positions (a real system would use UWB).';
    this.lagEl = info.appendChild(mk('div', 'dv-lag', DRIVE_LAG_NOTE));
    R.appendChild(info);

    const side = mk('div', 'dv-side');
    const rowC = mk('div', 'dv-row dv-ctl');
    const seg = mk('div', 'dv-seg');
    this.btnKeys = seg.appendChild(mk('button', null, 'Keys / pad'));
    this.btnPath = seg.appendChild(mk('button', null, 'Follow walk'));
    this.btnKeys.title = 'Direction from W A S D / arrows or the pad (relative to the camera)';
    this.btnPath.title = PATH_TITLE;
    this.btnKeys.addEventListener('click', () => { this._blurTarget(this.btnKeys); this.setMode('keys', true); });
    this.btnPath.addEventListener('click', () => { this._blurTarget(this.btnPath); this.setMode('path', true); });
    rowC.appendChild(seg);
    this.pad = side.appendChild(mk('div', 'dv-pad'));
    this.pad.title = 'Drag to walk (direction relative to the camera; the band sets the speed)';
    this.knob = this.pad.appendChild(mk('div', 'dv-knob'));
    this.pathEl = side.appendChild(mk('div', 'dv-path hide', DRIVE_PATH_TEXT));
    this.pad.addEventListener('pointerdown', (e) => this._padDown(e));
    this.pad.addEventListener('pointermove', (e) => this._padMove(e));
    this.pad.addEventListener('pointerup', (e) => this._padUp(e));
    this.pad.addEventListener('pointercancel', (e) => this._padUp(e));
    this.pad.addEventListener('lostpointercapture', (e) => this._padUp(e));

    this.chkManual = mk('input'); this.chkManual.type = 'checkbox';
    const lm = mk('label');
    lm.title = 'Test without a band: this speed replaces the band speed';
    this.rngManual = mk('input'); this.rngManual.type = 'range';
    this.rngManual.min = '0'; this.rngManual.max = String(DRIVE_MAX_SPEED); this.rngManual.step = '0.1'; this.rngManual.value = '1.3';
    this.manualVal = mk('span', null, '1.3');
    this.chkManual.addEventListener('change', () => { this._blurTarget(this.chkManual); this._changed(); });
    this.rngManual.addEventListener('input', () => { this.manualVal.textContent = fmt(this.rngManual.value, 1); this._changed(); });
    this.rngManual.addEventListener('change', () => this._blurTarget(this.rngManual));
    lm.appendChild(this.chkManual); lm.appendChild(mk('span', null, 'Manual speed'));
    rowC.appendChild(lm); rowC.appendChild(this.rngManual); rowC.appendChild(this.manualVal);
    this.btnFall = rowC.appendChild(mk('button', null, 'Fall (test)'));
    this.btnFall.title = 'Test without a band: the driven worker falls (on) and stands up again (off)';
    this.btnFall.addEventListener('click', () => { this._blurTarget(this.btnFall); this.btnFall.classList.toggle('on'); this._changed(); });
    this.btnStop = rowC.appendChild(mk('button', 'stop', 'Stop'));
    this.btnStop.title = 'End the live drive (the run is then replayed)';
    this.btnStop.addEventListener('click', () => { this._blurTarget(this.btnStop); if (this.onStop) this.onStop(); });
    R.appendChild(side);
    R.appendChild(rowC);                       // full width under the info and the pad
    if (document.body && document.body.appendChild) document.body.appendChild(R);
  }

  _blurTarget(t) { if (t && typeof t.blur === 'function') t.blur(); }
  _changed() { if (this.onChange) try { this.onChange(); } catch (_) { /* caller's problem */ } }

  /** show the overlay for a drive in `mode` ('keys' | 'path') */
  show(mode = 'keys') {
    this._build();
    this.setMode(mode);
    this.chkManual.checked = false;
    this.btnFall.classList.remove('on');
    this.speedEl.textContent = '-'; this.srcEl.textContent = 'starting…'; this.bandEl.textContent = ''; this.fallEl.textContent = ''; this.runEl.textContent = '';
    this.demoEl.textContent = ''; this.demoEl.classList.add('hide'); this.taskEl.textContent = ''; this.checkEl.textContent = ''; this.checkEl.classList.add('hide');
    this.helpEl.textContent = ''; this.helpEl.classList.add('hide');
    this._helpLine = ''; this.srvAssist = null; this.helpView = false;
    this.pathEl.textContent = DRIVE_PATH_TEXT; this.btnPath.title = PATH_TITLE;
    this.root.classList.add('on');
  }

  /** the help line (construction drive) of an episode: drive.assist or assistOf(a frame); '' hides */
  _help(a, radius) {
    const line = cardLine(a, (a && a.radius_m) || radius || ASSIST_RADIUS_M);
    if (line === this._helpLine) return;
    this._helpLine = line;
    this.helpEl.textContent = line;
    this.helpEl.classList.toggle('hide', !line);
    this.helpEl.classList.toggle('all', !!line && !cardGoing(a) && !!(a.helpers || []).length);
  }

  /**
   * the help line from the frame on screen (assistOf: the frame the 3D labels show, so the card
   * and the labels agree); undefined = no live frame on screen: the server's newest drive.assist
   */
  helpFrom(a, radius) {
    if (!this.root) return;
    this.helpView = a !== undefined;
    this._help(this.helpView ? a : this.srvAssist, radius);
  }

  hide() {
    this._padReset();
    if (this.root) this.root.classList.remove('on');
  }

  isShown() { return !!(this.root && this.root.classList.contains('on')); }

  setMode(mode, user = false) {
    this.mode = mode === 'path' ? 'path' : 'keys';
    if (!this.root) return;
    this.btnKeys.classList.toggle('on', this.mode === 'keys');
    this.btnPath.classList.toggle('on', this.mode === 'path');
    this.pad.classList.toggle('hide', this.mode === 'path');
    this.pathEl.classList.toggle('hide', this.mode !== 'path');
    if (this.mode === 'path') this._padReset();
    if (user) this._changed();
  }

  /** the pad's vector [right, fwd] while it is held, else null */
  padVector() { return this.padVec && (this.padVec[0] || this.padVec[1]) ? this.padVec : null; }

  _padDown(e) {
    if (this.mode !== 'keys') return;
    this._ptr = e.pointerId;
    if (this.pad.setPointerCapture) try { this.pad.setPointerCapture(e.pointerId); } catch (_) { /* old browsers */ }
    if (e.preventDefault) e.preventDefault();
    if (e.stopPropagation) e.stopPropagation();
    this._padMove(e);
  }

  _padMove(e) {
    if (this._ptr == null || e.pointerId !== this._ptr) return;
    const r = this.pad.getBoundingClientRect();
    const rad = r.width / 2;
    let dx = e.clientX - (r.left + rad), dy = e.clientY - (r.top + r.height / 2);
    const m = Math.hypot(dx, dy);
    if (m > rad) { dx *= rad / m; dy *= rad / m; }
    this.padVec = padToVector(dx, dy, rad);
    this.knob.style.transform = `translate(${dx.toFixed(1)}px, ${dy.toFixed(1)}px)`;
    if (e.preventDefault) e.preventDefault();
    this._changed();
  }

  _padUp(e) {
    if (this._ptr == null || (e && e.pointerId !== undefined && e.pointerId !== this._ptr)) return;
    this._padReset();
    this._changed();
  }

  _padReset() {
    this._ptr = null;
    this.padVec = null;
    if (this.knob) this.knob.style.transform = '';
  }

  /** the ctrl block of POST /api/hub/live_frames: {dir, mode, speed, fall_test} */
  ctrl(dir) {
    const manual = !!(this.chkManual && this.chkManual.checked);
    let speed = null;
    if (manual) { const v = +this.rngManual.value; speed = Number.isFinite(v) ? Math.min(DRIVE_MAX_SPEED, Math.max(0, Math.round(v * 10) / 10)) : null; }
    return {
      dir: this.mode === 'keys' && Array.isArray(dir) ? dir : null,
      mode: this.mode,
      speed,
      fall_test: !!(this.btnFall && this.btnFall.classList.contains('on')),
    };
  }

  /** drive block + live status of the server -> readout */
  update(d, st) {
    if (!this.root) return;
    if (d) {
      this.speedEl.textContent = fmt(d.speed, 1);
      const src = SOURCE_TEXT[d.source] || d.source || '';
      this.srcEl.textContent = `${src}${d.target != null && Math.abs((+d.target || 0) - (+d.speed || 0)) > 0.05 ? ` · target ${fmt(d.target, 1)} m/s` : ''}`;
      const age = d.band_age_s == null ? 'no data' : `${fmt(d.band_age_s, 1)} s ago`;
      const est = d.act_est != null && d.act != null && Math.abs(d.act_est - d.act) > 1e-4 ? ` (trend ${fmt(d.act_est, 3)})` : '';
      this.bandEl.textContent = `${d.dev || 'band'}: act ${fmt(d.act, 3)} g${est} · ${d.act_lvl || '-'} · ${d.band_state || '-'} · ${age}`;
      const fs = fallText(d);
      this.fallEl.textContent = d.fallen ? `FALLEN (${d.fall_test ? 'test' : 'band'}) · ${fs}` : fs;
      this.fallEl.classList.toggle('down', !!d.fallen);
      const dm = demoText(d.demo);
      this.demoEl.textContent = dm;
      this.demoEl.classList.toggle('hide', !dm);
      this.taskEl.textContent = taskText(d.task);
      const ck = checkText(d.check);
      this.checkEl.textContent = ck;
      this.checkEl.classList.toggle('hide', !ck);
      // the mode is the browser's (it rides on every poll); the server's echo can lag one tick
      if (d.mode === 'path') this.pathEl.textContent = d.path_len != null ? `${pathText(d, st)} (${fmt(d.path_s, 0)} / ${fmt(d.path_len, 0)} m)` : pathText(d, st);
      if (siteDrive(d, st)) this.btnPath.title = `Walk ${d.worker || 'the worker'}'s scripted work walk at the band speed`;
      // help line (construction drive): hidden when no one is down; from the frame on screen
      // while the live view shows it (helpFrom), else from this newest tick
      this.srvAssist = d.assist || null;
      if (!this.helpView) this._help(this.srvAssist);
    }
    if (st) {
      const mc = machineCmd(st);
      const w = st.warnings;
      this.runEl.textContent = `${st.running ? 'live' : st.done ? 'ended' : 'starting'} ${fmt(st.t, 1)} / ${fmt(st.duration, 0)} s · machine ${mc.cmd || '-'}${mc.vid ? ` (${mc.vid})` : ''}${w ? ` · ${w.sent} buzz${w.sent === 1 ? '' : 'es'}` : ' · no buzz'}`;
    }
  }

  dispose() {
    this.hide();
    if (this.root && this.root.remove) this.root.remove();
    this.root = null;
  }
}
