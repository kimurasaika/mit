// panel.js - the "What if" sandbox panel (DOM): base scenario, machine, worker, health, behaviour,
// layout and model variants; Run button; preview readout; result card. Styled like the HUD
// (style.css variables, .panel look), own CSS injected once. No three.js here.
//
//   const p = new SandboxPanel({ onChange, onRun, onReset, onEdit, onLayout, onVariants, onBase });
//   p.setBases(apiScenarios);            // GET /api/scenarios payload (or an offline stand-in)
//   p.setOnline(ok, hint);               // Run enabled only with the local server
//   p.settings()                         // settings for POST /api/run (only the touched fields)
//   p.applySettings(s)                   // the reverse (layout.json "sandbox"): -> {ignored: [...]}
//   p.setPoint('start' | 'cross' | 'lane_start' | 'lane_end', [x, y])   // from a 3D drag
//   p.setPreview({S_p, k, slow, approx, source});  p.setResult(runExport);  p.setStatus(text, kind)
//   Health source: Preset / Custom / Live hub (p.healthMode). Live hub (needs the local server):
//   p.setHubAvailable(ok, hint); p.setHubStatus(GET /api/hub/status); p.setLiveStatus(GET
//   /api/hub/live_status); callbacks onHubConnect(url), onHubDisconnect(), onHubMode(on),
//   onLiveRun({settings, dev, warn}), onLiveCancel(). Run then sends worker.health
//   {source: 'hub_snapshot', dev} or {source: 'hub_recording', dev, last_s}.
//   Drive with band (live) (server GET /api/ping hub.drive): p.setDriveAvailable(ok); callback
//   onDriveRun({settings (with worker.index), dev, warn, drive: {mode}, follow}), built by
//   p.driveRequest({dev, mode, follow, warn, workerIndex}) (also used by LIVE DATA, mode.js, which
//   never changes the panel's controls); p.selectArmband(dev).
//
// Settings are sent only for the fields the user touched, so an untouched panel reproduces the
// base scenario exactly (proxsim's own geometry, timing and shed).

import { DRIVE_SENTENCE, DRIVE_LAG_NOTE, demoText } from './drive.js';

export const OFFLINE_HINT = 'Live simulation needs the local server: start-demo.cmd (or python tools/server.py).';
export const HUB_OFFLINE_HINT = 'The live hub needs the local server: start-demo.cmd (or python tools/server.py).';
export const HUB_DEFAULT_URL = 'http://127.0.0.1:8080';
export const DRIVE_OFF_HINT = 'This server has no drive support (update tools/server.py).';
const DRIVE_TITLE = 'The chosen worker walks live in 3D: speed from the armband activity, direction from W A S D / arrows / the pad or the scenario walk. SLOW / STOP buzz the band (buzz on).';
/** Drive with band: direction source (the band always sets the speed) */
export const DRIVE_MODES = [['keys', 'Keys / pad (WASD, arrows)'], ['path', 'Follow the scenario walk (start -> crossing point -> beyond)']];
/** Run with the hub: the armband's state now (frozen for the run) or a stretch of the recording */
export const HUB_RUN_SOURCES = [['snapshot', 'live snapshot (frozen for the run)'], ['rec30', 'recording: last 30 s'], ['rec60', 'recording: last 60 s'], ['rec120', 'recording: last 2 min'], ['rec600', 'recording: last 10 min']];

const CSS = `
.sbx-toggle { position: fixed; left: 1rem; bottom: 7.2rem; z-index: 31; font: inherit; font-size: 1rem; font-weight: 700;
  color: var(--text, #f1f5f9); background: #0e7490; border: 1px solid #22d3ee; border-radius: 0.5rem; padding: 0.35rem 0.8rem; cursor: pointer; }
.sbx-toggle:hover { background: #0891b2; }
.toolbar .sbx-toggle { position: static; font-size: 1rem; padding: 0.28rem 0.65rem; border-radius: 0.45rem; }
.toolbar .sbx-toggle.on { background: rgba(34,211,238,0.35); }
.sbx { position: fixed; left: 1rem; top: 1rem; bottom: 9.6rem; width: min(30rem, 42vw); z-index: 30; display: none; flex-direction: column;
  background: var(--bg2, rgba(20,27,36,0.92)); border: 1px solid var(--line, rgba(255,255,255,0.14)); border-radius: var(--radius, 0.6rem);
  box-shadow: 0 0.4rem 1.4rem rgba(0,0,0,0.35); backdrop-filter: blur(10px) saturate(1.15); -webkit-backdrop-filter: blur(10px) saturate(1.15);
  color: var(--text, #f1f5f9); font-size: 1rem; line-height: 1.3; }
.sbx.open { display: flex; }
.sbx-head { display: flex; align-items: center; justify-content: space-between; gap: 0.5rem; padding: 0.6rem 0.9rem 0.4rem; border-bottom: 1px solid var(--line, rgba(255,255,255,0.14)); }
.sbx-head b { font-size: 1.15rem; }
.sbx-head .sbx-x { background: none; border: none; color: var(--muted, #b4c0cc); font-size: 1.3rem; cursor: pointer; }
.sbx-body { overflow-y: auto; padding: 0.4rem 0.9rem 0.6rem; flex: 1; }
.sbx fieldset { border: 1px solid var(--line, rgba(255,255,255,0.14)); border-radius: 0.5rem; margin: 0.45rem 0; padding: 0.35rem 0.6rem 0.5rem; }
.sbx legend { color: var(--muted, #b4c0cc); font-weight: 700; padding: 0 0.3rem; }
.sbx .row { display: grid; grid-template-columns: 9.5rem 1fr 4.2rem; align-items: center; gap: 0.4rem; margin: 0.22rem 0; }
.sbx .row.two { grid-template-columns: 9.5rem 1fr; }
.sbx .row.hide { display: none; }
.sbx label { color: #dbe4ec; }
.sbx .val { text-align: right; font-variant-numeric: tabular-nums; color: var(--text, #f1f5f9); }
.sbx .touched label { color: #67e8f9; }
.sbx input[type=range] { width: 100%; accent-color: #22d3ee; }
.sbx select, .sbx input[type=number], .sbx input[type=text] { font: inherit; font-size: 1rem; color: var(--text, #f1f5f9); background: rgba(255,255,255,0.07);
  border: 1px solid var(--line, rgba(255,255,255,0.14)); border-radius: 0.4rem; padding: 0.12rem 0.35rem; min-width: 0; }
.sbx select option { color: #0b0f14; }
.sbx input[type=number] { width: 100%; }
.sbx .pt { font-variant-numeric: tabular-nums; color: #dbe4ec; }
.sbx .btns { display: flex; flex-wrap: wrap; gap: 0.4rem; margin: 0.4rem 0; }
.sbx button { font: inherit; font-size: 1rem; color: var(--text, #f1f5f9); background: rgba(255,255,255,0.07); border: 1px solid var(--line, rgba(255,255,255,0.14));
  border-radius: 0.45rem; padding: 0.28rem 0.65rem; cursor: pointer; white-space: nowrap; }
.sbx button:hover { background: rgba(255,255,255,0.16); }
.sbx button.on { background: rgba(34,211,238,0.2); border-color: rgba(34,211,238,0.75); }
.sbx button.primary { background: #0e7490; border-color: #22d3ee; font-weight: 700; }
.sbx button:disabled { opacity: 0.45; cursor: not-allowed; }
.sbx-foot { border-top: 1px solid var(--line, rgba(255,255,255,0.14)); padding: 0.5rem 0.9rem 0.6rem; }
.sbx-hint { color: var(--muted, #b4c0cc); font-size: 0.95rem; margin-top: 0.25rem; }
.sbx-status { font-size: 0.95rem; margin-top: 0.3rem; min-height: 1.2em; color: var(--muted, #b4c0cc); }
.sbx-status.err { color: #fca5a5; } .sbx-status.ok { color: #86efac; }
.sbx-prev { display: flex; gap: 0.8rem; align-items: baseline; flex-wrap: wrap; margin: 0.2rem 0 0.3rem; }
.sbx-prev .tag { font-size: 0.85rem; font-weight: 800; letter-spacing: 0.06em; text-transform: uppercase; color: #0b0f14; background: #e2e8f0; border-radius: 0.3rem; padding: 0 0.35rem; }
.sbx-prev b { font-size: 1.25rem; font-variant-numeric: tabular-nums; }
.sbx-res { display: none; margin-top: 0.4rem; padding: 0.45rem 0.6rem; border-radius: 0.5rem; background: rgba(255,255,255,0.05); border: 1px solid var(--line, rgba(255,255,255,0.14)); }
.sbx-res.on { display: block; }
.sbx-res .g { display: grid; grid-template-columns: repeat(2, 1fr); gap: 0.25rem 0.8rem; }
.sbx-res .k { color: var(--muted, #b4c0cc); font-size: 0.95rem; } .sbx-res .v { font-weight: 700; font-size: 1.15rem; font-variant-numeric: tabular-nums; }
.sbx-res .bad { color: #fca5a5; } .sbx-res .good { color: #86efac; }
.sbx-disc { color: var(--muted, #b4c0cc); font-size: 0.9rem; margin-top: 0.35rem; }
.sbx-toggle.sbx-off, .sbx.sbx-off { display: none !important; }
.sbx-seg { display: flex; gap: 0; margin: 0.15rem 0 0.35rem; }
.sbx-seg button { flex: 1; border-radius: 0; margin: 0; }
.sbx-seg button:first-child { border-radius: 0.45rem 0 0 0.45rem; } .sbx-seg button:last-child { border-radius: 0 0.45rem 0.45rem 0; }
.sbx-hub.off { opacity: 0.5; pointer-events: none; }
.sbx-hub.hide, .sbx .hide { display: none; }
.sbx-hub input[type=text] { width: 100%; box-sizing: border-box; }
.sbx-hubhint { margin: 0 0 0.3rem; }
.sbx-hub .hb-line { font-size: 0.95rem; color: var(--muted, #b4c0cc); min-height: 1.2em; }
.sbx-hub .hb-line.ok { color: #86efac; } .sbx-hub .hb-line.err { color: #fca5a5; }
.sbx-hub table { width: 100%; border-collapse: collapse; margin: 0.25rem 0; font-variant-numeric: tabular-nums; }
.sbx-hub th { color: var(--muted, #b4c0cc); font-weight: 600; text-align: left; font-size: 0.9rem; padding: 0 0.2rem; }
.sbx-hub td { padding: 0.12rem 0.2rem; border-top: 1px solid var(--line, rgba(255,255,255,0.14)); }
.sbx-hub tr.sel td { background: rgba(34,211,238,0.12); }
.sbx-hub .rk { display: inline-block; min-width: 4.6rem; text-align: center; font-weight: 800; font-size: 0.9rem; letter-spacing: 0.04em; text-transform: uppercase; border-radius: 0.3rem; padding: 0 0.3rem; }
.sbx-hub .stale { color: #fca5a5; font-weight: 700; font-size: 0.9rem; }
.sbx-hub .demo { color: #1c1917; background: #fbbf24; font-weight: 800; font-size: 0.75rem; border-radius: 0.25rem; padding: 0 0.25rem; margin-left: 0.25rem; }
.sbx-hub .live { font-size: 1rem; margin-top: 0.25rem; }
.sbx-hub .live b { font-variant-numeric: tabular-nums; }
.sbx-hub .cmd { display: inline-block; font-weight: 800; border-radius: 0.3rem; padding: 0 0.35rem; color: #0b0f14; background: var(--go, #22c55e); }
.sbx-hub .cmd.SLOW { background: var(--slow, #f59e0b); } .sbx-hub .cmd.STOP { background: var(--stop, #ef4444); color: #fff; }
/* live run in progress: the replay is paused, the machine HUD dimmed under a badge (index.js) */
.sbx-live-badge { display: none; position: fixed; right: 1rem; top: 1rem; width: min(25rem, 32vw); box-sizing: border-box; z-index: 25; padding: 0.7rem 0.9rem;
  border-radius: var(--radius, 0.6rem); border: 2px solid #22d3ee; background: rgba(8, 47, 73, 0.94); color: var(--text, #f1f5f9); font-size: 1rem; line-height: 1.3; }
.sbx-live-badge b { display: block; font-size: 1.6rem; letter-spacing: 0.08em; color: #67e8f9; margin-bottom: 0.2rem; }
body.sbx-live .sbx-live-badge { display: block; }
body.sbx-live .hud-tr, body.sbx-live .hud-banner, body.sbx-live .hud-toast { opacity: 0.18; }
body.px-presenting .sbx-live-badge { display: none !important; }
.sbx-hub .sbx-drive-blk { margin-top: 0.45rem; padding-top: 0.35rem; border-top: 1px dashed var(--line, rgba(255,255,255,0.14)); }
.sbx-hub .sbx-drive-blk .dv-head { font-weight: 700; color: #67e8f9; }
.sbx-hub .sbx-drive-blk .dv-sim { color: #fde68a; font-weight: 700; }
.sbx-hub .sbx-drive-blk select { width: 100%; }
/* panel open: the top-left HUD cards (title, worker health) would sit half under the panel, and
   moved right of it they cover the machine. Hidden while the panel is open: the base scenario is
   in the panel and the run's health source in its result card. */
body.sbx-open .hud-tl { display: none; }
.sbx-label { position: fixed; z-index: 12; pointer-events: none; transform: translate(-50%, -120%); font-size: 0.95rem; font-weight: 700; color: #0b0f14;
  background: rgba(226,232,240,0.92); border-radius: 0.35rem; padding: 0.05rem 0.45rem; white-space: nowrap; display: none; }
`;

function injectCss() {
  if (document.getElementById('sbx-css')) return;
  const s = document.createElement('style');
  s.id = 'sbx-css';
  s.textContent = CSS;
  document.head.appendChild(s);
}

const el = (tag, cls, html) => { const e = document.createElement(tag); if (cls) e.className = cls; if (html != null) e.innerHTML = html; return e; };
const fmt = (v, d = 1) => (v == null || !Number.isFinite(+v) ? '-' : (+v).toFixed(d));
const esc = (s) => String(s).replace(/[&<>"']/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;' }[c]));

// field table: path in the settings, control, range / options, display decimals.
// min / max here are the offline defaults; with the server, setBases() replaces them with
// GET /api/scenarios ranges / limits (key = rangeKey || id), so the server stays the source.
const FIELDS = [
  { id: 'tech', path: ['tech'], label: 'Ranging tech', type: 'select', options: [['uwb_twr', 'UWB'], ['wifi_ftm', 'Wi-Fi FTM'], ['ble_rssi', 'BLE RSSI']], group: 'run' },
  { id: 'safety', path: ['safety'], label: 'Safety layer', type: 'select', options: [['true', 'on'], ['false', 'off (baseline)']], group: 'run' },
  { id: 'seed', path: ['seed'], label: 'Seed', type: 'number', min: 0, max: 999999, step: 1, group: 'run', noRange: true },
  { id: 'duration', path: ['duration'], label: 'Duration (s)', type: 'number', min: 1, max: 180, step: 1, group: 'run' },
  { id: 'speed_kmh', path: ['machine', 'speed_kmh'], label: 'Speed (km/h)', type: 'range', min: 0.5, max: 30, step: 0.5, d: 1, group: 'machine' },
  { id: 'brake_decel', path: ['machine', 'brake_decel'], label: 'Brake decel (m/s²)', type: 'range', min: 0.5, max: 8, step: 0.1, d: 1, group: 'machine' },
  { id: 'receivers', path: ['machine', 'receivers'], label: 'Receivers', type: 'select', options: [['1', '1'], ['2', '2'], ['3', '3']], group: 'machine' },
  { id: 'load_length', path: ['machine', 'load_length'], label: 'Hanging load (m)', type: 'range', min: 0, max: 5, step: 0.1, d: 1, group: 'machine', tractorOnly: true },
  { id: 'health', path: ['worker', 'health'], label: 'Health', type: 'select', options: [['scenario', 'scenario'], ['healthy', 'healthy'], ['caution', 'caution'], ['warning', 'warning'], ['danger', 'danger'], ['impaired', 'impaired'], ['custom', 'custom']], group: 'health' },
  { id: 'core', label: 'Core (°C)', type: 'range', min: 36, max: 41.5, step: 0.1, d: 1, group: 'health', custom: true },
  { id: 'psi', label: 'PSI', type: 'range', min: 0, max: 10, step: 0.1, d: 1, group: 'health', custom: true },
  { id: 'alertness', label: 'Alertness (0-1, hypothetical)', type: 'range', min: 0, max: 1, step: 0.05, d: 2, group: 'health', custom: true, nullable: true },
  { id: 'armband_side', path: ['worker', 'armband_side'], label: 'Armband arm', type: 'select', options: [['left', 'left'], ['right', 'right']], group: 'worker' },
  { id: 'facing', path: ['worker', 'facing'], label: 'Armband vs machine', type: 'select', options: [['auto', 'as the arm says'], ['toward', 'toward the machine'], ['away', 'away (body blocks)']], group: 'worker' },
  { id: 'walk_speed', path: ['worker', 'walk_speed'], label: 'Walk speed (m/s)', type: 'range', min: 0.3, max: 3, step: 0.1, d: 1, group: 'worker' },
  { id: 'timing', path: ['worker', 'timing'], label: 'Timing', type: 'select', options: [['collide', 'meet the machine'], ['keep', 'leave at t = 0']], group: 'worker' },
  { id: 'sprint_t', label: 'Sprint at t (s)', type: 'number', min: 0, max: 180, step: 0.5, group: 'behaviour', nullable: true, rangeKey: 'duration', minZero: true },
  { id: 'sprint_duration', label: 'Sprint for (s)', type: 'number', min: 0.2, max: 10, step: 0.1, group: 'behaviour' },
  { id: 'fall_t', label: 'Fall at t (s)', type: 'number', min: 0, max: 180, step: 0.5, group: 'behaviour', nullable: true, rangeKey: 'duration', minZero: true },
  { id: 'fall_dir', label: 'Fall direction', type: 'select', options: [['toward_lane', 'toward the lane'], ['random', 'random (seeded)']], group: 'behaviour' },
];

/** the run's target-worker health label (meta.workers[i].health_source of a sandbox run) */
export function healthSourceOf(d) {
  const sb = (d && d.sandbox) || {};
  const ws = (d && d.meta && d.meta.workers) || [];
  const w = ws[sb.worker_index || 0];
  const h = w && w.health_source;
  return typeof h === 'string' && h ? h.replace(/^sandbox: /, '') : '';
}

export class SandboxPanel {
  constructor(h = {}) {
    injectCss();
    this.h = h;
    this.bases = [];
    this.base = null;
    this.touched = new Set();
    this.points = {};
    this.online = false;
    this.ctl = {};
    this.healthMode = 'preset';             // 'preset' | 'custom' | 'hub'
    this.hub = { available: false, session: false, connected: false, url: HUB_DEFAULT_URL, armbands: {}, dev: null, runSource: 'snapshot', live: null, busy: false, drive: false };
    this._build();
  }

  _build() {
    this.toggle = el('button', 'sbx-toggle', 'What if…');
    this.toggle.title = 'Sandbox: change the machine, the worker and the layout, then re-run proxsim';
    this.toggle.addEventListener('click', () => this.setOpen(!this.isOpen()));
    const r = (this.root = el('div', 'sbx'));
    r.innerHTML = `<div class="sbx-head"><b>What if…</b><span class="muted" style="color:var(--muted)">re-run the simulator</span><button class="sbx-x" title="Close">×</button></div>
      <div class="sbx-body"></div>
      <div class="sbx-foot">
        <div class="sbx-prev"><span class="tag">preview</span><span>S<sub>p</sub> <b class="p-sp">-</b> m</span><span>slow <b class="p-slow">-</b> m</span><span>k <b class="p-k">-</b></span></div>
        <div class="btns"><button class="primary b-run">Run simulation</button><button class="b-edit" title="Drag the worker start / crossing point, the lane ends and props in 3D (Shift + drag rotates a prop)">Edit in 3D</button><button class="b-reset">Reset</button></div>
        <div class="sbx-hint b-hint"></div>
        <div class="sbx-status"></div>
        <div class="sbx-res"></div>
        <div class="sbx-disc">Simulation only. Not safety-certified.</div>
      </div>`;
    r.querySelector('.sbx-x').addEventListener('click', () => this.setOpen(false));
    const body = r.querySelector('.sbx-body');

    const fsBase = el('fieldset'); fsBase.appendChild(el('legend', null, 'Base scenario'));
    this.selBase = el('select'); this.selBase.style.width = '100%';
    this.selBase.addEventListener('change', () => this.selectBase(this.selBase.value, { user: true }));
    fsBase.appendChild(this.selBase);
    this.varRow = el('div', 'row two'); this.varRow.innerHTML = '<label>Variant</label>';
    this.selVar = el('select'); this.varRow.appendChild(this.selVar);
    this.selVar.addEventListener('change', () => { this.touched.add('variant'); this._changed(); });
    fsBase.appendChild(this.varRow);
    body.appendChild(fsBase);

    const groups = { run: 'Run', machine: 'Machine', worker: 'Worker', health: 'Health source', behaviour: 'Behaviour' };
    const fs = {};
    for (const [g, title] of Object.entries(groups)) { fs[g] = el('fieldset'); fs[g].appendChild(el('legend', null, title)); body.appendChild(fs[g]); }
    // health source: Preset / Custom / Live hub
    this.seg = el('div', 'sbx-seg');
    this.segBtns = {};
    for (const [m, t] of [['preset', 'Preset'], ['custom', 'Custom'], ['hub', 'Live hub']]) {
      const b = el('button', null, t); b.dataset.m = m;
      b.addEventListener('click', () => this.setHealthMode(m, { user: true }));
      this.seg.appendChild(b); this.segBtns[m] = b;
    }
    fs.health.appendChild(this.seg);
    this.hubOffLine = el('div', 'sbx-hint sbx-hubhint hide'); fs.health.appendChild(this.hubOffLine);
    for (const f of FIELDS) fs[f.group].appendChild(this._control(f));
    fs.health.appendChild(this._buildHub());

    // points (drag in 3D or type)
    this.ptRows = {};
    for (const [k, label, g] of [['lane_start', 'Lane start', 'machine'], ['lane_end', 'Lane end', 'machine'], ['start', 'Worker start', 'worker'], ['cross', 'Crossing point', 'worker']]) {
      const row = el('div', 'row two'); row.innerHTML = `<label>${label}</label><span class="pt">-</span>`;
      this.ptRows[k] = row;
      fs[g].appendChild(row);
    }

    const fsLay = el('fieldset'); fsLay.appendChild(el('legend', null, 'Layout and models'));
    const rowT = el('div', 'row two'); rowT.innerHTML = '<label>Tractor paint</label>';
    this.selPaint = el('select'); this.selPaint.innerHTML = '<option value="auto">as exported</option><option value="green">green</option><option value="orange">orange</option>';
    rowT.appendChild(this.selPaint); fsLay.appendChild(rowT);
    const rowW = el('div', 'row two'); rowW.innerHTML = '<label>Worker model</label>';
    this.selWorker = el('select'); this.selWorker.innerHTML = '<option value="auto">as exported</option><option value="worker_a">worker A</option><option value="worker_b">worker B</option>';
    rowW.appendChild(this.selWorker); fsLay.appendChild(rowW);
    const vch = () => this.h.onVariants && this.h.onVariants({ tractor: this.selPaint.value, worker: this.selWorker.value });
    this.selPaint.addEventListener('change', vch); this.selWorker.addEventListener('change', vch);
    const lb = el('div', 'btns');
    lb.innerHTML = '<button data-a="save">Save</button><button data-a="load">Load</button><button data-a="export">Export file</button><button data-a="import">Import file</button><button data-a="clear">Clear props</button>';
    lb.addEventListener('click', (e) => { const a = e.target && e.target.dataset && e.target.dataset.a; if (a && this.h.onLayout) this.h.onLayout(a); });
    fsLay.appendChild(lb);
    fsLay.appendChild(el('div', 'sbx-hint', 'Edit in 3D moves props, trees and anchor poles (Shift + drag turns them). Props and trees are scenery only. Moved anchor poles go into the next Run of the map scenario. Radio-blocking sheds come from the simulator and stay fixed.'));
    body.appendChild(fsLay);

    this.btnRun = r.querySelector('.b-run');
    this.btnEdit = r.querySelector('.b-edit');
    this.hint = r.querySelector('.b-hint');
    this.status = r.querySelector('.sbx-status');
    this.res = r.querySelector('.sbx-res');
    this.btnRun.addEventListener('click', () => this.h.onRun && this.h.onRun(this.settings()));
    this.btnEdit.addEventListener('click', () => { const on = !this.btnEdit.classList.contains('on'); this.btnEdit.classList.toggle('on', on); if (this.h.onEdit) this.h.onEdit(on); });
    r.querySelector('.b-reset').addEventListener('click', () => { this.selectBase(this.base && this.base.key, { reset: true }); if (this.h.onReset) this.h.onReset(); });
    this.pSp = r.querySelector('.p-sp'); this.pSlow = r.querySelector('.p-slow'); this.pK = r.querySelector('.p-k');
    this.setOnline(false, OFFLINE_HINT);
  }

  /** the Live hub block (URL, connect, live readout, armband, run source, live run) */
  _buildHub() {
    const H = (this.hubEl = el('div', 'sbx-hub hide'));
    const rowU = el('div', 'row two'); rowU.innerHTML = '<label>Hub URL</label>';
    this.hubUrl = el('input'); this.hubUrl.type = 'text'; this.hubUrl.value = HUB_DEFAULT_URL; this.hubUrl.title = 'http:// only, a SafeDor hub on this machine or the local network';
    rowU.appendChild(this.hubUrl); H.appendChild(rowU);
    const bb = el('div', 'btns');
    this.btnHubConn = el('button', null, 'Connect'); this.btnHubDis = el('button', null, 'Disconnect');
    this.btnHubConn.addEventListener('click', () => this.h.onHubConnect && this.h.onHubConnect(this.hubUrl.value.trim()));
    this.btnHubDis.addEventListener('click', () => this.h.onHubDisconnect && this.h.onHubDisconnect());
    bb.appendChild(this.btnHubConn); bb.appendChild(this.btnHubDis); H.appendChild(bb);
    this.hubLine = el('div', 'hb-line'); H.appendChild(this.hubLine);
    this.hubTable = el('div', 'hb-table'); H.appendChild(this.hubTable);
    const rowD = el('div', 'row two'); rowD.innerHTML = '<label>Armband = worker</label>';
    this.selDev = el('select'); rowD.appendChild(this.selDev); H.appendChild(rowD);
    this.selDev.addEventListener('change', () => { this.hub.dev = this.selDev.value || null; this.touched.add('health'); this._renderHub(); this._changed(); });
    const rowS = el('div', 'row two'); rowS.innerHTML = '<label>Run uses</label>';
    this.selHubSrc = el('select'); this.selHubSrc.innerHTML = HUB_RUN_SOURCES.map(([v, t]) => `<option value="${v}">${esc(t)}</option>`).join('');
    rowS.appendChild(this.selHubSrc); H.appendChild(rowS);
    this.selHubSrc.addEventListener('change', () => { this.hub.runSource = this.selHubSrc.value; this.touched.add('health'); this._changed(); });
    const lb = el('div', 'btns');
    this.btnLive = el('button', 'primary', 'Live run (armband buzzes)');
    this.btnLive.title = 'Runs the edited scenario in real time with the armband\'s live health; SLOW and STOP make the armband vibrate (warning / danger pattern)';
    this.btnLiveCancel = el('button', null, 'Cancel');
    this.chkWarn = el('input'); this.chkWarn.type = 'checkbox'; this.chkWarn.checked = true;
    const wl = el('label', null, ' buzz'); wl.title = 'Send vibrate commands to the armband (off: the run only reads the live health)';
    this.btnLive.addEventListener('click', () => {
      if (!this.h.onLiveRun || !this.hub.dev) return;
      const st = this.settings(); if (st.worker) { delete st.worker.health; if (!Object.keys(st.worker).length) delete st.worker; }
      this.h.onLiveRun({ settings: st, dev: this.hub.dev, warn: !!this.chkWarn.checked });
    });
    this.btnLiveCancel.addEventListener('click', () => this.h.onLiveCancel && this.h.onLiveCancel());
    lb.appendChild(this.btnLive); lb.appendChild(this.btnLiveCancel); lb.appendChild(this.chkWarn); lb.appendChild(wl);
    H.appendChild(lb);
    this.liveLine = el('div', 'live'); H.appendChild(this.liveLine);
    H.appendChild(this._buildDrive());
    this.hubHint = el('div', 'sbx-hint'); H.appendChild(this.hubHint);
    this.hubDisc = el('div', 'sbx-hint', 'The armband vibration is a warning to the worker, not a machine stop. Simulation only.'); H.appendChild(this.hubDisc);
    return H;
  }

  /**
   * "Drive with band (live)": one worker walks in step with the real armband. The band sets the
   * speed (server side), the direction comes from the keys / pad or the scenario's walk path.
   * Built with createElement + textContent (the test DOM stub does not parse innerHTML).
   */
  _buildDrive() {
    const D = (this.driveEl = el('div', 'sbx-drive-blk hide'));
    const head = el('div', 'dv-head'); head.textContent = 'Drive with band (live)'; D.appendChild(head);
    const rowW = el('div', 'row two'); const lw = el('label'); lw.textContent = 'Driven worker'; rowW.appendChild(lw);
    this.selDriveWorker = el('select'); rowW.appendChild(this.selDriveWorker); D.appendChild(rowW);
    const rowM = el('div', 'row two'); const lm = el('label'); lm.textContent = 'Direction'; rowM.appendChild(lm);
    this.selDriveMode = el('select');
    this.selDriveMode.innerHTML = DRIVE_MODES.map(([v, t]) => `<option value="${v}">${esc(t)}</option>`).join('');
    this.selDriveMode.value = 'keys';
    rowM.appendChild(this.selDriveMode); D.appendChild(rowM);
    const bb = el('div', 'btns');
    this.btnDrive = el('button', 'primary'); this.btnDrive.textContent = 'Drive with band (live)';
    this.btnDrive.title = DRIVE_TITLE;
    this.chkDriveFollow = el('input'); this.chkDriveFollow.type = 'checkbox'; this.chkDriveFollow.checked = true;
    const lf = el('label'); lf.textContent = ' camera follows'; lf.title = 'Follow-worker camera while driving';
    this.btnDrive.addEventListener('click', () => this._driveClick());
    bb.appendChild(this.btnDrive); bb.appendChild(this.chkDriveFollow); bb.appendChild(lf);
    D.appendChild(bb);
    this.driveHint = el('div', 'sbx-hint dv-sim'); this.driveHint.textContent = DRIVE_SENTENCE; D.appendChild(this.driveHint);
    this.driveLag = el('div', 'sbx-hint'); this.driveLag.textContent = DRIVE_LAG_NOTE + ' Use realtime 1 (the panel always does).'; D.appendChild(this.driveLag);
    this.driveOff = el('div', 'sbx-hint hide'); this.driveOff.textContent = DRIVE_OFF_HINT;
    const wrap = el('div'); wrap.appendChild(D); wrap.appendChild(this.driveOff);
    this._fillDriveWorkers();
    return wrap;
  }

  /** worker options "<i>: <id>" of the current base (kept when still valid) */
  _fillDriveWorkers() {
    if (!this.selDriveWorker) return;
    const ws = (this.base && this.base.workers) || [];
    const prev = this.selDriveWorker.value;
    this.selDriveWorker.innerHTML = ws.map((w, i) => `<option value="${i}">${i}: ${esc(w.id || 'worker ' + i)}</option>`).join('');
    this.selDriveWorker.value = prev !== '' && +prev < ws.length ? String(+prev) : '0';
  }

  /**
   * The onDriveRun payload {settings, dev, warn, drive: {mode}, follow} for the panel's edited
   * settings: the driven worker (index, clamped to the base's workers) has no scripted health /
   * sprint / fall / timing, and a worker other than 0 drops the worker-0 edits. Reads no control
   * but the settings, so LIVE DATA (mode.js) builds the same payload without touching the panel.
   */
  driveRequest({ dev = this.hub.dev, mode = 'keys', follow = true, warn = true, workerIndex = 0 } = {}) {
    const st = this.settings();
    const nW = ((this.base && this.base.workers) || []).length || 1;
    const idx = Math.min(Math.max(0, parseInt(workerIndex, 10) || 0), nW - 1);
    const w = st.worker || {};
    // the human drives: no scripted health / sprint / fall / timing
    for (const k of ['health', 'sprint', 'fall', 'timing']) delete w[k];
    // the panel's worker fields describe worker 0
    if (idx !== 0) for (const k of ['start', 'cross', 'walk_speed', 'facing', 'armband_side']) delete w[k];
    w.index = idx;
    st.worker = w;
    return { settings: st, dev, warn: !!warn, drive: { mode: mode === 'path' ? 'path' : 'keys' }, follow: !!follow };
  }

  _driveClick() {
    if (!this.h.onDriveRun || !this.hub.dev || !this.hub.drive) return undefined;
    const req = this.driveRequest({ dev: this.hub.dev, mode: this.selDriveMode.value, follow: this.chkDriveFollow.checked, warn: this.chkWarn.checked, workerIndex: this.selDriveWorker.value });
    if (this.btnDrive.blur) this.btnDrive.blur();
    return this.h.onDriveRun(req);
  }

  /** pick the armband `dev` when the hub lists it (LIVE DATA's auto-pick / chip); -> picked */
  selectArmband(dev) {
    if (!dev || !this.hub.armbands || !Object.prototype.hasOwnProperty.call(this.hub.armbands, dev)) return false;
    this.hub.dev = dev;
    this._renderHub();
    return true;
  }

  /** GET /api/ping hub.drive: show the drive block (else a hint that the server is too old) */
  setDriveAvailable(ok) { this.hub.drive = !!ok; this._renderHub(); }

  /** Preset / Custom / Live hub */
  setHealthMode(m, { user = false } = {}) {
    if (!['preset', 'custom', 'hub'].includes(m)) return;
    const prev = this.healthMode;
    this.healthMode = m;
    const hv = this.ctl.health.inp;
    if (m === 'custom') hv.value = 'custom';
    else if (m === 'preset' && hv.value === 'custom') hv.value = 'scenario';
    if (user && (m !== prev || m === 'hub')) { this.touched.add('health'); this.ctl.health.row.classList.add('touched'); }
    this._syncCustom();
    if (m !== prev && this.h.onHubMode) this.h.onHubMode(m === 'hub');
    if (user) this._changed();
  }

  /** the live hub is usable (local server up) or not (file:// / no server: the section is disabled) */
  setHubAvailable(ok, hint) {
    this.hub.available = !!ok;
    this.hubEl.classList.toggle('off', !ok);
    // visible in every mode (a projector has no hover for the button's tooltip)
    this.hubOffLine.textContent = ok ? '' : (hint || HUB_OFFLINE_HINT);
    this.hubOffLine.classList.toggle('hide', !!ok);
    this.segBtns.hub.disabled = !ok;
    this.segBtns.hub.title = ok ? 'Health from the SafeDor hub (armband telemetry, live)' : (hint || HUB_OFFLINE_HINT);
    if (!ok && this.healthMode === 'hub') this.setHealthMode('preset');
    this._renderHub(hint);
  }

  /** GET /api/hub/status -> readout, armband list */
  setHubStatus(st) {
    const hb = this.hub;
    hb.session = !!(st && st.session);
    hb.connected = !!(st && st.connected);
    hb.status = st || null;
    hb.armbands = (st && st.armbands) || {};
    if (st && st.url) hb.url = st.url;
    const devs = Object.keys(hb.armbands).sort();
    if (!hb.dev || (devs.length && !devs.includes(hb.dev))) hb.dev = devs.includes('arm-02') ? 'arm-02' : devs[0] || hb.dev || null;
    this._renderHub();
  }

  /** a hub connect / disconnect request is in flight: Connect and Disconnect wait for it */
  setHubBusy(on) { this.hub.reqBusy = !!on; this._renderHub(); }

  /** the live state of the chosen armband (HealthState fields) or null */
  hubState() { const a = this.hub.dev && this.hub.armbands[this.hub.dev]; return a ? a.state_full || null : null; }

  /** GET /api/hub/live_status (null = none) */
  setLiveStatus(st) { this.hub.live = st && !st.none ? st : null; this._renderHub(); }

  _renderHub(hint) {
    const hb = this.hub;
    const running = !!(hb.live && hb.live.running);
    if (hint !== undefined) this._hubHintText = hint;
    if (!hb.available) {
      this.hubLine.textContent = ''; this.hubLine.className = 'hb-line';
      this.hubHint.textContent = this._hubHintText || HUB_OFFLINE_HINT;
    } else {
      const st = hb.status;
      if (!hb.session) { this.hubLine.textContent = 'Not connected.'; this.hubLine.className = 'hb-line'; }
      else if (hb.connected) { this.hubLine.textContent = `Connected to ${hb.url} · ${st ? st.msgs : 0} messages`; this.hubLine.className = 'hb-line ok'; }
      else { this.hubLine.textContent = `Connecting to ${hb.url}…` + (st && st.last_error ? ` (${st.last_error})` : ''); this.hubLine.className = 'hb-line err'; }
      const sel = hb.dev && hb.armbands[hb.dev];
      this.hubHint.textContent = !hb.session ? 'Start the hub (README: live hub demo), then Connect.' : !Object.keys(hb.armbands).length ? 'Waiting for armband telemetry…'
        : sel && sel.stale ? `${hb.dev} is STALE (no fresh telemetry): proxsim uses its unknown-health floor, a cautious radius (the danger preset is larger).`
          : sel && sel.band && sel.band.demo ? `${hb.dev}: ${demoText(sel.band.demo)}. These values come from the band's virtual worker, not from a measurement; proxsim uses them like real ones.`
            : 'The white dashed ring follows the live armband; the 3D replay and its labels show the last run until you press Run.';
    }
    const devs = Object.keys(hb.armbands).sort();
    const rows = devs.map((d) => {
      const a = hb.armbands[d];
      const risk = esc(a.risk || 'unknown');
      const stale = a.stale ? '<span class="stale" title="STALE - unknown-health floor: no fresh telemetry, proxsim uses its cautious unknown-health radius">STALE</span>' : `${fmt(a.stale_s, 1)} s`;
      const demo = a.band && a.band.demo ? `<span class="demo" title="${esc(demoText(a.band.demo))}: not measured">DEMO</span>` : '';
      return `<tr class="${d === hb.dev ? 'sel' : ''}"><td>${esc(d)}${demo}</td><td><span class="rk risk ${risk}">${risk}</span></td><td>${fmt(a.psi, 1)}</td><td>${fmt(a.core, 2)}</td><td>${fmt(a.hr, 0)}</td><td>${fmt(a.k_total, 2)}</td><td>${stale}</td></tr>`;
    });
    this.hubTable.innerHTML = devs.length ? `<table><tr><th>armband</th><th>risk</th><th>PSI</th><th>core °C</th><th>HR</th><th>k</th><th>fresh</th></tr>${rows.join('')}</table>` : '';
    this.selDev.innerHTML = devs.map((d) => `<option value="${esc(d)}">${esc(d)}</option>`).join('');
    if (hb.dev) this.selDev.value = hb.dev;
    this.selHubSrc.value = hb.runSource;
    const can = hb.available && this.online;
    this.btnHubConn.disabled = !can || running || !!hb.reqBusy;
    this.btnHubDis.disabled = !can || !hb.session || running || !!hb.reqBusy;
    this.hubUrl.disabled = !can || running || !!hb.reqBusy;
    this.btnLive.disabled = !can || !hb.connected || !hb.dev || running || hb.busy;
    this.btnLiveCancel.disabled = !running;
    if (this.driveEl) {
      this.driveEl.classList.toggle('hide', !hb.drive);
      this.driveOff.classList.toggle('hide', !!hb.drive || !hb.available);
      this.btnDrive.disabled = this.btnLive.disabled || !hb.drive;
      this.btnDrive.title = !hb.drive ? DRIVE_OFF_HINT : this.btnDrive.disabled ? 'Connect the hub and pick the armband first (one live run at a time)' : DRIVE_TITLE;
    }
    const L = hb.live;
    if (L) {
      const cmds = Object.entries(L.cmds || {}).map(([v, c]) => `${esc(v)} <span class="cmd ${esc(c)}">${esc(c)}</span>`).join(' ');
      const w = L.warnings;
      const ws = w ? `buzzes <b>${w.sent}</b> sent${w.failed ? `, <b>${w.failed}</b> failed` : ''}` : 'no buzz (read only)';
      const what = L.drive ? 'Drive' : 'Live run';
      const head = L.running ? `${what} <b>${fmt(L.t, 1)}</b> / ${fmt(L.duration, 0)} s` : L.error ? `${what} ended: ${esc(L.error)}` : `${what} ${L.cancelled ? 'cancelled' : 'done'} at <b>${fmt(L.t, 1)}</b> s`;
      const dv = L.drive && L.running ? ` · worker ${esc(L.drive.worker || L.drive.worker_index)} <b>${fmt(L.drive.speed, 1)}</b> m/s (${esc(L.drive.source || '-')}${L.drive.act != null ? `, act ${fmt(L.drive.act, 3)} g` : ''})${L.drive.fallen ? ' · <b>fallen</b>' : ''}${L.drive.demo ? ' · <b>band DEMO</b>' : ''}` : '';
      this.liveLine.innerHTML = `${head} · ${cmds} · ${ws}${dv}`;
    } else this.liveLine.innerHTML = '';
    this._syncRunButton();
  }

  /** Run needs the server; with the live hub also a connected hub and an armband */
  _syncRunButton() {
    if (!this.btnRun) return;
    const hubOk = this.healthMode !== 'hub' || (this.hub.connected && !!this.hub.dev);
    const running = !!(this.hub.live && this.hub.live.running);
    this.btnRun.disabled = !this.online || !hubOk || running || !!this._busy;
    this.btnRun.title = !this.online ? OFFLINE_HINT : !hubOk ? 'Connect the hub and pick an armband first' : running ? 'A live run is in progress' : 'POST the settings to tools/server.py and replay the proxsim result';
  }

  /** the toggle goes into the HUD toolbar (after the Scenarios / Presentation / Compare buttons) */
  mount(parent = document.body) {
    const tb = typeof document.querySelector === 'function' ? document.querySelector('#hud .toolbar') : null;
    const sep = tb && tb.querySelector('.sep');
    if (sep) { tb.insertBefore(this.toggle, sep); this.inBar = true; } else parent.appendChild(this.toggle);
    parent.appendChild(this.root);
  }
  isOpen() { return this.root.classList.contains('open'); }
  setOpen(on) {
    this.root.classList.toggle('open', !!on);
    if (this.inBar) this.toggle.classList.toggle('on', !!on); else this.toggle.style.display = on ? 'none' : '';
    if (document.body && document.body.classList) document.body.classList.toggle('sbx-open', !!on);
    if (this.h.onOpen) this.h.onOpen(!!on);
  }
  dispose() { this.toggle.remove(); this.root.remove(); if (document.body && document.body.classList) document.body.classList.remove('sbx-open'); }
  /** presentation running: hide the button and the panel (closed), restore them afterwards */
  setSuspended(on) { if (on && this.isOpen()) this.setOpen(false); this.toggle.classList.toggle('sbx-off', !!on); this.root.classList.toggle('sbx-off', !!on); }

  _control(f) {
    const row = el('div', f.type === 'select' ? 'row two' : 'row');
    row.dataset.f = f.id;
    row.appendChild(el('label', null, esc(f.label)));
    let inp;
    if (f.type === 'select') {
      inp = el('select');
      inp.innerHTML = f.options.map(([v, t]) => `<option value="${esc(v)}">${esc(t)}</option>`).join('');
    } else {
      inp = el('input');
      inp.type = f.type;
      inp.min = f.min; inp.max = f.max; inp.step = f.step;
      if (f.nullable && f.type === 'number') inp.placeholder = 'off';
    }
    row.appendChild(inp);
    let val = null;
    if (f.type === 'range') { val = el('span', 'val', '-'); row.appendChild(val); }
    const onInput = () => {
      this.touched.add(f.id);
      row.classList.add('touched');
      if (val) val.textContent = fmt(inp.value, f.d);
      if (f.id === 'health') this._syncCustom();
      this._changed(f.type === 'range' ? 'input' : 'change');
    };
    inp.addEventListener(f.type === 'range' ? 'input' : 'change', onInput);
    this.ctl[f.id] = { f, row, inp, val };
    return row;
  }

  _syncCustom() {
    if (this.healthMode !== 'hub') this.healthMode = this.ctl.health.inp.value === 'custom' ? 'custom' : 'preset';
    const m = this.healthMode;
    for (const c of Object.values(this.ctl)) if (c.f.custom) c.row.classList.toggle('hide', m !== 'custom');
    this.ctl.health.row.classList.toggle('hide', m !== 'preset');
    if (this.hubEl) this.hubEl.classList.toggle('hide', m !== 'hub');
    if (this.segBtns) for (const [k, b] of Object.entries(this.segBtns)) b.classList.toggle('on', k === m);
    this._syncRunButton();
  }

  _set(id, v) {
    const c = this.ctl[id];
    if (!c) return;
    c.inp.value = v == null ? '' : String(v);
    if (c.val) c.val.textContent = fmt(v, c.f.d);
    c.row.classList.remove('touched');
  }

  /** GET /api/scenarios payload ({bases, bounds, ranges, ...}) or an offline stand-in */
  setBases(api) {
    this.api = api || { bases: [] };
    this._applyRanges(this.api.ranges);
    this.bases = (this.api.bases || []).filter((b) => !b.error);
    this.selBase.innerHTML = this.bases.map((b) => `<option value="${esc(b.key)}">${esc(b.title)}</option>`).join('');
    if (this.bases.length) this.selectBase(this.base && this.bases.some((b) => b.key === this.base.key) ? this.base.key : this.bases[0].key, { reset: true });
  }

  /** server ranges -> input min / max (sliders keep their step) */
  _applyRanges(ranges) {
    if (!ranges) return;
    for (const c of Object.values(this.ctl)) {
      const f = c.f;
      if (f.type === 'select' || f.noRange) continue;
      const r = ranges[f.rangeKey || f.id];
      if (!Array.isArray(r) || r.length !== 2) continue;
      c.inp.min = f.minZero ? 0 : r[0];
      c.inp.max = r[1];
    }
  }

  /** longest run for a base: limits.max_map_duration for map runs, else the duration range */
  maxDuration(b = this.base) {
    const lim = (this.api && this.api.limits) || {};
    const r = (this.api && this.api.ranges && this.api.ranges.duration) || [1, 180];
    const mapRun = b && (b.map_mode || b.key === 'three_tractors_map');
    return mapRun && lim.max_map_duration ? Math.min(lim.max_map_duration, r[1]) : (lim.max_duration || r[1]);
  }

  selectBase(key, { user = false, reset = true } = {}) {
    const b = this.bases.find((x) => x.key === key);
    if (!b) return;
    this.base = b;
    this.selBase.value = key;
    if (reset) { this.touched.clear(); this.points = {}; }
    const m = b.machines[0] || {}, w = b.workers[0] || {};
    this.selVar.innerHTML = '';
    const vopts = { occluded: [['true', 'worker behind a shed'], ['false', 'no shed']], mode: [['anchored', 'anchored map (3 poles)'], ['relative', 'relative map (no anchors)']] };
    const vk = (b.variants || []).find((k) => vopts[k]);
    this.varKey = vk || null;
    this.varRow.classList.toggle('hide', !vk);
    if (vk) this.selVar.innerHTML = vopts[vk].map(([v, t]) => `<option value="${v}">${esc(t)}</option>`).join('');
    this._set('tech', b.tech || 'uwb_twr');
    this._set('safety', 'true');
    this._set('seed', 0);
    this.ctl.duration.inp.max = this.maxDuration(b);
    this._set('duration', b.duration);
    this._set('speed_kmh', m.speed_kmh);
    this._set('brake_decel', m.brake_decel);
    this._set('receivers', m.receivers);
    this._set('load_length', m.load_length || 0);
    this.ctl.load_length.row.classList.toggle('hide', m.kind !== 'tractor');
    this._set('health', 'scenario');
    if (this.healthMode === 'hub') { this.touched.add('health'); this.ctl.health.row.classList.add('touched'); }   // the live hub stays picked
    const ps = (this.presets && this.presets.danger) || {};
    this._set('core', ps.core ?? 39); this._set('psi', ps.psi ?? 5); this._set('alertness', 1);
    this._set('armband_side', w.armband_side || 'left');
    this._set('facing', 'auto');
    this._set('walk_speed', w.walk_speed || 1.3);
    this._set('timing', 'collide');
    this._set('sprint_t', w.sprint_t ?? '');
    this._set('sprint_duration', 2);
    this._set('fall_t', w.fall_t ?? '');
    this._set('fall_dir', 'toward_lane');
    this._syncCustom();
    this._fillDriveWorkers();
    this.ctl.timing.row.classList.toggle('hide', !w.cross);
    this.ptRows.cross.classList.toggle('hide', !w.cross);
    this._showPoints();
    if (this.h.onBase) this.h.onBase(b, { user });
    this._changed();
  }

  /** default value of a point from the base scenario */
  basePoint(k) {
    const b = this.base; if (!b) return null;
    const m = b.machines[0] || {}, w = b.workers[0] || {};
    return { lane_start: m.lane_start, lane_end: m.lane_end, start: w.start, cross: w.cross }[k] || null;
  }

  point(k) { return this.points[k] || this.basePoint(k); }

  setPoint(k, xy, { silent = false } = {}) {
    this.points[k] = [Math.round(xy[0] * 100) / 100, Math.round(xy[1] * 100) / 100];
    this.touched.add(k);
    this._showPoints();
    if (!silent) this._changed('input');
  }

  _showPoints() {
    for (const [k, row] of Object.entries(this.ptRows)) {
      const p = this.point(k);
      row.querySelector('.pt').textContent = p ? `x ${fmt(p[0])}  y ${fmt(p[1])}` : '-';
      row.classList.toggle('touched', this.touched.has(k));
    }
  }

  _num(id) { const v = this.ctl[id].inp.value; return v === '' ? null : +v; }

  /** settings for POST /api/run: base + the touched fields only */
  settings() {
    const b = this.base;
    const s = { schema: 1, base: b ? b.key : 'crossing', machine: {}, worker: {} };
    const T = (id) => this.touched.has(id);
    if (T('tech')) s.tech = this.ctl.tech.inp.value;
    s.safety = this.ctl.safety.inp.value === 'true';
    s.seed = this._num('seed') || 0;
    if (T('duration') && this._num('duration') != null) s.duration = Math.min(Math.max(this._num('duration'), 1), this.maxDuration());
    if (this.varKey && T('variant')) s.variant = { [this.varKey]: this.varKey === 'occluded' ? this.selVar.value === 'true' : this.selVar.value };
    for (const id of ['speed_kmh', 'brake_decel', 'load_length', 'walk_speed']) {
      if (!T(id)) continue;
      const tgt = this.ctl[id].f.path[0] === 'machine' ? s.machine : s.worker;
      tgt[id] = this._num(id);
    }
    if (T('receivers')) s.machine.receivers = +this.ctl.receivers.inp.value;
    for (const k of ['lane_start', 'lane_end']) if (T(k) && this.points[k]) s.machine[k] = this.points[k];
    for (const k of ['start', 'cross']) if (T(k) && this.points[k]) s.worker[k] = this.points[k];
    const hv = this.ctl.health.inp.value;
    if (this.healthMode === 'hub') {
      const hb = this.hub;
      if (hb.dev) {
        const rs = hb.runSource || 'snapshot';
        s.worker.health = rs === 'snapshot' ? { source: 'hub_snapshot', dev: hb.dev } : { source: 'hub_recording', dev: hb.dev, last_s: +rs.slice(3) };
      }
    } else if (T('health') || T('core') || T('psi') || T('alertness')) {
      if (hv === 'custom') {
        const a = this._num('alertness');
        s.worker.health = { preset: 'custom', core: this._num('core'), psi: this._num('psi'), alertness: a != null && a < 1 ? a : null, hr: null, risk: 'ok' };
      } else if (hv !== 'scenario') s.worker.health = hv;
    }
    if (T('armband_side')) s.worker.armband_side = this.ctl.armband_side.inp.value;
    if (T('facing') && this.ctl.facing.inp.value !== 'auto') s.worker.facing = this.ctl.facing.inp.value;
    if (T('timing')) s.worker.timing = this.ctl.timing.inp.value;
    if (T('sprint_t') || T('sprint_duration')) {
      const t = this._num('sprint_t');
      s.worker.sprint = t == null ? null : { t, duration: this._num('sprint_duration') || 2 };
    }
    if (T('fall_t') || T('fall_dir')) {
      const t = this._num('fall_t');
      s.worker.fall = t == null ? null : { t, dir: this.ctl.fall_dir.inp.value };
    }
    if (!Object.keys(s.machine).length) delete s.machine;
    if (!Object.keys(s.worker).length) delete s.worker;
    return s;
  }

  /**
   * Put settings (layout.json "sandbox", the POST /api/run format) back into the panel: select
   * the base, set every field it has and mark it touched, so Run sends the same settings.
   * Fields the panel has no control for are listed in `ignored` (they are not sent).
   */
  applySettings(s) {
    const ignored = [];
    if (!s || !this.bases.some((b) => b.key === s.base)) return { ok: false, ignored: ['base ' + (s && s.base)] };
    this.selectBase(s.base, { reset: true });
    const hw = s.worker && s.worker.health;
    const hubSrc = !!(hw && typeof hw === 'object' && (hw.source === 'hub_snapshot' || hw.source === 'hub_recording'));
    if (!hubSrc && this.healthMode === 'hub') this.setHealthMode('preset');   // the file says what health to use
    const set = (id, v) => { const c = this.ctl[id]; if (!c) return; c.inp.value = v == null ? '' : String(v); if (c.val) c.val.textContent = fmt(v, c.f.d); this.touched.add(id); c.row.classList.add('touched'); };
    if (s.tech != null) set('tech', s.tech);
    if (s.safety != null) { this.ctl.safety.inp.value = String(!!s.safety); if (s.safety === false) this.ctl.safety.row.classList.add('touched'); }
    if (s.seed != null) { this.ctl.seed.inp.value = String(s.seed); }
    if (s.duration != null) set('duration', s.duration);
    if (s.brake_policy != null) ignored.push('brake_policy');
    if (s.variant && Object.keys(s.variant).length) {
      const k = Object.keys(s.variant)[0];
      if (k === this.varKey) { this.selVar.value = String(s.variant[k]); this.touched.add('variant'); } else ignored.push('variant.' + k);
      for (const extra of Object.keys(s.variant).slice(1)) ignored.push('variant.' + extra);
    }
    const m = s.machine || {}, w = s.worker || {};
    if (m.index) ignored.push('machine.index');
    if (w.index) ignored.push('worker.index');
    for (const k of ['speed_kmh', 'brake_decel', 'load_length']) if (m[k] != null) set(k, m[k]);
    if (m.receivers != null) set('receivers', m.receivers);
    for (const k of ['lane_start', 'lane_end']) if (m[k]) this.setPoint(k, m[k], { silent: true });
    for (const k of ['start', 'cross']) if (w[k]) this.setPoint(k, w[k], { silent: true });
    if (w.health != null) {
      const h = w.health;
      if (h && typeof h === 'object' && (h.source === 'hub_snapshot' || h.source === 'hub_recording')) {
        this.hub.dev = h.dev;
        const ls = h.source === 'hub_recording' ? h.last_s ?? 60 : null;
        this.hub.runSource = ls == null ? 'snapshot' : HUB_RUN_SOURCES.some(([v]) => v === 'rec' + ls) ? 'rec' + ls : 'rec60';
        if (ls != null && this.hub.runSource !== 'rec' + ls) ignored.push('worker.health.last_s');
        if (!this.hub.available) ignored.push('worker.health (live hub: needs the local server)');
        else { this.setHealthMode('hub'); this.touched.add('health'); this._renderHub(); }
      } else if (typeof h === 'string') set('health', h);
      else if ((h.preset || 'custom') === 'custom' && (h.source || 'preset') === 'preset') {
        set('health', 'custom'); set('core', h.core); if (h.psi != null) set('psi', h.psi); else ignored.push('worker.health.psi'); set('alertness', h.alertness == null ? 1 : h.alertness);
        if (h.hr != null) ignored.push('worker.health.hr');
        if (h.risk && h.risk !== 'ok') ignored.push('worker.health.risk');
      } else if (h.preset) set('health', h.preset);
      else ignored.push('worker.health');
      this._syncCustom();
    }
    for (const k of ['armband_side', 'facing', 'walk_speed', 'timing']) if (w[k] != null) set(k, w[k]);
    if ('sprint' in w) {
      if (w.sprint) { set('sprint_t', w.sprint.t); set('sprint_duration', w.sprint.duration ?? 2); if (w.sprint.speed != null) ignored.push('worker.sprint.speed'); if (w.sprint.direction && w.sprint.direction !== 'toward_machine') ignored.push('worker.sprint.direction'); } else set('sprint_t', null);
    }
    if ('fall' in w) {
      if (w.fall) { set('fall_t', w.fall.t); if (w.fall.dir === 'scenario') ignored.push('worker.fall.dir'); else set('fall_dir', w.fall.dir || 'toward_lane'); } else set('fall_t', null);
    }
    this._syncCustom();
    this._showPoints();
    this._changed();
    return { ok: true, ignored };
  }

  /** values the preview needs (touched or base): {speed_kmh, brake_decel, receivers, load_length, health, tech, kind} */
  previewInputs() {
    const b = this.base || { machines: [{}], workers: [{}] };
    const m = b.machines[0] || {};
    const hv = this.ctl.health.inp.value;
    let health = hv;
    if (this.healthMode === 'hub') health = { hub: true, dev: this.hub.dev, state: this.hubState() };
    else if (hv === 'custom') { const a = this._num('alertness'); health = { preset: 'custom', core: this._num('core'), psi: this._num('psi'), alertness: a != null && a < 1 ? a : null, hr: null, risk: 'ok' }; }
    return {
      tech: this.ctl.tech.inp.value, kind: m.kind || 'tractor', speed_kmh: this._num('speed_kmh') ?? m.speed_kmh,
      brake_decel: this._num('brake_decel') ?? m.brake_decel, receivers: +this.ctl.receivers.inp.value || m.receivers,
      load_length: this._num('load_length') ?? m.load_length ?? 0, base_load_length: m.load_length || 0,
      base_brake: m.brake_decel, health, height: (b.workers[0] || {}).height ?? null,
      // a multi-point path has turns (S_rot), which the JS preview leaves out: flag it approx
      turning: (m.path_points || 2) > 2 && !this.touched.has('lane_start') && !this.touched.has('lane_end'),
    };
  }

  _changed(kind = 'change') { if (this.h.onChange) this.h.onChange(this.settings(), kind); }

  setOnline(ok, hint) {
    this.online = !!ok;
    this.hint.textContent = ok ? (hint || '') : (hint || OFFLINE_HINT);
    this._syncRunButton();
    if (this.hubEl) this._renderHub();
  }

  setBusy(on) { this._busy = !!on; this.hub.busy = !!on; this.btnRun.textContent = on ? 'Running proxsim…' : 'Run simulation'; this._syncRunButton(); if (this.hubEl) this._renderHub(); }

  setStatus(text, kind = '') { this.status.textContent = text || ''; this.status.className = 'sbx-status' + (kind ? ' ' + kind : ''); }

  setPreview(p) {
    if (!p) { this.pSp.textContent = this.pSlow.textContent = this.pK.textContent = '-'; return; }
    this.pSp.textContent = fmt(p.S_p) + (p.approx ? '~' : '');
    this.pSlow.textContent = fmt(p.slow);
    this.pK.textContent = fmt(p.k, 2);
  }

  /** result card from a run export (d.metrics, d.sandbox.result / timing) */
  setResult(d) {
    if (!d) { this.res.classList.remove('on'); this.res.innerHTML = ''; return; }
    const m = d.metrics || {}, sb = d.sandbox || {}, r = sb.result || {}, bl = m.baseline;
    const col = m.collision ? '<span class="bad">yes</span>' : '<span class="good">none</span>';
    const blc = bl ? (bl.collision ? `<span class="bad">collides (t ${fmt(bl.t_contact)} s)</span>` : `no contact (${fmt(bl.min_clearance)} m)`) : '-';
    this.res.innerHTML = `<div class="g">
      <div><div class="k">First STOP</div><div class="v">${m.first_stop == null ? 'none' : fmt(m.first_stop, 2) + ' s'}</div></div>
      <div><div class="k">Min clearance</div><div class="v">${fmt(m.min_clearance, 2)} m</div></div>
      <div><div class="k">Collisions</div><div class="v">${col}</div></div>
      <div><div class="k">S<sub>p</sub> range</div><div class="v">${(d.meta && d.meta.safety === false) || sb.settings && sb.settings.safety === false ? '<span style="font-size:1rem">not used (safety layer off)</span>' : `${fmt(r.S_p_min)}-${fmt(r.S_p_max)} m`}</div></div>
      <div><div class="k">Without the shield</div><div class="v" style="font-size:1rem">${blc}</div></div>
      <div><div class="k">proxsim run</div><div class="v" style="font-size:1rem">${fmt(sb.timing && sb.timing.total_s, 2)} s</div></div></div>
      ${healthSourceOf(d) ? `<div class="sbx-hint"><b>Health:</b> ${esc(healthSourceOf(d))}</div>` : ''}
      ${(sb.warnings || []).map((w) => `<div class="sbx-hint">${esc(w)}</div>`).join('')}`;
    this.res.classList.add('on');
  }
}
