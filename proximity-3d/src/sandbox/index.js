// index.js - sandbox entry ("What if" mode). Part 2 wires it from main.js after app.init():
//
//   import { installSandbox } from './sandbox/index.js';
//   try { px.sandbox = installSandbox(app); } catch (e) { px.sandbox = null; console.warn('[sandbox]', e); }
//
// It needs only what App already has:
//   app.scene, app.camera, app.renderer.domElement, app.env (Environment: dyn group with the
//   'dressing' / 'sheds' / 'anchors' groups, userData.kind on dressing, the onLayout hook,
//   treeList + setTreePose / resetTrees, rebuildGround), app.views[0].state (vehicle poses),
//   app.data / app.key / app.setScenario / app.loadRun, app.director (stopped before a live run),
//   window.PX_PARAMS (offline preview constants).
// Movable in "Edit in 3D": the worker / lane points, props (pickup, water tank, straw, drums, the
// decorative shed), near trees ('tree-<k>') and UWB anchor poles ('anchor-<id>'). After a drop
// the crop field and ground mask are re-planned around the new places (env.rebuildGround).
// Moved anchor poles of the map scenario are sent with the next Run (settings.anchors).
//
// Live hub (needs tools/server.py): the panel's Health source "Live hub" connects the server to a
// SafeDor hub (POST /api/hub/connect), shows each armband's live state, moves the preview ring
// with the live health (~1/s), runs with a frozen snapshot or the recording, and starts a
// real-time "Live run" whose SLOW / STOP make the armband vibrate (POST /api/hub/live_run).
// "Drive with band (live)" (drive.js, live.js): a live run in which one worker walks in step with
// the real armband: the band sets the speed (server), the keys / pad or the scenario walk set the
// direction, and the 3D view shows the run LIVE from per-tick frames (POST /api/hub/live_frames).
// Position is simulated; speed comes from the band.
// LIVE DATA / SIMULATION (mode.js): an always-visible bar at the top centre. LIVE DATA connects the
// hub (?hub= > the remembered URL > http://127.0.0.1:8081, never probed, never at page load),
// picks the armband and starts "Drive with band" in path mode; a badge and a screen frame always
// say what the 3D view shows (SIMULATION / LIVE / REPLAY of a live run). A live result loads with
// loop off; a drive result is paused at its last frame.
// Construction site: LIVE DATA drives one crew member (the server's drive_bases, default arm-09)
// with the band while the rest of the crew and the machines run their scripts; when it falls the
// nearest crew walk over to help (ASSIST, assist.js; drawn by fx.js / hud.js / the drive card).
// The What-if panel stays farm-only there.
//
// Not installed (returns null) for captures and presentations: ?sandbox=0, ?present=1 or ?play=0
// (the frozen capture mode), unless ?sandbox=1 or opts.force. While the in-app presentation runs
// (app.director.active) the button and panel are hidden and the saved props / model variants are
// taken off, so a presentation always shows the exported scenes.
//
// Offline (file:// dist, no server): replay + preview + layout work; Run and the live hub are
// disabled with a hint.
// Simulation only. Not safety-certified.

import * as THREE from '../../vendor/three.module.min.js';
import { SandboxPanel, OFFLINE_HINT, HUB_OFFLINE_HINT } from './panel.js';
import { makeConstants, previewSp, stateFor, ringOutline, receiversToWorld, receiverMounts } from './preview.js';
import { DragController, laneEnd, DEFAULT_BOUNDS } from './drag.js';
import * as LAY from './layout.js';
import { KeyCapture, DriveOverlay, groundBasis, toSimDir, DRIVE_SENTENCE } from './drive.js';
import { LiveView } from './live.js';
import { ModeBar, LiveSwitch, screenMode, resolveHubUrl, hubStore, offlineReason } from './mode.js';
import { machineCmd } from './drive.js';
import { assistOf, assistRadius } from './assist.js';

// base scenario -> the exported replay that shows it (context while editing)
const BASE_DATA = {
  crossing: 'crossing', crossing_heat: 'crossing_heat', body_block_nlos: 'body_block_nlos_nlos', fall_in_path: 'fall_in_path',
  panic_run: 'panic_run', radio_dropout: 'radio_dropout', pendulum_load: 'pendulum_load', cooling_robot_approach: 'cooling_robot_approach',
  three_tractors_map: 'three_tractors_map_anchored', jos3_shift: 'jos3_min1',
};
// replay scene -> [base, variant] (the panel follows the scene picked in the Scenarios menu)
const SCENE_BASE = {
  crossing: ['crossing'], crossing_nosafety: ['crossing'], crossing_heat: ['crossing_heat'], body_block_nlos_nlos: ['body_block_nlos'], body_block_nlos_los: ['body_block_nlos'],
  fall_in_path: ['fall_in_path'], panic_run: ['panic_run'], radio_dropout: ['radio_dropout'], pendulum_load: ['pendulum_load'], cooling_robot_approach: ['cooling_robot_approach'],
  three_tractors_map_anchored: ['three_tractors_map', { mode: 'anchored' }], three_tractors_map_relative: ['three_tractors_map', { mode: 'relative' }],
  jos3_min1: ['jos3_shift'], jos3_min139: ['jos3_shift'], jos3_min166: ['jos3_shift'], jos3_curve: ['jos3_shift'],
};
const RUN_KEY = 'sandbox';
/** the construction site (theme 'construction') is pre-computed: no What-if base; LIVE DATA drives
 * one crew member there (a server with hub.drive_bases) */
export const WHATIF_SITE_NOTE = 'This scene is pre-computed. What-if runs use the farm scenes; LIVE DATA drives a worker here.';
/** the drive-only base of the construction site (server DRIVE_BASES) and its fallbacks */
export const SITE_BASE = 'construction_site';
const SITE_DRIVE = { duration: 120, default_worker: 'arm-09', default_worker_index: 8 };
const themeOf = (d) => ((d && d.meta && d.meta.scenario_meta) || {}).theme || 'farm';
const AUTO_VARIANTS = { tractor: 'auto', worker: 'auto' };

/** should the sandbox install for this URL query? (captures / presentations: no) */
export function sandboxWanted(search, force = false) {
  if (force) return true;
  const q = new URLSearchParams(search || '');
  const off = (k) => q.has(k) && /^(0|false|off|no)$/i.test(q.get(k));
  const on = (k) => q.has(k) && !off(k);
  if (off('sandbox')) return false;
  if (on('sandbox')) return true;
  return !(on('present') || off('play'));
}
const HANDLE_COLORS = { start: 0x22d3ee, cross: 0xfacc15, lane_start: 0xf97316, lane_end: 0xf97316, prop: 0xe2e8f0 };
const MAP_BASE = 'three_tractors_map';
const HUB_POLL_MS = 1000, LIVE_POLL_MS = 300;

/** offline stand-in for GET /api/scenarios, built from the exported replays (window.PX_DATA) */
export function basesFromData(data) {
  const bases = [];
  for (const [base, key] of Object.entries(BASE_DATA)) {
    const d = data && data[key];
    if (!d || !d.meta) continue;
    const m = d.meta;
    const crossing = ['crossing', 'crossing_heat', 'body_block_nlos', 'jos3_shift', 'pendulum_load'].includes(base);
    bases.push({
      key: base, title: m.title || base, group: m.group, duration: m.duration, tech: m.tech, variants: [], map_mode: !!m.map_mode,
      machines: m.vehicles.map((v) => ({ id: v.id, kind: v.kind === 'robot' ? 'cooling_robot' : 'tractor', speed_kmh: +(v.v_cruise * 3.6).toFixed(3), brake_decel: v.a_brake, receivers: v.receivers.length, lane_start: v.path[0], lane_end: v.path[v.path.length - 1], path_points: v.path.length, load_length: v.pendulum ? v.pendulum.L : 0 })),
      workers: m.workers.map((w) => ({ id: w.id, start: [w.path[0][1], w.path[0][2]], cross: crossing && w.path.length >= 2 ? [w.path[1][1], w.path[1][2]] : null, walk_speed: walkSpeed(w.path), armband_side: w.tag_side, fall_t: w.fall ? w.fall.t : null, sprint_t: null, height: w.height })),
    });
  }
  return { bases, bounds: DEFAULT_BOUNDS, offline: true };
}

function walkSpeed(path) {
  for (let i = 0; i < path.length - 1; i++) {
    const d = Math.hypot(path[i + 1][1] - path[i][1], path[i + 1][2] - path[i][2]);
    if (path[i + 1][0] > path[i][0] && d > 1e-6) return d / (path[i + 1][0] - path[i][0]);
  }
  return null;
}

async function getJson(url, opts = {}, timeoutMs = 4000) {
  const ctl = typeof AbortController !== 'undefined' ? new AbortController() : null;
  const tm = ctl ? setTimeout(() => ctl.abort(), timeoutMs) : null;
  try {
    const r = await fetch(url, { ...opts, signal: ctl ? ctl.signal : undefined });
    const j = await r.json().catch(() => ({ ok: false, error: 'bad response (HTTP ' + r.status + ')' }));
    return { status: r.status, ok: r.ok, json: j };
  } finally { if (tm) clearTimeout(tm); }
}

/**
 * Install the sandbox. opts: {base: server URL prefix ('' = same origin), parent (DOM), open}.
 * Returns {panel, drag, layout(), run(settings), preview(), dispose()}.
 */
export function installSandbox(app, opts = {}) {
  if (!sandboxWanted(typeof location !== 'undefined' ? location.search : '', opts.force)) return null;
  const base = opts.base || '';
  const S = { online: false, K: null, facts: null, factsKey: '', layout: LAY.loadLocal() || LAY.emptyLayout(), edit: false, lastPreview: null, running: false, suspended: false, runBase: null, hubOk: false, hubSeq: 0, hubSession: false, live: null,
    liveOff: null, lastSimKey: null, replayLoop: null, driveBases: [], driveInfo: {} };
  let previewTimer = null, factsTimer = null, raf = 0, hubTimer = 0, liveTimer = 0, disposed = false;
  let liveView = null;                                   // the live drive view (created below)
  let bar = null, sw = null, ready = null;               // the LIVE DATA / SIMULATION switch (mode.js)
  const driving = () => !!(liveView && liveView.active);
  try { if (window.PX_PARAMS) S.K = makeConstants(window.PX_PARAMS); } catch (e) { console.warn('[sandbox] preview constants:', e.message); }

  // ---------------------------------------------------------------- 3D overlay: preview ring + handles
  const group = new THREE.Group(); group.name = 'sandbox'; group.renderOrder = 20;
  app.scene.add(group);
  const ringGeo = new THREE.BufferGeometry();
  const ringMat = new THREE.LineDashedMaterial({ color: 0xf8fafc, dashSize: 0.9, gapSize: 0.5, transparent: true, opacity: 0.95, depthTest: false });
  const ring = new THREE.LineLoop(ringGeo, ringMat); ring.renderOrder = 21; ring.visible = false; group.add(ring);
  const slowMat = new THREE.LineDashedMaterial({ color: 0xf8fafc, dashSize: 0.4, gapSize: 0.8, transparent: true, opacity: 0.45, depthTest: false });
  const slowRing = new THREE.LineLoop(new THREE.BufferGeometry(), slowMat); slowRing.renderOrder = 21; slowRing.visible = false; group.add(slowRing);
  const label = document.createElement('div'); label.className = 'sbx-label'; document.body.appendChild(label);
  const handleObjs = {};
  const mkHandle = (k) => {
    const g = new THREE.Group();
    const m = new THREE.Mesh(new THREE.CylinderGeometry(0.45, 0.45, 0.12, 24), new THREE.MeshBasicMaterial({ color: HANDLE_COLORS[k], depthTest: false, transparent: true, opacity: 0.9 }));
    m.position.y = 0.08; m.renderOrder = 22; g.add(m);
    const pole = new THREE.Mesh(new THREE.CylinderGeometry(0.05, 0.05, 1.6, 8), m.material); pole.position.y = 0.8; pole.renderOrder = 22; g.add(pole);
    g.visible = false; group.add(g); handleObjs[k] = g; return g;
  };
  for (const k of ['start', 'cross', 'lane_start', 'lane_end']) mkHandle(k);
  const laneLine = new THREE.Line(new THREE.BufferGeometry(), new THREE.LineDashedMaterial({ color: 0xf97316, dashSize: 1, gapSize: 0.6, depthTest: false }));
  laneLine.renderOrder = 21; laneLine.visible = false; group.add(laneLine);
  const walkLine = new THREE.Line(new THREE.BufferGeometry(), new THREE.LineDashedMaterial({ color: 0x22d3ee, dashSize: 0.6, gapSize: 0.4, depthTest: false }));
  walkLine.renderOrder = 21; walkLine.visible = false; group.add(walkLine);

  // flat rings on every movable object while "Edit in 3D" is on (trees green, poles violet)
  const markGroup = new THREE.Group(); markGroup.name = 'sandbox-marks'; markGroup.visible = false; group.add(markGroup);
  const markGeo = new THREE.RingGeometry(0.82, 1.0, 40).rotateX(-Math.PI / 2);
  const markMats = Object.fromEntries(Object.entries({ tree: 0x86efac, anchor: 0xc084fc, prop: 0xe2e8f0 }).map(([k, c]) => [k, new THREE.MeshBasicMaterial({ color: c, depthTest: false, transparent: true, opacity: 0.85 })]));
  const MARK_R = { tree: 1.8, anchor: 1.1, prop: 1.5 };
  function syncMarks() {
    const on = S.edit && panel.isOpen() && !S.suspended;
    markGroup.visible = on;
    if (!on) return;
    const ps = sceneProps();
    while (markGroup.children.length < ps.length) { const m = new THREE.Mesh(markGeo, markMats.prop); m.renderOrder = 22; markGroup.add(m); }
    markGroup.children.forEach((m, i) => {
      const p = ps[i];
      m.visible = !!p;
      if (!p) return;
      const k = p.kind === 'tree' || p.kind === 'anchor' ? p.kind : 'prop';
      m.material = markMats[k];
      m.position.set(p.x, 0.06, -p.y);
      m.scale.setScalar(MARK_R[k]);
    });
  }

  const setLine = (line, pts, h = 0.12) => {
    line.geometry.setFromPoints(pts.map((p) => new THREE.Vector3(p[0], h, -p[1])));
    line.computeLineDistances();
  };

  // ---------------------------------------------------------------- movable scene objects
  const env = app.env;
  const prevOnLayout = env.onLayout || null;
  env.onLayout = (layout, rebuilt) => { if (prevOnLayout) prevOnLayout(layout, rebuilt); applyProps(); if (panel.isOpen()) followScene(); };
  const inBounds = (x, y, b = DEFAULT_BOUNDS) => x >= b[0] && x <= b[2] && y >= b[1] && y <= b[3];

  /**
   * draggable objects now in the scene: [{id, kind, x, y, heading, set(x, y, heading), home}]
   * props (dressing + decorative shed), near trees in the field, anchor poles.
   */
  function sceneProps() {
    const out = [];
    const dyn = env.dyn;
    if (!dyn) return out;
    const objEntry = (id, kind, o) => {
      if (!o.userData.sbxHome) o.userData.sbxHome = { x: o.position.x, y: -o.position.z, heading: o.rotation.y };
      return { id, kind, obj: o, x: o.position.x, y: -o.position.z, heading: o.rotation.y, home: o.userData.sbxHome,
        set: (x, y, h) => { o.position.x = x; o.position.z = -y; o.rotation.y = h; } };
    };
    const dressing = dyn.getObjectByName('dressing');
    if (dressing) {
      const ids = LAY.propIds(dressing.children.map((o) => o.userData.kind || 'drums'));
      dressing.children.forEach((o, i) => out.push(objEntry(ids[i], ids[i].replace(/-\d+$/, ''), o)));
    }
    const sheds = dyn.getObjectByName('sheds');
    const radio = env.layout && env.layout.obstacles && env.layout.obstacles.length > 0;
    if (sheds && !radio) sheds.children.forEach((o, i) => out.push(objEntry('shed-' + i, 'shed', o)));
    if (env.anchorGroup) for (const o of env.anchorGroup.children) if (o.userData.anchorId != null) out.push({ ...objEntry('anchor-' + o.userData.anchorId, 'anchor', o), rotatable: false });
    (env.treeList || []).forEach((it, k) => {
      if (!it.near || !it.inst || !inBounds(it.hx, it.hy)) return;
      out.push({ id: 'tree-' + k, kind: 'tree', tree: k, x: it.x, y: it.y, heading: it.rot, home: { x: it.hx, y: it.hy, heading: it.hrot },
        set: (x, y, h) => env.setTreePose(k, x, y, h) });
    });
    return out;
  }

  /** the scene key props are saved under: the replay key, or the base's replay for a sandbox run */
  function sceneKey() {
    if (app.key === RUN_KEY) return BASE_DATA[S.runBase || (panel.base && panel.base.key)] || RUN_KEY;
    return app.key;
  }

  /** saved places of this scene (presenting: every object at home) + the ground re-plan */
  function applyProps() {
    const byId = S.suspended ? {} : LAY.propsFor(S.layout, sceneKey());
    for (const p of sceneProps()) {
      const q = byId[p.id] || p.home;
      if (q.x !== p.x || q.y !== p.y || (q.heading || 0) !== p.heading) p.set(q.x, q.y, q.heading || 0);
    }
    syncGround();
  }

  /** crops + ground mask around the current places ('' = the layout's own plan) */
  function syncGround() {
    if (!env.rebuildGround) return;
    const key = S.suspended ? '' : LAY.editKey(S.layout, sceneKey());
    const ms = env.rebuildGround(key);
    if (ms > 0) S.groundMs = ms;
  }

  // ---------------------------------------------------------------- panel
  const panel = new SandboxPanel({
    onChange: () => { updateHandles(); schedulePreview(); },
    onRun: (s) => run(s),
    onEdit: (on) => {
      if (on && driving()) { panel.btnEdit.classList.remove('on'); panel.setStatus('Edit in 3D is off while driving.'); return; }
      S.edit = on; drag.setEnabled(on); updateHandles();
    },
    onReset: () => { panel.setResult(null); panel.setStatus(''); },
    onOpen: (on) => { if (!on) { drag.setEnabled(false); panel.btnEdit.classList.remove('on'); S.edit = false; } else { followScene(); pollHub(); } updateHandles(); schedulePreview(); },
    onBase: (b, { user }) => {
      const key = BASE_DATA[b.key];
      if (user && key && app.hasScenario(key) && app.key !== key && !driving()) {
        if (app.director && app.director.active) app.director.stop();
        app.setScenario(key);
      }
      S.factsKey = '';
    },
    onVariants: (v) => { S.layout = { ...S.layout, variants: v }; applyVariantsNow(); LAY.saveLocal(S.layout); },
    onLayout: (a) => layoutAction(a),
    onHubConnect: (url) => hubConnect(url),
    onHubDisconnect: () => hubDisconnect(),
    onHubMode: () => { S.factsKey = ''; pollHub(); schedulePreview(); },
    onLiveRun: (o) => liveRun(o),
    onLiveCancel: () => liveCancel(),
    onDriveRun: (o) => driveRun(o),
  });
  panel.mount(opts.parent || document.body);
  const store = hubStore();
  const search = () => (typeof location !== 'undefined' ? location.search || '' : '');
  panel.hubUrl.value = resolveHubUrl(search(), store.get()).url;
  if (S.K) panel.presets = S.K.presets;
  panel.selPaint.value = S.layout.variants.tractor; panel.selWorker.value = S.layout.variants.worker;
  /**
   * The panel's base follows the replay on screen (Scenarios menu, presentation end, layout load)
   * while the user has not edited the panel, so Run simulates the scene they look at. A sandbox
   * run on screen (app.key 'sandbox') or an edited panel is left alone.
   */
  function followScene() {
    if (S.suspended || !panel.base || app.key === RUN_KEY) return;
    // construction site: not followed (no sandbox base); the status line says why
    const site = themeOf(app.data && app.data[app.key]) === 'construction';
    if (site) { panel.setStatus(WHATIF_SITE_NOTE); return; }
    if (panel.status && panel.status.textContent === WHATIF_SITE_NOTE) panel.setStatus('');
    const sb = SCENE_BASE[app.key];
    if (!sb || !panel.bases.some((b) => b.key === sb[0])) return;
    const want = sb[1] ? String(Object.values(sb[1])[0]) : null;
    if (panel.base.key === sb[0] && (!want || panel.selVar.value === want)) return;
    if (!panelUntouched()) return;
    panel.selectBase(sb[0], { reset: true });
    panel.setResult(null);                             // the card belonged to the other scene
    if (want && panel.varKey === Object.keys(sb[1])[0]) { panel.selVar.value = want; panel.touched.add('variant'); S.autoVariant = want; } else S.autoVariant = null;
    S.factsKey = '';
  }

  /** nothing edited in the panel except what followScene / the live hub set themselves */
  function panelUntouched() {
    for (const k of panel.touched) {
      if (k === 'variant' && S.autoVariant != null && panel.selVar.value === S.autoVariant) continue;
      if (k === 'health' && panel.healthMode === 'hub') continue;
      return false;
    }
    return true;
  }

  /**
   * Load-time warm-up of the sandbox edit masks (C1): the stored layout moved objects in these
   * scenes, so each one's edited ground mask is drawn now (before the first frame is painted)
   * instead of stalling the first switch to it. Restores the scene, time and play state.
   */
  function warmEditMasks() {
    if (S.suspended || typeof app.frame !== 'function' || !app.playback || typeof app.playback.seek !== 'function') return 0;
    const keys = [];
    for (const p of S.layout.props || []) {
      const k = p.scenario || S.layout.scenario;
      if (k && !keys.includes(k) && k !== app.key && app.hasScenario(k) && LAY.editKey(S.layout, k)) keys.push(k);
    }
    if (!keys.length) return 0;
    const save = { key: app.key, t: app.playback.t, playing: app.playback.playing };
    app.playback.playing = false;
    try { for (const k of keys.slice(0, 3)) { app.setScenario(k, { keepCam: true }); app.frame(0); } } catch (e) { console.warn('[sandbox] warm-up:', e && e.message); }
    app.setScenario(save.key, { keepCam: true });
    app.playback.seek(save.t);
    app.playback.playing = save.playing;
    app.lastT = app.playback.t;
    return keys.length;
  }

  function applyVariantsNow() {
    if (S.suspended) return;
    const d = app.data[app.key];
    if (d && LAY.applyVariants(d, S.layout.variants)) app.setScenario(app.key, { keepCam: true });
  }

  /** presentation on/off (app.director.active): hide the sandbox, show the exported scenes */
  function syncDirector() {
    const act = !!(app.director && app.director.active);
    if (act === S.suspended) return;
    S.suspended = act;
    panel.setSuspended(act);
    if (act) {
      if (driving()) {                                   // a presentation ends the live drive
        liveView.stop();
        if (S.live && S.live.drive) { liveCancel(); S.live = null; }
      }
      if (sw) sw.reset();
      drag.setEnabled(false); S.edit = false; panel.btnEdit.classList.remove('on');
      let cur = false;
      for (const [k, d] of Object.entries(app.data || {})) if (LAY.applyVariants(d, AUTO_VARIANTS) && k === app.key) cur = true;
      if (cur) app.setScenario(app.key, { keepCam: true });
      applyProps();
      updateHandles();
    } else { applyVariantsNow(); applyProps(); }
  }

  async function layoutAction(a) {
    try {
      if (a === 'save') {
        S.layout = { ...S.layout, scenario: sceneKey(), sandbox: panel.settings() };
        LAY.saveLocal(S.layout);
        if (S.online) { const r = await LAY.saveServer(S.layout, base); panel.setStatus(`Layout saved (${r.props} props) to ${r.file} and this browser.`, 'ok'); } else panel.setStatus('Layout saved in this browser (localStorage).', 'ok');
      } else if (a === 'load') {
        const l = (S.online && (await LAY.loadServer(base))) || LAY.loadLocal();
        if (!l) return panel.setStatus('No saved layout.', 'err');
        useLayout(l, 'Layout loaded.');
      } else if (a === 'export') {
        LAY.downloadLayout({ ...S.layout, scenario: sceneKey(), sandbox: panel.settings() });
      } else if (a === 'import') {
        const r = await LAY.pickLayoutFile();
        if (!r.ok) return panel.setStatus(r.errors.slice(0, 3).join('; '), 'err');
        useLayout(r.value, 'Layout imported.');
      } else if (a === 'clear') {
        const k = sceneKey();
        S.layout = { ...S.layout, props: S.layout.props.filter((p) => (p.scenario || S.layout.scenario || k) !== k) };
        LAY.saveLocal(S.layout); applyProps(); panel.setStatus('Props of this scene back to their default places.');
      }
    } catch (e) { panel.setStatus('Layout: ' + e.message, 'err'); }
  }

  function useLayout(l, msg) {
    S.layout = l;
    LAY.saveLocal(l);
    panel.selPaint.value = l.variants.tractor; panel.selWorker.value = l.variants.worker;
    applyVariantsNow();
    applyProps();
    let extra = '';
    if (l.sandbox) {
      const r = panel.applySettings(l.sandbox);
      extra = r.ok ? ' Its sandbox settings are in the panel: press Run to simulate them.' + (r.ignored.length ? ' The panel has no control for (Run uses the panel value or leaves it out): ' + r.ignored.join(', ') + '.' : '')
        : ' Its sandbox settings name an unknown base (' + r.ignored.join(', ') + '): not applied.';
      updateHandles(); schedulePreview();
    }
    panel.setStatus(msg + extra, 'ok');
  }

  // ---------------------------------------------------------------- handles + drag
  function handleList() {
    if (!S.edit || !panel.isOpen()) return [];
    const hs = [];
    for (const k of ['lane_start', 'lane_end', 'start', 'cross']) {
      const p = panel.point(k);
      if (p && !panel.ptRows[k].classList.contains('hide')) hs.push({ id: k, kind: 'point', x: p[0], y: p[1], h: 0.1 });
    }
    for (const p of sceneProps()) {
      const tree = p.kind === 'tree', anchor = p.kind === 'anchor';
      hs.push({ id: p.id, kind: 'prop', propKind: p.kind, x: p.x, y: p.y, heading: p.heading, rotatable: !anchor, h: tree ? 1.2 : anchor ? 1.5 : 0.5, radiusPx: tree ? 22 : 30 });
    }
    return hs;
  }

  function updateHandles() {
    const on = S.edit && panel.isOpen();
    for (const [k, g] of Object.entries(handleObjs)) {
      const p = panel.point(k);
      const vis = on && !!p && !panel.ptRows[k].classList.contains('hide');
      g.visible = vis;
      if (vis) g.position.set(p[0], 0, -p[1]);
    }
    const a = panel.point('lane_start'), b = panel.point('lane_end');
    laneLine.visible = on && !!(a && b);
    if (laneLine.visible) setLine(laneLine, [a, b]);
    const s = panel.point('start'), c = panel.point('cross');
    walkLine.visible = on && !!(s && c) && !panel.ptRows.cross.classList.contains('hide');
    if (walkLine.visible) setLine(walkLine, [s, c]);
  }

  const drag = new DragController({
    THREE, camera: app.camera, dom: app.renderer.domElement, bounds: (panel.api && panel.api.bounds) || DEFAULT_BOUNDS,
    getHandles: handleList,
    onChange: (ev) => {
      if (ev.kind === 'point') {
        let p = { x: ev.x, y: ev.y };
        if (ev.id === 'lane_end' || ev.id === 'lane_start') {
          const other = panel.point(ev.id === 'lane_end' ? 'lane_start' : 'lane_end');
          if (other) p = laneEnd({ x: other[0], y: other[1] }, p, 5, drag.o.bounds);   // >= 5 m and in bounds
        }
        panel.setPoint(ev.id, [p.x, p.y], { silent: ev.phase === 'move' });
        updateHandles();
        if (ev.phase === 'move') schedulePreview();
        return;
      }
      const prop = sceneProps().find((q) => q.id === ev.id);
      if (!prop) return;
      const heading = prop.kind === 'anchor' ? prop.home.heading || 0 : ev.heading;
      prop.set(ev.x, ev.y, heading);
      if (ev.phase === 'end') {
        S.layout = LAY.upsertProp(S.layout, { id: prop.id, kind: prop.kind, x: ev.x, y: ev.y, heading, scenario: sceneKey() });
        LAY.saveLocal(S.layout);
        syncGround();
        if (prop.kind === 'anchor') panel.setStatus(anchorNote(), 'ok');
      }
    },
  });

  // ---------------------------------------------------------------- preview
  function schedulePreview() {
    if (previewTimer) return;
    previewTimer = requestAnimationFrame(() => { previewTimer = null; computePreview(); });
    if (S.online) { clearTimeout(factsTimer); factsTimer = setTimeout(fetchFacts, 180); }
  }

  function computePreview() {
    if (!S.K) { panel.setPreview(null); return; }
    const pi = panel.previewInputs();
    const kind = pi.kind === 'cooling_robot' ? 'cooling_robot' : 'tractor';
    const cls = S.K.VC[kind];
    const mounts = receiverMounts(kind, pi.receivers, cls.length, cls.width, S.K.C.TRACTOR_RX_INSET);
    const machine = { kind, a_brake: pi.brake_decel, length: cls.length, width: cls.width, receivers: mounts, pendulum_L: pi.load_length, v_cruise: (pi.speed_kmh || 0) / 3.6 };
    let facts = null;
    const fk = factsKeyOf(panel.settings());
    if (S.facts && S.factsKey === fk) facts = S.facts.machine;
    else if (pi.load_length > 0) {                       // last run / replay meta as the load facts
      const v = app.data[app.key] && app.data[app.key].meta.vehicles[0];
      if (v && v.pendulum && Math.abs(v.pendulum.L - pi.load_length) < 1e-9 && Math.abs(v.a_brake - pi.brake_decel) < 1e-9) facts = { a: v.a, swing: v.swing_bound, body_reach: v.body_reach };
    }
    try {
      let state = pi.health && pi.health.hub ? hubPreviewState(pi.health.state) : stateFor(pi.health, S.K);
      if (!state) { const d = app.data[app.key]; const hr = d && d.health && d.health.workers[0] && d.health.workers[0][0]; state = hr ? { risk: hr[1], psi: hr[2], core: hr[3], core_var: (S.K.presets.healthy || {}).core_var, hr: hr[4], hr_ok: hr[4] != null, state: hr[5], alertness: hr[6], fall: !!hr[7], act_lvl: (S.K.presets.healthy || {}).act_lvl } : null; }
      const p = previewSp({ machine, state, height: pi.height, tech: pi.tech, facts, turning: pi.turning }, S.K);
      if (facts && S.facts && S.factsKey === fk) { p.S_p = S.facts.S_p; p.k = S.facts.k; p.slow = S.facts.S_p * S.K.C.SLOW_FACTOR; p.approx = false; }
      S.lastPreview = { ...p, mounts };
      panel.setPreview(p);
    } catch (e) { panel.setPreview(null); console.warn('[sandbox] preview:', e.message); }
  }

  /** live armband HealthState -> preview state (no data yet: the scenario's own health) */
  function hubPreviewState(st) {
    if (!st) return null;
    return { ...st, stale_s: st.stale_s == null ? 1e9 : st.stale_s };
  }

  async function fetchFacts() {
    const s = panel.settings();
    const key = factsKeyOf(s);
    try {
      const r = await getJson(base + '/api/facts', { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(s) }, 3000);
      if (r.ok && r.json.ok) { S.facts = r.json; S.factsKey = key; computePreview(); }
    } catch (_) { /* preview stays the JS port */ }
  }

  /** facts cache key: the settings, plus the live status sequence for a hub source (it changes) */
  function factsKeyOf(s) { return JSON.stringify(s) + (panel.healthMode === 'hub' ? '#' + S.hubSeq : ''); }

  // per-frame: ring at the machine's current pose + label
  const tmp = new THREE.Vector3();
  function tick() {
    raf = requestAnimationFrame(tick);
    syncDirector();
    syncMarks();
    syncMode();
    syncHelp();
    const p = S.lastPreview;
    const v0 = app.views && app.views[0];
    const show = panel.isOpen() && p && v0 && v0.state && v0.state.vehicles[0];
    ring.visible = slowRing.visible = !!show;
    if (!show) { label.style.display = 'none'; return; }
    const veh = v0.state.vehicles[0];
    const rxw = receiversToWorld(p.mounts, { x: veh.x, y: veh.y, heading: veh.heading });
    const pts = ringOutline(rxw, p.S_p, [veh.x, veh.y], 120);
    setLine(ring, pts, 0.09);
    setLine(slowRing, ringOutline(rxw, p.slow, [veh.x, veh.y], 160), 0.08);
    const top = pts.reduce((a, q) => (q[1] > a[1] ? q : a), pts[0]);
    tmp.set(top[0], 0.2, -top[1]).project(app.camera);
    if (tmp.z < -1 || tmp.z > 1) { label.style.display = 'none'; return; }
    const rect = app.renderer.domElement.getBoundingClientRect();
    label.style.left = rect.left + ((tmp.x + 1) / 2) * rect.width + 'px';
    label.style.top = rect.top + ((1 - tmp.y) / 2) * rect.height + 'px';
    const live = panel.healthMode === 'hub' && panel.hub.dev && panel.hubState() ? ` · live ${panel.hub.dev}` : '';
    label.textContent = `preview S_p ${p.S_p.toFixed(1)} m${p.approx ? ' (approx.)' : ''}${live}`;
    label.style.display = 'block';
  }
  raf = requestAnimationFrame(tick);

  // ---------------------------------------------------------------- server
  async function connect() {
    if (location.protocol === 'file:') { S.liveOff = { kind: 'file' }; panel.setOnline(false, OFFLINE_HINT); panel.setHubAvailable(false, HUB_OFFLINE_HINT + ' Opened from a file: open http://127.0.0.1:8765/dist/proxsim-3d.html instead.'); return false; }
    panel.setHubAvailable(false, HUB_OFFLINE_HINT);
    try {
      const r = await getJson(base + '/api/ping', {}, 1500);
      if (!r.ok || !r.json.ok || !r.json.proxsim || !r.json.proxsim.ok) {
        const perr = r.json && r.json.proxsim && r.json.proxsim.error;
        S.liveOff = perr ? { kind: 'proxsim', err: perr } : { kind: 'noserver' };
        panel.setOnline(false, perr ? 'Server is up but proxsim failed to load: ' + perr : OFFLINE_HINT);
        return false;
      }
      const [sc, cs] = await Promise.all([getJson(base + '/api/scenarios', {}, 8000), getJson(base + '/api/constants', {}, 8000)]);
      if (cs.ok) { try { S.K = makeConstants(cs.json); panel.presets = S.K.presets; } catch (e) { console.warn('[sandbox]', e.message); } }
      if (sc.ok) { panel.setBases(sc.json); drag.o.bounds = sc.json.bounds || DEFAULT_BOUNDS; }
      // drive-only bases (construction site): not in the panel, only LIVE DATA uses them
      S.driveInfo = sc.ok && Array.isArray(sc.json.drive_bases) ? Object.fromEntries(sc.json.drive_bases.filter((b) => b && b.key).map((b) => [b.key, b])) : {};
      S.online = true;
      panel.setOnline(true, 'Connected to the local proxsim server.');
      const hub = r.json.hub;
      S.hubOk = !!(hub && r.json.proxsim.hub_bridge !== false);
      panel.setHubAvailable(S.hubOk, S.hubOk ? '' : 'This server has no live hub support (update tools/server.py).');
      panel.setDriveAvailable(!!(S.hubOk && hub && hub.drive));
      S.liveOff = S.hubOk && hub && hub.drive ? null : { kind: 'nohub' };
      S.driveBases = S.hubOk && hub && hub.drive && Array.isArray(hub.drive_bases) ? hub.drive_bases.slice() : [];
      // the hub field: the server's session URL, else ?hub= / the remembered URL / 8081 (the
      // server's hub.default_url 8080 is no longer used)
      panel.hubUrl.value = (hub && hub.url) || resolveHubUrl(search(), store.get()).url;
      if (hub && hub.session) {
        S.hubSession = true; pollHub();
        // pollHub reads the status only while the panel is open: seed the armband rows once (the
        // badge's "(simulated armband)" after a reload mid-drive comes from them)
        getJson(base + '/api/hub/status', {}, 2500).then((s) => { if (!disposed && s.ok && s.json && s.json.session) panel.setHubStatus(s.json); }).catch(() => {});
      }
      if (hub && hub.live_running) { liveWanted(); startLivePoll(); }
      schedulePreview();
      return true;
    } catch (_) {
      S.liveOff = { kind: 'noserver' };
      panel.setOnline(false, OFFLINE_HINT);
      return false;
    }
  }

  /** settings.anchors for the map scenario: its moved anchor poles (relative map: none) */
  function withAnchors(settings) {
    if (!settings || settings.base !== MAP_BASE || (settings.variant && settings.variant.mode === 'relative')) return settings;
    const anchors = LAY.anchorsFor(S.layout, BASE_DATA[MAP_BASE]);
    return anchors.length ? { ...settings, anchors } : settings;
  }

  function anchorNote() {
    const n = LAY.anchorsFor(S.layout, BASE_DATA[MAP_BASE]).length;
    if (sceneKey() !== BASE_DATA[MAP_BASE]) return 'Anchor pole moved (scenery only in this scene).';
    const pb = panel.base && panel.base.key;
    if (pb !== MAP_BASE) return `Anchor pole moved (${n} moved). The panel's base is "${panel.base ? panel.base.title : pb}": pick the three-tractor map as the base scenario (or Reset) to run with the new places.`;
    return `Anchor pole moved (${n} moved). The next Run of the anchored map uses the new places.`;
  }

  /**
   * a run export (POST /api/run or a live run) -> replay it. A live result (d.sandbox.live) plays
   * with loop off (restored by restoreLoop when it leaves the screen); atEnd (a drive run): it is
   * loaded PAUSED at its last frame, so the worker does not "keep walking" after the live part.
   */
  function showRun(d, settings, msg, { atEnd = false } = {}) {
    setLiveView(false);
    LAY.applyVariants(d, S.layout.variants);
    if (app.director && app.director.active) app.director.stop();
    S.runBase = settings.base;
    restoreLoop();
    // the replay of a construction drive: the site on screen stays (no 6-7 s rebuild)
    app.loadRun(d, RUN_KEY, { keepSiteLayout: themeOf(d) === 'construction' });
    app.deterministic = false;
    const pb = app.playback;
    if (pb && d && d.sandbox && d.sandbox.live) {
      S.replayLoop = { saved: pb.loop, dict: app.data && app.data[RUN_KEY] };
      pb.loop = false;
      if (atEnd) { pb.playing = false; if (typeof pb.seek === 'function') pb.seek(pb.tMax); } else pb.playing = true;
    } else if (pb) pb.playing = true;
    panel.setResult(d);
    panel.setStatus(msg, 'ok');
  }

  /** the loop flag a live replay turned off (timeline.js Playback is global) */
  function restoreLoop() {
    if (!S.replayLoop) return;
    if (app.playback) app.playback.loop = S.replayLoop.saved;
    S.replayLoop = null;
  }

  /** Watch the replay: from the start, once (loop stays off: it holds at the end) */
  function watchReplay() {
    const pb = app.playback;
    if (!pb) return;
    if (S.replayLoop) pb.loop = false;
    if (typeof pb.seek === 'function') pb.seek(pb.tMin || 0);
    app.deterministic = false;
    pb.playing = true;
  }

  /**
   * back to the scripted simulation: after a construction drive (or its replay) the construction
   * site, else the last exported scene (or the panel base's)
   */
  function toSim() {
    restoreLoop();
    if (app.director && app.director.active) return;
    const bk = panel.base && BASE_DATA[panel.base.key];
    // fallback: the app's default scenes without the construction site (no What-if base there)
    const defs = (app.defaultScenes || ['crossing']).filter((k) => themeOf(app.data && app.data[k]) !== 'construction');
    const key = [S.runBase === SITE_BASE ? SITE_BASE : null, S.lastSimKey, bk, ...defs, 'crossing'].find((k) => k && k !== RUN_KEY && app.hasScenario(k));
    if (key) app.setScenario(key);
    app.deterministic = false;
    if (app.playback) app.playback.playing = true;
  }

  async function run(settings) {
    if (!S.online || S.running) return null;
    settings = withAnchors(settings);
    S.running = true;
    panel.setBusy(true);
    panel.setStatus('Running proxsim…');
    const t0 = performance.now();
    try {
      const r = await getJson(base + '/api/run', { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(settings) }, 120000);
      if (!r.ok) { panel.setStatus((r.status === 429 ? 'Busy: ' : 'Error: ') + (r.json.error || 'HTTP ' + r.status), 'err'); return null; }
      const d = r.json;
      showRun(d, settings, `Replaying the proxsim result (${((performance.now() - t0) / 1000).toFixed(1)} s round trip).` + (settings.anchors ? ` Moved anchor poles: ${settings.anchors.map((a) => a.id).join(', ')}.` : ''));
      return d;
    } catch (e) {
      panel.setStatus('Error: ' + (e.name === 'AbortError' ? 'timed out' : e.message), 'err');
      return null;
    } finally { S.running = false; panel.setBusy(false); }
  }

  // ---------------------------------------------------------------- live hub
  const post = (path, body, ms = 8000) => getJson(base + path, { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(body || {}) }, ms);

  /**
   * POST /api/hub/connect -> the reply {ok, status, json}. setMode false (LIVE DATA): the panel's
   * Health source is left as it is. A URL that reports connected is remembered (hubStore).
   */
  async function hubConnect(url, { setMode = true } = {}) {
    if (!S.online || !S.hubOk || S.hubBusy) return { ok: false, status: 0, json: { error: 'busy' } };
    S.hubBusy = true; panel.setHubBusy(true);
    panel.setStatus('Connecting to the hub…');
    try {
      const r = await post('/api/hub/connect', { url, transport: 'sse' });
      if (!r.ok) { panel.setStatus('Hub: ' + (r.json.error || 'HTTP ' + r.status), 'err'); return r; }
      S.hubSession = true;
      panel.setHubStatus(r.json);
      if (r.json.connected) store.set(r.json.url);
      panel.setStatus(r.json.connected ? 'Hub connected. Pick the armband the worker wears.' : 'Hub session started; waiting for its stream…', r.json.connected ? 'ok' : '');
      if (setMode && panel.healthMode !== 'hub') panel.setHealthMode('hub', { user: true });
      pollHub();
      return r;
    } catch (e) {
      panel.setStatus('Hub: ' + e.message, 'err');
      return { ok: false, status: 0, json: { error: e.name === 'AbortError' ? 'timed out' : e.message } };
    } finally { S.hubBusy = false; panel.setHubBusy(false); }
  }

  async function hubDisconnect() {
    if (S.hubBusy) return;
    S.hubBusy = true; panel.setHubBusy(true);
    try {
      const r = await post('/api/hub/disconnect', {});
      if (!r.ok) { panel.setStatus('Hub: ' + (r.json.error || 'HTTP ' + r.status), 'err'); return; }
      S.hubSession = false;
      panel.setHubStatus(r.json);
      panel.setStatus('Hub disconnected; its recording was deleted.');
    } catch (e) { panel.setStatus('Hub: ' + e.message, 'err'); } finally { S.hubBusy = false; panel.setHubBusy(false); }
  }

  /** GET /api/hub/status every HUB_POLL_MS while the panel is open with a hub session / hub mode */
  async function pollHub() {
    clearTimeout(hubTimer); hubTimer = 0;
    if (disposed || !S.online || !S.hubOk) return;
    const want = S.hubSession || panel.healthMode === 'hub';
    if (!want) return;
    if (panel.isOpen()) {
      try {
        const r = await getJson(base + '/api/hub/status', {}, 2500);
        if (r.ok) {
          S.hubSession = !!r.json.session;
          if (r.json.connected) store.set(r.json.url);
          panel.setHubStatus(r.json);
          S.hubSeq++;
          if (panel.healthMode === 'hub') schedulePreview();
        }
      } catch (_) { /* next poll */ }
    }
    if (!disposed) hubTimer = setTimeout(pollHub, HUB_POLL_MS);
  }

  /**
   * While a live run is in progress the 3D view must not show the previous replay as if it were
   * live: the replay pauses, the old result card goes, and the machine HUD is dimmed under a
   * "LIVE RUN - see panel" badge. showRun() (the live result) or a failure undoes it.
   */
  const liveBadge = document.createElement('div');
  liveBadge.className = 'sbx-live-badge';
  liveBadge.innerHTML = '<b>LIVE RUN</b><span>the armband is being read now: progress, commands and buzzes are in the panel. The 3D view replays the result when it ends.</span>';
  document.body.appendChild(liveBadge);
  function setLiveView(on) {
    if (document.body && document.body.classList) document.body.classList.toggle('sbx-live', !!on);
    if (on) { if (app.playback) app.playback.playing = false; panel.setResult(null); }
  }

  async function liveRun({ settings, dev, warn }) {
    if (!S.online || S.running || S.live) return;
    restoreLoop();
    settings = withAnchors(settings);
    try {
      const r = await post('/api/hub/live_run', { settings, dev, warn: !!warn, realtime: 1 });
      if (!r.ok) { panel.setStatus('Live run: ' + (r.json.error || 'HTTP ' + r.status), 'err'); return; }
      S.live = { settings, dev, warn };
      S.runBase = settings.base;                         // toSim after this run: its farm scene
      liveWanted();
      if (app.director && app.director.active) app.director.stop();
      setLiveView(true);
      panel.setLiveStatus(r.json);
      panel.setStatus(`Live run with ${dev}${warn ? ': SLOW / STOP buzz the armband' : ' (read only, no buzz)'}…`);
      startLivePoll();
    } catch (e) { panel.setStatus('Live run: ' + e.message, 'err'); }
  }

  async function liveCancel() {
    try { await post('/api/hub/live_cancel', {}); } catch (_) { /* the poll shows the state */ }
  }

  /** the always-visible status line of a running live run (or drive) */
  function liveLineText(st) {
    const mc = machineCmd(st), w = st.warnings, cmd = (mc.cmd || '-') + (mc.vid ? ` (${mc.vid})` : '');
    const buzz = w ? ` · ${w.sent} buzz${w.sent === 1 ? '' : 'es'} sent${w.failed ? `, ${w.failed} failed` : ''}` : ' · no buzz';
    if (st.drive) {
      const d = st.drive;
      return `Drive with band (${st.dev || 'the armband'}): ${(+st.t).toFixed(1)} / ${(+st.duration).toFixed(0)} s · ${cmd}${buzz} · worker ${d.speed != null ? (+d.speed).toFixed(1) : '-'} m/s (${d.source || '-'})${d.demo ? ' · band DEMO (simulated health values)' : ''}. ${DRIVE_SENTENCE}`;
    }
    return `Live run with ${st.dev || 'the armband'}: ${(+st.t).toFixed(1)} / ${(+st.duration).toFixed(0)} s · ${cmd}${buzz}`;
  }

  /** a live run (or drive) ended: replay its result (GET /api/hub/live_result) */
  async function finishLive(st, { none = false } = {}) {
    if (none) {
      S.live = null; setLiveView(false); panel.setLiveStatus(null); panel.setStatus('Live run: the server has no live run any more.', 'err');
      if (sw) sw.onLiveEnded(null, { none: true });
      return;
    }
    st = st || {};
    const live = S.live || { settings: { base: st.base || (panel.base && panel.base.key) } };
    const drive = !!(live.drive || st.drive);
    const what = drive ? 'Drive with band' : 'Live run';
    S.live = null;
    // SIMULATION pressed during the run (or while its result loads): no replay, back to the scenes
    const discard = () => {
      setLiveView(false);
      panel.setStatus(what + ' ' + (st.cancelled ? 'cancelled' : 'done') + '; back to the simulation.');
      toSim();
      if (sw) sw.onLiveEnded(st, { discarded: true });
    };
    if (sw && sw.discarding()) return discard();
    try {
      const r = await getJson(base + '/api/hub/live_result', {}, 20000);
      if (sw && sw.discarding()) return discard();
      if (r.ok) {
        const w = st.warnings;
        const at = Number.isFinite(+st.t) ? (+st.t).toFixed(1) : '?';
        showRun(r.json, live.settings, `${what} ${st.cancelled ? 'cancelled' : 'done'} at ${at} s; ${w ? `${w.sent} buzz${w.sent === 1 ? '' : 'es'} sent${w.failed ? `, ${w.failed} failed` : ''}` : 'no buzz'}. Replaying it.`, { atEnd: drive });
        if (sw) sw.onLiveEnded(st, st.error ? { error: st.error } : { shown: true, drive });
      } else {
        setLiveView(false);
        const err = st.error || r.json.error || 'no result';
        panel.setStatus(what + ': ' + err, 'err');
        if (sw) sw.onLiveEnded(st, { error: err });
      }
    } catch (e) {
      setLiveView(false); panel.setStatus(what + ': ' + e.message, 'err');
      if (sw) sw.onLiveEnded(st, { error: e.message });
    }
  }

  function startLivePoll() {
    clearTimeout(liveTimer);
    const step = async () => {
      if (disposed) return;
      let st = null;
      try { const r = await getJson(base + '/api/hub/live_status', {}, 2500); if (r.ok) st = r.json; } catch (_) { /* retry */ }
      if (st && !st.none) panel.setLiveStatus(st);
      if (st && st.running) panel.setStatus(liveLineText(st));    // progress in the always-visible status line
      if (st && st.done) { await finishLive(st); return; }
      if (st && st.none) { S.live = null; setLiveView(false); if (sw) sw.onLiveEnded(null, { none: true }); return; }
      if (st && st.running && st.drive) {             // page reloaded mid-drive: live view, not the badge
        if (!driving()) {
          S.live = S.live || { settings: { base: st.base || (panel.base && panel.base.key) }, dev: st.dev, drive: true };
          S.runBase = S.live.settings.base;
          setLiveView(false);
          startDrive({ workerIndex: st.drive.worker_index || 0, mode: st.drive.mode || 'keys', follow: false });
        }
        return;
      }
      if (st && st.running && !document.body.classList.contains('sbx-live')) setLiveView(true);   // page reloaded mid-run
      liveTimer = setTimeout(step, LIVE_POLL_MS);
    };
    liveTimer = setTimeout(step, LIVE_POLL_MS);
  }

  // ---------------------------------------------------------------- drive with band (live)
  const keys = new KeyCapture({ onChange: () => liveView && liveView.kick() });
  const overlay = new DriveOverlay({ onStop: () => (sw ? sw.stop() : liveCancel()), onChange: () => liveView && liveView.kick() });
  // the drive card sits over the middle of the view: the HUD labels (the help walk's on the
  // construction site) keep off it while it is shown (hud.js extraAvoid; hidden card = no box)
  if (app.hud) app.hud.extraAvoid = () => [overlay.root];
  /**
   * every frame: the drive card's help line from the frame on screen (the one the 3D help labels
   * show), so the card and the labels agree; the server's newest tick when the live view is not
   * on screen
   */
  function syncHelp() {
    if (!liveView || !overlay.isShown()) return;           // liveView is set after the overlay
    const v0 = app.views && app.views[0];
    const on = !!(liveView.dict && v0 && v0.data === liveView.dict && v0.state && v0.timeline);
    overlay.helpFrom(on ? assistOf(v0.state.frame, v0.timeline.meta) : undefined, on ? assistRadius(v0.timeline.meta) : undefined);
  }
  const _vd = new THREE.Vector3(), _up = new THREE.Vector3();
  /** ctrl of the next poll: pad (while held) or keys, turned into the sim frame by the camera */
  function getCtrl() {
    const vec = overlay.padVector() || keys.vector();
    let dir = null;
    if (vec[0] || vec[1]) {
      app.camera.getWorldDirection(_vd);
      _up.set(0, 1, 0).applyQuaternion(app.camera.quaternion);
      dir = toSimDir(vec, groundBasis(_vd, _up));
    }
    return overlay.ctrl(dir);
  }
  liveView = new LiveView({
    app, post, panel, overlay, keys, getCtrl,
    applyVariants: (d) => LAY.applyVariants(d, S.layout.variants),
    onStatus: (st, err) => { if (err) panel.setStatus(err, 'err'); else if (st && st.running) panel.setStatus(liveLineText(st)); },
    onDone: (st, o) => finishLive(st, o),
  });

  function startDrive(o) { liveView.start({ ...o, drive: true }); }

  /**
   * POST /api/hub/live_run with a drive block, then the live view (no replay badge).
   * -> {ok: true} | {ok: false, status, error, live?} (live: a live run already runs here)
   */
  async function driveRun(o) {
    if (!S.online) return { ok: false, status: 0, error: 'offline' };
    if (S.running) return { ok: false, status: 429, error: 'busy' };
    if (S.live) return { ok: false, status: 409, error: 'a live run is already in progress', live: true };
    if (!o || !o.settings) return { ok: false, status: 0, error: 'no settings' };
    restoreLoop();                                       // before LiveView saves the loop flag
    // no anchors on the construction site (the server rejects them there)
    const settings = o.settings.base === SITE_BASE ? o.settings : withAnchors(o.settings);
    const drive = { mode: o.drive && o.drive.mode === 'path' ? 'path' : 'keys' };
    try {
      const r = await post('/api/hub/live_run', { settings, dev: o.dev, warn: !!o.warn, realtime: 1, drive });
      if (!r.ok) { panel.setStatus('Drive with band: ' + (r.json.error || 'HTTP ' + r.status), 'err'); return { ok: false, status: r.status, error: r.json.error || 'HTTP ' + r.status }; }
      S.live = { settings, dev: o.dev, warn: !!o.warn, drive: true };
      liveWanted();
      if (app.director && app.director.active) app.director.stop();
      drag.setEnabled(false); S.edit = false; panel.btnEdit.classList.remove('on'); updateHandles();
      S.runBase = settings.base;
      setLiveView(false);
      panel.setResult(null);
      panel.setLiveStatus(r.json);
      const d = r.json.drive || {};
      const wi = d.worker_index ?? (settings.worker && settings.worker.index) ?? 0;
      startDrive({ workerIndex: wi, mode: d.mode || drive.mode, follow: !!o.follow });
      panel.setStatus(`Drive with band (${o.dev}${o.warn ? ': SLOW / STOP buzz the armband' : ', no buzz'}): ${drive.mode === 'path' ? 'following the scenario walk' : 'steer with W A S D / arrows or the pad'}. ${DRIVE_SENTENCE}`);
      return { ok: true };
    } catch (e) {
      panel.setStatus('Drive with band: ' + e.message, 'err');
      return { ok: false, status: 0, error: e.name === 'AbortError' ? 'timed out' : e.message };
    }
  }

  // ---------------------------------------------------------------- LIVE DATA / SIMULATION (mode.js)
  /** the scene on screen (or the replay of a construction drive) is the construction site */
  function siteOnScreen() {
    if (themeOf(app.data && app.data[app.key]) === 'construction') return true;
    return app.key === RUN_KEY && S.runBase === SITE_BASE;
  }

  /** the construction site's drive defaults (GET /api/scenarios drive_bases, else SITE_DRIVE) */
  function siteInfo() { return { ...SITE_DRIVE, ...(S.driveInfo[SITE_BASE] || {}) }; }

  /** LIVE DATA on the construction site: the driven crew member in path mode, camera follows, buzz on */
  function siteDriveRequest(dev) {
    const info = siteInfo();
    return { settings: { schema: 1, base: SITE_BASE, seed: 0, safety: true, duration: info.duration, worker: { index: info.default_worker_index } },
      dev, warn: true, drive: { mode: 'path' }, follow: true };
  }

  /** can LIVE DATA work here? -> {ok} | {ok: false, kind, err} (file / noserver / proxsim / nohub / construction) */
  function available() {
    // no usable server (file, no server, proxsim error, no hub support): that reason first
    if (S.liveOff) return { ok: false, kind: S.liveOff.kind, err: S.liveOff.err || null };
    // the construction site needs a server that can drive it (hub.drive_bases): an older server
    // that answered without it keeps LIVE DATA off there, the tooltip says why
    if (S.online && themeOf(app.data && app.data[app.key]) === 'construction' && !(app.director && app.director.active) && !S.driveBases.includes(SITE_BASE)) return { ok: false, kind: 'construction', err: null };
    return { ok: true };
  }

  /** a run started here (panel, LIVE DATA, a re-attach): the switch follows it (no stale discard) */
  function liveWanted() { if (sw) { sw.want = 'live'; sw.discard = false; } }

  /**
   * the drive's live view is loaded AND on screen (the Scenarios menu or Compare during a drive
   * show another scene while the run goes on: the badge must not say LIVE then)
   */
  function liveOnScreen() {
    if (!liveView || !liveView.loaded || !liveView.dict || app.compare) return false;
    const v0 = app.views && app.views[0];
    return v0 ? v0.data === liveView.dict : app.key === RUN_KEY && !!app.data && app.data[RUN_KEY] === liveView.dict;
  }

  /** LIVE DATA while a drive runs off screen: its live view again (same dict, timeline rebuilt) */
  function showLive() {
    if (!driving() || !liveView.loaded || !liveView.dict || liveOnScreen()) return false;
    if (app.director && app.director.active) return false;
    if (!app.data || app.data[RUN_KEY] !== liveView.dict || typeof app.setScenario !== 'function') return false;
    app.setScenario(RUN_KEY, { keepCam: true, live: true });
    return true;
  }

  /** what the 3D view shows now (screenMode) */
  function currentScreen() {
    const hl = panel.hub.live;
    const dev = (S.live && S.live.dev) || (hl && hl.dev) || panel.hub.dev || null;
    const row = dev && panel.hub.armbands ? panel.hub.armbands[dev] : null;
    const cl = document.body && document.body.classList;
    return screenMode({
      driving: driving(), loaded: liveOnScreen(),
      liveRun: !!(cl && cl.contains('sbx-live')),
      dev, simBand: row && typeof row.sim === 'boolean' ? row.sim : null,
      manual: !!(hl && hl.drive && hl.drive.source === 'manual'),
      appKey: app.key, dict: app.data ? app.data[app.key] : null,
    });
  }

  /** every frame: badge, screen frame, loop restore, the switch's state */
  function syncMode() {
    if (!bar || !sw) return null;
    const scr = currentScreen();
    if (scr.kind === 'sim' && app.key && app.key !== RUN_KEY) S.lastSimKey = app.key;
    const pres = !!(app.director && app.director.active);
    const cl = document.body && document.body.classList;
    if (cl) {
      cl.toggle('px-mode-live', !pres && (scr.kind === 'live' || scr.kind === 'live-run'));
      cl.toggle('px-mode-replay', !pres && scr.kind === 'replay');
    }
    if (S.replayLoop && !driving() && (app.key !== RUN_KEY || (app.data && app.data[RUN_KEY]) !== S.replayLoop.dict)) restoreLoop();
    sw.frame(scr, { driving: driving() });
    bar.render(scr, sw.view(), available());
    return scr;
  }

  const blurActive = () => { const a = typeof document !== 'undefined' && document.activeElement; if (a && typeof a.blur === 'function') try { a.blur(); } catch (_) { /* cosmetic */ } };
  sw = new LiveSwitch({
    ready: () => ready,
    available,
    getStatus: async () => {
      try { return await getJson(base + '/api/hub/status', {}, 2500); } catch (e) { return { ok: false, status: 0, json: { error: e && e.message } }; }
    },
    connect: (url) => hubConnect(url, { setMode: false }),
    onStatus: (j) => {
      if (!j || typeof j !== 'object' || !('session' in j)) return;
      S.hubSession = !!j.session;
      panel.setHubStatus(j);
      S.hubSeq++;
    },
    attach: () => { liveWanted(); startLivePoll(); },
    startDrive: (dev) => {
      panel.selectArmband(dev);
      if (siteOnScreen() && S.driveBases.includes(SITE_BASE)) return driveRun(siteDriveRequest(dev));
      const wi = parseInt(panel.selDriveWorker && panel.selDriveWorker.value, 10) || 0;
      return driveRun(panel.driveRequest({ dev, mode: 'path', follow: true, warn: true, workerIndex: wi }));
    },
    siteDrive: () => {
      if (!siteOnScreen() || !S.driveBases.includes(SITE_BASE)) return null;
      const info = siteInfo();
      return { worker: info.default_worker, n: (info.assist && info.assist.n) || 2 };
    },
    cancel: () => liveCancel(),
    prepare: () => {
      if (app.director && app.director.active) app.director.stop();
      if (panel.isOpen()) panel.setOpen(false);        // at 639 px it covers the toolbar's first row
      blurActive();
    },
    toSim,
    showLive,
    toggleMenu: () => { const m = app.hud && app.hud.menu; if (m && m.classList) m.classList.toggle('open'); },
    watchReplay,
    openPanel: () => {
      panel.setOpen(true);
      const fs = panel.seg && panel.seg.parentNode;
      if (fs && typeof fs.scrollIntoView === 'function') try { fs.scrollIntoView({ block: 'start' }); } catch (_) { /* cosmetic */ }
    },
    store, search,
  });
  bar = new ModeBar({
    onLive: () => { sw.goLive(); syncMode(); },
    onSim: () => { sw.goSim(); syncMode(); },
    onStop: () => { sw.stop(); syncMode(); },
    onCancel: () => { sw.goSim(); syncMode(); },
    onClose: () => { sw.goSim(); syncMode(); },
    onPick: (dev) => { sw.pick(dev); syncMode(); },
    onConnect: (url) => { sw.retry(url); syncMode(); },
    onAgain: () => { sw.goLive(); syncMode(); },
    onWatch: () => { watchReplay(); syncMode(); },
    onAdvanced: () => { sw.d.openPanel(); },
  });
  bar.mount(document.body);

  panel.setBases(basesFromData(app.data));         // offline defaults; connect() replaces them
  syncDirector();
  if (S.layout.variants.tractor !== 'auto' || S.layout.variants.worker !== 'auto') applyVariantsNow();
  S.warmed = warmEditMasks();
  ready = connect();
  // the answer of connect() (drive_bases) decides LIVE DATA on the construction site: refresh the bar
  ready.then(() => { if (!disposed) syncMode(); }).catch(() => {});
  syncMode();
  if (opts.open) panel.setOpen(true);
  computePreview();

  return {
    panel, drag, connect, run,
    layout: () => S.layout,
    preview: () => S.lastPreview,
    online: () => S.online,
    groundMs: () => S.groundMs || 0,
    warmed: () => S.warmed || 0,
    followScene,
    pollHub, hubConnect, hubDisconnect, liveRun, liveCancel, withAnchors, syncDirector, sceneProps,
    driveRun, liveView, keys, overlay, getCtrl, syncHelp,
    mode: { bar, sw, screen: currentScreen, syncMode, store, available, toSim, watchReplay, restoreLoop, liveOnScreen, showLive, siteDriveRequest, siteOnScreen },
    dispose() {
      disposed = true;
      clearTimeout(hubTimer); clearTimeout(liveTimer);
      sw.dispose(); bar.dispose(); restoreLoop();
      if (document.body && document.body.classList) for (const c of ['px-mode-on', 'px-mode-live', 'px-mode-replay']) document.body.classList.remove(c);
      liveView.stop(); keys.uninstall(); overlay.dispose();
      if (app.hud && app.hud.extraAvoid) app.hud.extraAvoid = null;
      cancelAnimationFrame(raf);
      drag.dispose();
      panel.dispose();
      label.remove();
      liveBadge.remove();
      setLiveView(false);
      app.scene.remove(group);
      env.onLayout = prevOnLayout;
    },
  };
}
