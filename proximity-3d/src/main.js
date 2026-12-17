// main.js - proximity-3d app shell: loads the proxsim exports (window.PX_DATA / PX_INDEX), builds
// the farm (or the construction site), the actors and the explanation layer for a scenario,
// interpolates the 20 Hz (site: 10 Hz) frames at time t, renders, and exposes window.__px for
// deterministic tooling.
//
// URL parameters (all optional):
//   scenario=<key>       data key (default: the first of DEFAULT_SCENES that is loaded:
//                        construction_site, else crossing)   t=<s>        start time
//   cam=<mode>           orbit|follow|chase|closeup|top|cinematic|cab     play=0|1 (0 = frozen, deterministic)
//   hud=0|1              0 = no HUD (footer stays)          fx=0|1|pulses,rings,...  layers on
//   labels=0|1           3D labels                          speed=0.25..4
//   compare=1            split view crossing | crossing_heat present=1  start the presentation
//                        (present=farm: the farm storyboard; present=1 picks by the first scene)
//   quality=high|low     shadows / pixel ratio              dpr=<n>      pixel ratio override
//   post=0               no bloom / grade (plain renderer)
//   sandbox=0            no "What if" sandbox panel             warm=0       skip the load-time warm-up
//                        (with lead=1 the warm-up is a few frames of the site; warm=full: the presentation preroll too)
//   lead=1               site-lead view of the construction site (lead/lead.js: status rings, filters,
//                        hover cards, whole-site camera); also the toolbar button "Site lead view" / key L
//
// window.__px = { ready, setTime(t), setCam(name), setScenario(key), scenarios, state(),
//                 setLayer(name, on), setHud(on), setCompare(on), present(T), loadRun(dict, key),
//                 setMapBig(on), setTruth(on), focusMachine(id), encounters(),
//                 lead: {on(v), info(), pick(x, y), pin(j), unpin(), filter(f)}, app }  (tools/README.md page contract; same t -> same picture)
//
// Keys: space play/pause, arrows seek, 1-7 cameras, H HUD, P presentation, C compare, F full screen;
// on the construction site M = big site map, T = truth overlay on the map, L = site-lead view
// (Esc there lets go of a pinned worker).

import * as THREE from '../vendor/three.module.min.js';
import { Timeline, Playback, CMDS, RISKS } from './timeline.js';
import { Environment, layoutFromData, siteSig, S2T } from './env.js';
import { CameraRig, CAM_MODES } from './camera.js';
import { Fx, FX_LAYERS } from './fx.js';
import { Hud } from './hud.js';
import { Post } from './post.js';
import { ActorSet, setActorClasses } from './actors/registry.js';
import { VehicleActor } from './actors/vehicle.js';
import { HumanActor } from './actors/human.js';
import { Director, storyboard } from './director.js';
import { installSandbox } from './sandbox/index.js';
import { SiteMapData, encounters } from './sitemap.js';
import { loadStoryBundle } from './story/bundle.js'; // story: ?present=story data bundle (data/story/*.js)
import { LeadMode, leadWanted } from './lead/lead.js';

const Q = new URLSearchParams(location.search);
const qnum = (k, d) => (Q.has(k) && Q.get(k) !== '' && Number.isFinite(+Q.get(k)) ? +Q.get(k) : d);
const qbool = (k, d) => (Q.has(k) ? !/^(0|false|off|no)$/i.test(Q.get(k)) : d);
const LAYERS = [...FX_LAYERS, 'labels'];

// the real actors (PXM models from blender/build_*.py); placeholders stay as the fallback
setActorClasses({ VehicleActor, HumanActor });
const COMPARE_PAIR = ['crossing', 'crossing_heat'];
/** first view when the URL names no scenario: the first of these that is loaded */
export const DEFAULT_SCENES = ['construction_site', 'crossing'];
const themeOf = (meta) => ((meta && meta.scenario_meta) || {}).theme || 'farm';
/** layer defaults per scene theme (applied when the theme changes and the URL has no fx=) */
const THEME_LAYERS = { construction: { sitemap: true, paths: false, estimates: false }, farm: { paths: true, estimates: false } };

/**
 * Start time for a run whose machines all start in STOP: 4 s after the first frame where at
 * least two machines are not STOP (falls back to 0). Single-machine runs start at 0.
 */
function defaultStartT(v) {
  const m = v.data.meta, fr = v.data.frames;
  // the construction site opens at t = 0: the map starts empty and grows (SPEC 10.6)
  if (v.group === 'construction' || themeOf(m) === 'construction') return 0;
  if (!m.map_mode || m.vehicles.length < 2 || !fr || !fr.length) return 0;
  for (let k = 0; k < fr.length; k++) {
    const moving = fr[k].v.filter((r) => r[4] !== 2).length;
    if (moving >= 2 && k * m.frame_dt > 1) return Math.min(v.tMax * 0.6, m.t0 + k * m.frame_dt + 4);
  }
  return 0;
}

class SimView {
  constructor(app, key, data, label) {
    this.key = key;
    this.data = data;
    this.label = label;
    this.timeline = new Timeline(data);
    const idx = app.indexOf(key) || {};
    this.title = idx.title || data.meta.title || key;
    this.note = idx.note || data.meta.note || '';
    this.group = idx.group || data.meta.group || '';
    this.theme = themeOf(data.meta);
    // construction site: the UWB site map (meta.sitemap), shared by the 3D layer and the HUD panel
    this.siteMap = data.meta.sitemap ? new SiteMapData(data.meta) : null;
    this.actors = new ActorSet(app.scene, data.meta);
    this.fx = new Fx(app.scene);
    this.fx.attach(this.timeline, this.actors, this.siteMap);
    for (const k of FX_LAYERS) this.fx.setEnabled(k, app.layers[k]);
    const tc = data.metrics && data.metrics.t_contact;
    this.tMax = data.meta.safety === false && tc != null ? Math.max(0.1, tc - 0.3) : this.timeline.duration;
    this.state = this.timeline.sample(0);
    // focus pair: the closest call of the run (metrics.min_pair), else the first ones
    const mp = (data.metrics && data.metrics.min_pair) || [];
    this.focusV = Math.max(0, data.meta.vehicles.findIndex((v) => v.id === mp[0]));
    this.focusW = Math.max(0, data.meta.workers.findIndex((w) => w.id === mp[1]));
    this.center = this._actionCenter();
  }

  _actionCenter() {
    const m = this.data.meta, mt = this.data.metrics || {};
    const site = (m.scenario_meta || {}).site;
    if (this.theme === 'construction' && site && site.bounds) {
      // the whole site: centre of the hoarding (60, 36 for the 120 x 72 m site)
      const b = site.bounds; return S2T((b[0] + b[2]) / 2, (b[1] + b[3]) / 2, 0);
    }
    if (m.map_mode || m.vehicles.length > 1) {
      // a little south of the middle: the camera looks from the south and the toolbar covers the bottom
      const b = m.bbox; return S2T((b[0] + b[2]) / 2, (b[1] + b[3]) / 2 - (b[3] - b[1]) * 0.14, 0);
    }
    const t = mt.t_min_clearance ?? mt.first_stop ?? this.timeline.duration / 2;
    const s = this.timeline.sample(t);
    const w = s.workers[this.focusW], v = s.vehicles[this.focusV];
    const c = S2T((w.x + v.x) / 2, (w.y + v.y) / 2, 0);
    this.timeline.sample(0);
    return c;
  }

  apply(t, dt) {
    const tt = Math.min(t, this.tMax);
    this.state = this.timeline.sample(tt);
    this.actors.update(this.state, dt, tt);
    return tt;
  }

  setVisible(on) { this.actors.setVisible(on); this.fx.setVisible(on); }
  dispose() { this.actors.dispose(); this.fx.dispose(); }
}

class App {
  constructor() {
    this.data = window.PX_DATA || {};
    this.index = (window.PX_INDEX || Object.keys(this.data).map((key) => ({ key, title: key, group: '', kind: 'run' })))
      .filter((it) => this.data[it.key]);
    // runs exported outside proxsim.export3d's index (tools/export_working.py): list them from their meta
    for (const [key, d] of Object.entries(this.data)) {
      if (!d || !d.frames || this.index.some((it) => it.key === key)) continue;
      const m = d.meta || {};
      this.index.push({ key, title: m.title || key, group: m.group || '', duration: m.duration, note: m.note || '', kind: 'run' });
    }
    this.layers = Object.fromEntries(LAYERS.map((k) => [k, true]));
    const fxq = Q.get('fx');
    // estimate ellipses are for the map shot: off by default (M6), ?fx=...,estimates turns them on
    if (fxq == null) this.layers.estimates = false;
    if (fxq != null) {
      if (/^(0|false|off|no)$/i.test(fxq)) for (const k of FX_LAYERS) this.layers[k] = false;
      else if (!/^(1|true|on|yes)$/i.test(fxq)) { const on = new Set(fxq.split(',')); for (const k of FX_LAYERS) this.layers[k] = on.has(k); }
    }
    this.layers.labels = qbool('labels', true);
    this.fxFromUrl = fxq != null;
    this.theme = null;
    this.defaultScenes = DEFAULT_SCENES;
    this.views = [];
    this._retired = [];   // views replaced this frame: disposed after the next render (C1)
    this.key = null;
    this.compare = false;
    this.camMode = CAM_MODES.includes(Q.get('cam')) ? Q.get('cam') : 'orbit';
    this.deterministic = !qbool('play', true);
    this.ambient = 0;
    this.lastT = 0;
    this.quality = Q.get('quality') === 'low' ? 'low' : 'high';
  }

  indexOf(key) { return this.index.find((it) => it.key === key); }
  hasScenario(key) { return !!(this.data[key] && this.data[key].frames); }
  noteOf(key) { const it = this.indexOf(key); return (it && it.note) || (this.data[key] && this.data[key].meta.note) || ''; }

  init() {
    const usePost = qbool('post', true);
    const r = (this.renderer = new THREE.WebGLRenderer({ antialias: !usePost, preserveDrawingBuffer: true, powerPreference: 'high-performance', stencil: false }));
    const dpr = qnum('dpr', Math.min(window.devicePixelRatio || 1, this.quality === 'low' ? 1 : 1.5));
    r.setPixelRatio(dpr);
    r.setSize(window.innerWidth, window.innerHeight);
    r.outputColorSpace = THREE.SRGBColorSpace;
    r.toneMapping = THREE.ACESFilmicToneMapping;
    r.toneMappingExposure = 1.0;
    r.shadowMap.enabled = true;
    r.shadowMap.type = THREE.PCFShadowMap;
    document.getElementById('app').appendChild(r.domElement);

    this.scene = new THREE.Scene();
    this.camera = new THREE.PerspectiveCamera(40, window.innerWidth / window.innerHeight, 0.15, 7000);
    this.env = new Environment(r, this.scene, { quality: this.quality });
    this.env.useAvailableModels();
    this.post = new Post(r, { samples: this.quality === 'low' ? 2 : 4 });
    this.post.enabled = usePost;
    this.rig = new CameraRig(this.camera, r.domElement);
    this.rig.setContext(() => this.camContext());
    this.rig.onUserInput = () => { if (this.director.active) this.director.stop(); };
    this.playback = new Playback();
    this.playback.speed = qnum('speed', 1);

    this.hud = new Hud(document.getElementById('hud'), {
      onPlayPause: () => { this.deterministic = false; this.playback.playing = !this.playback.playing; },
      onSeek: (t) => { this.playback.seek(t); },
      onSpeed: (s) => { this.playback.speed = s; },
      onCam: (c) => this.setCam(c),
      onToggle: (k, on) => this.setLayer(k, on),
      onScenario: (k) => { if (this.director.active) this.director.stop(); this.setScenario(k); },
      onPresent: () => { if (this.director.active) this.director.stop(); else { this.deterministic = false; this.director.start(); } },
      onCompare: () => this.setCompare(!this.compare),
      onHud: (on) => this.hud.setHidden(!on),
      onMapBig: (on) => this.setMapBig(on),
      onTruth: (on) => this.setTruth(on),
    });
    this.hud.setIndex(this.index, window.PX_SUMMARY, this.data.jos3_curve || null);
    for (const k of LAYERS) this.hud.setToggle(k, this.layers[k]);
    if (!qbool('hud', true)) { this.hud.setHidden(true); this.hud.setAuto(true); }
    this.director = new Director(this);
    // site-lead view (?lead=1 / toolbar / key L): applied from the first update after lead.start()
    this.lead = new LeadMode(this, { on: leadWanted(location.search) });

    let key = Q.get('scenario');
    if (!this.hasScenario(key) && !(key === 'jos3_curve' && this.data.jos3_curve)) key = DEFAULT_SCENES.find((k) => this.hasScenario(k)) || (this.index.find((i) => this.hasScenario(i.key)) || {}).key;
    if (!key) throw new Error('no scenario data loaded (window.PX_DATA is empty)');
    if (qbool('compare', false)) this.setCompare(true, { silent: true });
    else this.setScenario(key);
    this.rig.setMode(this.camMode, { cut: true });
    if (Q.has('t')) this.playback.seek(qnum('t', 0));
    this.playback.playing = !this.deterministic;

    window.addEventListener('resize', () => this.resize());
    window.addEventListener('keydown', (e) => this.key_(e));
    this.resize();
    if (qbool('warm', true)) this.warmup();
    this.frame(0);
    this._last = performance.now();
    const loop = (now) => {
      requestAnimationFrame(loop);
      const dt = Math.min(0.1, Math.max(0, (now - this._last) / 1000));
      this._last = now;
      this.frame(dt);
    };
    requestAnimationFrame(loop);
  }

  // ---------------------------------------------------------------- scenario / views

  /**
   * Replaced views are hidden now and disposed after the next render (frame()). Their materials
   * keep the shader programs alive until the new view's identical materials have reused them;
   * disposing first made three.js delete and recompile those programs on every switch (C1).
   */
  _clearViews() {
    for (const v of this.views) { v.setVisible(false); this._retired.push(v); }
    this.views = [];
  }

  _disposeRetired() {
    if (!this._retired.length) return;
    for (const v of this._retired) v.dispose();
    this._retired = [];
  }

  /**
   * Load-time warm-up (C1): show every scenario once (the presentation's last, so their ground
   * masks are the most recent in the cache), plus the split view, so each one's shaders are
   * compiled, its models uploaded and its ground mask drawn before the first frame is shown. A
   * later switch (scenario menu, presentation) then never stalls the main thread. Runs inside
   * init(), so nothing of it is ever painted. Restores the scenario, camera and time afterwards.
   * Stops early when the 2D canvas is not GPU-accelerated (a mask then takes seconds).
   */
  warmup() {
    const t0 = performance.now();
    const save = { key: this.key, compare: this.compare, cam: this.camMode, t: this.playback.t, playing: this.playback.playing };
    const show = [];
    let present = [];
    try { present = storyboard(this).map((s) => s.scenario); } catch (e) { console.warn('[warmup] storyboard:', e && e.message); }
    for (const it of this.index) if (this.hasScenario(it.key) && !present.includes(it.key) && !show.includes(it.key)) show.push(it.key);
    for (const k of present) if (this.hasScenario(k) && !show.includes(k)) show.push(k);
    this.playback.playing = false;
    let n = 0;
    try {
      if (COMPARE_PAIR.every((k) => this.hasScenario(k))) { this.setCompare(true, { silent: true }); this.frame(0); n++; }
      for (const k of show) {
        const before = this.env.maskMs;
        this.setScenario(k, { keepCam: true });
        this.frame(0);
        n++;
        if (this.env.maskMs !== before && this.env.maskMs > 500) { console.warn(`[warmup] ground mask took ${this.env.maskMs.toFixed(0)} ms (2D canvas not GPU-accelerated): warm-up stopped`); break; }
      }
    } catch (e) { console.warn('[warmup]', e && e.message); }
    // back to the state init() set up
    this.compare = false;
    this.playback.seek(0);
    if (save.compare) this.setCompare(true, { silent: true });
    else this.setScenario(save.key);
    this.rig.setMode(save.cam, { cut: true });
    this.playback.seek(save.t);
    this.playback.playing = save.playing;
    this.lastT = this.playback.t;
    this.ambient = 0;
    this.warm = { views: n, ms: Math.round(performance.now() - t0) };
  }

  /**
   * Show scenario `key`. live: a live run that grows while it is shown (sandbox drive): the scene
   * layout (crop clearing, footpaths) comes from the meta paths, not from the first frames.
   * keepSiteLayout: a construction run on the same site as the one on screen (same siteSig) keeps
   * the built site, its dressing and anchors (no 6-7 s rebuild); anything else is laid out as usual.
   */
  setScenario(key, { keepCam = false, live = false, keepSiteLayout = false } = {}) {
    let showKey = key;
    if (key === 'jos3_curve') showKey = this.hasScenario('jos3_min139') ? 'jos3_min139' : this.index.find((i) => i.group === 'jos3' && this.hasScenario(i.key))?.key;
    if (!this.hasScenario(showKey)) return false;
    this.compare = false;
    this._clearViews();
    const v = new SimView(this, showKey, this.data[showKey]);
    this.views = [v];
    this.key = showKey;
    const lay = layoutFromData(v.data, live ? null : v.timeline), cur = this.env.layout;
    const keepSite = !!keepSiteLayout && !!cur && cur.theme === 'construction' && lay.theme === 'construction' && siteSig(cur.site) === siteSig(lay.site);
    if (!keepSite) this.env.setLayout(lay);
    this.playback.setRange(0, v.tMax);
    this._themeDefaults(v.theme);
    this.hud.setCompare(null);
    this.hud.setScenario({ key: showKey, data: v.data, timeline: v.timeline, title: v.title, note: v.note, group: v.group, tMax: v.tMax, center: v.center, siteMap: v.siteMap });
    this._frameCamera(v, keepCam);
    // map runs: every tractor starts in STOP (workers start inside S_p); open them where the
    // fleet moves (m16). A ?t= in the URL or a director shot seeks afterwards and wins.
    const t0 = this.playback.t < 0.5 && !(this.director && this.director.active) ? defaultStartT(v) : 0;
    this.playback.seek(Math.min(Math.max(this.playback.t, t0), v.tMax));
    return true;
  }

  /**
   * a new scene theme (farm <-> construction): its layer defaults (construction: site map on, paths
   * and estimates off; farm: paths on) unless the URL set fx=, and the big site map on for the site
   */
  _themeDefaults(theme) {
    if (theme === this.theme) return;
    this.theme = theme;
    if (!this.fxFromUrl && !(this.director && this.director.active)) {
      for (const [k, on] of Object.entries(THEME_LAYERS[theme] || THEME_LAYERS.farm)) {
        this.layers[k] = on;
        for (const v of this.views) v.fx.setEnabled(k, on);
        this.hud.setToggle(k, on);
      }
    }
    if (theme === 'construction' && !(this.director && this.director.active)) this.hud.setMapBig(true);
  }

  /** big site map (construction; key M) */
  setMapBig(on) { this.hud.setMapBig(!!on); }
  /** truth overlay on the site map (key T): simulated ground truth, labelled */
  setTruth(on) { this.hud.setTruth(!!on); }

  /** chase / orbit focus on vehicle id (construction tests and screenshots) */
  focusMachine(id) {
    const v = this.views[0];
    if (!v) return false;
    const i = v.data.meta.vehicles.findIndex((q) => q.id === id);
    if (i < 0) return false;
    v.focusV = i;
    const q = v.state.vehicles[i];
    if (q && q.worst >= 0) v.focusW = q.worst;
    // backhoe: from the north-west, over the pit (the hoe and the worker behind it in view, the
    // spoil heap behind the machine); other machines from the south-east
    if (this.camMode === 'orbit' && q) this.rig.frame(S2T(q.x, q.y, 0), 42, q.kind === 'backhoe_loader' ? -2.4 : 0.5, 0.62);
    return true;
  }

  setCompare(on, { silent = false } = {}) {
    if (on && !(this.hasScenario(COMPARE_PAIR[0]) && this.hasScenario(COMPARE_PAIR[1]))) return false;
    if (!on) { this.compare = false; return this.setScenario(this.key && this.hasScenario(this.key) ? this.key : COMPARE_PAIR[0], { keepCam: true }); }
    this._clearViews();
    this.compare = true;
    const a = new SimView(this, COMPARE_PAIR[0], this.data[COMPARE_PAIR[0]], 'HEALTHY WORKER');
    const b = new SimView(this, COMPARE_PAIR[1], this.data[COMPARE_PAIR[1]], 'WORKER IN HEAT STRAIN');
    this.views = [a, b];
    this.key = COMPARE_PAIR[1];
    this.env.setLayout(layoutFromData(a.data, a.timeline));
    this.playback.setRange(0, Math.min(a.tMax, b.tMax));
    this._themeDefaults(a.theme);
    this.hud.setScenario({ key: a.key, data: a.data, timeline: a.timeline, title: 'Same crossing: healthy vs heat strain', note: b.note, group: 'crossing', tMax: Math.min(a.tMax, b.tMax), center: a.center });
    this.hud.setCompare([{ title: a.title, label: a.label }, { title: b.title, label: b.label }]);
    this._frameCamera(a, silent);
    return true;
  }

  _orbitFraming(v) {
    const m = v.data.meta;
    const b = m.bbox || [0, 0, 100, 60];
    const ext = Math.max(b[2] - b[0], b[3] - b[1]);
    const multi = m.vehicles.length > 1 || !!m.map_mode;
    const robot = m.vehicles[0] && m.vehicles[0].kind === 'robot';
    // site-lead view: the whole site from a 3/4 view (lead/lead.js LEAD_VIEW)
    if (v.theme === 'construction' && this.lead && this.lead.active) return this.lead.framing(v);
    // construction site: the whole 120 x 72 m site in the left half (the big site map takes the right half)
    if (v.theme === 'construction') return { center: v.center, dist: Math.min(170, ext * 1.35), az: 0.3, el: 0.98 };
    // map runs: from the south (north up, like the minimap); lane runs: from the east-north-east
    return { center: v.center, dist: multi ? Math.min(130, ext * 2.15) : robot ? 14 : 38, az: multi ? 0.3 : 2.2, el: multi ? 0.86 : robot ? 0.42 : 0.36 };
  }

  _frameCamera(v, keepCam) {
    const f = this._orbitFraming(v);
    if (this.camMode === 'orbit' || !keepCam) {
      this.rig.setMode(this.camMode, { cut: true });
      this.rig.frame(f.center, f.dist, f.az, f.el);
    }
  }

  /**
   * replay a live proxsim result (sandbox / tools/server.py): same schema as data/<key>.js.
   * opts.live: the run is still growing (sandbox/live.js appends frames to its timeline).
   * opts.keepSiteLayout: keep the construction site on screen when the run is on the same site
   * (the construction drive and its replay); default false (presentations, captures, scene switches).
   */
  loadRun(dict, key = 'live', opts = {}) {
    if (!dict || !dict.meta || !dict.frames) throw new Error('loadRun: not a proxsim export');
    this.data[key] = dict;
    if (!this.indexOf(key)) this.index.push({ key, title: dict.meta.title || 'Live run', group: dict.meta.group || 'crossing', duration: dict.meta.duration, note: dict.meta.note || '', kind: 'run' });
    this.hud.setIndex(this.index, window.PX_SUMMARY, this.data.jos3_curve || null);
    this.playback.seek(0);
    return this.setScenario(key, { keepCam: true, live: !!(opts && opts.live), keepSiteLayout: !!(opts && opts.keepSiteLayout) });
  }

  setLayer(k, on) {
    this.layers[k] = !!on;
    for (const v of this.views) v.fx.setEnabled(k, !!on);
    this.hud.setToggle(k, !!on);
  }

  setCam(name, { cut = false } = {}) {
    // site-lead view: the drive's follow camera (sandbox live.js) becomes a followed, pinned card
    if (name === 'follow' && this.lead && this.lead.active && this.lead.followFocus()) return;
    // site-lead view: any other camera (keys 1-7, the overview, back to the simulation) lets go of the
    // pinned worker first, else the lead's follow keeps the orbit centre on that worker
    if (this.lead && this.lead.active) this.lead.unpin({ overview: false });
    this.camMode = CAM_MODES.includes(name) ? name : 'orbit';
    this.rig.setMode(this.camMode, { cut });
    if (this.camMode === 'orbit' && this.views[0]) {
      const f = this._orbitFraming(this.views[0]);
      this.rig.frame(f.center, f.dist, f.az, f.el);
    }
  }

  /** absolute shot from the director: {pos:[x,y,h], target:[x,y,h], fov} in sim coordinates */
  setShot(spec, { cut = false } = {}) {
    this.rig.setShot({ pos: S2T(spec.pos[0], spec.pos[1], spec.pos[2]), target: S2T(spec.target[0], spec.target[1], spec.target[2]), fov: spec.fov || 40 }, { cut });
    this.camMode = 'shot';
  }

  onDirector(on) {
    if (this.hud.btnPresent) this.hud.btnPresent.textContent = on ? '■ Stop presentation' : '▶ Presentation';
    // the sandbox panel and its button stay out of the presentation and the video (style.css)
    document.body.classList.toggle('px-presenting', !!on);
    if (on && this.sandbox && this.sandbox.panel && this.sandbox.panel.isOpen()) this.sandbox.panel.setOpen(false);
  }

  camContext() {
    const v = this.views[0];
    if (!v) return { center: new THREE.Vector3(), bbox: [0, 0, 100, 60] };
    const s = v.state;
    const w = s.workers[v.focusW], veh = s.vehicles[v.focusV];
    const ctx = { center: v.center, bbox: v.data.meta.bbox, t: s.t, single: v.data.meta.vehicles.length === 1 && !v.data.meta.map_mode, obstacles: v.data.meta.obstacles || [], mapBig: !!(this.hud && this.hud.mapBigOn) };
    if (w) {
      ctx.worker = { pos: S2T(w.x, w.y, 0), facing: w.facing, fallen: !!w.fallen, tagSide: w.spec.tag_side, tag: v.actors.tagWorld(v.focusW, s, new THREE.Vector3()) };
    }
    if (veh) {
      ctx.vehicle = { pos: S2T(veh.x, veh.y, 0), heading: veh.heading, v: veh.v, kind: veh.kind, toolC: veh.toolC || 0 };
      const a = v.actors.vehicles[v.focusV];
      if (a && a.seatWorld) { const p = new THREE.Vector3(); if (a.seatWorld(p)) ctx.vehicle.seat = p; }
    }
    // orbit follow (m14): single-machine runs keep the worker and the machine in the picture: the
    // orbit centre is their midpoint, pulled toward the run's centre, the distance grows with
    // their separation. Map runs keep the whole map.
    if (ctx.single && w && veh && !this.compare) {
      const mx = (w.x + veh.x) / 2, my = (w.y + veh.y) / 2;
      const sep = Math.hypot(w.x - veh.x, w.y - veh.y);
      const c = v.center, cx = c.x, cy = -c.z;
      const k = sep < 60 ? 0.8 : 0.3;
      ctx.follow = { target: S2T(cx + (mx - cx) * k, cy + (my - cy) * k, c.y), dist: sep * 1.25 + 8 };
    }
    return ctx;
  }

  // ---------------------------------------------------------------- frame

  resize() {
    const W = window.innerWidth, H = window.innerHeight;
    this.renderer.setSize(W, H);
    const pr = this.renderer.getPixelRatio();
    this.post.setSize(Math.round(W * pr), Math.round(H * pr));
  }

  frame(dt) {
    if (!this.views.length) return;
    const presenting = this.director.active;
    if (presenting && this.director.live) this.director.update(dt);   // seeks the playback itself
    else if (!this.deterministic) this.playback.step(dt);
    const t = this.playback.t;
    // wind / blink clock: presentation time while presenting, sim time when frozen (deterministic)
    this.ambient = presenting ? this.director.T : this.deterministic ? t : this.ambient + dt;
    const simDt = t - this.lastT;
    this.lastT = t;
    for (const v of this.views) { v.actors.setDriversVisible(this.camMode !== 'cab'); v.apply(t, simDt); }

    const W = window.innerWidth, H = window.innerHeight;
    const pr = this.renderer.getPixelRatio();
    const n = this.views.length;
    const cw = W / n;
    this.camera.aspect = cw / H;
    // interactive view: the cards and machine panel take the right side, so the picture centre
    // shifts left (the subject sits in the left two thirds); presentation shots frame themselves.
    // The big site map takes the right half: the picture centre moves to the left half (W / 4)
    const hudOn = !this.hud.root.classList.contains('hidden');
    // site-lead view: the right column (filters) takes ~21rem: the site centres in the space left of it
    if (n === 1 && hudOn && W > 900 && this.lead && this.lead.active) { const o = this.lead.viewShift(); this.camera.setViewOffset(W, H, o.x, o.y, W, H); }
    else if (n === 1 && hudOn && W > 900 && this.hud.mapBigOn) this.camera.setViewOffset(W, H, Math.round(W * 0.25), 0, W, H);
    else if (!presenting && n === 1 && hudOn && W > 900) this.camera.setViewOffset(W, H, Math.round(W * 0.08), 0, W, H);
    else if (this.camera.view && this.camera.view.enabled) this.camera.clearViewOffset();
    this.camera.updateProjectionMatrix();
    this.rig.update(dt, this.deterministic);
    // site-lead view: status rings / pins, filters, hover card (after the camera, before the render)
    if (this.lead) this.lead.update(dt);
    // construction crew: worker shadows only near the camera focus (draw-call budget, SPEC 11)
    for (const v of this.views) v.actors.setShadowFocus(this.rig.focus, this.quality);
    this.env.update({ t: this.ambient, camera: this.camera, focus: this.rig.focus, viewDist: this.rig.viewDist });

    const bufW = Math.round(W * pr), bufH = Math.round(H * pr);
    const vw = Math.floor(bufW / n);
    const viewports = this.views.map((v, i) => ({
      camera: this.camera, x: i * vw, y: 0, w: i === n - 1 ? bufW - i * vw : vw, h: bufH,
      before: () => {
        this.views.forEach((q, k) => q.setVisible(k === i));
        v.fx.update(v.state, Math.min(t, v.tMax), this.camera, { x: (i === n - 1 ? bufW - i * vw : vw) / pr, y: H });
      },
    }));
    this.post.render(this.scene, viewports);
    for (const v of this.views) v.setVisible(true);
    this._disposeRetired();

    this.hud.update({
      t: Math.min(t, this.views[0].tMax), playing: this.playback.playing, speed: this.playback.speed, camMode: this.camMode,
      views: this.views.map((v, i) => ({ state: v.state, timeline: v.timeline, camera: this.camera, rect: { x: i * cw, y: 0, w: cw, h: H }, actors: v.actors, fx: v.fx, siteMap: v.siteMap, prefix: 'v' + i + ':' })),
    });
  }

  key_(e) {
    if (e.target && /input|textarea|select/i.test(e.target.tagName)) return;
    const pb = this.playback;
    const D = this.director;
    if (D.active && D.live) {             // presentation: space pauses, arrows step through the shots
      if (e.key === ' ') { D.paused = !D.paused; e.preventDefault(); return; }
      if (e.key === 'ArrowRight' || e.key === 'PageDown') { D.jump(1); e.preventDefault(); return; }
      if (e.key === 'ArrowLeft' || e.key === 'PageUp') { D.jump(-1); e.preventDefault(); return; }
      if (e.key === 'Home') { D.T = 0; D.i = -1; e.preventDefault(); return; }
    }
    switch (e.key) {
      case ' ': this.deterministic = false; pb.playing = !pb.playing; e.preventDefault(); break;
      case 'ArrowRight': pb.seek(pb.t + (e.shiftKey ? 0.1 : 1)); break;
      case 'ArrowLeft': pb.seek(pb.t - (e.shiftKey ? 0.1 : 1)); break;
      case 'Home': pb.seek(0); break;
      case 'h': case 'H': this.hud.setHidden(!this.hud.root.classList.contains('hidden')); break;
      case 'p': case 'P': if (this.director.active) this.director.stop(); else { this.deterministic = false; this.director.start(); } break;
      case 'c': case 'C': this.setCompare(!this.compare); break;
      case 'f': case 'F': if (document.fullscreenElement) document.exitFullscreen(); else document.documentElement.requestFullscreen?.(); break;
      case 'Escape': if (this.director.active) this.director.stop(); else if (this.lead) this.lead.unpin(); break;
      case 'l': case 'L': if (this.lead && !(this.director.active)) this.lead.toggle(); break;
      case 'm': case 'M': if (this.hud.sitePanel) this.setMapBig(!this.hud.mapBig); break;
      case 't': case 'T': if (this.hud.sitePanel) this.setTruth(!this.hud.truth); break;
      default: {
        const i = '1234567'.indexOf(e.key);
        if (i >= 0) this.setCam(['orbit', 'follow', 'chase', 'closeup', 'top', 'cinematic', 'cab'][i]);
      }
    }
  }

  snapshot() {
    const v = this.views[0];
    if (!v) return null;
    const s = v.state;
    return {
      key: this.key, compare: this.compare, t: +s.t.toFixed(3), cam: this.camMode, playing: this.playback.playing,
      vehicles: s.vehicles.map((q) => ({ id: q.id, x: q.x, y: q.y, v: q.v, cmd: CMDS[q.cmd], failsafe: q.failsafe, Sp: q.Sp, ttc: q.ttc, r: q.rUsed })),
      workers: s.workers.map((w) => ({ id: w.id, x: w.x, y: w.y, facing: w.facing, speed: w.speed, risk: RISKS[w.risk], fallen: w.fallen, alert: w.alert, core: w.health.core, psi: w.health.psi, k: w.kTotal })),
      crops: this.env.cropCount,
    };
  }
}

// ------------------------------------------------------------------ boot

function fatal(err) {
  console.error(err);
  const d = document.createElement('div');
  d.style.cssText = 'position:fixed;left:2rem;top:2rem;right:2rem;padding:1rem 1.2rem;background:#3b0d0d;color:#fff;font:16px Segoe UI,sans-serif;border-radius:8px;z-index:99;white-space:pre-wrap';
  d.textContent = 'proximity-3d failed to start:\n' + (err && (err.stack || err.message) || err);
  document.body.appendChild(d);
}

const nextFrame = () => new Promise((r) => requestAnimationFrame(() => r()));

/**
 * Run the presentation once, live, under the loading cover (C1): ~12 frames from the start of
 * every shot. Without it the first live show still stalled 100-230 ms in the title shot and at
 * the map shot (one-time costs of the live path; a second show never stalled, and painting the
 * shots in deterministic mode did not help). The cover is 98.5 % opaque on purpose: a fully
 * covered page may skip rasterising. Restores the time, the camera and the play state.
 */
async function preroll(app) {
  const D = app.director;
  const save = { t: app.playback.t, det: app.deterministic, playing: app.playback.playing };
  app.deterministic = false;
  D.start();
  if (D.active) {
    let T = 0;
    for (const s of D.shots) {
      D.T = T + 0.01;
      for (let k = 0; k < 12 && D.active; k++) await nextFrame();
      T += s.dur;
    }
    D.stop();
  }
  app.deterministic = save.det;
  app.playback.seek(save.t);
  app.playback.playing = save.playing;
  app.lastT = app.playback.t;
  app.frame(0);
  await nextFrame();
}

async function boot() {
  let hudRoot = document.getElementById('hud');
  if (!hudRoot) { hudRoot = document.createElement('div'); hudRoot.id = 'hud'; document.body.appendChild(hudRoot); }
  // story: ?present=story loads data/story/*.js (not in index.html / dist) before the app reads PX_DATA
  if (Q.get('present') === 'story') { try { await loadStoryBundle(); } catch (e) { console.warn('[story] bundle:', e); } }
  const app = new App();
  const px = {
    ready: false,
    scenarios: app.index.map((i) => i.key),
    app,
    // While a presentation time is set (setPresentationTime), setTime / setCam are ignored: the
    // capture tool calls setTime(t) before its per-frame js. setScenario / stopPresentation leave it.
    setTime(t) {
      if (app.director.active && !app.director.live) return;
      if (app.director.active) app.director.stop();
      app.deterministic = true;
      app.playback.playing = false;
      app.playback.seek(+t || 0);
      app.frame(0);
    },
    setCam(name) {
      if (app.director.active && !app.director.live) return;
      if (app.director.active) app.director.stop();
      app.deterministic = true;
      app.setCam(name, { cut: true });
      app.frame(0);
    },
    setScenario(key) { if (app.director.active) app.director.stop(); const ok = app.setScenario(key); app.frame(0); return ok; },
    setLayer(name, on) { app.setLayer(name, on); app.frame(0); },
    setHud(on) { app.hud.setHidden(!on); app.hud.setAuto(!on); },
    setCompare(on) { if (app.director.active) app.director.stop(); const ok = app.setCompare(!!on, { silent: true }); app.frame(0); return ok; },
    present(T) { app.deterministic = true; app.playback.playing = false; const r = app.director.at(+T || 0); app.frame(0); return r; },
    setPresentationTime(T) { return px.present(T); },
    presentation: () => ({ duration: app.director.duration(), shots: app.director.shots.map((s) => ({ id: s.id, label: s.label, dur: s.dur, scenario: s.scenario })) }),
    stopPresentation() { app.director.stop(); app.frame(0); },
    loadRun(dict, key) { if (app.director.active) app.director.stop(); const ok = app.loadRun(dict, key); app.frame(0); return ok; },
    state: () => app.snapshot(),
    // construction site (SPEC 6.6)
    setMapBig(on) { app.setMapBig(!!on); app.frame(0); return app.hud.mapBigOn; },
    setTruth(on) { app.setTruth(!!on); app.frame(0); return !!app.hud.truth; },
    focusMachine(id) { if (app.director.active && !app.director.live) return false; const ok = app.focusMachine(id); app.frame(0); return ok; },
    lead: {
      on(v) { if (v !== undefined) { app.lead.toggle(!!v); app.frame(0); } return app.lead.on; },
      info: () => app.lead.info(),
      pick: (x, y) => app.lead.pick(x, y),
      pin(j) { const ok = app.lead.pin(j); app.frame(0); return ok; },
      unpin() { const ok = app.lead.unpin(); app.frame(0); return ok; },
      filter(f) { app.lead.setFilter(f || {}); app.frame(0); return app.lead.info().filter; },
    },
    encounters() {
      const v = app.views[0];
      const d = v && v.theme === 'construction' ? v.data : app.data.construction_site;
      const e = encounters(d);
      return e && { e1: e.e1, e2: e.e2, e3: e.e3, firstLocated: e.firstLocated };
    },
  };
  window.__px = px;
  try {
    app.init();
  } catch (e) { fatal(e); return; }
  // sandbox ("What if" panel, SANDBOX.md): replay + preview offline, Run needs tools/server.py.
  // A sandbox failure must not take the replay app down.
  if (Q.get('sandbox') !== '0') {
    try { px.sandbox = app.sandbox = installSandbox(app); } catch (e) { console.warn('[sandbox] not installed:', e); }
  }
  // site-lead view (?lead=1, the judge page's 3D tab, reloaded on every tab visit): it never runs the
  // presentation shots, so the warm-up is the site itself in the lead view (a few frames under the
  // cover: shaders, markers, panels), not the full presentation preroll (~5 s less). ?warm=full or
  // ?present=: the full preroll as before.
  const leadBoot = leadWanted(location.search) && !qbool('present', false) && Q.get('warm') !== 'full';
  if (qbool('warm', true) || Q.get('warm') === 'full') {
    const cover = document.createElement('div');
    cover.id = 'px-loading';
    cover.innerHTML = leadBoot ? '<div><b>SafeFlow · 3D site</b><span>Preparing the site…</span></div>'
      : '<div><b>SafeDor Proximity Shield</b><span>Preparing the scenes…</span></div>';
    document.body.appendChild(cover);
    if (leadBoot) {
      app.lead.start();
      for (let k = 0; k < 8; k++) await nextFrame();
    } else { try { await preroll(app); } catch (e) { console.warn('[preroll]', e); } }
    cover.remove();
  }
  app.lead.start();
  px.ready = true;
  if (qbool('present', false)) { app.deterministic = false; app.director.start(Q.get('present') === 'farm' ? 'farm' : undefined); }
}

if (document.readyState === 'loading') document.addEventListener('DOMContentLoaded', boot);
else boot();
