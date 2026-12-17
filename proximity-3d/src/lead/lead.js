// lead/lead.js - "Site lead" mode of the 3D construction site: the same site as the team's site-lead
// dashboard (judge-view), as a model. Turned on by ?lead=1, the toolbar button "Site lead view" or
// key L; "Developer view" (or L) goes back. Only on the construction site; it steps aside while a
// presentation runs and on the farm scenes (and comes back after).
//
//   const lead = new LeadMode(app, { on: true });   // main.js, after the HUD exists
//   lead.start();                                    // after the load-time warm-up
//   lead.update(dt);                                 // every frame, after the camera rig update
//
// What it does while on:
//   - declutters: the developer HUD steps aside (cards, machine panels, UWB site map, toolbar,
//     timeline, What if; hud.setLead hides the worker badges, anchor and range labels and the big
//     map), the explanation layers go off (UWB pulses, site map on the ground, paths, estimates,
//     S_p rings, ripples; restored by Developer view) and the camera frames the whole site from a
//     3/4 view. Machine tags and zone names stay.
//   - per worker a status ring on the ground and a pin above the head, coloured like the site lead:
//     OK mint, Needs a break orange, Fell down red (pulsing), Close call white (status.js has the
//     mapping from the data). Legend bottom left.
//   - summary strip (On site / OK / Need a break / Fell down / Close calls) and headline top left;
//     filter chips (status, activity, zone, with counts) and the machines in the right column under
//     LIVE DATA / SIMULATION. Filtered-out workers dim (see-through model, grey ring), never vanish.
//   - hover a worker (person, ring or pin; screen-space pick on pointer move, once per frame at most)
//     -> a compact card next to the cursor (kept off the summary strip and the right column); click
//     pins it: the card docks under the summary strip with a leader line to the worker, the HUD
//     labels (help walk, machine tags) keep off it, and the camera follows the worker; Esc, the
//     card's x, a click on empty ground or a camera change (keys 1-7) lets go.
//   - LIVE DATA: the band's worker gets "Live band" on its card and in the source chip, and the
//     band's team number (status.js BAND_WORKER: arm-fab0 -> Worker 26, as on the other tabs); the
//     drive's follow camera becomes a pinned, followed card that lasts only while the screen is
//     live: Stop (REPLAY) or SIMULATION lets go and the camera goes back to the whole site.
//   - the right column (filters, machines) shrinks with the mode bar above it (the machine list
//     scrolls first); "Whole site" / "Developer view" sit at the bottom right, always on screen.
// Privacy as on the site lead: status, zone, activity and the machine nearby only; no body data.
// Simulation only. Not safety-certified.

import * as THREE from '../../vendor/three.module.min.js';
import { LEAD_CSS } from './css.js';
import { INTER_WOFF2 } from './inter.js';
import * as ST from './status.js';

/** ?lead=1 (also true / on / yes) */
export function leadWanted(search) {
  const q = new URLSearchParams(search || '');
  return q.has('lead') && !/^(0|false|off|no)$/i.test(q.get('lead'));
}

/** layers while the site-lead view is on (the rest keep their state) */
export const LEAD_LAYERS = { sitemap: false, pulses: false, paths: false, estimates: false, rings: false, ripples: false };
/** whole-site camera: 3/4 view from the south-south-east */
export const LEAD_VIEW = { dist: 138, az: 0.36, el: 0.8 };
const FOLLOW = { dist: 46, el: 0.95 };
const DIM_OPACITY = 0.22;
const HOVER_EVERY_MS = 120;

const el = (tag, cls, html) => { const e = document.createElement(tag); if (cls) e.className = cls; if (html != null) e.innerHTML = html; return e; };
const esc = (s) => String(s).replace(/[&<>"]/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;' }[c]));
function setText(e, s) { if (e.__t !== s) { e.textContent = s; e.__t = s; } }
function setHtml(e, s) { if (e.__h !== s) { e.innerHTML = s; e.__h = s; } }
function setCls(e, s) { if (e.__c !== s) { e.className = s; e.__c = s; } }
const clamp = (x, a, b) => Math.max(a, Math.min(b, x));

let _pinTex = null;
/** white disc with a dark rim (the material colour tints the disc) */
function pinTexture() {
  if (_pinTex) return _pinTex;
  const c = document.createElement('canvas'); c.width = c.height = 64;
  const g = c.getContext('2d');
  g.beginPath(); g.arc(32, 32, 27, 0, Math.PI * 2); g.fillStyle = 'rgba(5,5,6,0.82)'; g.fill();
  g.beginPath(); g.arc(32, 32, 19, 0, Math.PI * 2); g.fillStyle = '#ffffff'; g.fill();
  _pinTex = new THREE.CanvasTexture(c);
  _pinTex.colorSpace = THREE.SRGBColorSpace;
  return _pinTex;
}

const COL = Object.fromEntries(Object.entries(ST.STATUS_HEX).map(([k, v]) => [k, new THREE.Color(v)]));
const DIM_COL = new THREE.Color('#5B5F68');
const WHITE = new THREE.Color('#ffffff');

export class LeadMode {
  constructor(app, { on = false } = {}) {
    this.app = app;
    this.on = !!on;
    this.started = false;           // start(): after the load-time warm-up / preroll
    this.active = false;
    this.filter = { status: 'all', activity: null, zone: null };
    this.rows = [];
    this.counts = ST.countRows([]);
    this.hover = -1;
    this.pinned = -1;
    this.followOn = false;
    this._saved = null;             // layers before the first apply (restored by Developer view)
    this._set = null;               // what this mode set (a layer someone changed since stays)
    this._view = null;
    this._zones = [];
    this._dimmed = [];
    this._dimMats = [];
    this._mouse = null;
    this._down = null;
    this._pickAt = 0;
    this._panelAt = 0;
    this._screenAt = 0;
    this._screen = { kind: 'sim', text: '' };
    this._pinByDrive = false;       // the pin came from the live drive's follow camera (ends with the live screen)
    this._liveDev = null;           // the band of the last live run ("arm-fab0"), for the replay's names
    this._t = 0;
    this.group = new THREE.Group();
    this.group.name = 'lead-markers';
    this.group.visible = false;
    app.scene.add(this.group);
    this.markers = [];
    this._geo = {
      ring: new THREE.RingGeometry(0.6, 0.86, 48).rotateX(-Math.PI / 2),
      fill: new THREE.CircleGeometry(0.6, 40).rotateX(-Math.PI / 2),
      outer: new THREE.RingGeometry(1.02, 1.16, 48).rotateX(-Math.PI / 2),
    };
    this._v = new THREE.Vector3(); this._v2 = new THREE.Vector3(); this._v3 = new THREE.Vector3();
    this._css();
    this._build();
    this._bind();
  }

  // ------------------------------------------------------------------ public

  /** begin (main.js boot, after the warm-up): the first update applies the mode when it is on */
  start() { this.started = true; }

  /** on / off (button, key L); returns the new state */
  toggle(on = !this.on) {
    this.on = !!on;
    if (!this.on && this.active) this._unapply(true);
    this._syncEnter();
    return this.on;
  }

  /** the whole-site camera (orbit framing for main.js _orbitFraming) */
  framing(v) { return { center: v.center, dist: LEAD_VIEW.dist, az: LEAD_VIEW.az, el: LEAD_VIEW.el }; }

  /** pin worker j (card stays, camera follows unless follow = false); drive: from the live drive */
  pin(j, { follow = true, drive = false } = {}) {
    const v = this.app.views[0];
    if (!this.active || !v || !v.state.workers[j]) return false;
    this.pinned = j;
    this.followOn = !!follow;
    this._pinByDrive = !!drive;
    if (follow) {
      const app = this.app, rig = app.rig;
      if (app.camMode !== 'orbit') { app.camMode = 'orbit'; rig.setMode('orbit'); }
      const w = v.state.workers[j];
      rig.goal.target.set(w.x, 0, -w.y);
      rig.goal.dist = FOLLOW.dist; rig.goal.el = FOLLOW.el;
      rig.baseDist = FOLLOW.dist; rig.userZoom = false; rig.follow = true;
    }
    this._card(true);
    return true;
  }

  /** let go of the pinned worker; the camera goes back to the whole site when it was following */
  unpin({ overview = true } = {}) {
    this._pinByDrive = false;
    if (this.pinned < 0) return false;
    const was = this.followOn;
    this.pinned = -1; this.followOn = false;
    if (overview && was) this.overview();
    this._card(true);
    return true;
  }

  /** the camera back to the whole site (smooth) */
  overview() {
    const app = this.app, v = app.views[0];
    if (!v) return;
    const rig = app.rig;
    if (app.camMode !== 'orbit') { app.camMode = 'orbit'; rig.setMode('orbit'); }
    const f = this.framing(v);
    // the nearest turn of the whole-site azimuth (no spin back after the user turned the site round)
    const TAU = Math.PI * 2;
    rig.goal.target.copy(f.center); rig.goal.az = f.az + Math.round((rig.goal.az - f.az) / TAU) * TAU; rig.goal.el = f.el; rig.goal.dist = f.dist;
    rig.baseDist = f.dist; rig.userZoom = false; rig.follow = true;
    for (const k of ['az', 'el', 'zoom']) { rig.offGoal[k] = 0; }
  }

  /** view offset {x, y} (px) that centres the picture in the free space: left of the right column,
   *  between the summary strip and the legend (main.js camera.setViewOffset) */
  viewShift() {
    const now = performance.now();
    if (!this._shiftAt || now - this._shiftAt > 400) {
      this._shiftAt = now;
      const W = window.innerWidth, H = window.innerHeight;
      const c = this.col.getBoundingClientRect(), t = this.top.getBoundingClientRect(), l = this.legend.getBoundingClientRect();
      const x = c.width > 0 ? Math.max(0, (W - c.left + 12) / 2) : 0;
      const y = t.height > 0 && l.height > 0 ? -Math.max(0, ((t.bottom + l.top) / 2 - H / 2)) : 0;
      this._shift = { x: Math.round(x), y: Math.round(y) };
    }
    return this._shift || { x: 0, y: 0 };
  }

  /** the drive's follow camera (sandbox live.js -> app.setCam('follow')) becomes a followed pin */
  followFocus() {
    const v = this.app.views[0];
    if (!v) return false;
    return this.pin(v.focusW, { follow: true, drive: true });
  }

  /** filter: {status, activity, zone} (partial; null clears a key) */
  setFilter(f = {}) {
    this.filter = { ...this.filter, ...f };
    if (!this.filter.status) this.filter.status = 'all';
    this._panelAt = 0;
    this._applyDim();
  }

  clearFilter() { this.setFilter({ status: 'all', activity: null, zone: null }); }

  /** the band of the live run on screen / last shown (LIVE DATA picked it), or null */
  liveDev() {
    const sc = this._screen;
    const m = sc && sc.kind === 'live' ? String(sc.text || '').match(/from (\S+)/) : null;
    if (m) this._liveDev = m[1];
    else if (!this._liveDev) { try { const sw = this.app.sandbox && this.app.sandbox.mode && this.app.sandbox.mode.sw; if (sw && sw.dev) this._liveDev = sw.dev; } catch (_) { /* optional */ } }
    return this._liveDev;
  }

  /** worker index under the screen point (CSS px), or -1 */
  pick(mx, my) {
    const v = this.app.views[0];
    if (!this.active || !v) return -1;
    const cam = this.app.camera, s = v.state;
    const W = window.innerWidth, H = window.innerHeight;
    const P = this._v, Q = this._v2;
    let best = -1, bd = Infinity;
    for (let j = 0; j < s.workers.length; j++) {
      const w = s.workers[j];
      P.set(w.x, 0.05, -w.y).project(cam);
      if (P.z <= -1 || P.z >= 1) continue;
      const mk = this.markers[j];
      if (mk) Q.copy(mk.pin.position); else Q.set(w.x, 2.2, -w.y);
      Q.project(cam);
      const ax = (P.x * 0.5 + 0.5) * W, ay = (-P.y * 0.5 + 0.5) * H;
      const bx = (Q.x * 0.5 + 0.5) * W, by = (-Q.y * 0.5 + 0.5) * H;
      // ring radius on screen: the ring's outer edge projected
      const rr = mk ? mk.g.scale.x * 0.86 : 1;
      const R = this._v3.set(w.x + rr, 0.05, -w.y).project(cam);
      const ringPx = Math.hypot((R.x * 0.5 + 0.5) * W - ax, (-R.y * 0.5 + 0.5) * H - ay);
      const dx = bx - ax, dy = by - ay, L2 = dx * dx + dy * dy;
      const u = L2 > 0 ? clamp(((mx - ax) * dx + (my - ay) * dy) / L2, 0, 1) : 0;
      const d = Math.hypot(mx - (ax + u * dx), my - (ay + u * dy));
      const tol = Math.max(12, ringPx * 1.05, Math.sqrt(L2) * 0.3);
      if (d <= tol && d - tol * 0.25 < bd) { bd = d - tol * 0.25; best = j; }
    }
    return best;
  }

  /** for tests / tools: the rows, counts, filter and pick state now */
  info() {
    return {
      on: this.on, active: this.active, filter: { ...this.filter }, counts: { ...this.counts, zones: { ...this.counts.zones } },
      rows: this.rows.map((r) => ({ j: r.j, id: r.id, name: r.name, status: r.status, act: r.act, zone: r.zone, line: ST.cardLine(r), dim: !!this._dimmed[r.j], live: r.live })),
      hover: this.hover, pinned: this.pinned, follow: this.followOn, byDrive: this._pinByDrive, screen: this._screen.kind,
      card: this.card.classList.contains('on') ? this.card.textContent : '',
    };
  }

  // ------------------------------------------------------------------ apply / remove

  _apply() {
    const app = this.app;
    this.active = true;
    if (!this._saved) this._saved = { ...app.layers };
    this._set = {};
    for (const [k, on] of Object.entries(LEAD_LAYERS)) if (k in app.layers) { app.setLayer(k, on); this._set[k] = on; }
    if (app.hud.setLead) app.hud.setLead(true);
    // the HUD labels keep off the lead panels and the pinned card (help walk / machine tags move beside it)
    if (app.hud) app.hud.leadAvoid = () => [this.top, this.col, this.legend, this.btns, this.card.classList.contains('pinned') ? this.card : null];
    // help-walk labels name the crew as the cards do ("arm-09" -> "Worker 9", the live band's row its team number)
    if (app.hud) app.hud.leadName = (id) => { const r = this.rows.find((q) => q.id === id); return r ? r.name : null; };
    document.body.classList.add('px-lead');
    this._measureBar();
    this.group.visible = true;
    this._view = null;
    if (app.camMode !== 'orbit') app.setCam('orbit');
    else { const v = app.views[0]; const f = this.framing(v); app.rig.frame(f.center, f.dist, f.az, f.el); }
    this._syncEnter();
  }

  /** user: Developer view (restore the layers this mode set and nobody changed since); else the
   *  mode only steps aside (a presentation runs, a farm scene is shown) */
  _unapply(user) {
    const app = this.app;
    this.active = false;
    if (app.hud.setLead) app.hud.setLead(false);
    if (app.hud) { app.hud.leadAvoid = null; app.hud.leadName = null; }
    document.body.classList.remove('px-lead');
    this._measureBar();
    this.group.visible = false;
    this.hover = -1; this.pinned = -1; this.followOn = false; this._pinByDrive = false;
    this._card(true);
    this._undimAll();
    const presenting = app.director && app.director.active;
    if (!presenting && this._saved && this._set) {
      for (const [k, on] of Object.entries(this._set)) if (app.layers[k] === on && k in this._saved) app.setLayer(k, this._saved[k]);
    }
    this._set = null;
    if (user) {
      this._saved = null;
      if (!presenting && app.views[0]) app.setCam('orbit');
    }
    this._syncEnter();
  }

  // ------------------------------------------------------------------ per frame

  update(dt) {
    const app = this.app, v = app.views[0];
    this._t += Math.max(0, dt || 0);
    const want = this.started && this.on && !!v && v.theme === 'construction' && !app.compare && !(app.director && app.director.active);
    if (want !== this.active) { if (want) this._apply(); else this._unapply(false); }
    if (!this.active) return;
    const hudOff = app.hud.root.classList.contains('hidden');
    this.ui.classList.toggle('hud-off', hudOff);
    this.group.visible = !hudOff;
    if (v !== this._view) this._onView(v);
    const s = v.state, m = v.data.meta;
    const now = performance.now();
    if (now - this._screenAt > 500) { this._screenAt = now; this._screen = this._screenNow(); }
    // the drive's pin lasts only while the screen is live: Stop (REPLAY) or SIMULATION lets go and
    // the camera goes back to the whole site (else it keeps following a worker who is not live)
    if (this._pinByDrive && this._screen.kind !== 'live') this.unpin({ overview: true });
    const li = this._liveIndex(m);
    this.rows = ST.leadRows(s, m, { zones: this._zones, liveIndex: li, liveDev: li >= 0 ? this.liveDev() : null });
    this.counts = ST.countRows(this.rows);
    // follow the pinned worker (a pan by the user ends the follow; the card stays)
    if (this.pinned >= 0) {
      const w = s.workers[this.pinned];
      if (!w) { this.pinned = -1; this.followOn = false; }
      else if (this.followOn) { if (!app.rig.follow) this.followOn = false; else app.rig.goal.target.set(w.x, 0, -w.y); }
    }
    this._applyDim();
    // hover: re-pick when the pointer moved, and now and then while workers walk under it
    if (this._mouse && !this._down && (this._mouse.dirty || now - this._pickAt > HOVER_EVERY_MS)) {
      this._mouse.dirty = false; this._pickAt = now;
      this.hover = this.pick(this._mouse.x, this._mouse.y);
      app.renderer.domElement.style.cursor = this.hover >= 0 ? 'pointer' : '';
    }
    this._markers(s);
    if (now - this._panelAt > 250) { this._panelAt = now; this._panels(s, m); }
    this._card(false);
  }

  _onView(v) {
    const first = !this._view;
    this._view = v;
    const m = v.data.meta;
    this._zones = ST.siteZones(m);
    this._undimAll(true);
    this._ensureMarkers(m.workers.length);
    // a new scene (live run, its replay, back to the simulation): a pin the user made on the old
    // scene goes (setScenario framed the whole site already); the drive's pin is checked against the
    // screen now, not 0.5 s later
    this._screenAt = performance.now(); this._screen = this._screenNow();
    if (this.pinned >= 0 && !first && (!this._pinByDrive || this._screen.kind !== 'live')) this.unpin({ overview: this._pinByDrive });
    if (this.pinned >= m.workers.length) { this.pinned = -1; this.followOn = false; this._pinByDrive = false; }
    this.hover = -1;
    this._buildZoneChips(m);
    this._panelAt = 0;
  }

  _liveIndex(m) {
    const k = this._screen.kind;
    if ((k === 'live' || k === 'replay') && m && m.drive && Number.isInteger(m.drive.worker_index)) return m.drive.worker_index;
    return -1;
  }

  /** LIVE DATA can run here (the local server is up and drives the site): the sim chip says how to go live */
  _liveAvail() {
    try {
      const md = this.app.sandbox && this.app.sandbox.mode;
      return !!(md && typeof md.available === 'function' && (md.available() || {}).ok && (!this.app.sandbox.online || this.app.sandbox.online()));
    } catch (_) { return false; }
  }

  _screenNow() {
    try {
      const sb = this.app.sandbox;
      if (sb && sb.mode && typeof sb.mode.screen === 'function') return sb.mode.screen() || { kind: 'sim', text: '' };
    } catch (_) { /* the sandbox is optional */ }
    return { kind: 'sim', text: '' };
  }

  // ------------------------------------------------------------------ 3D markers

  _ensureMarkers(n) {
    if (this.markers.length === n) return;
    for (const mk of this.markers) { this.group.remove(mk.g); this.group.remove(mk.pin); mk.ring.material.dispose(); mk.fill.material.dispose(); mk.outer.material.dispose(); mk.pin.material.dispose(); }
    this.markers = [];
    const basic = (opacity) => new THREE.MeshBasicMaterial({ color: COL.ok, transparent: true, opacity, depthWrite: false, toneMapped: false, polygonOffset: true, polygonOffsetFactor: -2, polygonOffsetUnits: -2 });
    for (let j = 0; j < n; j++) {
      const g = new THREE.Group(); g.name = 'lead-ring';
      const fill = new THREE.Mesh(this._geo.fill, basic(0.16));
      const ring = new THREE.Mesh(this._geo.ring, basic(0.95));
      const outer = new THREE.Mesh(this._geo.outer, basic(0.9));
      outer.material.color.copy(WHITE);
      for (const o of [fill, ring, outer]) { o.renderOrder = 5; o.frustumCulled = false; g.add(o); }
      const pin = new THREE.Sprite(new THREE.SpriteMaterial({ map: pinTexture(), color: COL.ok, depthTest: false, depthWrite: false, sizeAttenuation: false, transparent: true, toneMapped: false }));
      pin.name = 'lead-pin'; pin.renderOrder = 999;
      this.group.add(g); this.group.add(pin);
      this.markers.push({ g, ring, fill, outer, pin });
    }
  }

  _markers(s) {
    const cam = this.app.camera, actors = this._view && this._view.actors;
    const pulse = 1 + 0.22 * Math.sin(this._t * 6.5);
    for (const r of this.rows) {
      const mk = this.markers[r.j], w = s.workers[r.j];
      if (!mk || !w) continue;
      const dim = !!this._dimmed[r.j];
      const hot = r.j === this.hover || r.j === this.pinned;
      const c = dim ? DIM_COL : COL[r.status];
      // about the same size on screen from the whole-site view down to the follow camera
      const d = cam.position.distanceTo(this._v.set(w.x, 0, -w.y));
      let k = clamp(d / 52, 0.85, 2.5);
      if (r.status === 'fell' && !dim) k *= pulse;
      mk.g.position.set(w.x, 0.04, -w.y);
      mk.g.scale.setScalar(k);
      mk.ring.material.color.copy(c); mk.ring.material.opacity = dim ? 0.3 : 0.95;
      mk.fill.material.color.copy(c); mk.fill.material.opacity = dim ? 0.03 : r.status === 'ok' ? 0.14 : 0.3;
      mk.outer.visible = hot || (r.status === 'fell' && !dim);
      mk.outer.material.color.copy(hot ? WHITE : COL.fell);
      // the pin: above the head (lower when the worker lies down)
      if (actors) actors.headWorld(r.j, mk.pin.position); else mk.pin.position.set(w.x, 1.85, -w.y);
      mk.pin.position.y += w.fallen ? 0.9 : 0.55 + 0.1 * k;
      mk.pin.material.color.copy(c);
      mk.pin.material.opacity = dim ? 0.5 : 1;
      const ps = (dim ? 0.007 : 0.017) * (hot ? 1.35 : 1) * (r.status === 'fell' && !dim ? pulse : 1);
      mk.pin.scale.set(ps, ps, 1);
    }
  }

  /** filtered-out workers: see-through model + grey ring (they never vanish) */
  _applyDim() {
    const v = this._view;
    if (!v) return;
    const on = ST.filterOn(this.filter);
    for (const r of this.rows) {
      const want = on && !ST.matches(r, this.filter);
      if (!!this._dimmed[r.j] !== want) this._dimWorker(r.j, want);
    }
  }

  _dimWorker(j, on) {
    const v = this._view;
    this._dimmed[j] = on;
    const root = v && v.actors && v.actors.hRoots[j];
    if (!root) return;
    const dimMat = (mat) => {
      const c = mat.clone();
      c.transparent = true; c.opacity = DIM_OPACITY * (mat.opacity ?? 1);
      this._dimMats.push(c);
      return c;
    };
    root.traverse((o) => {
      if (!o.isMesh || o.name === 'contact-shadow') return;
      const u = o.userData;
      if (on) {
        if (!u.ldDim) { u.ldOrig = o.material; u.ldDim = Array.isArray(o.material) ? o.material.map(dimMat) : dimMat(o.material); }
        o.material = u.ldDim;
      } else if (u.ldOrig) o.material = u.ldOrig;
    });
  }

  /** everyone back to the normal look; viewChanged: the old view's actors are gone, drop the clones */
  _undimAll(viewChanged = false) {
    if (!viewChanged) for (let j = 0; j < this._dimmed.length; j++) if (this._dimmed[j]) this._dimWorker(j, false);
    this._dimmed = [];
    if (viewChanged || !this.active) { for (const m of this._dimMats) m.dispose(); this._dimMats = []; this._forgetClones(); }
  }

  _forgetClones() {
    const v = this._view;
    if (!v || !v.actors) return;
    for (const root of v.actors.hRoots) root.traverse((o) => { if (o.userData && o.userData.ldDim) { if (o.userData.ldOrig) o.material = o.userData.ldOrig; delete o.userData.ldDim; delete o.userData.ldOrig; } });
  }

  // ------------------------------------------------------------------ DOM

  _css() {
    if (document.getElementById('px-lead-css')) return;
    const f = document.createElement('style'); f.id = 'px-lead-font';
    f.textContent = `@font-face{font-family:Inter;font-weight:100 900;font-display:swap;src:url(data:font/woff2;base64,${INTER_WOFF2}) format("woff2")}`;
    document.head.appendChild(f);
    const st = document.createElement('style'); st.id = 'px-lead-css'; st.textContent = LEAD_CSS;
    document.head.appendChild(st);
  }

  _build() {
    const ui = (this.ui = el('div', 'ld-ui'));
    // top left: brand + chips, headline, summary strip
    const top = (this.top = el('div', 'ld-top'));
    const bar = el('div', 'ld-glass ld-bar');
    bar.innerHTML = '<div class="ld-brand"><span class="ld-logo"></span><b>SafeFlow</b><span>Site lead · 3D site</span></div>'
      + '<span class="ld-chip" title="The site lead sees safety status only: no core temperature, heart rate or skin data (those stay on the worker\'s phone)"><i style="background:#2FE0B5"></i>Safety status only</span>';
    this.srcChip = bar.appendChild(el('span', 'ld-chip sim', '<i></i><span>Simulated crew</span>'));
    top.appendChild(bar);
    this.head = top.appendChild(el('div', 'ld-glass ld-head', '<i></i><b></b><span></span>'));
    this.headB = this.head.querySelector('b'); this.headS = this.head.querySelector('span');
    const kp = top.appendChild(el('div', 'ld-kpis'));
    this.kpis = {};
    for (const [key, label, st, c] of [['on_site', 'On site', 'all', '#8B8F98'], ['ok', 'OK', 'ok', ST.STATUS_HEX.ok], ['break', 'Need a break', 'break', ST.STATUS_HEX.break], ['fell', 'Fell down', 'fell', ST.STATUS_HEX.fell], ['close', 'Close calls', 'close', ST.STATUS_HEX.close]]) {
      const b = el('button', 'ld-glass ld-kpi', `<div class="k"><i></i>${label}</div><div class="v">0</div>`);
      b.style.setProperty('--c', c);
      b.title = st === 'all' ? 'Show everyone (clears every filter)' : `Show only: ${ST.STATUS_WORD[st]}`;
      b.dataset.k = key;
      b.addEventListener('click', () => { if (st === 'all') this.clearFilter(); else this.setFilter({ status: this.filter.status === st ? 'all' : st }); b.blur(); });
      kp.appendChild(b);
      this.kpis[key] = { b, v: b.querySelector('.v'), st };
    }
    ui.appendChild(top);

    // right column: filters, machines, buttons
    const col = (this.col = el('div', 'ld-col'));
    const fp = col.appendChild(el('div', 'ld-glass ld-panel ld-filters'));
    fp.innerHTML = '<h3>Filter <button type="button" class="ld-clear" title="Show everyone">Clear</button></h3>';
    fp.querySelector('.ld-clear').addEventListener('click', (e) => { this.clearFilter(); e.currentTarget.blur(); });
    this.chips = { status: {}, activity: {}, zone: {} };
    const grp = (label) => { const g = fp.appendChild(el('div', 'ld-grp')); g.appendChild(el('span', 'ld-gl', label)); return g.appendChild(el('div', 'ld-chips')); };
    const chip = (row, kind, key, label, c, sq = false) => {
      const b = el('button', 'ld-f', `<i${sq ? ' class="sq"' : ''}></i><span>${esc(label)}</span><b>0</b>`);
      b.type = 'button';
      if (c) b.style.setProperty('--c', c);
      b.addEventListener('click', () => {
        if (kind === 'status') this.setFilter({ status: this.filter.status === key && key !== 'all' ? 'all' : key });
        else this.setFilter({ [kind]: this.filter[kind] === key ? null : key });
        b.blur();
      });
      row.appendChild(b);
      this.chips[kind][key] = { b, n: b.querySelector('b') };
    };
    const rs = grp('Status');
    chip(rs, 'status', 'all', 'All', '#F4F5F7');
    for (const st of ['ok', 'break', 'fell', 'close']) chip(rs, 'status', st, ST.STATUS_WORD[st], ST.STATUS_HEX[st]);
    const ra = grp('Activity');
    for (const a of ST.ACTIVITIES) chip(ra, 'activity', a, ST.ACTIVITY_WORD[a], '#58A6FF', true);
    this.zoneRow = grp('Zone');
    this._chip = chip;
    this.mach = col.appendChild(el('div', 'ld-glass ld-panel ld-mach', '<h3>Machines <span>slow / stop for people</span></h3><div class="ld-mlist"></div>'));
    this.mlist = this.mach.querySelector('.ld-mlist');
    // the view buttons: bottom right, out of the column (always on screen, whatever the mode bar's height)
    const bb = (this.btns = el('div', 'ld-btns'));
    const bWhole = bb.appendChild(el('button', 'ld-btn', 'Whole site'));
    bWhole.type = 'button'; bWhole.title = 'Camera back to the whole site';
    bWhole.addEventListener('click', () => { this.unpin({ overview: false }); this.overview(); bWhole.blur(); });
    const bDev = bb.appendChild(el('button', 'ld-btn', 'Developer view'));
    bDev.type = 'button'; bDev.title = 'The full simulation HUD: UWB map, timeline, What if (L)';
    bDev.addEventListener('click', () => { this.toggle(false); bDev.blur(); });
    ui.appendChild(col);
    ui.appendChild(bb);

    // bottom left: legend
    const lg = (this.legend = el('div', 'ld-glass ld-legend'));
    lg.innerHTML = ['ok', 'break', 'fell', 'close'].map((k) => `<span><i class="ring" style="--c:${ST.STATUS_HEX[k]}"></i>${ST.STATUS_WORD[k]}</span>`).join('')
      + '<span><i class="ring dim"></i>Filtered out</span><span class="hint">Hover a worker · click to follow · Esc to let go</span>';
    ui.appendChild(lg);

    // the pinned card's leader line (card -> the worker's pin)
    const NS = 'http://www.w3.org/2000/svg';
    this.leader = ui.appendChild(document.createElementNS(NS, 'svg'));
    this.leader.setAttribute('class', 'ld-leader');
    this.leadLine = this.leader.appendChild(document.createElementNS(NS, 'line'));
    this.leadDot = this.leader.appendChild(document.createElementNS(NS, 'circle'));
    this.leadDot.setAttribute('r', '5');
    // the card
    this.card = ui.appendChild(el('div', 'ld-glass ld-card'));
    this.card.innerHTML = '<div class="c-head"><div class="c-av"></div><div class="c-name"><b></b><small></small></div><button type="button" class="c-x" title="Let go (Esc)">×</button></div><div class="c-grid"></div><div class="c-foot"></div>';
    this.cAv = this.card.querySelector('.c-av'); this.cName = this.card.querySelector('.c-name b'); this.cSub = this.card.querySelector('.c-name small');
    this.cGrid = this.card.querySelector('.c-grid'); this.cFoot = this.card.querySelector('.c-foot'); this.cX = this.card.querySelector('.c-x');
    this.cX.addEventListener('click', () => this.unpin());
    document.body.appendChild(ui);

    // the way in from the developer view: a toolbar button (construction site only, CSS)
    const tb = this.app.hud && this.app.hud.toolbarEl;
    if (tb) {
      const b = (this.btnEnter = el('button', 'ld-enter', 'Site lead view'));
      b.title = 'Site lead view: status rings, filters and hover cards on the whole site (L)';
      b.addEventListener('click', () => { this.toggle(true); b.blur(); });
      tb.insertBefore(b, tb.children[1] || null);
    }
  }

  _syncEnter() { if (this.btnEnter) this.btnEnter.classList.toggle('on', !!this.on); }

  _buildZoneChips(m) {
    const row = this.zoneRow;
    row.innerHTML = '';
    this.chips.zone = {};
    for (const z of [...this._zones, ST.OPEN_ZONE]) this._chip(row, 'zone', z.id, z.name, '#8B8F98', true);
    if (this.filter.zone && !this.chips.zone[this.filter.zone]) this.filter.zone = null;
  }

  _bind() {
    const cv = this.app.renderer.domElement;
    cv.addEventListener('pointermove', (e) => { if (!this.active) return; this._mouse = { x: e.clientX, y: e.clientY, dirty: true }; });
    cv.addEventListener('pointerleave', () => { this._mouse = null; if (this.active) { this.hover = -1; cv.style.cursor = ''; } });
    cv.addEventListener('pointerdown', (e) => { if (!this.active || e.button !== 0) return; this._down = { x: e.clientX, y: e.clientY, t: performance.now() }; this.hover = -1; });
    const up = (e) => {
      const d = this._down;
      this._down = null;
      if (!this.active || !d || e.button !== 0) return;
      if (Math.hypot(e.clientX - d.x, e.clientY - d.y) > 6 || performance.now() - d.t > 700) return;
      const j = this.pick(e.clientX, e.clientY);
      if (j >= 0) this.pin(j);
      else this.unpin();
      if (this._mouse) this._mouse.dirty = true;
    };
    cv.addEventListener('pointerup', up);
    cv.addEventListener('pointercancel', () => { this._down = null; });
  }

  /** the mode bar changes size in this view: re-measure --px-mode-bottom now (it does so itself every 1 s) */
  _measureBar() {
    try { const b = this.app.sandbox && this.app.sandbox.mode && this.app.sandbox.mode.bar; if (b && b.measure) b.measure(); } catch (_) { /* cosmetic */ }
  }

  _panels(s, m) {
    this._measureBar();
    const n = this.counts, f = this.filter;
    // headline
    const hl = ST.headline(this.rows, s, m);
    this.head.style.setProperty('--c', ST.STATUS_HEX[hl.status]);
    setCls(this.head, 'ld-glass ld-head' + (hl.status === 'fell' ? ' alarm' : ''));
    setText(this.headB, hl.text);
    setText(this.headS, hl.sub ? '· ' + hl.sub : '');
    // summary strip
    for (const [key, K] of Object.entries(this.kpis)) {
      setText(K.v, String(n[key] ?? 0));
      const hot = (key === 'break' || key === 'fell' || key === 'close') && n[key] > 0;
      setCls(K.b, 'ld-glass ld-kpi' + (hot ? ' hot' : '') + (f.status === K.st && K.st !== 'all' ? ' sel' : ''));
    }
    // chips
    const cnt = { status: { all: n.on_site, ok: n.ok, break: n.break, fell: n.fell, close: n.close }, activity: { walking: n.walking, working: n.working, resting: n.resting }, zone: n.zones };
    for (const kind of ['status', 'activity', 'zone']) {
      for (const [key, C] of Object.entries(this.chips[kind])) {
        const k = cnt[kind][key] || 0;
        setText(C.n, String(k));
        const on = kind === 'status' ? f.status === key : f[kind] === key;
        setCls(C.b, 'ld-f' + (on ? ' on' : '') + (!on && k === 0 && key !== 'all' ? ' zero' : ''));
      }
    }
    // source chip
    const sc = this._screen, li = this._liveIndex(m);
    let src = 'Simulated crew', cls = 'sim';
    if (sc.kind === 'live') {
      const dev = /from \S+/.test(String(sc.text || '')) ? this.liveDev() : null;
      const lr = li >= 0 ? this.rows.find((q) => q.j === li) : null;
      src = `${lr ? lr.name : 'One worker'} = live band${dev ? ' ' + dev : ''} · others simulated`; cls = 'live';
    } else if (sc.kind === 'live-run') { src = 'Live run · simulated crew'; cls = 'live'; }
    else if (sc.kind === 'replay') { src = 'Replay of a live run'; cls = 'replay'; }
    else if (this._liveAvail()) src = 'Simulated crew · press LIVE DATA for the real band';
    setCls(this.srcChip, 'ld-chip ' + cls);
    setText(this.srcChip.lastChild, src);
    // machines
    const mr = ST.machineRows(s, m, this.rows);
    const PILL = { GO: '#2FE0B5', SLOW: '#FF8A1F', STOP: '#FF3B4E', 'NO SHIELD': '#8B8F98' };
    setHtml(this.mlist, mr.map((q) => `<div class="ld-mrow"><b>${esc(q.name)}</b><span class="ld-pill" style="--c:${PILL[q.cmd] || '#8B8F98'}">${esc(q.cmd === 'GO' ? 'Working' : q.cmd)}</span>`
      + `<small>${esc(q.task)}${q.for ? ` · for ${esc(q.for.name)}${q.r != null ? `, ${Math.max(1, Math.round(q.r))} m` : ''}` : ''}</small></div>`).join(''));
    // the legend's height (the live drive card sits above it) and the view buttons' (the column ends above them)
    const lh = this.legend.getBoundingClientRect().height;
    if (lh > 0 && lh !== this._lh) { this._lh = lh; document.body.style.setProperty('--ld-legend-h', Math.round(lh) + 'px'); }
    // the machine list scrolls when the column is short (tall mode bar): a fade at its foot says so
    const ml = this.mlist;
    setCls(ml, 'ld-mlist' + (ml.scrollHeight > ml.clientHeight + 2 && ml.scrollTop + ml.clientHeight < ml.scrollHeight - 2 ? ' more' : ''));
    const bh = this.btns.getBoundingClientRect().height;
    if (bh > 0 && bh !== this._bh) { this._bh = bh; document.body.style.setProperty('--ld-btns-h', Math.round(bh) + 'px'); }
  }

  /** the hover / pinned card: content when it changes, position every frame */
  _card(force) {
    const j = this.pinned >= 0 ? this.pinned : this.hover;
    const r = this.active && j >= 0 ? this.rows.find((q) => q.j === j) : null;
    const C = this.card;
    if (!r) {
      if (C.classList.contains('on') || force) { C.classList.remove('on', 'pinned'); this._cardKey = ''; }
      this._leader(null);
      return;
    }
    const pinned = this.pinned === j;
    const key = [ST.cardLine(r), r.live, pinned, this.followOn].join('|');
    if (key !== this._cardKey || force) {
      this._cardKey = key;
      C.style.setProperty('--c', ST.STATUS_HEX[r.status]);
      setText(this.cAv, r.num != null ? String(r.num) : '?');
      setText(this.cName, r.name);
      setText(this.cSub, [r.role, r.live ? 'live band' : ''].filter(Boolean).join(' · '));
      const mt = r.machine ? ST.machineText(r.machine).replace(/^near /, '') : `none within ${ST.NEAR_M} m`;
      setHtml(this.cGrid, `<span>Status</span><b class="st">${esc(ST.STATUS_WORD[r.status])}</b>`
        + `<span>Activity</span><b>${esc(ST.ACTIVITY_WORD[r.activity])}</b>`
        + `<span>Zone</span><b>${esc(r.zoneName)}</b>`
        + `<span>Machine</span><b>${esc(mt)}</b>`);
      const src = r.live ? 'Live band: status and speed from the band · position simulated' : 'Simulated · safety status only';
      setText(this.cFoot, pinned ? `${src} · ${this.followOn ? 'following' : 'pinned'} · Esc to let go` : src);
      C.title = ST.cardLine(r);
      C.classList.add('on');
      C.classList.toggle('pinned', pinned);
    }
    const W = window.innerWidth, H = window.innerHeight;
    const cw = C.offsetWidth || 260, ch = C.offsetHeight || 140;
    const colL = this.col.getBoundingClientRect().left || W;
    const right = Math.min(W, colL) - 10;
    const tb = this.top.getBoundingClientRect();
    // the worker's pin on screen
    const mk = this.markers[j];
    const p = this._v.copy(mk ? mk.pin.position : this._v.set(r.x, 2, -r.y)).project(this.app.camera);
    const onScr = p.z > -1 && p.z < 1;
    const px = (p.x * 0.5 + 0.5) * W, py = (-p.y * 0.5 + 0.5) * H;
    let x, y;
    if (pinned) {
      // docked under the summary strip (left), a leader line to the worker: the card never sits on
      // the help-walk labels round the worker, and those labels keep off it (leadAvoid)
      x = tb.left || 12; y = (tb.bottom || 8) + 10;
      y = clamp(y, 8, Math.max(8, H - ch - 40));
    } else {
      // hover: next to the cursor, off the summary strip and the right column
      const ax = this._mouse ? this._mouse.x : px, ay = this._mouse ? this._mouse.y : py;
      x = ax + 18; y = ay - ch - 14;
      if (x + cw > right) x = ax - cw - 18;
      x = clamp(x, 8, Math.max(8, right - cw));
      const overTop = x < tb.right + 4 && x + cw > tb.left - 4;
      const minY = overTop && tb.height > 0 ? tb.bottom + 8 : 8;
      if (y < minY) y = Math.max(minY, ay + 22);
      y = clamp(y, minY, Math.max(minY, H - ch - 40));
    }
    const tr = `translate3d(${x.toFixed(0)}px, ${y.toFixed(0)}px, 0)`;
    if (C.__tr !== tr) { C.style.transform = tr; C.__tr = tr; }
    // leader line: from the card's nearest edge to the pin (pinned only, pin on screen and not under the card)
    if (pinned && onScr && !(px >= x && px <= x + cw && py >= y && py <= y + ch)) {
      const ex = clamp(px, x, x + cw), ey = clamp(py, y, y + ch);
      this._leader([ex, ey, px, py], ST.STATUS_HEX[r.status]);
    } else this._leader(null);
  }

  /** the pinned card's leader line [x1, y1, x2, y2] (CSS px) or null */
  _leader(seg, color) {
    const L = this.leader;
    if (!L) return;
    if (!seg) { if (L.__on) { L.style.display = 'none'; L.__on = false; } return; }
    if (!L.__on) { L.style.display = 'block'; L.__on = true; }
    const [x1, y1, x2, y2] = seg.map((q) => q.toFixed(0));
    const k = [x1, y1, x2, y2, color].join(',');
    if (L.__k === k) return;
    L.__k = k;
    const ln = this.leadLine;
    ln.setAttribute('x1', x1); ln.setAttribute('y1', y1); ln.setAttribute('x2', x2); ln.setAttribute('y2', y2);
    ln.setAttribute('stroke', color);
    this.leadDot.setAttribute('cx', x2); this.leadDot.setAttribute('cy', y2); this.leadDot.setAttribute('stroke', color);
  }
}
