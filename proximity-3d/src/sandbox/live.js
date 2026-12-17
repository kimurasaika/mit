// live.js - the LIVE 3D view of a running live hub run ("Drive with band (live)"). One poll,
// POST /api/hub/live_frames every LIVE_FRAMES_MS, carries the drive control up (ctrl: direction,
// mode, manual speed, fall test) and the new 20 Hz frames down (tools/server.py builds them per
// sim tick from proxsim's own truth and decisions, DATA-SCHEMA.md "Live runs"). The first batch
// with the header becomes a normal run dict (app.loadRun once); later batches are appended to its
// Timeline (timeline.js append), so the actors, rings, pulses and HUD run unchanged. Playback runs
// LIVE_LAG_S behind the newest frame (no loop) so it can interpolate. At the end the existing
// live_result replay takes over (onDone).
// Construction drive (scenario_meta.theme 'construction'): the site on screen is kept
// (loadRun keepSiteLayout) and the big site map is off while live (the live frames carry no map
// rows; the small map stays); the big-map state comes back when the view stops. frames[k].assist
// (the help walk) rides along in the raw frames.
//
//   const lv = new LiveView({app, post, panel, overlay, keys, getCtrl, onDone, onStatus, applyVariants});
//   lv.start({workerIndex, mode, follow, drive: true});  lv.kick();  lv.stop();
//
// Pure parts (node-tested): buildLiveDict, nextCursor, emptyCursor, fallsByWorker, applyFalls.
// No three.js import. Simulation only. Not safety-certified.

export const LIVE_FRAMES_MS = 150;    // poll period (ctrl up, frames down)
export const LIVE_LAG_S = 0.4;        // render this far behind the newest frame
export const LIVE_BEHIND_S = 2;       // further behind (throttled tab): jump to the edge
export const LIVE_FRAMES_MAX = 400;   // server page size: a full page means "poll again at once"
export const LIVE_KICK_MIN_MS = 50;   // an early poll (key / pad change) waits at least this long
const MARKS_EVERY_MS = 1000;          // HUD timeline markers refresh at most 1/s

/** a run dict / meta of the construction site (scenario_meta.theme) */
export function isSiteMeta(meta) {
  return ((meta && meta.scenario_meta) || {}).theme === 'construction';
}

/** cursors of a fresh poll (frames, events, reasons, health from 0; header wanted) */
export function emptyCursor() {
  return { run_id: null, since: 0, events_from: 0, reasons_from: 0, health_from: 0, meta: true };
}

/**
 * Cursors after a reply. A run_id change (the server started another live run) resets every
 * cursor and asks for the header again (reset: true; the reply's data belongs to the old cursors
 * and must be dropped).
 */
export function nextCursor(cur, resp) {
  if (!resp || resp.none) return { ...cur };
  if (cur.run_id != null && resp.run_id != null && resp.run_id !== cur.run_id) return { ...emptyCursor(), run_id: resp.run_id, reset: true };
  const n = (a) => (Array.isArray(a) ? a.length : 0);
  const at = (v, d) => (Number.isInteger(v) ? v : d);
  return {
    run_id: resp.run_id ?? cur.run_id,
    since: at(resp.k0, cur.since) + n(resp.frames),
    events_from: at(resp.events_from, cur.events_from) + n(resp.events),
    reasons_from: at(resp.reasons_from, cur.reasons_from) + n(resp.reasons),
    health_from: at(resp.health_from, cur.health_from) + n(resp.health),
    meta: !!cur.meta && !resp.meta,
  };
}

/** live_frames falls [{worker, t, duration, dir, dist, tag_down, t_clear, source}] -> per worker */
export function fallsByWorker(falls, nW) {
  const out = Array.from({ length: nW }, () => []);
  for (const f of falls || []) {
    if (!f || !Number.isInteger(f.worker) || !out[f.worker] || !Number.isFinite(f.t)) continue;
    out[f.worker].push({ t: f.t, duration: f.duration ?? 0.8, dir: f.dir, dist: f.dist ?? 0, tag_down: !!f.tag_down, t_clear: f.t_clear ?? null });
  }
  return out;
}

/**
 * Copy the reply's fall episodes into meta.workers[j].falls (in place: the timeline state's
 * spec IS meta.workers[j]). Only workers that have a `falls` list (drive runs: the driven one) or
 * an episode get one, so a scripted fall of another worker keeps its meta.fall.
 */
export function applyFalls(meta, falls) {
  if (!meta || !Array.isArray(meta.workers) || !Array.isArray(falls)) return false;
  const per = fallsByWorker(falls, meta.workers.length);
  let changed = false;
  meta.workers.forEach((w, j) => {
    if (!per[j].length && !Array.isArray(w.falls)) return;
    const a = JSON.stringify(w.falls || []), b = JSON.stringify(per[j]);
    if (a !== b) { w.falls = per[j]; changed = true; }
  });
  return changed;
}

/** first live_frames reply (meta + frames) -> a run dict for app.loadRun (DATA-SCHEMA.md) */
export function buildLiveDict(resp, frames) {
  const meta = resp.meta;
  const nW = meta.workers.length;
  const workers = Array.from({ length: nW }, () => []);
  for (const h of resp.health || []) if (Array.isArray(h) && workers[h[0]] && Array.isArray(h[1])) workers[h[0]].push(h[1]);
  const d = {
    meta, metrics: resp.metrics || {}, frames,
    events: (resp.events || []).slice(), reasons: (resp.reasons || []).slice(),
    health: { cols: resp.health_cols || ['t', 'risk', 'psi', 'core', 'hr', 'state', 'alertness', 'fall'], workers },
    actuator_events: [],
  };
  applyFalls(meta, resp.falls);
  return d;
}

/**
 * Drives one live view. post(path, body, ms) -> {ok, status, json} (index.js getJson wrapper).
 * getCtrl() -> {dir, mode, speed, fall_test} (drive runs only). onDone(status, {none}) when the
 * run ended (the caller loads live_result) or the server has no live run any more (none).
 */
export class LiveView {
  constructor(o = {}) {
    this.o = o;
    this.app = o.app;
    this.active = false;
    this.loaded = false;
    this.cur = emptyCursor();
    this.timer = 0;
    this.inflight = false;
    this.pending = false;
    this.lastPost = 0;
    this.fails = 0;
    this.dict = null;
    this.tl = null;
    this.saved = null;
    this.mapBig = null;                 // the big site map state before a construction live view
    this._evN = 0;
    this._marksAt = 0;
    this.now = o.now || (() => (typeof performance !== 'undefined' ? performance.now() : Date.now()));
    this.setT = o.setTimeout || ((f, ms) => setTimeout(f, ms));
    this.clearT = o.clearTimeout || ((h) => clearTimeout(h));
  }

  /** start polling; drive: send ctrl and show the drive UI (overlay, keys, body class) */
  start({ workerIndex = 0, mode = 'keys', follow = false, drive = true } = {}) {
    this.stop({ quiet: true });
    this.active = true;
    this.loaded = false;
    this.dict = null; this.tl = null;
    this.cur = emptyCursor();
    this.workerIndex = workerIndex | 0;
    this.follow = !!follow;
    this.drive = !!drive;
    this.fails = 0;
    this._evN = 0;
    if (this.drive) {
      if (typeof document !== 'undefined' && document.body && document.body.classList) document.body.classList.add('sbx-drive');
      if (this.o.overlay) this.o.overlay.show(mode);
      if (this.o.keys) this.o.keys.install();
      // a focused button / select would take Space and the arrows
      if (typeof document !== 'undefined' && document.activeElement && typeof document.activeElement.blur === 'function') document.activeElement.blur();
    }
    this._schedule(0);
  }

  /** stop polling and undo the drive UI (the run itself is cancelled by the caller) */
  stop({ quiet = false } = {}) {
    const was = this.active;
    this.active = false;
    if (this.timer) { this.clearT(this.timer); this.timer = 0; }
    this.pending = false;
    if (this.saved && this.app && this.app.playback) {
      this.app.playback.loop = this.saved.loop;
      this.app.playback.speed = this.saved.speed;
    }
    this.saved = null;
    this._restoreMap();
    if (this.o.keys) this.o.keys.uninstall();
    if (this.o.overlay) this.o.overlay.hide();
    if (typeof document !== 'undefined' && document.body && document.body.classList) document.body.classList.remove('sbx-drive');
    return was && !quiet;
  }

  /** poll early (a key / pad / control change), at least LIVE_KICK_MIN_MS after the last post */
  kick() {
    if (!this.active) return;
    if (this.inflight) { this.pending = true; return; }
    const wait = Math.max(0, LIVE_KICK_MIN_MS - (this.now() - this.lastPost));
    this._schedule(wait);
  }

  _schedule(ms) {
    if (!this.active) return;
    if (this.timer) this.clearT(this.timer);
    this.timer = this.setT(() => { this.timer = 0; this._poll(); }, ms);
  }

  _body() {
    const c = this.cur;
    const b = { since: c.since, events_from: c.events_from, reasons_from: c.reasons_from, health_from: c.health_from, meta: !!c.meta };
    if (this.drive && this.o.getCtrl) {
      try { const ctl = this.o.getCtrl(); if (ctl) b.ctrl = ctl; } catch (e) { console.warn('[live] ctrl:', e && e.message); }
    }
    return b;
  }

  async _poll() {
    if (!this.active || this.inflight) return;
    this.inflight = true;
    this.pending = false;
    const t0 = this.now();
    this.lastPost = t0;
    let again = LIVE_FRAMES_MS;
    try {
      const r = await this.o.post('/api/hub/live_frames', this._body(), 4000);
      if (!this.active) return;
      if (!r.ok) {
        this.fails++;
        const err = (r.json && r.json.error) || 'HTTP ' + r.status;
        if (r.status === 409 && this.drive) this.drive = false;            // not a drive run: frames only
        if (this.o.onStatus) this.o.onStatus(null, `Live view: ${err}${this.fails > 1 ? ' (retrying)' : ''}`);
      } else {
        this.fails = 0;
        again = this._apply(r.json);
      }
    } catch (e) {
      this.fails++;
      if (this.active && this.o.onStatus) this.o.onStatus(null, `Live view: the server does not answer (${e && e.name === 'AbortError' ? 'timed out' : e && e.message}), retrying…`);
    } finally {
      this.inflight = false;
    }
    if (!this.active || again == null) return;
    const spent = this.now() - t0;
    this._schedule(this.pending ? Math.max(0, LIVE_KICK_MIN_MS - spent) : Math.max(0, again - spent));
  }

  /** one reply -> view; returns the delay to the next poll, or null when the view ended */
  _apply(resp) {
    const o = this.o;
    if (!resp || resp.none) { this._finish(null, true); return null; }
    if (this.cur.run_id != null && resp.run_id != null && resp.run_id !== this.cur.run_id) {
      this.cur = nextCursor(this.cur, resp);                                // another run: start over
      this.loaded = false;
      return 0;
    }
    if (resp.status) {
      if (o.panel) o.panel.setLiveStatus(resp.status);
      if (o.onStatus) o.onStatus(resp.status);
    }
    if (o.overlay && this.drive) o.overlay.update(resp.drive || null, resp.status || null);
    const frames = Array.isArray(resp.frames) ? resp.frames : [];
    if (!this.loaded) {
      if (!resp.meta || !frames.length) {
        if (resp.run_id != null) this.cur.run_id = resp.run_id;
        if (this._ended(resp)) { this._finish(resp.status); return null; }
        return LIVE_FRAMES_MS;
      }
      this._load(resp, frames);
    } else this._append(resp, frames);
    this.cur = nextCursor(this.cur, resp);
    if (this._ended(resp)) { this._finish(resp.status); return null; }
    return frames.length >= LIVE_FRAMES_MAX ? 0 : LIVE_FRAMES_MS;
  }

  /** the server says done only once every frame was handed out; an old reply without it: status */
  _ended(resp) { return resp.done != null ? !!resp.done : !!(resp.status && resp.status.done && !resp.status.running); }

  /** the big site map back as it was before the construction live view (not in a presentation) */
  _restoreMap() {
    if (this.mapBig == null) return;
    const app = this.app, on = this.mapBig;
    this.mapBig = null;
    if (app && app.hud && typeof app.hud.setMapBig === 'function' && !(app.director && app.director.active)) app.hud.setMapBig(on);
  }

  _load(resp, frames) {
    const app = this.app;
    const d = (this.dict = buildLiveDict(resp, frames.slice()));
    if (this.o.applyVariants) try { this.o.applyVariants(d); } catch (_) { /* model variants are cosmetic */ }
    if (app.director && app.director.active) app.director.stop();
    const site = isSiteMeta(d.meta);
    app.loadRun(d, 'sandbox', site ? { live: true, keepSiteLayout: true } : { live: true });
    // construction: no big site map while live (no map rows in live frames); the state the scene
    // had (its defaults or the user's choice) is restored by stop()
    if (site && app.hud && typeof app.hud.setMapBig === 'function') {
      if (this.mapBig == null) this.mapBig = !!app.hud.mapBig;
      app.hud.setMapBig(false);
    }
    const v = app.views && app.views[0];
    this.tl = v ? v.timeline : null;
    if (v) v.focusW = Math.min(this.workerIndex, d.meta.workers.length - 1);
    const pb = app.playback;
    if (pb && !this.saved) this.saved = { loop: pb.loop, speed: pb.speed };
    app.deterministic = false;
    if (pb) { pb.loop = false; pb.speed = 1; pb.playing = true; }
    if (this.follow && app.setCam) app.setCam('follow');
    this.loaded = true;
    this._evN = this.tl ? this.tl.events.length : 0;
    this._edge(true);
  }

  _append(resp, frames) {
    const app = this.app;
    const v = app.views && app.views[0];
    const onView = !!(v && v.data === this.dict);
    // the scene was rebuilt from the same dict (model variant change): continue on its timeline
    if (onView && v.timeline !== this.tl) this.tl = v.timeline;
    if (!this.tl) return;
    // never append a frame twice (k0 is min(since, n) on the server)
    const skip = Math.max(0, this.tl.n - (Number.isInteger(resp.k0) ? resp.k0 : this.tl.n));
    this.tl.append({ frames: skip ? frames.slice(skip) : frames, events: resp.events || [], reasons: resp.reasons || [], health: resp.health || [] });
    applyFalls(this.dict.meta, resp.falls);
    if (!onView) return;
    v.focusW = Math.min(this.workerIndex, this.dict.meta.workers.length - 1);
    this._edge(false);
    const nE = this.tl.events.length;
    const now = this.now();
    if (nE !== this._evN && now - this._marksAt >= MARKS_EVERY_MS && app.hud && app.hud.refreshEvents) {
      this._evN = nE; this._marksAt = now;
      try { app.hud.refreshEvents(v); } catch (_) { /* markers are cosmetic */ }
    }
  }

  /** playback range = [0, newest - LIVE_LAG_S]; jump to the edge when far behind (throttled tab) */
  _edge(first) {
    const pb = this.app.playback, tl = this.tl;
    if (!pb || !tl) return;
    const tMax = Math.max(tl.t0, tl.tEnd - LIVE_LAG_S);
    pb.setRange(0, tMax);
    pb.playing = true;
    this.app.deterministic = false;
    if (first || pb.t < tMax - LIVE_BEHIND_S) pb.seek(tMax);
  }

  _finish(status, none = false) {
    this.stop({ quiet: true });
    if (this.o.onDone) this.o.onDone(status || { done: true }, { none });
  }
}
