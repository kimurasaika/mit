// timeline.js - read one proxsim export (data/<key>.js, DATA-SCHEMA.md) and give the state at any
// time t, plus the playback clock.
//
//   const tl = new Timeline(data);
//   const s = tl.sample(12.5);          // interpolated state (object reused between calls)
//   s.workers[j] = {x, y, facing, speed, fallen, falling, tagX, tagY, risk, kTotal, canSelfEvade,
//                   sprinting, dist, alert, alertCmd, health:{risk, psi, core, hr, state, alertness, fall}}
//   s.vehicles[i] = {x, y, heading, headingRate, v, cmd, cmdActive, Sp, ttc, ttcS (0.5 s mean),
//                    reasonIdx, swing, failsafe, rUsed (frame k, = the range the decision used),
//                    worst, dist, cooling, rx:[[x, y], ...] (world), dec (decision.js explain()),
//                    task / taskIdx (step), toolA / toolB / toolC, s (linear): the per-run columns
//                    appended to meta.cols.v (construction site), read BY NAME; null when absent}
//   s.frame = frames[k] (links, rr, est, reach, rings, sweep, map of frame k)
//   tl.pulses(t, life, fn)              // fn(tk, link) for every link measured in (t-life, t]
//   tl.vehiclePose(i, t, out)           // {x, y, heading, v} at any t (for deterministic particles)
//   const pb = new Playback(); pb.step(dtWall) ...
//   tl.append({frames, events, reasons, health})   // live runs: grow the timeline (same result as a
//                                                  // fresh Timeline of all the frames)
//
// Several falls (live drive runs): meta.workers[j].falls = [{t, duration, dir, dist, tag_down,
// t_clear}] (t_clear null = still down). sample() puts the episode active at t into spec.fall, so
// the actors reuse the single-fall animation; old data without `falls` is unchanged.
//
// Interpolation per DATA-SCHEMA.md: positions, speeds, S_p, swing linear; angles on the shortest
// arc; codes, flags, reason from frame k (step). The decision range r_used is also a step value
// (frame k) so the panel, the 3D range label and the reason string quote the same number.
// Everything is a pure function of t.

import { parseReasonList, explain } from './decision.js';

export const CMDS = ['GO', 'SLOW', 'STOP'];
export const RISKS = ['ok', 'caution', 'warning', 'danger', 'unknown'];
const TAU = Math.PI * 2;

export function wrapAngle(a) { return ((((a + Math.PI) % TAU) + TAU) % TAU) - Math.PI; }
export function lerpAngle(a, b, f) { return a + wrapAngle(b - a) * f; }
const lerp = (a, b, f) => a + (b - a) * f;
const lerpN = (a, b, f) => (a == null || b == null ? (f < 0.5 ? a : b) : a + (b - a) * f);

/**
 * The fall episode of a worker active at time t: the last one with ep.t <= t, or null when there
 * is none or that one was cleared (t_clear set and t >= t_clear).
 */
export function activeFall(falls, t) {
  if (!Array.isArray(falls)) return null;
  let ep = null;
  for (const f of falls) if (f && Number.isFinite(f.t) && f.t <= t + 1e-9 && (!ep || f.t >= ep.t)) ep = f;
  if (!ep) return null;
  if (ep.t_clear != null && t >= ep.t_clear) return null;
  return ep;
}

/** armband alert windows of data.band_events (story runs, BUILD-SPEC 4.5): kind -> [window s, cmd, who].
 *  who 'j' = the row's worker j (the hero for heat / OK prompts, the helper for help_buzz). */
export const BAND_ALERTS = { heat_warning: [1.6, 1], heat_danger: [2.4, 2], ok_prompt: [1.0, 2], help_buzz: [1.6, 2] };

/** per-worker [[t0, t1, cmd], ...] from data.band_events, or null when the run has none */
export function bandWindows(data, nW) {
  const rows = data && data.band_events;
  if (!Array.isArray(rows)) return null;
  const cols = (data.meta && data.meta.band_event_cols) || ['t', 'j', 'kind', 'a', 'b'];
  const it = cols.indexOf('t'), ij = cols.indexOf('j'), ik = cols.indexOf('kind');
  const out = Array.from({ length: nW }, () => []);
  for (const r of rows) {
    const a = r && BAND_ALERTS[r[ik]];
    const j = r ? r[ij] : -1;
    if (!a || !Number.isFinite(r[it]) || !(j >= 0 && j < nW)) continue;
    out[j].push([r[it], r[it] + a[0], a[1]]);
  }
  return out;
}

function bsearchT(rows, t) { // last row with rows[i][0] <= t (rows sorted by t), -1 if none
  let lo = 0, hi = rows.length - 1, r = -1;
  while (lo <= hi) {
    const m = (lo + hi) >> 1;
    if (rows[m][0] <= t + 1e-9) { r = m; lo = m + 1; } else hi = m - 1;
  }
  return r;
}

export class Timeline {
  constructor(data) {
    this.data = data;
    const m = (this.meta = data.meta);
    this.frames = data.frames;
    this.n = this.frames.length;
    this.t0 = m.t0 ?? 0.05;
    this.dt = m.frame_dt ?? 0.05;
    this.duration = m.duration ?? this.t0 + (this.n - 1) * this.dt;
    this.tEnd = this.t0 + (this.n - 1) * this.dt;
    this.nW = m.workers.length;
    this.nV = m.vehicles.length;
    this.events = data.events || [];
    this.reasons = data.reasons || [];
    this.healthRows = (data.health && data.health.workers) || [];
    this.bandWin = bandWindows(data, this.nW);   // story runs: armband alerts from band_events (G9)
    this.receivers = m.receivers || [];
    this.vehIndex = Object.fromEntries(m.vehicles.map((v, i) => [v.id, i]));
    // per-run vehicle columns after the fixed 13 (construction: task_idx, tool_a..c, s), by name
    const cv = (m.cols && m.cols.v) || [];
    const ci = (name) => { const i = cv.indexOf(name); return i >= 13 ? i : -1; };
    this.vCol = { task: ci('task_idx'), toolA: ci('tool_a'), toolB: ci('tool_b'), toolC: ci('tool_c'), s: ci('s') };
    this.taskNames = m.task_names || [];
    // windows in frames, so 10 Hz exports smooth over the same time as the 20 Hz farm ones
    this.ttcWin = Math.max(1, Math.round(0.5 / this.dt));
    this.rateHalf = Math.max(1, Math.round(0.15 / this.dt));
    this._parsed = new Map();
    this._precompute();
    this.state = this._makeState();
  }

  _precompute() {
    const n = this.n;
    // cumulative distance (worker body, vehicle odometer) -> deterministic gait phase / wheel spin
    this.wDist = [];
    for (let j = 0; j < this.nW; j++) this.wDist.push(new Float64Array(n));
    this.vDist = [];
    this.vRate = [];
    for (let i = 0; i < this.nV; i++) { this.vDist.push(new Float64Array(n)); this.vRate.push(new Float32Array(n)); }
    this._fillTables(0, n);
    this._firstStops();
  }

  /** wDist / vDist for frames [from, n) and vRate for every frame whose +-3 window reaches them */
  _fillTables(from, n) {
    const F = this.frames;
    for (let j = 0; j < this.nW; j++) {
      const d = this.wDist[j];
      for (let k = Math.max(1, from); k < n; k++) {
        const a = F[k - 1].w[j], b = F[k].w[j];
        d[k] = d[k - 1] + Math.hypot(b[0] - a[0], b[1] - a[1]);
      }
    }
    for (let i = 0; i < this.nV; i++) {
      const d = this.vDist[i], r = this.vRate[i];
      for (let k = Math.max(1, from); k < n; k++) {
        const a = F[k - 1].v[i], b = F[k].v[i];
        d[k] = d[k - 1] + 0.5 * (a[3] + b[3]) * this.dt;
      }
      const hw = this.rateHalf || 3;
      for (let k = Math.max(0, from - hw); k < n; k++) { // heading rate, centred over +-0.15 s (3 frames at 20 Hz)
        const k0 = Math.max(0, k - hw), k1 = Math.min(n - 1, k + hw);
        r[k] = k1 > k0 ? wrapAngle(F[k1].v[i][2] - F[k0].v[i][2]) / ((k1 - k0) * this.dt) : 0;
      }
    }
  }

  /** first STOP per vehicle (for the robot "cooling" state) */
  _firstStops() {
    this.firstStop = this.meta.vehicles.map((v) => {
      const e = this.events.find((ev) => ev[1] === v.id && ev[2] === 'STOP');
      return e ? e[0] : Infinity;
    });
  }

  /**
   * Live runs: append frames (and the new events / reasons / health rows) to this timeline. The
   * frames go into the same array as data.frames; indices of events and reasons stay valid
   * (append-only). health = [[j, row], ...]. Returns the number of frames added. The result equals
   * a fresh Timeline built from all the frames; `duration` (the planned length) is kept.
   */
  append({ frames = [], events = [], reasons = [], health = [] } = {}) {
    const nOld = this.n;
    for (const fr of frames) this.frames.push(fr);
    const n = this.frames.length;
    if (n > nOld) {
      const grow = (arr, Typed) => arr.map((a) => {
        if (a.length >= n) return a;
        const b = new Typed(Math.max(n, a.length * 2, 64));
        b.set(a);
        return b;
      });
      this.wDist = grow(this.wDist, Float64Array);
      this.vDist = grow(this.vDist, Float64Array);
      this.vRate = grow(this.vRate, Float32Array);
      this.n = n;
      this._fillTables(nOld, n);
      this.tEnd = this.t0 + (n - 1) * this.dt;
    }
    for (const e of events) this.events.push(e);
    for (const r of reasons) this.reasons.push(r);
    for (const h of health) {
      if (!Array.isArray(h) || !Array.isArray(h[1])) continue;
      const j = h[0];
      if (!this.healthRows[j]) this.healthRows[j] = [];
      this.healthRows[j].push(h[1]);
    }
    if (events.length) this._firstStops();
    return n - nOld;
  }

  _makeState() {
    const m = this.meta;
    return {
      t: 0, k: 0, f: 0, frame: this.frames[0],
      workers: m.workers.map((w, j) => ({ idx: j, id: w.id, spec: w, x: 0, y: 0, facing: 0, speed: 0, fallen: 0, falling: 0,
        fallT: 0, tagX: 0, tagY: 0, risk: 0, kTotal: 1, canSelfEvade: 1, sprinting: 0, dist: 0, alert: 0, alertCmd: 0,
        health: { risk: 'ok', psi: null, core: null, hr: null, state: 'working', alertness: null, fall: 0 } })),
      vehicles: m.vehicles.map((v, i) => ({ idx: i, id: v.id, kind: v.kind, spec: v, x: 0, y: 0, heading: 0, headingRate: 0,
        v: 0, cmd: 0, cmdActive: 0, Sp: 0, ttc: null, ttcS: null, reasonIdx: 0, dec: null, t: 0, swing: 0, failsafe: 0, rUsed: null, worst: -1,
        dist: 0, cooling: 0, rx: v.receivers.map(() => [0, 0]),
        task: null, taskIdx: null, toolA: null, toolB: null, toolC: null, s: null })),
    };
  }

  /** frame index k and fraction f for time t (clamped to the data) */
  locate(t) {
    // integer milliseconds: (9.15 - 0.05) / 0.05 is 181.99999999999997 in floating point, which
    // would put an exact event time one frame early (state behind the toast)
    const u = Math.round((t - this.t0) * 1e6) / Math.round(this.dt * 1e6);
    if (!(u > 0)) return [0, 0];
    if (u >= this.n - 1) return [this.n - 1, 0];
    const k = Math.floor(u + 1e-9);
    return [k, Math.max(0, u - k)];
  }

  /** parsed reasons of reason_idx (cached) */
  parsedReasons(idx) {
    let p = this._parsed.get(idx);
    if (!p) { p = parseReasonList(this.reasons[idx]); this._parsed.set(idx, p); }
    return p;
  }

  frameTime(k) { return this.t0 + k * this.dt; }

  sample(t) {
    const s = this.state;
    const [k, f] = this.locate(t);
    const k1 = Math.min(this.n - 1, k + 1);
    const A = this.frames[k], B = this.frames[k1];
    s.t = t; s.k = k; s.f = f; s.frame = A;
    for (let j = 0; j < this.nW; j++) {
      const a = A.w[j], b = B.w[j], w = s.workers[j];
      w.x = lerp(a[0], b[0], f); w.y = lerp(a[1], b[1], f);
      w.facing = lerpAngle(a[2], b[2], f);
      w.speed = lerp(a[3], b[3], f);
      w.fallen = a[4]; w.falling = a[5];
      w.tagX = lerp(a[6], b[6], f); w.tagY = lerp(a[7], b[7], f);
      w.risk = a[8]; w.kTotal = lerp(a[9], b[9], f); w.canSelfEvade = a[10]; w.sprinting = a[11];
      w.dist = lerp(this.wDist[j][k], this.wDist[j][k1], f);
      if (Array.isArray(w.spec.falls)) w.spec.fall = activeFall(w.spec.falls, t);
      const fall = w.spec.fall;
      w.fallT = fall && t >= fall.t ? Math.min(1, (t - fall.t) / (fall.duration || 0.8)) : 0;
      w.alert = 0; w.alertCmd = 0;
      // band-driven alerts (heat, OK prompt, HELP buzz); machine-driven ones below win if larger
      if (this.bandWin) for (const bw of this.bandWin[j]) if (t >= bw[0] - 1e-9 && t < bw[1]) { w.alert = 1; w.alertCmd = Math.max(w.alertCmd, bw[2]); }
      const rows = this.healthRows[j];
      if (rows && rows.length) {
        const r = rows[Math.max(0, bsearchT(rows, t))];
        const h = w.health;
        h.risk = r[1]; h.psi = r[2]; h.core = r[3]; h.hr = r[4]; h.state = r[5]; h.alertness = r[6]; h.fall = r[7];
      }
    }
    for (let i = 0; i < this.nV; i++) {
      const a = A.v[i], b = B.v[i], v = s.vehicles[i];
      v.x = lerp(a[0], b[0], f); v.y = lerp(a[1], b[1], f);
      v.heading = lerpAngle(a[2], b[2], f);
      v.v = lerp(a[3], b[3], f);
      v.cmd = a[4]; v.cmdActive = a[5];
      v.Sp = lerp(a[6], b[6], f);
      v.ttc = lerpN(a[7], b[7], f);
      // TTC for display: mean over the last 0.5 s of frames (raw TTC jumps frame to frame)
      let ts = 0, tn = 0;
      const tw = this.ttcWin;
      for (let q = Math.max(0, k - tw + 1); q <= k; q++) { const x = this.frames[q].v[i][7]; if (x != null) { ts += x; tn++; } }
      v.ttcS = tn >= Math.ceil(tw / 2) ? ts / tn : null;
      v.reasonIdx = a[8];
      v.swing = lerp(a[9], b[9], f);
      v.failsafe = a[10];
      v.rUsed = a[11];
      v.worst = a[12];
      v.dist = lerp(this.vDist[i][k], this.vDist[i][k1], f);
      v.headingRate = lerp(this.vRate[i][k], this.vRate[i][k1], f);
      const C = this.vCol;
      if (C.task >= 0) { v.taskIdx = a[C.task]; v.task = v.taskIdx == null ? null : this.taskNames[v.taskIdx] ?? null; }
      if (C.toolA >= 0) v.toolA = lerpN(a[C.toolA], b[C.toolA], f);
      if (C.toolB >= 0) v.toolB = lerpN(a[C.toolB], b[C.toolB], f);
      if (C.toolC >= 0) v.toolC = lerpN(a[C.toolC], b[C.toolC], f);
      if (C.s >= 0) v.s = lerpN(a[C.s], b[C.s], f);
      const c = Math.cos(v.heading), sn = Math.sin(v.heading);
      const rxs = v.spec.receivers;
      for (let r = 0; r < rxs.length; r++) {
        v.rx[r][0] = v.x + c * rxs[r].x - sn * rxs[r].y;
        v.rx[r][1] = v.y + sn * rxs[r].x + c * rxs[r].y;
      }
      // armband vibration: the machine's reported worker while it issues SLOW/STOP
      if (v.worst >= 0 && v.cmd >= 1 && s.workers[v.worst]) {
        const w = s.workers[v.worst];
        w.alert = 1; w.alertCmd = Math.max(w.alertCmd, v.cmd);
      }
      v.t = t;
      v.cooling = 0;
      if (v.kind === 'robot' && t >= this.firstStop[i] && v.v < 0.08 && this.nW) {
        let dmin = Infinity;
        for (const w of s.workers) dmin = Math.min(dmin, Math.hypot(w.x - v.x, w.y - v.y));
        if (dmin < 9) v.cooling = 1;
      }
    }
    for (const v of s.vehicles) v.dec = explain(v, this);
    return s;
  }

  /** pose of vehicle i at time t without touching the shared state */
  vehiclePose(i, t, out = {}) {
    const [k, f] = this.locate(t);
    const a = this.frames[k].v[i], b = this.frames[Math.min(this.n - 1, k + 1)].v[i];
    out.x = lerp(a[0], b[0], f); out.y = lerp(a[1], b[1], f);
    out.heading = lerpAngle(a[2], b[2], f); out.v = lerp(a[3], b[3], f);
    out.cmd = a[4];
    return out;
  }

  /** acceleration-ish throttle 0..1 of vehicle i at t (for exhaust density) */
  throttle(i, t) {
    const p0 = this.vehiclePose(i, t - 0.3, {}), p1 = this.vehiclePose(i, t + 0.3, {});
    const acc = (p1.v - p0.v) / 0.6;
    const vc = this.meta.vehicles[i].v_cruise || 3;
    return Math.max(0, Math.min(1, 0.35 + 0.4 * (p1.v / vc) + 0.5 * Math.max(0, acc)));
  }

  /** call fn(tk, link, k) for every measured link with tk in (t - life, t] (links start at t_k) */
  pulses(t, life, fn) {
    const [k] = this.locate(t);
    for (let i = k; i >= 0; i--) {
      const tk = this.frameTime(i);
      if (tk > t + 1e-9) continue;
      if (t - tk >= life) break;
      const L = this.frames[i].links;
      if (L) for (const l of L) fn(tk, l, i);
    }
  }

  /** receiver-to-receiver ranges (map runs) within the window */
  rrPulses(t, life, fn) {
    const [k] = this.locate(t);
    for (let i = k; i >= 0; i--) {
      const tk = this.frameTime(i);
      if (t - tk >= life) break;
      const L = this.frames[i].rr;
      if (L) for (const l of L) fn(tk, l, i);
    }
  }

  /** world position [x, y] of receiver rxIdx at the sampled state */
  receiverWorld(rxIdx, s = this.state) {
    const r = this.receivers[rxIdx];
    if (!r) return null;
    if (r.vehicle < 0) return [r.x, r.y];
    const v = s.vehicles[r.vehicle];
    const local = v.spec.receivers.findIndex((q) => q.idx === rxIdx);
    return local >= 0 ? v.rx[local] : [v.x, v.y];
  }

  /** decision events [{t, vehicle, cmd, reason}] */
  eventList() {
    return this.events.map((e) => ({ t: e[0], vehicle: e[1], cmd: e[2], reason: e[3], reasonIdx: e[4] }));
  }

  /** last event of `vehicleId` at or before t */
  lastEvent(t, vehicleId) {
    let r = null;
    for (const e of this.events) { if (e[0] > t + 1e-9) break; if (!vehicleId || e[1] === vehicleId) r = e; }
    return r;
  }

  reasonText(idx) {
    const r = this.reasons[idx];
    return Array.isArray(r) ? r : r ? [String(r)] : [];
  }

  /** points of the worker's true track (every `step` frames) for footpaths / crop clearing */
  workerTrack(j, step = 5) {
    const out = [];
    for (let k = 0; k < this.n; k += step) out.push([this.frames[k].w[j][0], this.frames[k].w[j][1]]);
    const last = this.frames[this.n - 1].w[j];
    out.push([last[0], last[1]]);
    return out;
  }
}

/** Playback clock: play / pause / speed / seek / loop inside [tMin, tMax]. Wall-clock driven. */
export class Playback {
  constructor() {
    this.t = 0; this.tMin = 0; this.tMax = 30; this.playing = true; this.speed = 1; this.loop = true;
    this.hold = 1.5; // seconds to hold the last frame before looping
    this._held = 0;
  }
  setRange(tMin, tMax) { this.tMin = tMin; this.tMax = tMax; this.t = Math.min(Math.max(this.t, tMin), tMax); }
  seek(t) { this.t = Math.min(Math.max(t, this.tMin), this.tMax); this._held = 0; }
  step(dtWall) {
    if (!this.playing) return this.t;
    const dt = Math.min(dtWall, 0.1) * this.speed;
    if (this.t >= this.tMax - 1e-6) {
      this._held += dtWall;
      if (this.loop && this._held > this.hold) { this.t = this.tMin; this._held = 0; }
      return this.t;
    }
    this.t = Math.min(this.tMax, this.t + dt);
    return this.t;
  }
}
