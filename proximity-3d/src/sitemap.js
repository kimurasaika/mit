// sitemap.js - the construction site's UWB map (SPEC 10.2-10.4), built only from proxsim's exported
// estimates (meta.sitemap: the SiteMapper cells, landmarks, close calls, series; frames[k].map: the
// map builder's estimates). The 3D view is the simulated site (truth); this map is what UWB knows.
// Simulated truth appears only in the Truth overlay and the labelled error line.
//
//   const sd = new SiteMapData(meta)          // query view of meta.sitemap (null-safe helpers)
//   sd.visibleCount(t) / sd.mappedArea(t) / sd.seriesAt(t) / sd.landmarkState(i, t, frame)
//   const L = new SiteMapLayer(sd)            // 3D: one InstancedMesh of 0.92 m ground quads
//   L.setTime(t)                              // pure function of t (instanceCount + uTime)
//   const P = new SiteMapPanel(sd, meta)      // 2D canvas panel
//   P.draw(canvas, { s, t, big, truth, px })  // per frame; the cell layer is cached offscreen
//   encounters(data) -> { e1, e2, e3, firstLocated }   (SPEC 4.1 / 6.6, times from the data)
//
// Site border: the panel draws the outline through the surveyed corner anchors
// (scenario_meta.site.border_anchors, positions from meta.anchors; surveyed = known to the
// estimator, so drawing them is not truth), labelled SM_TEXT.border.
//
// Cells: [ix, iy, layer (0 walk, 1 drive, 2 shared), t1, t8, t40] (time the cell reached 1 / 8 / 40
// gated samples; null = never), sorted by t1. A cell is drawn from t1 on, brighter at t8 / t40.

import * as THREE from '../vendor/three.module.min.js';

export const SM = {
  walk: '#22d3ee', drive: '#f59e0b', drivePanel: '#b45309', shared: '#ef4444', surveyed: '#c084fc',
  searching: '#e879f9', located: '#22c55e', slow: '#f59e0b', stop: '#ef4444', bg: '#0f1a14',
  privacy: 'rgba(148,163,184,0.25)',
};
export const SM_TEXT = {
  header: 'Site map from UWB', sub: 'armband ranges only · no GPS · no drawings',
  big: 'Big map (M)', close: 'Close map (M)', truth: 'Truth (T)',
  truthTip: "Show the simulator's ground truth. A real system never has it.",
  empty: 'The map starts empty. It grows where tagged people and machines move.',
  crewTitle: 'Mapped area over time: 4, 8, 16 armbands', crewNote: 'Same site, same seed. More walkers map more, sooner.',
  legend: ['walked (estimate)', 'machine route (estimate)', 'shared by people and machines', 'surveyed anchor', 'site border (surveyed corners)', 'anchor located by the crew', 'anchor not located yet', 'close call'],
  border: 'Site border (surveyed corners)',
  privacy: 'Camp (not mapped)', foot: 'Gaps mean nobody walked there. Walls are not detected. Simulation only.',
};
const WALK_A = [0.22, 0.34, 0.48];
const INF = 1e9;
const num = (v) => (v == null || !Number.isFinite(+v) ? INF : +v);
const colIdx = (cols, name, dflt) => { const i = (cols || []).indexOf(name); return i >= 0 ? i : dflt; };

/** count of a sorted Float64Array <= t */
function countLE(arr, t) {
  let lo = 0, hi = arr.length;
  while (lo < hi) { const m = (lo + hi) >> 1; if (arr[m] <= t + 1e-9) lo = m + 1; else hi = m; }
  return lo;
}

/** short machine id for the map: backhoe-1 -> BH1, crane-1 -> CR1, tractor-2 -> T2 */
export function shortMachine(v) {
  const n = (String(v.id).match(/(\d+)$/) || ['', ''])[1];
  const p = v.kind === 'backhoe_loader' ? 'BH' : v.kind === 'wrecking_crane' ? 'CR' : /^tractor/.test(v.kind || '') ? 'T' : String(v.id).slice(0, 2).toUpperCase();
  return p + n;
}

// ------------------------------------------------------------------ data view

export class SiteMapData {
  constructor(meta) {
    const sm = meta.sitemap;
    this.meta = meta;
    this.ok = !!sm;
    if (!sm) return;
    this.sm = sm;
    this.cell = sm.cell || 1;
    this.x0 = sm.x0 ?? 0; this.y0 = sm.y0 ?? 0; this.nx = sm.nx || 1; this.ny = sm.ny || 1;
    this.gate = sm.gate_2sigma ?? 1.5;
    this.privacy = sm.privacy || ((meta.scenario_meta || {}).site || {}).privacy || [];
    // cells, sorted by t1 (stable)
    const C = sm.cols || ['ix', 'iy', 'layer', 't1', 't8', 't40'];
    const ci = { ix: colIdx(C, 'ix', 0), iy: colIdx(C, 'iy', 1), L: colIdx(C, 'layer', 2), t1: colIdx(C, 't1', 3), t8: colIdx(C, 't8', 4), t40: colIdx(C, 't40', 5) };
    const rows = (sm.cells || []).map((r, i) => ({ i, ix: r[ci.ix], iy: r[ci.iy], L: r[ci.L] | 0, t1: num(r[ci.t1]), t8: num(r[ci.t8]), t40: num(r[ci.t40]) }));
    rows.sort((a, b) => a.t1 - b.t1 || a.i - b.i);
    this.cells = rows;
    this.t1 = Float64Array.from(rows.map((r) => r.t1));
    // mapped area: distinct cells of the walk / drive layers by first time
    const first = new Map();
    for (const r of rows) if (r.L < 2 && r.t1 < INF) { const k = r.ix + ',' + r.iy; if (!first.has(k) || first.get(k) > r.t1) first.set(k, r.t1); }
    this.unionT = Float64Array.from([...first.values()].sort((a, b) => a - b));
    this.layerT = [0, 1, 2].map((L) => Float64Array.from(rows.filter((r) => r.L === L && r.t1 < INF).map((r) => r.t1)));
    // landmarks (anchors): true mounts from meta.anchors (3D truth), estimate rows from frames[k].map
    const LC = sm.landmarks_cols || ['id', 'known', 't_seen', 't_located', 'two_sigma_final', 'err_vs_truth'];
    const li = (n, d) => colIdx(LC, n, d);
    const unknown = new Set(meta.anchors_unknown || []);
    const anchors = new Map((meta.anchors || []).map((a) => [a[0], a]));
    const lmRows = sm.landmarks || (meta.anchors || []).map((a) => [a[0], !unknown.has(a[0]), 0, 0, 0, 0]);
    // optional provenance columns (newer exports): t_heard (first range from any tag) and how many
    // accepted ranges came from walking / standing armbands and machine tags
    const opt = (r, n) => { const i = colIdx(LC, n, -1); return i >= 0 && r[i] != null ? r[i] : null; };
    this.landmarks = lmRows.map((r) => {
      const id = r[li('id', 0)], a = anchors.get(id);
      const known = !!r[li('known', 1)] && !unknown.has(id);
      const th = opt(r, 't_heard');
      return { id, known, tSeen: known ? 0 : num(r[li('t_seen', 2)]), tLocated: known ? 0 : num(r[li('t_located', 3)]), s2Final: r[li('two_sigma_final', 4)], err: r[li('err_vs_truth', 5)], x: a ? a[1] : null, y: a ? a[2] : null,
        tHeard: known || th == null ? null : num(th), nWalk: opt(r, 'n_walk'), nStand: opt(r, 'n_stand'), nMachine: opt(r, 'n_machine') };
    });
    this.nUnknown = this.landmarks.filter((l) => !l.known).length;
    // site border through the surveyed corner anchors (null unless every corner is a surveyed anchor)
    const bIds = ((meta.scenario_meta || {}).site || {}).border_anchors || [];
    const bPts = bIds.map((id) => this.landmarks.find((l) => l.id === id)).filter((l) => l && l.known && l.x != null).map((l) => [l.x, l.y]);
    this.border = bPts.length >= 3 && bPts.length === bIds.length ? bPts : null;
    this.locatedT = Float64Array.from(this.landmarks.filter((l) => !l.known && l.tLocated < INF).map((l) => l.tLocated).sort((a, b) => a - b));
    // map node index -> role
    const nodes = meta.map_nodes || [];
    const wIdx = new Map(meta.workers.map((w, j) => [w.id, j])), vIdx = new Map(meta.vehicles.map((v, i) => [v.id, i])), lIdx = new Map(this.landmarks.map((l, i) => [l.id, i]));
    this.node = nodes.map((id) => (wIdx.has(id) ? { kind: 'w', i: wIdx.get(id) } : vIdx.has(id) ? { kind: 'v', i: vIdx.get(id) } : lIdx.has(id) ? { kind: 'l', i: lIdx.get(id) } : { kind: '?', i: -1 }));
    // close calls
    const EC = sm.events_cols || ['t', 'v_idx', 'w_idx', 'cmd_idx', 'x', 'y'];
    const ei = (n, d) => colIdx(EC, n, d);
    this.events = (sm.events || []).map((r) => ({ t: +r[ei('t', 0)], v: r[ei('v_idx', 1)], w: r[ei('w_idx', 2)], cmd: r[ei('cmd_idx', 3)], x: r[ei('x', 4)], y: r[ei('y', 5)] })).sort((a, b) => a.t - b.t);
    // 1 Hz series (by column name)
    const SC = sm.series_cols || [];
    this.sCol = Object.fromEntries(SC.map((n, i) => [n, i]));
    this.series = sm.series || [];
    // truth cells (scoring overlay only)
    const TC = sm.truth_cols || ['ix', 'iy', 't1'];
    this.truth = (sm.truth_walk || []).map((r) => ({ ix: r[colIdx(TC, 'ix', 0)], iy: r[colIdx(TC, 'iy', 1)], t1: num(r[colIdx(TC, 't1', 2)]) })).sort((a, b) => a.t1 - b.t1);
    this.truthT = Float64Array.from(this.truth.map((r) => r.t1));
    this.byCrew = sm.by_crew || null;
  }

  /** instances drawn at t (= cells with t1 <= t, every layer) */
  visibleCount(t) { return this.ok ? countLE(this.t1, t) : 0; }
  /** cells of one layer with t1 <= t */
  layerCount(L, t) { return this.ok ? countLE(this.layerT[L], t) : 0; }
  /** mapped area at t (m²): distinct walk / drive cells */
  mappedArea(t) { return this.ok ? countLE(this.unionT, t) * this.cell * this.cell : 0; }
  /** crowd anchors located by t */
  locatedCount(t) { return this.ok ? countLE(this.locatedT, t) : 0; }
  /** the series row in force at t (1 Hz), or null before the first */
  seriesAt(t) {
    let r = null;
    for (const q of this.series) { if (q[0] > t + 1e-9) break; r = q; }
    return r;
  }
  seriesVal(row, name) { const i = this.sCol[name]; return row && i != null ? row[i] : null; }
  inPrivacy(x, y) { return this.privacy.some((r) => x >= r[0] && x <= r[2] && y >= r[1] && y <= r[3]); }
  /** landmark i at t: 'unseen' | 'searching' | 'located' (surveyed: 'surveyed') */
  landmarkState(i, t) {
    const l = this.landmarks[i];
    if (l.known) return 'surveyed';
    if (t + 1e-9 < l.tSeen) return 'unseen';
    return t + 1e-9 >= l.tLocated ? 'located' : 'searching';
  }
  /** the frame's map rows sorted by node kind: { w: Map(j -> row), v: Map(i -> row), l: Map(i -> row) } */
  rowsOf(frame) {
    const out = { w: new Map(), v: new Map(), l: new Map() };
    for (const r of (frame && frame.map) || []) { const n = this.node[r[0]]; if (n && out[n.kind]) out[n.kind].set(n.i, r); }
    return out;
  }
  /** workers with a gated estimate outside the privacy zone at this frame */
  onMap(frame) {
    let n = 0;
    for (const r of (frame && frame.map) || []) { const q = this.node[r[0]]; if (q && q.kind === 'w' && r[3] < this.gate && !this.inPrivacy(r[1], r[2])) n++; }
    return n;
  }
}

// ------------------------------------------------------------------ encounters (SPEC 4.1)

const frameAt = (d, t) => d.frames[Math.max(0, Math.min(d.frames.length - 1, Math.round((t - (d.meta.t0 ?? 0.05)) / (d.meta.frame_dt || 0.05))))];

/**
 * First SLOW / STOP of `vid` whose worst worker (frame column) is `wid`; falls back to the first
 * SLOW / STOP of that machine. Returns the event row or null.
 */
export function encounterEvent(d, vid, wid, { task } = {}) {
  if (!d) return null;
  const m = d.meta, i = m.vehicles.findIndex((v) => v.id === vid), j = m.workers.findIndex((w) => w.id === wid);
  if (i < 0) return null;
  const t0 = m.t0 ?? 0.05;
  const cols = (m.cols && m.cols.v) || [];
  const ti = cols.indexOf('task_idx'), tn = m.task_names || [];
  const cand = d.events.filter((e) => e[1] === vid && (e[2] === 'SLOW' || e[2] === 'STOP') && e[0] > t0 + 1e-6);
  const ok = (e) => {
    const f = frameAt(d, e[0]);
    if (j >= 0 && f.v[i][12] !== j) return false;
    if (task && ti >= 0 && tn[f.v[i][ti]] !== task) return false;
    return true;
  };
  return cand.find(ok) || cand.find((e) => j < 0 || frameAt(d, e[0]).v[i][12] === j) || cand[0] || null;
}

/** encounter times from the data: E1 crane / arm-09, E2 backhoe digging / arm-10, E3 backhoe / arm-03 */
export function encounters(d) {
  if (!d) return null;
  const e1 = encounterEvent(d, 'crane-1', 'arm-09');
  const e2 = encounterEvent(d, 'backhoe-1', 'arm-10', { task: 'dig' });
  let e3 = encounterEvent(d, 'backhoe-1', 'arm-03');
  if (e3 && e2 && e3 === e2) e3 = null;
  const sd = d.meta.sitemap ? new SiteMapData(d.meta) : null;
  const fl = sd && sd.locatedT.length ? sd.locatedT[0] : null;
  const lm = sd && fl != null ? sd.landmarks.find((l) => !l.known && l.tLocated === fl) : null;
  return { e1: e1 ? e1[0] : null, e2: e2 ? e2[0] : null, e3: e3 ? e3[0] : null, firstLocated: fl, firstLocatedId: lm ? lm.id : null,
    cmd: { e1: e1 ? e1[2] : null, e2: e2 ? e2[2] : null, e3: e3 ? e3[2] : null } };
}

// ------------------------------------------------------------------ 3D ground layer

const L_VERT = /* glsl */`
attribute vec2 aOff;
attribute vec3 aT;
attribute float aLayer;
uniform float uTime;
varying vec2 vW; varying float vA; varying float vLayer; varying float vGlow;
void main() {
  vec3 p = position + vec3(aOff.x, 0.04 + aLayer * 0.003, aOff.y);
  vW = p.xz;
  float lvl = uTime >= aT.z ? 0.48 : (uTime >= aT.y ? 0.34 : 0.22);
  vGlow = clamp(1.0 - (uTime - aT.x) / 1.2, 0.0, 1.0);
  vLayer = aLayer;
  vA = aLayer < 0.5 ? lvl : (aLayer < 1.5 ? 0.18 + (lvl - 0.22) * 0.5 : 0.55);
  gl_Position = aT.x > uTime ? vec4(2.0, 2.0, 2.0, 1.0) : projectionMatrix * modelViewMatrix * vec4(p, 1.0);
}`;
const L_FRAG = /* glsl */`
uniform vec3 uWalk; uniform vec3 uDrive; uniform vec3 uShared;
varying vec2 vW; varying float vA; varying float vLayer; varying float vGlow;
void main() {
  vec3 c = vLayer < 0.5 ? uWalk : (vLayer < 1.5 ? uDrive : uShared);
  float a = vA;
  if (vLayer > 1.5) {                    // shared ground: red 45 deg stripes in world space
    float st = step(0.5, fract((vW.x + vW.y) * 0.7071 / 0.55));
    a *= st;
  }
  c = mix(c, vec3(1.0), vGlow * 0.7);    // growth front: white for 1.2 s after t1
  a = min(1.0, a + vGlow * 0.3 * step(0.01, a));
  if (a < 0.01) discard;
  gl_FragColor = vec4(c, a);
}`;

export class SiteMapLayer {
  constructor(sd) {
    this.sd = sd;
    const n = sd.cells.length;
    const base = new THREE.PlaneGeometry(0.92 * sd.cell, 0.92 * sd.cell);
    base.rotateX(-Math.PI / 2);
    const g = new THREE.InstancedBufferGeometry();
    g.index = base.index;
    g.setAttribute('position', base.getAttribute('position'));
    const off = new Float32Array(n * 2), tt = new Float32Array(n * 3), lay = new Float32Array(n);
    sd.cells.forEach((c, i) => {
      const x = sd.x0 + (c.ix + 0.5) * sd.cell, y = sd.y0 + (c.iy + 0.5) * sd.cell;
      off[i * 2] = x; off[i * 2 + 1] = -y;                 // sim (x, y) -> three (x, -y)
      tt[i * 3] = Math.min(c.t1, INF); tt[i * 3 + 1] = Math.min(c.t8, INF); tt[i * 3 + 2] = Math.min(c.t40, INF);
      lay[i] = c.L;
    });
    g.setAttribute('aOff', new THREE.InstancedBufferAttribute(off, 2));
    g.setAttribute('aT', new THREE.InstancedBufferAttribute(tt, 3));
    g.setAttribute('aLayer', new THREE.InstancedBufferAttribute(lay, 1));
    g.instanceCount = 0;
    this.uniforms = { uTime: { value: 0 }, uWalk: { value: new THREE.Color(SM.walk) }, uDrive: { value: new THREE.Color(SM.drive) }, uShared: { value: new THREE.Color(SM.shared) } };
    this.mesh = new THREE.Mesh(g, new THREE.ShaderMaterial({
      vertexShader: L_VERT, fragmentShader: L_FRAG, uniforms: this.uniforms, transparent: true, depthWrite: false,
      polygonOffset: true, polygonOffsetFactor: -2, polygonOffsetUnits: -2,
    }));
    this.mesh.name = 'sitemap';
    this.mesh.frustumCulled = false;
    this.mesh.renderOrder = 3;
    base.dispose();
  }
  /** cells are sorted by t1: the first visibleCount(t) instances are the visible ones */
  setTime(t) {
    this.uniforms.uTime.value = t;
    this.mesh.geometry.instanceCount = this.sd.visibleCount(t);
  }
  get count() { return this.mesh.geometry.instanceCount; }
  dispose() { this.mesh.geometry.dispose(); this.mesh.material.dispose(); }
}

// ------------------------------------------------------------------ 2D panel

const hex = (h) => [parseInt(h.slice(1, 3), 16), parseInt(h.slice(3, 5), 16), parseInt(h.slice(5, 7), 16)];
const over = (fg, a, bg) => { const F = hex(fg), B = hex(bg); return `rgb(${F.map((c, i) => Math.round(c * a + B[i] * (1 - a))).join(',')})`; };
const WALK_FILL = WALK_A.map((a) => over(SM.walk, a, SM.bg));
const DRIVE_FILL = [0.62, 0.8, 1].map((a) => over(SM.drivePanel, a, SM.bg));
const fmt1 = (v) => (v == null || !Number.isFinite(+v) ? '–' : (+v).toFixed(1));

export class SiteMapPanel {
  constructor(sd, meta) {
    this.sd = sd;
    this.meta = meta;
    this.cache = null;           // { cv, key, upto (index into ev), t }
    // draw events: (time, cell, level) for every cell, sorted by time
    const ev = [];
    sd.cells.forEach((c, i) => {
      if (c.t1 < INF) ev.push([c.t1, i, 0]);
      if (c.L < 2 && c.t8 < INF) ev.push([c.t8, i, 1]);
      if (c.L < 2 && c.t40 < INF) ev.push([c.t40, i, 2]);
    });
    ev.sort((a, b) => a[0] - b[0] || a[1] - b[1] || a[2] - b[2]);
    this.ev = ev;
    this.evT = Float64Array.from(ev.map((e) => e[0]));
    // shared cells by key (stripes are redrawn over a later walk / drive level change)
    this.sharedAt = new Map();
    for (const c of sd.cells) if (c.L === 2 && c.t1 < INF) this.sharedAt.set(c.ix + ',' + c.iy, c.t1);
    this.site = (meta.scenario_meta || {}).site || null;
  }

  /** layout of the canvas: map rect + side / bottom area (device px) */
  _layout(W, H, big, px) {
    const sd = this.sd;
    const gw = sd.nx * sd.cell, gh = sd.ny * sd.cell;
    let map = { x: 0, y: 0, w: W, h: H }, side = null, band = null;
    if (big) {
      // charts + legend in a side column or a bottom band: whichever leaves the bigger map
      const sideW = Math.max(210 * px, W * 0.3);
      const bh = Math.max(Math.min(H * 0.28, 140 * px), 88 * px);
      const sSide = Math.min((W - sideW - 8 * px) / gw, H / gh), sBand = Math.min(W / gw, (H - bh - 6 * px) / gh);
      if (sSide >= sBand) { map = { x: 0, y: 0, w: W - sideW - 8 * px, h: H }; side = { x: W - sideW, y: 0, w: sideW, h: H }; }
      else { map = { x: 0, y: 0, w: W, h: H - bh - 6 * px }; band = { x: 0, y: H - bh, w: W, h: bh }; }
    }
    const sc = Math.min(map.w / gw, map.h / gh);
    const ox = map.x + (map.w - gw * sc) / 2, oy = map.y + (map.h - gh * sc) / 2;
    return { map, side, band, sc, ox, oy, gw, gh };
  }

  /** (re)draw the cached cell layer up to time t */
  _cells(Lt, t, px) {
    const sd = this.sd, cs = Lt.sc * sd.cell;
    const w = Math.ceil(Lt.gw * Lt.sc), h = Math.ceil(Lt.gh * Lt.sc);
    const key = `${w}x${h}`;
    let C = this.cache;
    if (!C || C.key !== key || t + 1e-9 < C.t) {
      const cv = (C && C.key === key && C.cv) || (typeof OffscreenCanvas !== 'undefined' ? new OffscreenCanvas(w, h) : Object.assign(document.createElement('canvas'), { width: w, height: h }));
      cv.width = w; cv.height = h;
      C = this.cache = { cv, ctx: cv.getContext('2d'), key, upto: 0, t: -1, w, h, cs };
      C.stripe = this._stripe(C.ctx, Math.max(3, cs * 0.55));
    }
    const ctx = C.ctx;
    const n = countLE(this.evT, t);
    const X = (ix) => ix * cs, Y = (iy) => h - (iy + 1) * cs;
    const g = Math.max(0, cs * 0.04);
    for (let k = C.upto; k < n; k++) {
      const [, ci, lvl] = this.ev[k];
      const c = sd.cells[ci];
      if (c.L === 2) { ctx.fillStyle = C.stripe; ctx.fillRect(X(c.ix) + g, Y(c.iy) + g, cs - 2 * g, cs - 2 * g); continue; }
      ctx.fillStyle = c.L === 0 ? WALK_FILL[lvl] : DRIVE_FILL[lvl];
      ctx.fillRect(X(c.ix) + g, Y(c.iy) + g, cs - 2 * g, cs - 2 * g);
      const st = this.sharedAt.get(c.ix + ',' + c.iy);
      if (st != null && st <= t + 1e-9) { ctx.fillStyle = C.stripe; ctx.fillRect(X(c.ix) + g, Y(c.iy) + g, cs - 2 * g, cs - 2 * g); }
    }
    C.upto = n; C.t = t;
    return C;
  }

  _stripe(ctx, period) {
    const p = Math.max(4, Math.round(period));
    const c = typeof OffscreenCanvas !== 'undefined' ? new OffscreenCanvas(p, p) : Object.assign(document.createElement('canvas'), { width: p, height: p });
    const g = c.getContext('2d');
    g.strokeStyle = SM.shared; g.lineWidth = p * 0.35;
    for (const o of [-p, 0, p]) { g.beginPath(); g.moveTo(o, p); g.lineTo(o + p, 0); g.stroke(); }
    return ctx.createPattern(c, 'repeat');
  }

  /**
   * draw the panel canvas. o = { s: sampled state, t, big, truth, px (canvas px per CSS px at 16 px
   * root), now (presentation-safe, unused) }. Returns { mapRect } (device px) for tests.
   */
  draw(cv, o) {
    const sd = this.sd, m = this.meta, s = o.s, t = o.t, px = o.px;
    const W = cv.width, H = cv.height;
    const ctx = cv.getContext('2d');
    const Lt = this._layout(W, H, !!o.big, px);
    const X = (x) => Lt.ox + (x - sd.x0) * Lt.sc, Y = (y) => Lt.oy + Lt.gh * Lt.sc - (y - sd.y0) * Lt.sc;
    ctx.clearRect(0, 0, W, H);
    ctx.fillStyle = SM.bg; ctx.fillRect(0, 0, W, H);
    const font = (sz, w = 500) => `${w} ${sz * px}px Segoe UI, sans-serif`;
    // grid 10 m
    ctx.save();
    ctx.beginPath(); ctx.rect(Lt.ox, Lt.oy, Lt.gw * Lt.sc, Lt.gh * Lt.sc); ctx.clip();
    ctx.strokeStyle = 'rgba(255,255,255,0.07)'; ctx.lineWidth = px;
    for (let x = Math.ceil(sd.x0 / 10) * 10; x <= sd.x0 + Lt.gw; x += 10) { ctx.beginPath(); ctx.moveTo(X(x), Lt.oy); ctx.lineTo(X(x), Lt.oy + Lt.gh * Lt.sc); ctx.stroke(); }
    for (let y = Math.ceil(sd.y0 / 10) * 10; y <= sd.y0 + Lt.gh; y += 10) { ctx.beginPath(); ctx.moveTo(Lt.ox, Y(y)); ctx.lineTo(Lt.ox + Lt.gw * Lt.sc, Y(y)); ctx.stroke(); }
    // privacy hatch + label
    for (const r of sd.privacy) {
      const x = X(r[0]), y = Y(r[3]), w = (r[2] - r[0]) * Lt.sc, h = (r[3] - r[1]) * Lt.sc;
      ctx.save(); ctx.beginPath(); ctx.rect(x, y, w, h); ctx.clip();
      ctx.strokeStyle = SM.privacy; ctx.lineWidth = 2 * px;
      for (let d = -h; d < w + h; d += 7 * px) { ctx.beginPath(); ctx.moveTo(x + d, y + h); ctx.lineTo(x + d + h, y); ctx.stroke(); }
      ctx.restore();
      ctx.strokeStyle = 'rgba(148,163,184,0.5)'; ctx.lineWidth = px; ctx.strokeRect(x, y, w, h);
      ctx.fillStyle = '#cbd5e1'; ctx.font = font(12, 600);
      const tw = ctx.measureText(SM_TEXT.privacy).width;
      if (tw < w - 6 * px) ctx.fillText(SM_TEXT.privacy, x + (w - tw) / 2, y + h / 2 + 4 * px);
    }
    // cached cells
    const C = this._cells(Lt, t, px);
    ctx.drawImage(C.cv, Lt.ox, Lt.oy);
    // site border: outline through the surveyed corner anchors
    if (sd.border) {
      ctx.strokeStyle = 'rgba(192,132,252,0.9)'; ctx.lineWidth = 1.8 * px;
      ctx.beginPath(); sd.border.forEach(([x, y], k) => (k ? ctx.lineTo(X(x), Y(y)) : ctx.moveTo(X(x), Y(y)))); ctx.closePath(); ctx.stroke();
    }
    // truth overlay (labelled: simulated ground truth)
    if (o.truth) {
      ctx.strokeStyle = 'rgba(255,255,255,0.55)'; ctx.lineWidth = Math.max(1, 0.8 * px);
      const nT = countLE(sd.truthT, t);
      for (let k = 0; k < nT; k++) { const c = sd.truth[k]; ctx.strokeRect(X(sd.x0 + c.ix * sd.cell), Y(sd.y0 + (c.iy + 1) * sd.cell), sd.cell * Lt.sc, sd.cell * Lt.sc); }
      if (this.site) {
        ctx.setLineDash([5 * px, 4 * px]); ctx.strokeStyle = 'rgba(226,232,240,0.75)'; ctx.lineWidth = 1.2 * px;
        for (const f of this.site.features || []) { const r = f.rect; if (r) ctx.strokeRect(X(r[0]), Y(r[3]), (r[2] - r[0]) * Lt.sc, (r[3] - r[1]) * Lt.sc); }
        ctx.setLineDash([]);
      }
      ctx.strokeStyle = '#ffffff'; ctx.lineWidth = 1.6 * px;
      for (const w of s.workers) { ctx.beginPath(); ctx.arc(X(w.x), Y(w.y), 4.5 * px, 0, Math.PI * 2); ctx.stroke(); }
    }
    const rows = sd.rowsOf(s.frame);
    const ell = (x, y, a, b, ang, stroke, fill, lw = 1.5) => {
      ctx.beginPath(); ctx.ellipse(X(x), Y(y), Math.max(2.5 * px, Math.min(a, 20) * Lt.sc), Math.max(2.5 * px, Math.min(b, 20) * Lt.sc), -ang, 0, Math.PI * 2);
      if (fill) { ctx.fillStyle = fill; ctx.fill(); }
      if (stroke) { ctx.strokeStyle = stroke; ctx.lineWidth = lw * px; ctx.stroke(); }
    };
    const tri = (x, y, sz, fill, stroke) => {
      ctx.beginPath(); ctx.moveTo(x, y - sz); ctx.lineTo(x + sz * 0.87, y + sz * 0.6); ctx.lineTo(x - sz * 0.87, y + sz * 0.6); ctx.closePath();
      if (fill) { ctx.fillStyle = fill; ctx.fill(); }
      if (stroke) { ctx.strokeStyle = stroke; ctx.lineWidth = 2 * px; ctx.stroke(); }
    };
    // anchors: surveyed at their survey; crowd anchors at their estimate (not before t_seen). An id
    // label goes up-right of its triangle, flipped left / below where it would leave the map (the
    // border anchors sit on the map edge)
    ctx.font = font(11, 700);
    const mapR = Lt.ox + Lt.gw * Lt.sc, mapT = Lt.oy;
    const idLabel = (txt, x, y) => {
      const tw = ctx.measureText(txt).width;
      const lx = x + 7 * px + tw > mapR - 2 * px ? x - 7 * px - tw : x + 7 * px;
      const ly = y - 15 * px < mapT ? y + 15 * px : y - 4 * px;
      ctx.fillText(txt, lx, ly);
    };
    // crowd-anchor ids are drawn last (after workers and close calls) with a dark halo, so a worker
    // standing next to an anchor never covers its name
    const lateLabels = [];
    sd.landmarks.forEach((l, i) => {
      const st = sd.landmarkState(i, t);
      // surveyed ids only on a map of >= 3 px per m (the small panel keeps the 14 border ids off)
      if (st === 'surveyed') { if (l.x == null) return; tri(X(l.x), Y(l.y), 6 * px, SM.surveyed); if (Lt.sc >= 3 * px) { ctx.fillStyle = '#e9d5ff'; idLabel(l.id, X(l.x), Y(l.y)); } return; }
      if (st === 'unseen') return;
      const r = rows.l.get(i);
      if (!r) return;
      const col = st === 'located' ? SM.located : SM.searching;
      ell(r[1], r[2], r[3], r[4], r[5], col, st === 'located' ? 'rgba(34,197,94,0.15)' : 'rgba(232,121,249,0.12)', 1.4);
      tri(X(r[1]), Y(r[2]), 6 * px, st === 'located' ? col : null, col);
      lateLabels.push([l.id, X(r[1]), Y(r[2]), col]);
    });
    // border label inside the bottom-right corner (empty ground east of the spoil heap); the legend
    // names the line when the map is too small for the label
    if (sd.border) {
      ctx.font = font(11, 700);
      const txt = SM_TEXT.border, tw = ctx.measureText(txt).width;
      const bx = Math.max(...sd.border.map((q) => q[0])), by = Math.min(...sd.border.map((q) => q[1]));
      if (tw <= 45 * Lt.sc) {
        const x = X(bx) - tw - 6 * px, y = Y(by + 5);
        ctx.fillStyle = 'rgba(6,10,14,0.72)'; ctx.fillRect(x - 4 * px, y - 11 * px, tw + 8 * px, 15 * px);
        ctx.fillStyle = '#e9d5ff'; ctx.fillText(txt, x, y);
      }
    }
    // machines: estimate ellipse + short id
    m.vehicles.forEach((v, i) => {
      const r = rows.v.get(i);
      if (!r) return;
      ell(r[1], r[2], Math.max(r[3], (v.length || 4) / 2), Math.max(r[4], (v.width || 2) / 2), r[5], '#fbbf24', 'rgba(245,158,11,0.25)', 1.6);
      ctx.fillStyle = '#fde68a'; ctx.font = font(12, 800); ctx.fillText(shortMachine(v), X(r[1]) + 8 * px, Y(r[2]) + 4 * px);
    });
    // workers: estimate dot + ellipse (hidden inside the privacy zone)
    for (const [, r] of rows.w) {
      if (sd.inPrivacy(r[1], r[2]) || r[3] >= 20) continue;
      if (sd.storyPlacesOnly) continue; // story: ?present=story S13-S15 draw places only (set by story/director-story.js)
      const gated = r[3] < sd.gate;
      ell(r[1], r[2], r[3], r[4], r[5], gated ? '#67e8f9' : 'rgba(103,232,249,0.45)', gated ? 'rgba(103,232,249,0.16)' : null, 1.3);
      ctx.fillStyle = gated ? '#67e8f9' : 'rgba(103,232,249,0.5)'; ctx.beginPath(); ctx.arc(X(r[1]), Y(r[2]), 2.6 * px, 0, Math.PI * 2); ctx.fill();
    }
    // close calls (estimated positions)
    for (const e of sd.events) {
      if (e.t > t + 1e-9) break;
      if (sd.storyPlacesOnly) break; // story: no close-call markers at worker positions in ?present=story S13-S15
      if (e.x == null || e.y == null) continue;
      const x = X(e.x), y = Y(e.y), d = 5.5 * px;
      ctx.beginPath(); ctx.moveTo(x, y - d); ctx.lineTo(x + d, y); ctx.lineTo(x, y + d); ctx.lineTo(x - d, y); ctx.closePath();
      ctx.fillStyle = e.cmd >= 2 ? SM.stop : SM.slow; ctx.fill(); ctx.strokeStyle = '#0b0f14'; ctx.lineWidth = px; ctx.stroke();
    }
    if (lateLabels.length) {
      ctx.font = font(11, 800); ctx.lineJoin = 'round';
      for (const [txt, x, y, col] of lateLabels) {
        const tw = ctx.measureText(txt).width;
        const lx = x + 7 * px + tw > mapR - 2 * px ? x - 7 * px - tw : x + 7 * px;
        const ly = y - 15 * px < mapT ? y + 15 * px : y - 4 * px;
        ctx.strokeStyle = 'rgba(6,10,14,0.92)'; ctx.lineWidth = 3.2 * px; ctx.strokeText(txt, lx, ly);
        ctx.fillStyle = col; ctx.fillText(txt, lx, ly);
      }
    }
    ctx.restore();
    // frame of the site
    ctx.strokeStyle = 'rgba(255,255,255,0.18)'; ctx.lineWidth = px; ctx.strokeRect(Lt.ox, Lt.oy, Lt.gw * Lt.sc, Lt.gh * Lt.sc);
    // empty state
    if (sd.visibleCount(t) === 0) {
      ctx.font = font(13, 600); ctx.fillStyle = '#e2e8f0';
      const txt = SM_TEXT.empty, tw = ctx.measureText(txt).width;
      const mx = Lt.ox + (Lt.gw * Lt.sc) / 2, my = Lt.oy + (Lt.gh * Lt.sc) / 2;
      ctx.fillStyle = 'rgba(6,10,14,0.75)'; ctx.fillRect(mx - Math.min(tw, Lt.gw * Lt.sc) / 2 - 8 * px, my - 14 * px, Math.min(tw, Lt.gw * Lt.sc) + 16 * px, 22 * px);
      ctx.fillStyle = '#e2e8f0';
      if (tw <= Lt.gw * Lt.sc) ctx.fillText(txt, mx - tw / 2, my + 2 * px);
      else { const half = txt.indexOf('. ') + 1; const a = txt.slice(0, half), b = txt.slice(half + 1); ctx.fillText(a, mx - ctx.measureText(a).width / 2, my - 4 * px); ctx.fillText(b, mx - ctx.measureText(b).width / 2, my + 12 * px); }
    }
    // scale bar 10 m (with a site border: clear of the D1 corner anchor; on a map of >= 3 px per m
    // in the strip below the south border with the text right of the bar, on a smaller map just
    // inside the border with the text above the bar)
    ctx.strokeStyle = '#e2e8f0'; ctx.lineWidth = 2 * px; ctx.font = font(11, 600); ctx.fillStyle = '#e2e8f0';
    const yBot = Lt.oy + Lt.gh * Lt.sc;
    if (sd.border) {
      const bx0 = Math.min(...sd.border.map((q) => q[0])), by0 = Math.min(...sd.border.map((q) => q[1]));
      const sx = Math.max(Lt.ox + 8 * px, X(bx0) + 9 * px);
      if (Lt.sc >= 3 * px) {
        const sy = Math.min(yBot - 3 * px, (yBot + Y(by0)) / 2 + 2 * px);
        ctx.beginPath(); ctx.moveTo(sx, sy); ctx.lineTo(sx + 10 * Lt.sc, sy); ctx.stroke();
        ctx.fillText('10 m', sx + 10 * Lt.sc + 4 * px, sy + 4 * px);
      } else {
        const sy = Y(by0) - 6 * px;
        ctx.beginPath(); ctx.moveTo(sx, sy); ctx.lineTo(sx + 10 * Lt.sc, sy); ctx.stroke();
        ctx.fillText('10 m', sx, sy - 4 * px);
      }
    } else {
      const sx = Lt.ox + 8 * px, sy = yBot - 8 * px;
      ctx.beginPath(); ctx.moveTo(sx, sy); ctx.lineTo(sx + 10 * Lt.sc, sy); ctx.stroke();
      ctx.fillText('10 m', sx, sy - 4 * px);
    }
    // side column / bottom band: sparkline, crew chart, legend
    if (Lt.side) this._side(ctx, Lt.side, t, px, font, true);
    else if (Lt.band) this._side(ctx, Lt.band, t, px, font, false);
    return { map: { x: Lt.ox, y: Lt.oy, w: Lt.gw * Lt.sc, h: Lt.gh * Lt.sc }, sc: Lt.sc, side: Lt.side, band: Lt.band };
  }

  _side(ctx, R, t, px, font, column) {
    const sd = this.sd;
    const pad = 6 * px;
    // areas: column = stacked (spark, crew, legend); band = three columns
    let A, B, Lg;
    if (column) {
      const lh = 8 * 15 * px + 6 * px;
      const rest = R.h - lh - pad * 3;
      A = { x: R.x + pad, y: R.y + pad, w: R.w - 2 * pad, h: rest * 0.42 };
      B = { x: R.x + pad, y: A.y + A.h + pad, w: R.w - 2 * pad, h: rest * 0.58 };
      Lg = { x: R.x + pad, y: B.y + B.h + pad, w: R.w - 2 * pad, h: lh };
    } else {
      const w3 = (R.w - 4 * pad) / 3;
      A = { x: R.x + pad, y: R.y + pad, w: w3, h: R.h - 2 * pad };
      B = { x: A.x + w3 + pad, y: A.y, w: w3, h: A.h };
      Lg = { x: B.x + w3 + pad, y: A.y, w: w3, h: A.h };
    }
    ctx.fillStyle = 'rgba(255,255,255,0.04)';
    for (const q of [A, B]) ctx.fillRect(q.x, q.y, q.w, q.h);
    // sparkline: walked and machine-route area over the run (series, 1 Hz)
    const S = sd.series, tc = sd.sCol;
    const dur = S.length ? S[S.length - 1][0] : 60;
    if (S.length && tc.walk_m2 != null) {
      const mx = Math.max(1, ...S.map((r) => (r[tc.walk_m2] || 0) + 0), ...S.map((r) => r[tc.drive_m2] || 0));
      const top = A.y + 16 * px, bot = A.y + A.h - 5 * px;
      const Xs = (x) => A.x + 4 * px + (x / dur) * (A.w - 8 * px), Ys = (v) => bot - (v / mx) * (bot - top);
      ctx.font = font(11, 600); ctx.fillStyle = '#b4c0cc';
      // the scale (largest walk / drive area of the run), not the area at t: the stats line has that
      ctx.fillText(`max ${Math.round(mx)} m²`, A.x + 4 * px, A.y + 12 * px);
      const line = (col, name) => {
        ctx.strokeStyle = col; ctx.lineWidth = 1.8 * px; ctx.beginPath();
        let first = true;
        for (const r of S) { if (r[0] > t + 1e-9) break; const x = Xs(r[0]), y = Ys(r[tc[name]] || 0); if (first) { ctx.moveTo(x, y); first = false; } else ctx.lineTo(x, y); }
        ctx.stroke();
      };
      line(SM.walk, 'walk_m2'); if (tc.drive_m2 != null) line(SM.drive, 'drive_m2');
      ctx.strokeStyle = 'rgba(255,255,255,0.5)'; ctx.lineWidth = px; ctx.beginPath(); ctx.moveTo(Xs(Math.min(t, dur)), top); ctx.lineTo(Xs(Math.min(t, dur)), bot); ctx.stroke();
    }
    // crew chart: mapped (walked) area over time for 4, 8, 16 armbands (by_crew)
    const bc = sd.byCrew;
    ctx.font = font(11, 700); ctx.fillStyle = '#e2e8f0';
    this._wrapText(ctx, SM_TEXT.crewTitle, B.x + 4 * px, B.y + 13 * px, B.w - 8 * px, 13 * px, 2);
    if (bc) {
      const keys = Object.keys(bc).sort((a, b) => +a - +b);
      const all = keys.flatMap((k) => bc[k].map((r) => r[1] || 0));
      const mx = Math.max(1, ...all);
      const d2 = Math.max(...keys.map((k) => (bc[k].length ? bc[k][bc[k].length - 1][0] : 0)), 1);
      // the note under the chart takes 1 or 2 lines; when that would leave the chart under 14 px
      // (big map beside a short panel) the note is left out rather than drawn clipped or over it
      ctx.font = font(10.5, 500);
      let noteLines = ctx.measureText(SM_TEXT.crewNote).width > B.w - 8 * px ? 2 : 1;
      if (B.h - 34 * px - (10 + 12 * noteLines) * px < 14 * px) noteLines = 0;
      const top = B.y + 34 * px, bot = B.y + B.h - (10 + 12 * noteLines) * px;
      const Xc = (x) => B.x + 4 * px + (x / d2) * (B.w - 30 * px), Yc = (v) => bot - (v / mx) * (bot - top);
      const cols = { 4: '#94a3b8', 8: '#cbd5e1', 16: SM.walk };
      for (const k of keys) {
        ctx.strokeStyle = cols[k] || '#e2e8f0'; ctx.lineWidth = (k === '16' ? 2.2 : 1.6) * px; ctx.beginPath();
        bc[k].forEach((r, i) => (i ? ctx.lineTo(Xc(r[0]), Yc(r[1] || 0)) : ctx.moveTo(Xc(r[0]), Yc(r[1] || 0))));
        ctx.stroke();
        const last = bc[k][bc[k].length - 1];
        if (last) { ctx.fillStyle = cols[k] || '#e2e8f0'; ctx.font = font(11, 800); ctx.fillText(k, Xc(last[0]) + 3 * px, Yc(last[1] || 0) + 4 * px); }
      }
      ctx.fillStyle = '#b4c0cc'; ctx.font = font(10.5, 500);
      if (noteLines) this._wrapText(ctx, SM_TEXT.crewNote, B.x + 4 * px, B.y + B.h - 8 * px - (noteLines - 1) * 12 * px, B.w - 8 * px, 12 * px, noteLines);
    }
    // legend
    const items = [
      ['sq', over(SM.walk, 0.48, SM.bg)], ['sq', SM.drivePanel], ['stripe', SM.shared], ['tri', SM.surveyed],
      ['line', SM.surveyed], ['tri', SM.located], ['tri-o', SM.searching], ['dia', SM.stop],
    ];
    ctx.font = font(11, 500);
    const step = column ? 15 * px : Math.min(15 * px, Lg.h / items.length);
    items.forEach(([k, c], i) => {
      const x = Lg.x + 2 * px, y = Lg.y + i * step + step * 0.5;
      const sz = 4.5 * px;
      ctx.fillStyle = c; ctx.strokeStyle = c; ctx.lineWidth = 1.6 * px;
      if (k === 'sq') ctx.fillRect(x, y - sz, 2 * sz, 2 * sz);
      else if (k === 'stripe') { ctx.save(); ctx.beginPath(); ctx.rect(x, y - sz, 2 * sz, 2 * sz); ctx.clip(); for (let d = -2 * sz; d < 4 * sz; d += 3.5 * px) { ctx.beginPath(); ctx.moveTo(x + d, y + sz); ctx.lineTo(x + d + 2 * sz, y - sz); ctx.stroke(); } ctx.restore(); }
      else if (k === 'line') { ctx.lineWidth = 2 * px; ctx.beginPath(); ctx.moveTo(x, y + sz * 0.6); ctx.lineTo(x, y - sz * 0.6); ctx.lineTo(x + 2 * sz, y - sz * 0.6); ctx.stroke(); }
      else if (k === 'dia') { ctx.beginPath(); ctx.moveTo(x + sz, y - sz); ctx.lineTo(x + 2 * sz, y); ctx.lineTo(x + sz, y + sz); ctx.lineTo(x, y); ctx.closePath(); ctx.fill(); }
      else { ctx.beginPath(); ctx.moveTo(x + sz, y - sz); ctx.lineTo(x + 2 * sz, y + sz * 0.8); ctx.lineTo(x, y + sz * 0.8); ctx.closePath(); if (k === 'tri-o') ctx.stroke(); else ctx.fill(); }
      ctx.fillStyle = '#dbe4ec';
      ctx.fillText(this._fit(ctx, SM_TEXT.legend[i], Lg.w - 16 * px), x + 2 * sz + 5 * px, y + 4 * px);
    });
  }

  _fit(ctx, txt, w) {
    if (ctx.measureText(txt).width <= w) return txt;
    let s = txt;
    while (s.length > 4 && ctx.measureText(s + '…').width > w) s = s.slice(0, -1);
    return s + '…';
  }

  _wrapText(ctx, txt, x, y, w, lh, maxLines) {
    const words = txt.split(' ');
    let line = '', n = 0;
    for (const wd of words) {
      const tst = line ? line + ' ' + wd : wd;
      if (ctx.measureText(tst).width > w && line) { ctx.fillText(line, x, y + n * lh); n++; line = wd; if (n >= maxLines) return; }
      else line = tst;
    }
    if (line && n < maxLines) ctx.fillText(n === maxLines - 1 ? this._fit(ctx, line, w) : line, x, y + n * lh);
  }

  /** stats line (SPEC 13): Mapped {A} m² · anchors {k}/{n} located · {w}/{W} armbands on the map */
  stats(s, t) {
    const sd = this.sd;
    const parts = [`Mapped ${Math.round(sd.mappedArea(t))} m²`];
    if (sd.nUnknown > 0) parts.push(`anchors ${sd.locatedCount(t)}/${sd.nUnknown} located`);
    parts.push(`${sd.onMap(s.frame)}/${this.meta.workers.length} armbands on the map`);
    return parts.join(' · ');
  }

  /** error line vs simulated truth (series rmse_w / rmse_lm at t) */
  errorLine(t) {
    const sd = this.sd, r = sd.seriesAt(t);
    const ew = sd.seriesVal(r, 'rmse_w'), ea = sd.seriesVal(r, 'rmse_lm');
    return sd.nUnknown > 0 ? `Error vs simulated truth: workers ${fmt1(ew)} m · anchors ${fmt1(ea)} m` : `Error vs simulated truth: workers ${fmt1(ew)} m`;
  }
}
