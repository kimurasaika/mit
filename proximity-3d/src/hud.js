// hud.js - DOM overlay for proximity-3d (projector-first: >= 16 px text, high contrast).
//
//   const hud = new Hud(document.getElementById('hud'), handlers);
//   hud.setIndex(PX_INDEX, PX_SUMMARY, jos3CurveData);
//   hud.setScenario(view)       // view = { key, data, timeline, title, note, group }
//   hud.setCompare([viewA, viewB] | null)
//   hud.update(info)            // per frame, see main.js frameInfo()
//   hud.setCaption(text, sub) / hud.setCaption(null)   (director)
//   hud.setHidden(bool), hud.setAuto(bool)  (auto = automation: no "show HUD" button)
//
// Components: title + caption card; health card (risk, core, PSI, HR, k, source); machine panel(s)
// (speed km/h, big GO / SLOW / STOP, range, S_p, TTC, reason, fail-safe); minimap "Map without GPS"
// (anchors, receivers, estimates with 2-sigma ellipses vs true positions, range-only rings,
// receiver-to-receiver ranges); JOS-3 S_p-vs-shift chart; timeline with event markers, play/pause,
// speed, scrub; camera buttons; layer toggles; grouped scenario picker; Presentation + Compare;
// event toast; baseline banner; 3D-anchored labels (worker badges, machine tags, range labels).
// Every number shown comes from the exported data (state, events, meta, summary).
//
// Construction site (theme 'construction', SPEC 10.3-10.6 / 13): the map panel is the "Site map from
// UWB" (sitemap.js SiteMapPanel: estimates only, Truth overlay on request), big by default
// (hud.setMapBig, key M; it hides the top-left cards and folds the fleet rows into its header),
// Truth (key T); worker badges "{id} · {role}", anchor labels by locating state, zone labels,
// machine names and task chips, timeline pins "{Kind} stops: {role} {r} m away". A construction
// drive (frames[k].assist, sandbox/assist.js) labels the helpers "arm-07 coming to help · 12 m ·
// 8 s" / "arm-07 with you" and the fallen worker "FALL: 2 coming" / "HELP: arm-07 with you".
// Site-lead view (hud.setLead, src/lead/lead.js): the dev cards, site map and worker / anchor /
// range labels are off; zone labels, machine tags and the help-walk labels ("Worker 7 ...") stay.

import * as THREE from '../vendor/three.module.min.js';
import { CMDS, RISKS } from './timeline.js';
import { CAM_LABELS, CAM_LABELS_SITE } from './camera.js';
import { humanReason, EVENT_PIN, parseReason, workerRole } from './decision.js';
import { estAxes } from './fx.js';
import { SiteMapPanel, SiteMapData, SM_TEXT, shortMachine, encounters } from './sitemap.js';
import { assistOf, assistRadius, helperLabel, fallenLabel, ensureAssistCss } from './sandbox/assist.js';

const GROUP_TITLES = { construction: 'Construction site (UWB map)', crossing: 'Crossing', baseline: 'Baseline', worker: 'Worker', radio: 'Radio', map: 'Map without GPS', robot: 'Cooling robot', machine: 'Machine', jos3: 'JOS-3 heat strain' };
/** scenario menu order (groups not listed keep their data order, after these) */
export const GROUP_ORDER = ['construction', 'map', 'crossing', 'baseline', 'worker', 'radio', 'machine', 'robot', 'jos3'];
const themeOf = (meta) => ((meta && meta.scenario_meta) || {}).theme || 'farm';
const RISK_HEX = { ok: '#22c55e', caution: '#eab308', warning: '#f97316', danger: '#ef4444', unknown: '#94a3b8' };
const CMD_HEX = { GO: '#22c55e', SLOW: '#f59e0b', STOP: '#ef4444' };
const TOGGLES = [['sitemap', 'Map', 'UWB site map on the ground'], ['pulses', 'Pulses'], ['rings', 'Rings'], ['paths', 'Paths'], ['estimates', 'Estimates'], ['labels', 'Labels']];
const CAMS = ['orbit', 'follow', 'chase', 'closeup', 'top', 'cinematic'];
const CAM_SHORT = { orbit: 'Orbit', follow: 'Worker', chase: 'Tractor', closeup: 'Armband', top: 'Top', cinematic: 'Cinematic' };
const CAM_SHORT_SITE = { ...CAM_SHORT, chase: 'Machine' };
export const KIND_NAME = { tractor: 'Tractor', tractor_loader: 'Loader tractor', robot: 'SafeDor cooling robot', backhoe_loader: 'Backhoe loader', wrecking_crane: 'Crane with wrecking ball' };
/** construction task chip of a machine: 'digging' / 'driving' / crane 'load swing {deg}°' */
export function taskChip(v) {
  if (v.kind === 'wrecking_crane') return `load swing ${Math.abs((v.swing || 0) * 180 / Math.PI).toFixed(1)}°`;
  if (v.task === 'dig') return 'digging';
  if (v.task === 'drive') return 'driving';
  return v.task || '';
}

const el = (tag, cls, html) => { const e = document.createElement(tag); if (cls) e.className = cls; if (html != null) e.innerHTML = html; return e; };
const fmt = (v, d = 1) => (v == null || !Number.isFinite(v) ? '–' : v.toFixed(d));
function setText(e, s) { if (e.__t !== s) { e.textContent = s; e.__t = s; } }
function setHtml(e, s) { if (e.__h !== s) { e.innerHTML = s; e.__h = s; } }
function setCls(e, s) { if (e.__c !== s) { e.className = s; e.__c = s; } }
function show(e, on) { const d = on ? '' : 'none'; if (e.style.display !== d) e.style.display = d; }
const esc = (s) => String(s).replace(/[&<>"]/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;' }[c]));

function machinePanel(compact) {
  const p = el('div', 'panel machine' + (compact ? ' compact' : ''));
  p.innerHTML = `
    <div class="m-head"><b class="m-name"></b></div><div class="m-fs fs-badge" style="display:none">FAIL-SAFE</div>
    <div class="m-cmd"><div class="pill">GO</div><div class="m-speed"><div class="v num">0.0</div><div class="k">km/h</div></div></div>
    <div class="m-grid">
      <div class="stat" title="range the decision used (fused UWB range to the reported armband)"><div class="k m-rk">Range</div><div class="v num m-r">–</div></div>
      <div class="stat" title="protective distance of the rule that set the command"><div class="k m-spk">S<sub>p</sub> (decision)</div><div class="v num m-sp">–</div></div>
      <div class="stat" title="time to contact, 0.5 s mean; – when the machine is (almost) stopped"><div class="k">TTC</div><div class="v num m-ttc">–</div></div>
    </div>
    <div class="m-spnote"></div>
    <div class="m-cmp num"></div>
    <div class="m-reason"></div>`;
  return {
    root: p, name: p.querySelector('.m-name'), fs: p.querySelector('.m-fs'), pill: p.querySelector('.pill'),
    speed: p.querySelector('.m-speed .v'), r: p.querySelector('.m-r'), sp: p.querySelector('.m-sp'), ttc: p.querySelector('.m-ttc'),
    spNote: p.querySelector('.m-spnote'), cmp: p.querySelector('.m-cmp'), reason: p.querySelector('.m-reason'), spk: p.querySelector('.m-spk'), rk: p.querySelector('.m-rk'),
  };
}

const TTC_MIN_V = 0.5, TTC_MAX = 30;
/** TTC for display: 0.5 s mean, '–' while the machine crawls or contact is far away (m1) */
export const ttcShown = (v) => (v.v < TTC_MIN_V || v.ttcS == null || !(v.ttcS <= TTC_MAX) ? null : v.ttcS);

function updateMachine(P, v, tl, safety) {
  setText(P.name, `${v.id} · ${KIND_NAME[v.kind] || v.kind}`);
  const cmd = CMDS[v.cmd] || 'GO';
  if (!safety) { setText(P.pill, 'NO SHIELD'); setCls(P.pill, 'pill OFF'); }
  else if (v.failsafe) { setText(P.pill, 'STOP'); setCls(P.pill, 'pill FAIL'); }
  else { setText(P.pill, cmd); setCls(P.pill, 'pill ' + cmd); }
  const D = v.dec || {};
  // the fail-safe banner stays up while the STOP it caused is held, until the resume event (M4)
  const fsOn = !!v.failsafe || !!D.failsafeHold;
  show(P.fs, safety && fsOn);
  if (fsOn) setText(P.fs, v.failsafe & 2 ? 'FAIL-SAFE: GO link lost' : v.failsafe ? 'FAIL-SAFE: no fresh range' : `FAIL-SAFE STOP held (since ${fmt(D.origin && D.origin.t, 2)} s)`);
  setText(P.speed, fmt(v.v * 3.6, 1));
  // Range and S_p are the two numbers the active rule compared (decision.js), so STOP always reads
  // Range < S_p (or < 1.5 S_p) on screen; the ring on the ground is S_p at the current speed (C1)
  const pair = D.range != null && D.sp != null && safety ? fmtPairHud(D.range, D.sp) : null;
  setHtml(P.r, D.range == null || !safety ? '–' : `${pair ? pair[0] : fmt(D.range, 1)}<small>m</small>`);
  if (safety && D.alt) setHtml(P.sp, `${esc(D.alt.value)}<small>${esc(D.alt.unit)}</small>`);
  else setHtml(P.sp, safety && D.sp != null ? `${pair ? pair[1] : fmt(D.sp, 1)}<small>m</small>` : '–');
  const ttc = safety ? ttcShown(v) : null;
  setHtml(P.ttc, ttc == null ? '–' : `${fmt(ttc, 1)}<small>s</small>`);
  setHtml(P.spk, esc(D.alt ? D.alt.label : D.spLabel || 'S_p').replace('S_p', 'S<sub>p</sub>'));
  if (P.rk) setText(P.rk, safety && D.rangeLabel ? D.rangeLabel : 'Range');
  const notes = [];
  // the ring on the ground is S_p at the current speed: say so when it differs from the panel value;
  // the white dashed ring is the limit the decision used (M5)
  if (safety && !D.alt && D.sp != null && v.Sp > 0 && Math.abs(D.sp - v.Sp) > 0.95) notes.push(`solid ring: S_p ${fmt(v.Sp, 1)} m at ${fmt(v.v * 3.6, 1)} km/h`);
  if (safety && D.ghost) notes.push(`white dashed ring: ${D.ghost.label}`);
  setText(P.spNote, notes.join(' · '));
  show(P.spNote, notes.length > 0);
  setText(P.cmp, safety ? D.cmp || '' : '');
  show(P.cmp, !!(safety && D.cmp));
  setText(P.reason, safety ? D.text || humanReason(tl.reasonText(v.reasonIdx)[0] || '') : 'No proximity shield: the machine does not react to people');
}

/**
 * One ring figure on screen (M2, M3): "Ring vs healthy" in every scenario. While the worker's health
 * is the run's starting health: this machine's ring growth at cruise speed, proxsim's
 * sp_cruise.k = S_p / S_p(healthy worker) (the captions and notes use the same field). After the
 * health changes during the run (scripted armband timeline, a fall): proxsim's per-frame badge
 * k_total, which is the same ratio for proxsim's reference tractor (said in the tooltip).
 */
function ringStat(w, tl) {
  const sc = tl.meta.vehicles[0] && tl.meta.vehicles[0].sp_cruise;
  const k0 = tl.frames[0] && tl.frames[0].w[w.idx] ? tl.frames[0].w[w.idx][9] : 1;
  const pctOf = (k) => Math.round((k - 1) * 100);
  const txt = (p) => (p === 0 ? '±0 %' : `${p > 0 ? '+' : ''}${p} %`);
  if (sc && sc.k != null && Math.abs((w.kTotal ?? k0) - k0) < 1e-3) {
    const pct = pctOf(sc.k);
    return { label: 'Ring vs healthy', value: txt(pct), badge: pct === 0 ? 'ring as healthy' : `ring ${txt(pct)}`, title: `S_p ${sc.S_p.toFixed(1)} m vs ${sc.S_p_healthy.toFixed(1)} m for a healthy worker at ${(sc.v * 3.6).toFixed(1)} km/h (proxsim sp_cruise.k ${sc.k.toFixed(3)})` };
  }
  const pct = pctOf(w.kTotal);
  return { label: 'Ring vs healthy', value: txt(pct), badge: pct === 0 ? 'ring as healthy' : `ring ${txt(pct)}`, title: `health changed during the run: proxsim badge k_total ${fmt(w.kTotal, 2)} = S_p / S_p(healthy) for the reference tractor at cruise` };
}
function setRingStat(H, w, tl) {
  const r = ringStat(w, tl);
  if (H.kl) setText(H.kl, r.label);
  setText(H.k, r.value);
  if (H.kstat && H.kstat.title !== r.title) H.kstat.title = r.title;
}
/** chip / badge status: the risk level, or FALLEN (red) once the worker is down (M3) */
function workerStatus(w) {
  if (w.fallen) return { text: w.falling ? 'COLLAPSING' : 'FALLEN', cls: 'danger' };
  const r = RISKS[w.risk] || 'unknown';
  return { text: r.toUpperCase(), cls: r };
}
/** first time the armband reports the fall (health row with fall = 1) */
function fallReportT(tl, j) {
  for (const r of tl.healthRows[j] || []) if (r[7]) return r[0];
  return null;
}
function sourceText(src) {
  const s = String(src || 'proxsim');
  return /^scripted armband health/.test(s) ? 'armband health (scripted for this scenario)' : s;
}
/** scenario notes from the exporter, with the ring growth written the same way as the card (M2) */
export function noteText(note) {
  return String(note || '')
    .replace(/\(k (\d+(?:\.\d+)?)\)/g, (_, k) => { const p = Math.round((+k - 1) * 100); return `(ring +${p} % vs healthy)`; })
    .replace(/ring (\d+(?:\.\d+)?) -> (\d+(?:\.\d+)?) m/g, (_, a, b) => `ring ${a} → ${b} m (+${Math.round((+b / +a - 1) * 100)} %)`);
}

/** 1 decimal, or 2 when the rounded Range / S_p would tie or flip */
function fmtPairHud(a, b) {
  const A = +a.toFixed(1), B = +b.toFixed(1);
  const d = A === B || (a < b) !== (A < B) ? 2 : 1;
  return [a.toFixed(d), b.toFixed(d)];
}

function fleetPanel(n, site = false) {
  const p = el('div', 'panel fleet' + (site ? ' site' : ''));
  p.innerHTML = '<h3>Machines</h3>';
  const rows = [];
  for (let i = 0; i < n; i++) {
    const r = el('div', 'fl-row');
    r.innerHTML = `<span class="fl-id"><b class="fl-name"></b>${site ? '<small class="fl-task"></small>' : ''}</span><span class="pill sm">GO</span><span class="fl-v num"></span><span class="fl-sp num"></span><span class="fl-r num"></span>`;
    p.appendChild(r);
    rows.push({ name: r.querySelector('.fl-name'), task: r.querySelector('.fl-task'), pill: r.querySelector('.pill'), v: r.querySelector('.fl-v'), sp: r.querySelector('.fl-sp'), r: r.querySelector('.fl-r') });
  }
  return { root: p, rows };
}

function updateFleetRow(R, v, safety) {
  setText(R.name, v.id);
  if (R.task) setText(R.task, taskChip(v));
  if (!safety) { setText(R.pill, 'NO SHIELD'); setCls(R.pill, 'pill sm OFF'); }
  else if (v.failsafe) { setText(R.pill, 'STOP'); setCls(R.pill, 'pill sm FAIL'); }
  else { const c = CMDS[v.cmd] || 'GO'; setText(R.pill, c); setCls(R.pill, 'pill sm ' + c); }
  setHtml(R.v, `${fmt(v.v * 3.6, 1)}<small>km/h</small>`);
  const D = v.dec || {};
  setHtml(R.sp, safety && D.sp != null ? `<small>S<sub>p</sub></small>${fmt(D.sp, 1)}<small>m</small>` : '');
  setHtml(R.r, D.range == null ? '<small>r</small>–' : `<small>r</small>${fmt(D.range, 1)}<small>m</small>`);
}

// ------------------------------------------------------------------ label layer

class LabelLayer {
  constructor(root) {
    this.root = root;
    this.pool = new Map();
    this.v = new THREE.Vector3();
    this.seen = new Set();
    this.items = [];
  }
  begin() { this.seen.clear(); this.items.length = 0; this.actors = []; }
  /** place a label (key, class, html) at world pos for camera + viewport rect {x, y, w, h} (CSS px).
   *  drop = true (construction site, many labels): the label is hidden instead of moved when it would
   *  cover a label placed before it (higher priority), a HUD panel or the viewport edge;
   *  drop = 'late': moved like any label; if the panel pass put it back on a placed label it moves
   *  below that label, or is hidden when that is blocked too.
   *  drop = 'side' (the construction drive's help labels): like 'late', but before it is hidden it
   *  tries the nearest free place beside the labels it hits, at its own height (leader line).
   *  lift = true: an anchor inside the view but behind the toolbar (y >= maxY) is lifted to just
   *  above it instead of hidden (a worker lying low in a close camera keeps its story label) */
  put(key, cls, html, pos, camera, rect, maxDist = 400, prio = 1, drop = false, lift = false) {
    let e = this.pool.get(key);
    if (!e) { e = el('div', 'lbl'); e.appendChild(el('div')); this.root.appendChild(e); this.pool.set(key, e); }
    const v = this.v.copy(pos).project(camera);
    const d = camera.position.distanceTo(pos);
    let yPx = rect.y + (-v.y * 0.5 + 0.5) * rect.h;
    if (lift && this.maxY && yPx >= this.maxY - 2 && v.y >= -1) yPx = this.maxY - 2;
    const vis = v.z < 1 && v.z > -1 && Math.abs(v.x) < 1.15 && Math.abs(v.y) < 1.15 && d < maxDist && yPx < (this.maxY || 1e9);
    this.seen.add(key);
    if (!vis) { show(e, false); return; }
    show(e, true);
    const inner = e.firstChild;
    setCls(inner, cls);
    if (inner.__h !== html) { inner.innerHTML = html; inner.__h = html; e.__sz = null; }
    const x = rect.x + (v.x * 0.5 + 0.5) * rect.w, y = yPx;
    this.items.push({ e, x, y, prio, drop, mid: /^(rlabel|glabel|zlabel)/.test(cls), rx0: rect.x, rx1: rect.x + rect.w, ry0: rect.y, actor: /^(badge|vtag)/.test(cls), ghost: cls.startsWith('glabel') });
  }
  /** screen box (CSS px) of an actor: oriented box half-sizes hx, hy (sim m) at (x, y), heading h, height H */
  actorBox(camera, rect, x, y, hx, hy, h, H) {
    const c = Math.cos(h), sn = Math.sin(h);
    let l = 1e9, r = -1e9, t = 1e9, b = -1e9, n = 0;
    for (const sx of [-1, 1]) for (const sy of [-1, 1]) for (const z of [0, H]) {
      const px = x + c * sx * hx - sn * sy * hy, py = y + sn * sx * hx + c * sy * hy;
      const v = this.v.set(px, z, -py).project(camera);
      if (v.z >= 1 || v.z <= -1) continue;
      const X = rect.x + (v.x * 0.5 + 0.5) * rect.w, Y = rect.y + (-v.y * 0.5 + 0.5) * rect.h;
      l = Math.min(l, X); r = Math.max(r, X); t = Math.min(t, Y); b = Math.max(b, Y); n++;
    }
    if (n < 8 || r - l < 4 || r - l > rect.w * 0.6 || b - t > rect.h * 0.6) return;   // off screen or a close-up subject
    (this.actors || (this.actors = [])).push({ l, r, t, b });
  }
  /** resolve overlaps (higher priority keeps its place, the others move up), then position */
  end() {
    for (const [k, e] of this.pool) if (!this.seen.has(k)) show(e, false);
    const its = this.items;
    for (const it of its) {
      if (!it.e.__sz) { const c = it.e.firstChild; it.e.__sz = [c.offsetWidth, c.offsetHeight]; }
      const [w, h] = it.e.__sz;
      it.l = it.x - w / 2; it.r = it.x + w / 2;
      it.t = it.mid ? it.y - h / 2 : it.y - h; it.b = it.t + h;
      it.dy = 0;
    }
    its.sort((a, b) => b.prio - a.prio || a.y - b.y);
    const placed = [];
    for (const it of its) {
      // off the actors' screen boxes first (a badge, machine tag or decision-ring label must not
      // hide the machine or the worker), then off the labels already placed, then off the panels
      let dx = 0;
      const offActors = () => {
        if (!(it.actor || it.ghost)) return;
        for (let iter = 0; iter < 4; iter++) {
          let hit = null;
          for (const A of this.actors || []) if (it.l + dx < A.r + 3 && it.r + dx > A.l - 3 && it.t + it.dy < A.b + 2 && it.b + it.dy > A.t - 2) { hit = A; break; }
          if (!hit) break;
          const up = hit.t - 6 - it.b;
          if (up >= it.dy || it.t + up < 4) break;
          it.dy = up;
        }
      };
      const offLabels = () => {
        for (let iter = 0; iter < 8; iter++) {
          let hit = null;
          for (const p of placed) if (it.l + dx < p.r + 4 && it.r + dx > p.l - 4 && it.t + it.dy < p.b + 3 && it.b + it.dy > p.t - 3) { hit = p; break; }
          if (!hit) break;
          it.dy = hit.t - 3 - it.b;            // move just above the label it hits
        }
      };
      offActors();
      const dy0 = it.dy;
      if (it.drop === true) {
        // declutter: the label stays where it is or is hidden (never stacked over another label)
        const l = it.l, r = it.r, t = it.t + it.dy, b = it.b + it.dy;
        const hit = (A, mx, my) => r > A.l - mx && l < A.r + mx && b > A.t - my && t < A.b + my;
        const bad = l < it.rx0 + 4 || r > it.rx1 - 4 || t < it.ry0 + 4 || b > (this.maxY || 1e9)
          || placed.some((p) => hit(p, 4, 3))
          || (this.avoid || []).some((A) => hit({ l: A.left, r: A.right, t: A.top, b: A.bottom }, 6, 4));
        if (bad) { show(it.e, false); continue; }
      } else offLabels();
      // keep the label off the HUD panels (cards, machine panel, map stack): the smallest move
      // left, right or down that clears the panel and stays inside the viewport (M7)
      for (let pass = 0; pass < 2; pass++) {
        for (const A of this.avoid || []) {
          const l = it.l + dx, r = it.r + dx, t = it.t + it.dy, b = it.b + it.dy;
          if (!(r > A.left - 6 && l < A.right + 6 && b > A.top - 4 && t < A.bottom + 4)) continue;
          const c = [];
          const dL = A.left - 6 - r, dR = A.right + 6 - l, dD = A.bottom + 4 - t;
          if (l + dL >= it.rx0 + 6) c.push(['x', dL]);
          if (r + dR <= it.rx1 - 6) c.push(['x', dR]);
          if (b + dD <= (this.maxY || 1e9)) c.push(['y', dD]);
          if (!c.length) continue;
          c.sort((p, q) => Math.abs(p[1]) - Math.abs(q[1]));
          if (c[0][0] === 'x') dx += c[0][1]; else it.dy += c[0][1];
        }
      }
      if (it.l + dx < it.rx0 + 6) dx = it.rx0 + 6 - it.l;   // and inside its viewport
      if (it.r + dx > it.rx1 - 6) dx = it.rx1 - 6 - it.r;
      if (it.drop === 'late' || it.drop === 'side') {
        // the panel pass may have put it back on a placed label: move it just below that label
        // (the label above stays), hide it when that runs into a panel or the toolbar
        const hitP = () => placed.find((p) => it.r + dx > p.l - 2 && it.l + dx < p.r + 2 && it.b + it.dy > p.t - 1 && it.t + it.dy < p.b + 1);
        const hitA = () => (this.avoid || []).some((A) => it.r + dx > A.left - 6 && it.l + dx < A.right + 6 && it.b + it.dy > A.top - 4 && it.t + it.dy < A.bottom + 4);
        const bad = () => hitP() || hitA() || it.b + it.dy > (this.maxY || 1e9);
        const dx1 = dx;
        for (let iter = 0, h; iter < 8 && (h = hitP()); iter++) it.dy = h.b + 3 - it.t;
        if (bad() && it.drop === 'side') {
          // left or right of a placed label (in its row, or at its own height): the free place
          // nearest its anchor
          const c = [];
          for (const p of placed) {
            for (const ddy of [dy0, p.t - it.t]) {
              if (it.b + ddy > p.t - 1 && it.t + ddy < p.b + 1) c.push([p.l - 2 - it.r, ddy], [p.r + 2 - it.l, ddy]);
            }
          }
          c.sort((a, b) => Math.hypot(a[0], a[1] - dy0) - Math.hypot(b[0], b[1] - dy0));
          const ok = c.find(([x, ddy]) => { dx = x; it.dy = ddy; return it.l + dx >= it.rx0 + 6 && it.r + dx <= it.rx1 - 6 && it.t + it.dy >= it.ry0 + 4 && !bad(); });
          if (!ok) { dx = dx1; it.dy = dy0; }
        }
        if (bad()) { show(it.e, false); continue; }
      }
      placed.push({ l: it.l + dx, r: it.r + dx, t: it.t + it.dy, b: it.b + it.dy });
      const tr = `translate3d(${(it.x + dx).toFixed(1)}px, ${(it.y + it.dy).toFixed(1)}px, 0)`;
      if (it.e.__tr !== tr) { it.e.style.transform = tr; it.e.__tr = tr; }
      // leader line back to the anchor when the label moved away from it
      const far = it.actor && (Math.abs(it.dy) > 12 || Math.abs(dx) > 12);
      let ld = it.e.__ld;
      if (far) {
        if (!ld) { ld = it.e.__ld = el('i', 'leader'); it.e.appendChild(ld); }
        const len = Math.hypot(dx, it.dy), ang = Math.atan2(-it.dy, -dx);
        const st = `${len.toFixed(1)}px|${ang.toFixed(3)}`;
        if (ld.__st !== st) { ld.style.width = `${len.toFixed(1)}px`; ld.style.transform = `rotate(${ang.toFixed(3)}rad)`; ld.__st = st; }
        show(ld, true);
      } else if (ld) show(ld, false);
    }
  }
  clear() { for (const e of this.pool.values()) e.remove(); this.pool.clear(); }
}

// ------------------------------------------------------------------ HUD

export class Hud {
  constructor(root, handlers = {}) {
    this.root = root;
    this.h = handlers;
    root.classList.add('hud');
    this.toggles = Object.fromEntries(TOGGLES.map(([k]) => [k, true]));
    this.view = null;
    this.compareViews = null;
    this._build();
  }

  _build() {
    const r = this.root;
    r.innerHTML = '';
    this.labelsRoot = el('div', 'labels'); r.appendChild(this.labelsRoot);
    this.labels = new LabelLayer(this.labelsRoot);

    // top-left
    const tl = el('div', 'hud-tl'); r.appendChild(tl); this.tlEl = tl;
    this.titleCard = el('div', 'panel title-card');
    this.titleCard.innerHTML = `<div class="brand"><span class="dot"></span><b>SafeDor Proximity Shield</b><span>armband = tag · machines listen · no GPS</span></div>
      <span class="chip t-group"></span><h1 class="t-title"></h1><p class="t-note"></p>`;
    tl.appendChild(this.titleCard);
    this.tGroup = this.titleCard.querySelector('.t-group');
    this.tTitle = this.titleCard.querySelector('.t-title');
    this.tNote = this.titleCard.querySelector('.t-note');
    this.health = el('div', 'panel health-card');
    this.health.innerHTML = `<div class="hc-head"><b class="hc-id"></b><span class="chip risk hc-risk"></span></div>
      <div class="hc-grid">
        <div class="stat"><div class="k">Core</div><div class="v num hc-core"></div></div>
        <div class="stat"><div class="k">PSI</div><div class="v num hc-psi"></div></div>
        <div class="stat"><div class="k">HR</div><div class="v num hc-hr"></div></div>
        <div class="stat hc-kstat"><div class="k hc-kl">Ring vs healthy</div><div class="v num hc-k"></div></div>
      </div>
      <div class="hc-src"></div><div class="hc-list"></div>`;
    tl.appendChild(this.health);
    this.hc = {};
    for (const k of ['id', 'risk', 'core', 'psi', 'hr', 'k', 'kl', 'kstat', 'src', 'list']) this.hc[k] = this.health.querySelector('.hc-' + k);

    // top-right machines
    this.tr = el('div', 'hud-tr'); r.appendChild(this.tr);
    this.machines = [];

    // banner, toast, caption
    this.banner = el('div', 'hud-banner'); r.appendChild(this.banner);
    this.toast = el('div', 'hud-toast'); r.appendChild(this.toast);
    this.caption = el('div', 'hud-caption'); r.appendChild(this.caption);
    for (const e of [this.banner, this.toast]) show(e, false);

    // bottom-right: minimap + chart
    const br = el('div', 'hud-br'); r.appendChild(br); this.brEl = br;
    this.chartBox = el('div', 'panel chart');
    this.chartBox.innerHTML = `<h3><b>S<sub>p</sub> over the JOS-3 work shift</b><span>lane tractor at cruise</span></h3><canvas></canvas>`;
    br.appendChild(this.chartBox);
    this.chartCanvas = this.chartBox.querySelector('canvas');
    this.mapBox = el('div', 'panel minimap');
    this.mapBox.innerHTML = `<h3><b class="mm-title">Map without GPS</b><span class="mm-sub">UWB ranges only</span><span class="mm-chips"><button class="mm-chip mm-big"></button><button class="mm-chip mm-truth"></button></span></h3>
      <div class="mm-fleet"></div><canvas></canvas><div class="mm-stats num"></div><div class="mm-err num"></div>
      <div class="legend"><span><i style="background:#67e8f9"></i>estimate (2σ)</span><span><i style="border:2px solid #fff;background:none;box-sizing:border-box"></i>true position</span><span class="mm-anchor"><i style="background:#c084fc;border-radius:0"></i>anchor pole</span></div>
      <div class="mm-foot"></div>`;
    br.appendChild(this.mapBox);
    this.mapCanvas = this.mapBox.querySelector('canvas');
    this.mapTitle = this.mapBox.querySelector('.mm-title');
    this.mapSub = this.mapBox.querySelector('.mm-sub');
    this.mapAnchorKey = this.mapBox.querySelector('.mm-anchor');
    this.mapLegend = this.mapBox.querySelector('.legend');
    this.mapFleet = this.mapBox.querySelector('.mm-fleet');
    this.mapStats = this.mapBox.querySelector('.mm-stats');
    this.mapErr = this.mapBox.querySelector('.mm-err');
    this.mapFoot = this.mapBox.querySelector('.mm-foot');
    this.mapChips = this.mapBox.querySelector('.mm-chips');
    this.chipBig = this.mapBox.querySelector('.mm-big');
    this.chipTruth = this.mapBox.querySelector('.mm-truth');
    this.chipTruth.textContent = SM_TEXT.truth;
    this.chipTruth.title = SM_TEXT.truthTip;
    setText(this.mapFoot, SM_TEXT.foot);
    this.chipBig.onclick = () => this.h.onMapBig && this.h.onMapBig(!this.mapBig);
    this.chipTruth.onclick = () => this.h.onTruth && this.h.onTruth(!this.truth);
    this.mapBig = false; this.truth = false;
    this.sitePanel = null;

    // compare strip
    this.cmpStrip = el('div', 'compare-strip'); r.appendChild(this.cmpStrip);
    this.cmpDivider = el('div', 'compare-divider'); r.appendChild(this.cmpDivider);

    // bottom: toolbar + timeline
    const bottom = el('div', 'hud-bottom'); r.appendChild(bottom);
    this.bottomEl = bottom;
    const tb = el('div', 'panel toolbar'); bottom.appendChild(tb);
    this.toolbarEl = tb;                 // lead/lead.js adds its "Site lead view" button here
    this.btnMenu = el('button', 'primary', 'Scenarios ▾'); tb.appendChild(this.btnMenu);
    this.btnPresent = el('button', '', '▶ Presentation'); tb.appendChild(this.btnPresent);
    this.btnCompare = el('button', '', 'Compare heat'); tb.appendChild(this.btnCompare);
    tb.appendChild(el('div', 'sep'));
    tb.appendChild(el('span', 'label', 'Camera'));
    this.camBtns = {};
    for (const c of CAMS) { const b = el('button', '', CAM_SHORT[c]); b.title = CAM_LABELS[c]; b.onclick = () => this.h.onCam && this.h.onCam(c); tb.appendChild(b); this.camBtns[c] = b; }
    tb.appendChild(el('div', 'sep'));
    const tg = el('span', 'tg'); tb.appendChild(tg);
    tg.appendChild(el('span', 'label', 'Show'));
    this.layersBtn = el('button', 'layers-btn', 'Layers ▾'); tb.appendChild(this.layersBtn);
    this.layersMenu = el('div', 'panel menu layers-menu'); this.root.appendChild(this.layersMenu);
    this.layersBtn.onclick = () => this.layersMenu.classList.toggle('open');
    this.togBtns = {};
    for (const [k, label, tip] of TOGGLES) {
      const flip = () => { this.setToggle(k, !this.toggles[k]); this.h.onToggle && this.h.onToggle(k, this.toggles[k]); };
      const b = el('button', 'on', label); b.onclick = flip; tg.appendChild(b);
      const b2 = el('button', 'on item', label); b2.onclick = flip; this.layersMenu.appendChild(b2);
      if (tip) { b.title = tip; b2.title = tip; }
      this.togBtns[k] = [b, b2];
    }
    const hb = el('button', '', 'Hide'); hb.title = 'Hide the HUD (H)'; hb.onclick = () => this.h.onHud && this.h.onHud(false); tb.appendChild(hb);

    const tlp = el('div', 'panel timeline'); bottom.appendChild(tlp);
    this.btnPlay = el('button', 'play', '❚❚'); tlp.appendChild(this.btnPlay);
    this.timeText = el('div', 'time num', '0.0 / 0.0 s'); tlp.appendChild(this.timeText);
    this.track = el('div', 'track'); tlp.appendChild(this.track);
    this.track.innerHTML = '<div class="rail"></div><div class="fill"></div><div class="marks"></div><div class="head"></div>';
    this.trackFill = this.track.querySelector('.fill');
    this.trackHead = this.track.querySelector('.head');
    this.trackMarks = this.track.querySelector('.marks');
    const sp = el('div', 'speeds'); tlp.appendChild(sp);
    this.speedBtns = {};
    for (const s of [0.25, 0.5, 1, 2, 4]) { const b = el('button', '', `${s}×`); b.onclick = () => this.h.onSpeed && this.h.onSpeed(s); sp.appendChild(b); this.speedBtns[s] = b; }

    // menu
    this.menu = el('div', 'panel menu'); r.appendChild(this.menu);
    this.btnMenu.onclick = () => this.menu.classList.toggle('open');
    this.btnPresent.onclick = () => this.h.onPresent && this.h.onPresent();
    this.btnCompare.onclick = () => this.h.onCompare && this.h.onCompare();
    this.btnPlay.onclick = () => this.h.onPlayPause && this.h.onPlayPause();

    // scrub
    let drag = false;
    const seek = (e) => {
      const b = this.track.getBoundingClientRect();
      const f = Math.min(1, Math.max(0, (e.clientX - b.left) / b.width));
      if (this.h.onSeek && this._dur) this.h.onSeek(f * this._dur);
    };
    this.track.addEventListener('pointerdown', (e) => { drag = true; this.track.setPointerCapture(e.pointerId); seek(e); });
    this.track.addEventListener('pointermove', (e) => { if (drag) seek(e); });
    this.track.addEventListener('pointerup', () => { drag = false; });

    this.showBtn = el('button', 'hud-show', 'Show HUD'); r.appendChild(this.showBtn);
    this.showBtn.onclick = () => this.h.onHud && this.h.onHud(true);

    // presentation layer (director): step chip, full-screen overlay card, freeze tint, dip to black,
    // progress line. All driven by presentation time (deterministic, no CSS transitions).
    this.stepChip = el('div', 'pres-step'); tl.insertBefore(this.stepChip, tl.firstChild);
    this.overlay = el('div', 'pres-overlay'); r.appendChild(this.overlay);
    this.freeze = el('div', 'pres-freeze'); r.appendChild(this.freeze);
    this.fadeEl = el('div', 'pres-fade'); r.appendChild(this.fadeEl);
    this.progress = el('div', 'pres-progress', '<i></i>'); r.appendChild(this.progress);
    this.progressBar = this.progress.firstChild;
    for (const e of [this.stepChip, this.overlay, this.freeze, this.fadeEl, this.progress]) show(e, false);
  }

  /** presentation layout: { panels: [...], step, total, label, compare } or null to leave it */
  setPresent(cfg) {
    const r = this.root;
    for (const c of [...r.classList]) if (c.startsWith('p-')) r.classList.remove(c);
    r.classList.toggle('presenting', !!cfg);
    show(this.progress, !!cfg);
    if (!cfg) { show(this.stepChip, false); show(this.freeze, false); show(this.fadeEl, false); return; }
    for (const p of cfg.panels || []) r.classList.add('p-' + p);
    setHtml(this.stepChip, `<b>${cfg.step} / ${cfg.total}</b><span>${esc(cfg.label || '')}</span>`);
    show(this.stepChip, !!cfg.label);
    this._mapBounds = null;
  }

  /** full-screen card (title / results); html null hides it */
  setOverlay(html, kind) {
    if (!html) { show(this.overlay, false); return; }
    setHtml(this.overlay, html);
    setCls(this.overlay, 'pres-overlay ' + (kind || ''));
    show(this.overlay, true);
  }
  setOverlayOpacity(a) { const v = (+a).toFixed(3); if (this.overlay.style.opacity !== v) this.overlay.style.opacity = v; }

  /** dip-to-black amount 0..1 and the red freeze tint 0..1 */
  setFade(a, freeze = 0) {
    const fa = Math.max(0, Math.min(1, +a || 0)), fr = Math.max(0, Math.min(1, +freeze || 0));
    show(this.fadeEl, fa > 0.001);
    if (fa > 0.001) this.fadeEl.style.opacity = fa.toFixed(3);
    show(this.freeze, fr > 0.001);
    if (fr > 0.001) this.freeze.style.opacity = fr.toFixed(3);
  }

  /** thin progress line of the presentation */
  setPresentClock(T, total) {
    const w = `${Math.max(0, Math.min(100, (T / (total || 1)) * 100)).toFixed(2)}%`;
    if (this.progressBar.style.width !== w) this.progressBar.style.width = w;
  }

  setIndex(index, summary, curve) {
    this.index = index || [];
    this.summary = summary;
    this.curve = curve;
    const groups = new Map();
    for (const it of this.index) { if (!groups.has(it.group)) groups.set(it.group, []); groups.get(it.group).push(it); }
    // GROUP_ORDER first (construction on top), any other group after them in data order
    const rank = (g) => { const i = GROUP_ORDER.indexOf(g); return i < 0 ? GROUP_ORDER.length : i; };
    const sorted = [...groups].map((e, i) => [e, i]).sort((a, b) => rank(a[0][0]) - rank(b[0][0]) || a[1] - b[1]).map((e) => e[0]);
    this.menu.innerHTML = '';
    for (const [g, items] of sorted) {
      this.menu.appendChild(el('h4', '', GROUP_TITLES[g] || g));
      for (const it of items) {
        const d = el('div', 'item', `<span>${esc(it.title)}</span><span>${it.kind === 'curve' ? 'chart' : Math.round(it.duration) + ' s'}</span>`);
        d.dataset.key = it.key;
        d.onclick = () => { this.menu.classList.remove('open'); this.h.onScenario && this.h.onScenario(it.key); };
        this.menu.appendChild(d);
      }
    }
  }

  setScenario(view) {
    this.view = view;
    const m = view.data.meta;
    setText(this.tGroup, GROUP_TITLES[view.group] || view.group || '');
    setText(this.tTitle, view.title || m.title || view.key);
    // product name: the construction scenes use the new name (SafeFlow, as the site storyboard P1);
    // the farm scenes keep theirs
    setText(this.titleCard.querySelector('.brand b'), themeOf(m) === 'construction' ? 'SafeFlow Proximity Shield' : 'SafeDor Proximity Shield');
    let note = noteText(view.note || m.note || '');
    // the exporter writes the armband fall event with 1 decimal; the card quotes the first health
    // row with the fall flag (2 decimals): use that one everywhere (m5)
    const tf = fallReportT(view.timeline, 0);
    if (tf != null) note = note.replace(/fall event at \d+(?:\.\d+)? s/, `fall event at ${tf.toFixed(2)} s`);
    this.noteShown = note;
    setText(this.tNote, note);
    for (const it of this.menu.querySelectorAll('.item')) it.classList.toggle('cur', it.dataset.key === view.key);
    // machine panels
    this.tr.innerHTML = '';
    this.machines = [];
    this.fleet = null;
    // construction site (theme flag, SPEC 6.1): machine names, task chips, the UWB site map
    const site = themeOf(m) === 'construction';
    this.site = site;
    this.root.classList.toggle('site', site);
    this.sitePanel = m.sitemap ? new SiteMapPanel(view.siteMap || new SiteMapData(m), m) : null;
    this.tr.classList.toggle('fleet-on', m.vehicles.length > 1);
    if (m.vehicles.length > 1) { this.fleet = fleetPanel(m.vehicles.length, site); this.tr.appendChild(this.fleet.root); }
    else this.machines = m.vehicles.map(() => { const P = machinePanel(false); this.tr.appendChild(P.root); return P; });
    // banner for the baseline
    if (m.safety === false) {
      const tc = view.data.metrics && view.data.metrics.t_contact;
      const goes = site ? 'Without the shield the machine keeps going' : 'the tractor keeps going';
      setHtml(this.banner, `WITHOUT PROXIMITY SHIELD<small>${tc != null ? `${goes}: contact at t = ${tc.toFixed(2)} s, replay frozen before contact` : site ? goes : 'no safety layer'}</small>`);
      show(this.banner, true);
    } else show(this.banner, false);
    // chart only for the JOS-3 group
    this.showChart = view.group === 'jos3' && !!this.curve;
    show(this.chartBox, this.showChart);
    // the map panel: "Site map from UWB" (estimates only) on the construction site
    const sp = !!this.sitePanel;
    this.mapBox.classList.toggle('site', sp);
    setText(this.mapTitle, sp ? SM_TEXT.header : 'Map without GPS');
    this.mapSub.textContent = sp ? SM_TEXT.sub : m.map_mode === 'anchored' ? `UWB ranges + ${(m.anchors || []).length} anchor poles` : m.map_mode === 'relative' ? 'UWB ranges only, no anchors' : 'UWB ranges from the machines';
    for (const e of [this.mapChips, this.mapStats, this.mapErr, this.mapFoot, this.mapFleet]) show(e, sp);
    show(this.mapLegend, !sp);
    for (const b of this.togBtns.sitemap || []) show(b, sp);
    // legend: the anchor-pole key only when the run has anchor poles (m5)
    if (this.mapAnchorKey) this.mapAnchorKey.style.display = (m.anchors && m.anchors.length) ? '' : 'none';
    // camera button: the chase camera follows "the machine" on the site
    if (this.camBtns.chase) { setText(this.camBtns.chase, (site ? CAM_SHORT_SITE : CAM_SHORT).chase); this.camBtns.chase.title = (site ? CAM_LABELS_SITE : CAM_LABELS).chase; }
    this._applyMapBig();
    this._mapBounds = null;
    this._markers(view);
    this.labels.clear();
  }

  /** big site map (construction only; key M): hides the top-left cards, folds the fleet rows into the map header */
  setMapBig(on) { this.mapBig = !!on; this._applyMapBig(); }
  /** truth overlay on the site map (key T): the simulator's ground truth, labelled as such */
  setTruth(on) { this.truth = !!on; this.chipTruth.classList.toggle('on', this.truth); }
  /** true while the big site map is on screen (never in the site-lead view) */
  get mapBigOn() { return !!(this.sitePanel && this.mapBig && !this.lead); }
  /**
   * site-lead view (lead/lead.js): the developer panels step aside (CSS body.px-lead), the big map
   * stays off (the user's choice is kept for the developer view), and the 3D labels keep only the
   * machine tags, the zone names and the help-walk story (no worker badges, anchors or ranges).
   */
  setLead(on) { this.lead = !!on; this.root.classList.toggle('lead', this.lead); this._applyMapBig(); this.labels.clear(); }
  _applyMapBig() {
    const big = this.mapBigOn;
    this.root.classList.toggle('map-big', big);
    setText(this.chipBig, this.mapBig ? SM_TEXT.close : SM_TEXT.big);
    this.chipBig.classList.toggle('on', !!this.mapBig);
    this.chipTruth.classList.toggle('on', !!this.truth);
    if (this.sitePanel) { show(this.mapFoot, !!this.mapBig); show(this.mapFleet, !!this.mapBig); }
  }

  /** live runs: re-draw the timeline markers after new decision events (cheap, no rebuild) */
  refreshEvents(view = this.view) { if (view) this._markers(view); }

  _markers(view) {
    const tl = view.timeline, m = view.data.meta;
    const dur = view.tMax || tl.duration;
    this._dur = dur;
    const box = this.trackMarks;
    box.innerHTML = '';
    const pct = (t) => `${Math.min(100, Math.max(0, (t / dur) * 100)).toFixed(3)}%`;
    // every marker gets a label (m6): labels stay inside the track (left / right aligned near the
    // ends) and go to a second row when they would overlap the previous one
    const trackPx = Math.max(200, box.clientWidth || 900);
    const reqs = [];
    // prio (construction pins): lower is placed first; drop = hide the label (the mark and its
    // tooltip stay) when it fits no row, instead of drawing it over another label
    const add = (t, cls, title, label, tLabel = t, short = null, prio = 0, drop = false) => {
      if (t == null || t > dur + 1e-6) return;
      const d = el('div', 'mk ' + cls); d.style.left = pct(t); d.title = title; box.appendChild(d);
      if (label) reqs.push({ t: tLabel, title, label, short, prio, drop });
    };
    // two rows (above / below the rail), placed in time order; a label that fits neither row is
    // shortened, then put where it overlaps least
    const placeAll = () => {
      const rows = [[], []];
      const span = (txt, tL) => {
        const p = (tL / dur) * 100, wPct = (txt.length * 8.6 + 8) / trackPx * 100;
        let a0 = p - wPct / 2, align = 0;
        if (p + wPct / 2 > 99) { align = 1; a0 = p - wPct; } else if (p - wPct / 2 < 1) { align = -1; a0 = p; }
        return { txt, a0, a1: a0 + wPct, align };
      };
      const over = (r, S) => rows[r].reduce((acc, q) => acc + Math.max(0, Math.min(q[1], S.a1 + 0.8) - Math.max(q[0], S.a0 - 0.8)), 0);
      reqs.sort((x, y) => x.prio - y.prio || x.t - y.t);
      for (const q of reqs) {
        let S = span(q.label, q.t);
        let row = [0, 1].find((r) => over(r, S) === 0);
        if (row == null) { const S2 = span(q.label.replace(/(\d+\.\d)\d s$/, '$1').replace(/ s$/, ''), q.t); const r2 = [0, 1].find((r) => over(r, S2) === 0); if (r2 != null) { S = S2; row = r2; } }
        // a short form of the label (construction pins: "Crane slows") when the long one fits no row
        if (row == null && q.short) { const S3 = span(q.short, q.t); const r3 = [0, 1].find((r) => over(r, S3) === 0); if (r3 != null) { S = S3; row = r3; } }
        if (row == null && q.drop) continue;
        if (row == null) row = over(0, S) <= over(1, S) ? 0 : 1;
        rows[row].push([S.a0, S.a1]);
        const l = el('div', 'mk-label', esc(S.txt)); l.style.left = pct(q.t); l.title = q.title; box.appendChild(l);
        if (S.align === 1) l.style.transform = 'translateX(calc(-100% + 0.2rem))';
        else if (S.align === -1) l.style.transform = 'translateX(-0.2rem)';
        if (row === 1) l.classList.add('row2');
      }
    };
    const win = (t0, t1, title) => { if (t0 == null) return; const d = el('div', 'win'); d.style.left = pct(t0); d.style.width = `${(((Math.min(t1, dur) - t0) / dur) * 100).toFixed(3)}%`; d.title = title; box.appendChild(d); };
    const roster = m.roster || [];
    for (const w of m.dropouts || []) {
      // a worker who has not entered the scene yet is listed as a dropout from t = 0: not a radio loss
      if (roster.some((r) => r[0] === w[2] && Math.abs(r[1] - w[1]) < 1e-6 && w[0] <= tl.t0 + 1e-6)) continue;
      win(w[0], w[1], 'ranges lost');
    }
    for (const w of m.go_drops || []) win(w[0], w[1], 'GO link lost');
    const ev = tl.events.slice(1).filter((e) => e[0] > tl.t0 + 1e-6);
    if (themeOf(m) === 'construction') { this._siteMarkers(view, ev, add); placeAll(); return; }
    const single = m.vehicles.length === 1;
    const vShort = (id) => (/^tractor-(\d+)$/.test(id) ? 'T' + id.match(/(\d+)$/)[1] : id);
    // every marker gets a short label (m7); events closer than 0.4 s share one label
    const groups = [];
    for (const e of ev) { const g = groups[groups.length - 1]; if (g && e[0] - g[0][0] < 0.4) g.push(e); else groups.push([e]); }
    for (const g of groups) {
      const title = g.map((e) => `${e[0].toFixed(2)} s ${e[1]} ${e[2]}: ${humanReason(String(e[3] || '').split('; ')[0])}`).join('\n');
      let label;
      if (single) label = g.length === 1 ? `${g[0][2]} ${g[0][0].toFixed(2)} s` : `${g.map((e) => e[2]).join('→')} ${g[0][0].toFixed(2)} s`;
      else {
        const last = new Map();
        for (const e of g) last.set(e[1], e[2]);
        label = `${[...last].map(([id, c]) => `${vShort(id)} ${c}`).join(' · ')} ${g[0][0].toFixed(2)} s`;
      }
      g.forEach((e, i) => add(e[0], e[2], title, i === g.length - 1 ? label : null, g[0][0]));
    }
    const sm = m.scenario_meta || {};
    if (sm.t_appear != null) add(sm.t_appear, 'info', 'worker steps out of the shed', 'steps out');
    if (sm.fall_at != null) add(sm.fall_at, 'info', 'worker falls', 'falls');
    for (const w of m.workers) if (w.sprint) add(w.sprint.t0, 'info', 'panic sprint starts', 'sprint');
    const tc = view.data.metrics && view.data.metrics.t_contact;
    if (m.safety === false && tc != null) add(Math.min(tc, dur), 'contact', `contact at ${tc.toFixed(2)} s (replay stops before it)`, `contact ${tc.toFixed(2)} s`);
    placeAll();
  }

  /**
   * construction pins: every SLOW / STOP gets a mark; only the first SLOW / STOP of each
   * (machine, worker) encounter gets a label "{Kind} slows: {role} {r} m away" ("stops while
   * digging" when the backhoe was digging). Numbers from the event's own reason (decision.js).
   */
  _siteMarkers(view, ev, add) {
    const tl = view.timeline, m = view.data.meta;
    const SHORT_KIND = { backhoe_loader: 'Backhoe', wrecking_crane: 'Crane' };
    const cols = (m.cols && m.cols.v) || [];
    const ti = cols.indexOf('task_idx'), tn = m.task_names || [];
    const seen = new Set();
    // the three story encounters (E1-E3) are placed before every other pin, so their labels keep
    // the full text when the track is crowded
    if (!view._encT) { const E = encounters(view.data) || {}; view._encT = [E.e1, E.e2, E.e3].filter((x) => x != null); }
    const isEnc = (t) => view._encT.some((x) => Math.abs(x - t) < 1e-6);
    for (const e of ev) {
      const first = parseReason(String(e[3] || '').split('; ')[0]);
      const title = `${e[0].toFixed(2)} s ${e[1]} ${e[2]}: ${humanReason(first.raw)}`;
      const i = m.vehicles.findIndex((v) => v.id === e[1]);
      const kind = i >= 0 ? m.vehicles[i].kind : '';
      let label = null, short = null, prio = 0;
      if ((e[2] === 'SLOW' || e[2] === 'STOP') && first.worker && !seen.has(e[1] + '|' + first.worker)) {
        seen.add(e[1] + '|' + first.worker);
        const k = Math.max(0, Math.min(tl.frames.length - 1, Math.round((e[0] - tl.t0) / tl.dt)));
        const digging = ti >= 0 && i >= 0 && tn[tl.frames[k].v[i][ti]] === 'dig';
        const verb = e[2] === 'SLOW' ? 'slows' : digging ? 'stops while digging' : 'stops';
        const role = workerRole(m, first.worker) || first.worker;
        const K = SHORT_KIND[kind] || KIND_NAME[kind] || e[1];
        label = `${K} ${verb}: ${role}${first.r != null ? ` ${first.r.toFixed(1)} m away` : ''}`;
        short = `${K} ${e[2] === 'SLOW' ? 'slows' : 'stops'}`;
        // STOPs first, then SLOWs; a SLOW in the first second is the start state (workers already
        // inside the slow zone at t = 0), labelled only if there is room
        prio = isEnc(e[0]) ? -1 : e[2] === 'STOP' ? 0 : e[0] - tl.t0 < 1 ? 2 : 1;
      }
      add(e[0], e[2], title, label, e[0], short, prio, true);
    }
  }

  setCompare(views) {
    this.compareViews = views;
    this.root.classList.toggle('compare', !!views);
    this.cmpStrip.classList.toggle('on', !!views);
    this.cmpStrip.innerHTML = '';
    this.cmp = [];
    if (!views) return;
    for (const v of views) {
      const col = el('div', 'compare-col');
      const title = el('div', 'panel cmp-title', esc(v.label || v.title));
      col.appendChild(title);
      const row = el('div', 'row');
      const P = machinePanel(true);
      row.appendChild(P.root);
      const hc = el('div', 'panel health-card');
      hc.style.minWidth = '15rem';
      hc.innerHTML = `<div class="hc-head"><b class="hc-id"></b><span class="chip risk hc-risk"></span></div><div class="hc-grid" style="grid-template-columns:repeat(3,1fr)">
        <div class="stat"><div class="k">Core</div><div class="v num hc-core"></div></div><div class="stat"><div class="k">PSI</div><div class="v num hc-psi"></div></div>
        <div class="stat hc-kstat"><div class="k hc-kl">Ring vs healthy</div><div class="v num hc-k"></div></div></div>`;
      row.appendChild(hc);
      col.appendChild(row);
      this.cmpStrip.appendChild(col);
      const H = {};
      for (const k of ['id', 'risk', 'core', 'psi', 'k', 'kl', 'kstat']) H[k] = hc.querySelector('.hc-' + k);
      this.cmp.push({ P, H });
    }
  }

  setCaption(text, sub, opacity = 1) {
    if (!text) { this.caption.classList.remove('on'); return; }
    setHtml(this.caption, `<span class="cap-main">${esc(text)}</span>` + (sub ? `<small>${esc(sub)}</small>` : ''));
    this.caption.classList.add('on');
    const o = Math.max(0, Math.min(1, opacity)).toFixed(3);
    if (this.caption.style.opacity !== o) this.caption.style.opacity = o;
  }

  setHidden(on) { this.root.classList.toggle('hidden', !!on); }
  setAuto(on) { this.root.classList.toggle('auto', !!on); }
  setToggle(k, on) { this.toggles[k] = !!on; for (const b of this.togBtns[k] || []) b.classList.toggle('on', !!on); }

  // ---------------------------------------------------------------- per frame

  update(info) {
    const { t, playing, speed, camMode, views } = info;
    const main = views[0];
    if (!main) return;
    const tl = main.timeline, s = main.state, m = tl.meta;
    // timeline
    const dur = this._dur || tl.duration;
    setText(this.timeText, `${fmt(t, 1)} / ${fmt(dur, 1)} s`);
    const f = Math.min(1, Math.max(0, t / dur));
    const pc = `${(f * 100).toFixed(3)}%`;
    if (this.trackHead.style.left !== pc) { this.trackHead.style.left = pc; this.trackFill.style.width = pc; }
    setText(this.btnPlay, playing ? '❚❚' : '▶');
    for (const [k, b] of Object.entries(this.speedBtns)) b.classList.toggle('on', +k === speed);
    for (const [k, b] of Object.entries(this.camBtns)) b.classList.toggle('on', k === camMode);
    // close cameras (armband, worker, cab): the map stack would sit on the subject; hide it (M7)
    this.root.classList.toggle('cam-close', ['closeup', 'follow', 'cab'].includes(camMode));
    this._camMode = camMode;
    // --hud-bottom-h: the measured toolbar + timeline height (it wraps to 2 rows on narrow screens);
    // the map stack and the menus sit above it
    const bt = this.bottomEl.getBoundingClientRect();
    const bh = bt.height > 0 ? Math.round(window.innerHeight - bt.top) : 0;
    if (bh > 0 && bh !== this._bottomH) { this._bottomH = bh; this.root.style.setProperty('--hud-bottom-h', bh + 'px'); }
    this.btnCompare.classList.toggle('on', !!this.compareViews);

    if (this.compareViews) {
      views.forEach((v, i) => {
        const C = this.cmp[i];
        if (!C) return;
        updateMachine(C.P, v.state.vehicles[0], v.timeline, v.timeline.meta.safety !== false);
        this._healthMini(C.H, v.state.workers[0], v.timeline);
      });
    } else if (!this.lead) {
      // (site-lead view: these panels are hidden and the health card's body data is not drawn at all)
      if (this.fleet) s.vehicles.forEach((v, i) => updateFleetRow(this.fleet.rows[i], v, m.safety !== false));
      else s.vehicles.forEach((v, i) => this.machines[i] && updateMachine(this.machines[i], v, tl, m.safety !== false));
      this._healthCard(s, tl, main);
      this._toast(t, tl);
      if (this.showChart) this._chart(this.view);
      if (!this.root.classList.contains('hidden')) { if (this.sitePanel) this._siteMap(s, tl, t); else this._minimap(s, tl); }
    }
    // labels
    this.labels.begin();
    // site-lead view: no toolbar; the labels stop above the footer line
    const foot = this.lead ? document.getElementById('px-footer') : null;
    this.labels.maxY = this.lead ? (foot ? foot.getBoundingClientRect().top : window.innerHeight) - 6 : bt.top - 6;
    // labels keep off every visible HUD panel (cards, machine panels, map / chart stack)
    const av = [];
    const addR = (e) => { if (!e) return; const b = e.getBoundingClientRect(); if (b.width > 0 && b.height > 0) av.push(b); };
    addR(this.brEl);
    addR(this.toast); addR(this.banner);
    for (const c of this.tlEl.children) addR(c);
    for (const c of this.tr.children) addR(c);
    if (this.compareViews) for (const c of this.cmpStrip.querySelectorAll('.panel')) addR(c);
    // panels from outside the HUD (the sandbox's LIVE DRIVE card): () -> elements, hidden ones skip
    if (this.extraAvoid) for (const e of this.extraAvoid() || []) addR(e);
    if (this.lead && this.leadAvoid) for (const e of this.leadAvoid() || []) addR(e);
    this.labels.avoid = av;
    if (this.toggles.labels && !this.root.classList.contains('hidden')) for (const v of views) this._labels(v);
    this.labels.end();
  }

  _focusWorker(s, m) {
    // a drive (meta.drive, live and its replay): the band's worker, not a scripted crew member
    const dw = m && m.drive ? m.drive.worker_index : null;
    if (Number.isInteger(dw) && s.workers[dw]) return dw;
    for (const v of s.vehicles) if (v.worst >= 0 && v.cmd >= 1) return v.worst;
    for (const v of s.vehicles) if (v.worst >= 0) return v.worst;
    return 0;
  }

  _healthCard(s, tl, view) {
    const j = this._focusWorker(s, tl.meta);
    const w = s.workers[j];
    if (!w) { show(this.health, false); return; }
    show(this.health, true);
    const H = this.hc;
    const st = workerStatus(w);
    const role = w.spec.role;
    setText(H.id, role ? `Worker ${w.id} · ${role} · armband ${w.spec.tag_side} arm` : `Worker ${w.id} · armband ${w.spec.tag_side} arm`);
    setText(H.risk, st.text);
    setCls(H.risk, 'chip risk hc-risk ' + st.cls);
    const h = w.health;
    setHtml(H.core, h.core == null ? '–' : `${fmt(h.core, 1)}<small>°C</small>`);
    setText(H.psi, h.psi == null ? '–' : fmt(h.psi, 1));
    setHtml(H.hr, h.hr == null ? '–' : `${Math.round(h.hr)}<small>bpm</small>`);
    setRingStat(H, w, tl);
    const extra = [];
    if (h.state && h.state !== 'working') extra.push(h.state);
    if (h.alertness != null) extra.push(`alertness ${fmt(h.alertness, 2)}`);
    if (w.fallen && !h.fall) { const tf = fallReportT(tl, j); extra.push(tf != null && tf > s.t ? `fall not yet reported (armband reports at ${tf.toFixed(2)} s)` : 'fall not yet reported'); }
    else if (w.fallen) extra.push('fall reported by the armband');
    if (!w.canSelfEvade) extra.push('cannot self-evade');
    setHtml(H.src, `Source: <b>${esc(sourceText(w.spec.health_source))}</b>${extra.length ? ' · ' + esc(extra.join(' · ')) : ''}`);
    if (s.workers.length > 1) {
      // same vocabulary as the 3D badges: risk colour dot, plus "in zone" when a machine acts on them.
      // More than 6 workers (construction crew of 16): the ones in a zone or at risk, then "+{n} ok"
      const item = (q) => { const r = workerStatus(q); return `<span class="w"><i style="background:${RISK_HEX[r.cls] || RISK_HEX.unknown}"></i>${esc(q.id)} <span class="muted">${esc(r.text.toLowerCase())}</span>${q.alert ? ` <b style="color:${CMD_HEX[CMDS[q.alertCmd]] || CMD_HEX.SLOW}">in zone</b>` : ''}</span>`; };
      let list = s.workers;
      let more = '';
      if (s.workers.length > 6) {
        const hot = (q) => q.alert || q === w || !['ok', 'unknown'].includes(workerStatus(q).cls);
        list = s.workers.filter(hot).slice(0, 6);
        const n = s.workers.length - list.length;
        if (n > 0) more = `<span class="w more muted">+${n} ok</span>`;
      }
      setHtml(H.list, list.map(item).join('') + more);
      show(H.list, true);
    } else show(H.list, false);
  }

  _healthMini(H, w, tl) {
    if (!w) return;
    const st = workerStatus(w);
    setText(H.id, w.id);
    setText(H.risk, st.text); setCls(H.risk, 'chip risk hc-risk ' + st.cls);
    setHtml(H.core, w.health.core == null ? '–' : `${fmt(w.health.core, 1)}<small>°C</small>`);
    setText(H.psi, w.health.psi == null ? '–' : fmt(w.health.psi, 1));
    setRingStat(H, w, tl);
  }

  _toast(t, tl) {
    let e = null;
    for (const ev of tl.events) { if (ev[0] > t + 1e-9) break; if (ev[0] > tl.t0 + 1e-6) e = ev; }
    if (!e || t - e[0] > EVENT_PIN || tl.meta.safety === false) { show(this.toast, false); return; }
    const reason = (e[3] || '').split('; ')[0];
    setHtml(this.toast, `<b style="color:${CMD_HEX[e[2]] || "#fff"}">${esc(e[2])}</b>${esc(e[1])} · ${e[0].toFixed(2)} s<br><span class="muted">${esc(humanReason(reason))}</span>`);
    setCls(this.toast, 'hud-toast ' + e[2]);
    show(this.toast, true);
  }

  _labels(view) {
    const { state: s, timeline: tl, camera, rect, actors, fx, prefix = '' } = view;
    const v3 = new THREE.Vector3();
    if (themeOf(tl.meta) === 'construction') { this._siteLabels(view, v3); return; }
    s.workers.forEach((w, j) => {
      const st = workerStatus(w);
      const risk = st.cls;
      const pos = actors ? actors.headWorld(j, v3) : v3.set(w.x, 2.0, -w.y);
      if (w.fallen) pos.y = Math.max(0.9, pos.y * 0.45);
      const h = w.health;
      const parts = [];
      if (s.workers.length > 2) {            // crowded scenes: id + risk only, details in the health card
        this.labels.put(prefix + 'w' + j, `badge ${risk}${w.alert ? ' alert' : ''}`, `<b>${esc(w.id)}</b><span class="rk">${esc(st.text)}</span>`, pos, camera, rect, 200, 3);
        return;
      }
      if (h.core != null) parts.push(`${fmt(h.core, 1)} °C`);
      if (h.psi != null) parts.push(`PSI ${fmt(h.psi, 1)}`);
      const rk = ringStat(w, tl);
      parts.push(rk.badge);
      const html = `<b>${esc(w.id)}</b><span class="rk">${esc(st.text)}</span>${parts.join(' · ')}`;
      this.labels.put(prefix + 'w' + j, `badge ${risk}${w.alert ? ' alert' : ''}`, html, pos, camera, rect, 160, 3);
    });
    // screen boxes of the actors: labels move off them (with a leader line) instead of covering
    // the machine or the worker they point at (m8)
    s.workers.forEach((w) => {
      const H = (w.spec.height || 1.7) * (w.fallen ? 0.35 : 1.05), R = w.fallen ? (w.spec.height || 1.7) * 0.6 : 0.4;
      this.labels.actorBox(camera, rect, w.x, w.y, R, R, 0, H);
    });
    s.vehicles.forEach((v) => {
      const L = v.spec.length || 3.5, Wd = v.spec.width || 2;
      this.labels.actorBox(camera, rect, v.x, v.y, L / 2, Wd / 2, v.heading, v.kind === 'robot' ? 1.2 : 2.7);
    });
    s.vehicles.forEach((v, i) => {
      const cmd = v.failsafe ? 'FAIL' : CMDS[v.cmd];
      const h = v.kind === 'robot' ? 1.6 : 3.6;
      const txt = tl.meta.safety === false ? `${v.id} · no shield` : `${v.id} · ${v.failsafe ? 'FAIL-SAFE STOP' : CMDS[v.cmd]}`;
      this.labels.put(prefix + 'v' + i, 'vtag ' + (tl.meta.safety === false ? 'OFF' : cmd), esc(txt), v3.set(v.x, h, -v.y), camera, rect, 220, 2);
    });
    // several machines: only the range each machine acts on (its closest worker), not every link
    const keep = s.vehicles.length > 1 ? new Set(s.vehicles.map((v, i) => (v.worst >= 0 ? v.worst + ':' + i : '')).filter(Boolean)) : null;
    if (fx) for (const L of fx.rangeLabels) {
      if (L.kind === 'ghost') {
        if (!fx.enabled.rings) continue;
        // first candidate spot on the ring that is on screen, above the toolbar and away from the worker
        const pw = L.worker ? L.worker.clone().project(camera) : null;
        let pos = null;
        for (const q of L.alts || [L.pos]) {
          const p = q.clone().project(camera);
          if (p.z <= -1 || p.z >= 1 || Math.abs(p.x) > 0.8 || p.y < -0.62 || p.y > 0.8) continue;
          if (pw && Math.hypot((p.x - pw.x) * rect.w, (p.y - pw.y) * rect.h) < 260) continue;
          pos = q; break;
        }
        if (pos) this.labels.put(prefix + 'g' + L.key, 'glabel ' + (CMDS[L.cmd] || 'GO'), esc(L.text), pos, camera, rect, 160, 1);
        continue;
      }
      if (fx.enabled.pulses && (!keep || keep.has(L.key))) this.labels.put(prefix + 'r' + L.key, 'rlabel' + (L.nlos ? ' nlos' : ''), esc(L.text), L.pos, camera, rect, 90, 0);
    }
    for (const a of tl.meta.anchors || []) this.labels.put(prefix + 'a' + a[0], 'alabel', `${esc(a[0])} anchor`, v3.set(a[1], 3.4, -a[2]), camera, rect, 260);
  }

  /**
   * construction site labels (SPEC 13): worker badges "{id} · {role}" (compact "{id}" far away) with a
   * grey "not on map" chip when the map builder has no gated estimate of that armband; machine tags
   * "{Kind} · {cmd}" + task chip at the model's height; anchor labels by locating state (Truth adds
   * the error vs the true mount); zone labels in the orbit / top views.
   */
  _siteLabels(view, v3) {
    const { state: s, timeline: tl, camera, rect, actors, fx, prefix = '' } = view;
    const m = tl.meta, sd = view.siteMap && view.siteMap.ok ? view.siteMap : null;
    const rows = sd ? sd.rowsOf(s.frame) : null;
    // declutter (16 workers, 19 anchors, 6 zones): machine tags and the ranges they act on always
    // show; the worker a machine acts on and workers inside a slow zone next; anchors, zones and the
    // other workers are hidden when they would cover a label placed before them
    const actedOn = new Set(s.vehicles.map((v) => v.worst).filter((j) => j >= 0));
    // construction drive: the help walk of this frame (helpers + the fallen worker get the story label)
    const as = assistOf(s.frame, m);
    if (as) ensureAssistCss();
    s.workers.forEach((w, j) => {
      const st = workerStatus(w);
      const pos = actors ? actors.headWorld(j, v3) : v3.set(w.x, 2.0, -w.y);
      if (w.fallen) pos.y = Math.max(0.9, pos.y * 0.45);
      if (as) {
        const h = as.helpers.find((q) => q.j === j);
        // site-lead view: crew names as on the hover card ("Worker 7", not "arm-07")
        // (lead.js leadName: the live band's row has the band's team number, e.g. "Worker 26")
        const nm = (t) => (t && this.lead ? t.replace(/\barm-0*(\d+)\b/g, (id, n) => (this.leadName && this.leadName(id)) || 'Worker ' + n) : t);
        const ht = h ? nm(helperLabel(h)) : null;
        // 600 m: like the machine tags, readable from the orbit / top views too
        if (ht) { this.labels.put(prefix + 'w' + j, 'badge assist', `<b>${esc(ht)}</b>`, pos, camera, rect, 600, 4, 'side'); return; }
        // the fallen worker's label goes before the helpers' (prio 4.5; they move beside or above
        // it) and is lifted above the toolbar when the body lies behind it (close cameras)
        const ft = j === as.to ? nm(fallenLabel(as, assistRadius(m))) : null;
        if (ft) { this.labels.put(prefix + 'w' + j, 'badge danger alert', `<b>${esc(ft)}</b>`, pos, camera, rect, 600, 4.5, 'side', true); return; }
      }
      if (this.lead) return;               // site-lead view: the status rings and the hover card say it
      const near = camera.position.distanceTo(pos) < 55 || w.alert;
      const r = rows ? rows.w.get(j) : null;
      const inCamp = sd && sd.inPrivacy(w.x, w.y);
      const off = sd && !inCamp && !(r && r[3] < sd.gate) ? '<span class="nomap">not on map</span>' : '';
      const role = w.spec.role;
      const html = near && role ? `<b>${esc(w.id)} · ${esc(role)}</b>${off}` : `<b>${esc(w.id)}</b>${near ? off : ''}`;
      const key = w.alert || actedOn.has(j);
      this.labels.put(prefix + 'w' + j, `badge ${st.cls}${w.alert ? ' alert' : ''}`, html, pos, camera, rect, 200, key ? 3 : 1, key ? 'late' : true);
    });
    s.workers.forEach((w) => {
      const H = (w.spec.height || 1.7) * (w.fallen ? 0.35 : 1.05), R = w.fallen ? (w.spec.height || 1.7) * 0.6 : 0.4;
      this.labels.actorBox(camera, rect, w.x, w.y, R, R, 0, H);
    });
    s.vehicles.forEach((v, i) => {
      const L = v.spec.length || 3.5, Wd = v.spec.width || 2;
      this.labels.actorBox(camera, rect, v.x, v.y, L / 2, Wd / 2, v.heading, actors ? Math.min(4, actors.tagHeight(i) - 0.5) : 2.7);
    });
    s.vehicles.forEach((v, i) => {
      const cmd = v.failsafe ? 'FAIL' : CMDS[v.cmd];
      const h = actors ? actors.tagHeight(i) : 3.6;
      const name = KIND_NAME[v.kind] || v.id;
      const state = m.safety === false ? 'no shield' : v.failsafe ? 'FAIL-SAFE STOP' : CMDS[v.cmd];
      const chip = taskChip(v);
      // 600 m: the top view with the big map (whole site in the left half) films from ~300 m
      this.labels.put(prefix + 'v' + i, 'vtag ' + (m.safety === false ? 'OFF' : cmd), `${esc(name)} · ${esc(state)}${chip ? `<small class="task">${esc(chip)}</small>` : ''}`, v3.set(v.x, h, -v.y), camera, rect, 600, 5);
    });
    if (this.lead) { this._zoneLabels(view, v3); return; }
    const keep = new Set(s.vehicles.map((v, i) => (v.worst >= 0 ? v.worst + ':' + i : '')).filter(Boolean));
    if (fx) for (const L of fx.rangeLabels) {
      if (L.kind === 'ghost') continue;
      if (fx.enabled.pulses && keep.has(L.key)) this.labels.put(prefix + 'r' + L.key, 'rlabel' + (L.nlos ? ' nlos' : ''), esc(L.text), L.pos, camera, rect, 90, 2.5, 'late');
    }
    // anchors: at the true mount (the 3D view is the simulated site), just above the module on its
    // host (site.anchor_hosts[id].h); text = what UWB knows
    const aHosts = (((m.scenario_meta || {}).site || {}).anchor_hosts) || {};
    // no site map (a live construction drive: live frames carry no map rows): the crowd anchors
    // (meta.anchors_unknown) say so instead of "surveyed"; their locating state is not known live
    const crowd = new Set(m.anchors_unknown || []);
    (sd ? sd.landmarks : (m.anchors || []).map((a) => ({ id: a[0], known: !crowd.has(a[0]), x: a[1], y: a[2] }))).forEach((l, i) => {
      if (l.x == null) return;
      let txt;
      if (l.known) txt = `${l.id} · surveyed`;
      else if (!sd) txt = `${l.id} · crowd anchor`;
      else {
        // not heard yet (no tag in range) -> searching (ranges, no fix yet) -> rough fix -> located
        const st = sd.landmarkState(i, s.t);
        const r = rows.l.get(i);
        const s2 = r ? r[3].toFixed(1) : null;
        const heard = l.tHeard == null || s.t + 1e-9 >= l.tHeard;
        txt = st === 'located' ? `${l.id} · located ±${s2 ?? '–'} m`
          : r && st !== 'unseen' ? `${l.id} · rough ±${s2} m`
            : heard ? `${l.id} · searching` : `${l.id} · not heard yet`;
        if (this.truth && r) txt += ` · error ${Math.hypot(r[1] - l.x, r[2] - l.y).toFixed(1)} m`;
      }
      const st = l.known ? 'surveyed' : sd ? sd.landmarkState(i, s.t) : 'unseen';
      const lh = aHosts[l.id] && aHosts[l.id].h ? aHosts[l.id].h + 0.5 : 3.4;
      this.labels.put(prefix + 'a' + l.id, 'alabel ' + st, esc(txt), v3.set(l.x, lh, -l.y), camera, rect, 260, l.known ? 1.5 : 2, true);
    });
    this._zoneLabels(view, v3);
  }

  /** zone labels (orbit / top only) */
  _zoneLabels(view, v3) {
    const { timeline: tl, camera, rect, prefix = '' } = view;
    const site = (tl.meta.scenario_meta || {}).site;
    if (site && (this._camMode === 'orbit' || this._camMode === 'top')) {
      for (const z of site.zones || []) {
        if (!z.rect || !z.label) continue;
        const cx = (z.rect[0] + z.rect[2]) / 2, cy = (z.rect[1] + z.rect[3]) / 2;
        this.labels.put(prefix + 'z' + z.id, 'zlabel', esc(z.label), v3.set(cx, 0.8, -cy), camera, rect, 400, 0.5, true);
      }
    }
  }

  // ---------------------------------------------------------------- site map (construction)

  _siteMap(s, tl, t) {
    const P = this.sitePanel, cv = this.mapCanvas;
    const dpr = Math.min(2, window.devicePixelRatio || 1);
    const W = Math.round(cv.clientWidth * dpr), H = Math.round(cv.clientHeight * dpr);
    if (!W || !H) return;
    if (cv.width !== W || cv.height !== H) { cv.width = W; cv.height = H; }
    const px = dpr * Math.max(1, (parseFloat(getComputedStyle(document.documentElement).fontSize) || 16) / 16);
    this.siteDraw = P.draw(cv, { s, t, big: this.mapBig, truth: this.truth, px });
    setText(this.mapStats, P.stats(s, t));
    setText(this.mapErr, this.mapBig || this.truth ? P.errorLine(t) : '');
    show(this.mapErr, this.mapBig || this.truth);
    if (this.mapBig) {
      const safety = tl.meta.safety !== false;
      setHtml(this.mapFleet, s.vehicles.map((v) => {
        const c = !safety ? 'OFF' : v.failsafe ? 'FAIL' : CMDS[v.cmd] || 'GO';
        const chip = taskChip(v);
        const name = KIND_NAME[v.kind] || v.id;
        return `<span class="mf" title="${esc(v.id)}"><b class="mf-long">${esc(name)}</b><b class="mf-short" title="${esc(name)}">${esc(shortMachine(v))}</b><span class="pill sm ${c}">${!safety ? 'NO SHIELD' : v.failsafe ? 'STOP' : c}</span>${chip ? `<small>${esc(chip)}</small>` : ''}</span>`;
      }).join(''));
    }
    show(this.mapFleet, this.mapBig);
  }

  // ---------------------------------------------------------------- minimap

  _minimap(s, tl) {
    const cv = this.mapCanvas;
    const dpr = Math.min(2, window.devicePixelRatio || 1);
    const W = Math.round(cv.clientWidth * dpr), H = Math.round(cv.clientHeight * dpr);
    if (!W || !H) return;
    if (cv.width !== W || cv.height !== H) { cv.width = W; cv.height = H; this._mapBounds = null; }
    const ctx = cv.getContext('2d');
    const m = tl.meta;
    if (!this._mapBounds) {
      let [x0, y0, x1, y1] = m.bbox || [0, 0, 100, 60];
      const pad = Math.max(6, 0.08 * Math.max(x1 - x0, y1 - y0));
      x0 -= pad; y0 -= pad; x1 += pad; y1 += pad;
      const c = this.view && this.view.center;
      if (c && m.vehicles.length === 1 && !m.map_mode) {
        // one machine: a window around the closest call, not the whole 90 m lane, grown so the
        // machine and the workers at the start are inside too (m5)
        const sp = Math.max(...tl.frames.map((f) => f.v[0][6] || 0));
        const hx = Math.max(14, Math.min(32, sp * 2.3)), hy = hx * H / W;
        x0 = c.x - hx; x1 = c.x + hx; y0 = -c.z - hy; y1 = -c.z + hy;
        const f0 = tl.frames[0];
        const pts = [[f0.v[0][0], f0.v[0][1]], ...f0.w.map((q) => [q[0], q[1]])];
        for (const [px0, py0] of pts) { x0 = Math.min(x0, px0 - 5); x1 = Math.max(x1, px0 + 5); y0 = Math.min(y0, py0 - 5); y1 = Math.max(y1, py0 + 5); }
      }
      const sc = Math.min(W / (x1 - x0), H / (y1 - y0));
      const ox = (W - (x1 - x0) * sc) / 2, oy = (H - (y1 - y0) * sc) / 2;
      this._mapBounds = { x0, y0, x1, y1, sc, ox, oy };
    }
    const B = this._mapBounds;
    const X = (x) => B.ox + (x - B.x0) * B.sc, Y = (y) => H - (B.oy + (y - B.y0) * B.sc);
    const px = dpr * Math.max(1, (parseFloat(getComputedStyle(document.documentElement).fontSize) || 16) / 16);   // canvas text and lines grow with the HUD
    ctx.clearRect(0, 0, W, H);
    ctx.fillStyle = 'rgba(16, 26, 20, 0.95)'; ctx.fillRect(0, 0, W, H);
    // grid 10 m
    ctx.strokeStyle = 'rgba(255,255,255,0.06)'; ctx.lineWidth = px;
    for (let x = Math.ceil(B.x0 / 10) * 10; x < B.x1; x += 10) { ctx.beginPath(); ctx.moveTo(X(x), 0); ctx.lineTo(X(x), H); ctx.stroke(); }
    for (let y = Math.ceil(B.y0 / 10) * 10; y < B.y1; y += 10) { ctx.beginPath(); ctx.moveTo(0, Y(y)); ctx.lineTo(W, Y(y)); ctx.stroke(); }
    // obstacles
    for (const o of m.obstacles || []) {
      ctx.fillStyle = 'rgba(148,163,184,0.45)'; ctx.fillRect(X(o[0]), Y(o[3]), (o[2] - o[0]) * B.sc, (o[3] - o[1]) * B.sc);
      ctx.fillStyle = '#cbd5e1'; ctx.font = `${13 * px}px Segoe UI, sans-serif`; ctx.fillText('shed', X(o[0]) + 3 * px, Y(o[3]) + 14 * px);
    }
    // vehicle paths
    ctx.setLineDash([4 * px, 4 * px]); ctx.strokeStyle = 'rgba(255,255,255,0.22)'; ctx.lineWidth = 1.5 * px;
    for (const v of m.vehicles) { ctx.beginPath(); v.path.forEach((p, i) => (i ? ctx.lineTo(X(p[0]), Y(p[1])) : ctx.moveTo(X(p[0]), Y(p[1])))); ctx.stroke(); }
    ctx.setLineDash([]);
    const fr = s.frame;
    // receiver-to-receiver ranges (map runs)
    if (fr.rr) {
      ctx.strokeStyle = 'rgba(192,132,252,0.45)'; ctx.lineWidth = 1 * px;
      for (const [a, b, r, ok] of fr.rr) {
        if (!ok) continue;
        const pa = tl.receiverWorld(a, s), pb = tl.receiverWorld(b, s);
        if (!pa || !pb) continue;
        ctx.beginPath(); ctx.moveTo(X(pa[0]), Y(pa[1])); ctx.lineTo(X(pb[0]), Y(pb[1])); ctx.stroke();
      }
    }
    // S_p rings (around each receiver: union); the no-shield baseline has none (m5)
    if (m.safety !== false) for (const v of s.vehicles) {
      const c = v.failsafe ? '#ff2d2d' : CMD_HEX[CMDS[v.cmd]];
      ctx.strokeStyle = c; ctx.globalAlpha = 0.5; ctx.lineWidth = 1.5 * px;
      for (const r of v.rx) { ctx.beginPath(); ctx.arc(X(r[0]), Y(r[1]), v.Sp * B.sc, 0, Math.PI * 2); ctx.stroke(); }
      ctx.globalAlpha = 1;
    }
    // anchors
    for (const a of m.anchors || []) {
      const x = X(a[1]), y = Y(a[2]);
      ctx.fillStyle = '#c084fc';
      ctx.beginPath(); ctx.moveTo(x, y - 7 * px); ctx.lineTo(x + 6 * px, y + 5 * px); ctx.lineTo(x - 6 * px, y + 5 * px); ctx.closePath(); ctx.fill();
      ctx.font = `${12 * px}px Segoe UI, sans-serif`; ctx.fillText(a[0], x + 7 * px, y - 4 * px);
    }
    // vehicles (true pose) + receivers
    for (const v of s.vehicles) {
      const c = v.failsafe ? '#ff2d2d' : CMD_HEX[CMDS[v.cmd]];
      ctx.save(); ctx.translate(X(v.x), Y(v.y)); ctx.rotate(-v.heading);
      const L = (v.spec.length || 3.5) * B.sc, Wd = (v.spec.width || 2) * B.sc;
      ctx.fillStyle = c; ctx.globalAlpha = 0.9;
      ctx.fillRect(-L / 2, -Wd / 2, L, Wd);
      ctx.globalAlpha = 1; ctx.fillStyle = '#0b0f14';
      ctx.beginPath(); ctx.moveTo(L / 2, 0); ctx.lineTo(L / 2 - Math.min(L, 6 * px), -Wd / 2 + px); ctx.lineTo(L / 2 - Math.min(L, 6 * px), Wd / 2 - px); ctx.closePath(); ctx.fill();
      ctx.restore();
      ctx.fillStyle = '#22d3ee';
      for (const r of v.rx) { ctx.beginPath(); ctx.arc(X(r[0]), Y(r[1]), 2.2 * px, 0, Math.PI * 2); ctx.fill(); }
    }
    // map estimates of vehicles (map runs)
    if (fr.map && m.map_nodes) {
      for (const [ni, x, y, a, b, ang] of fr.map) {
        const id = m.map_nodes[ni];
        if (m.workers.some((w) => w.id === id)) continue;
        ctx.strokeStyle = '#c084fc'; ctx.lineWidth = 1.5 * px;
        ctx.beginPath(); ctx.ellipse(X(x), Y(y), Math.max(2 * px, a * B.sc), Math.max(2 * px, b * B.sc), -ang, 0, Math.PI * 2); ctx.stroke();
      }
    }
    // range-only rings
    if (fr.rings) {
      ctx.setLineDash([3 * px, 3 * px]); ctx.strokeStyle = 'rgba(103,232,249,0.6)'; ctx.lineWidth = 1 * px;
      for (const [, , rx, ry, r] of fr.rings) { ctx.beginPath(); ctx.arc(X(rx), Y(ry), r * B.sc, 0, Math.PI * 2); ctx.stroke(); }
      ctx.setLineDash([]);
    }
    // worker estimates (est, else map nodes) + true positions
    const drawEst = (x, y, a, b, ang) => {
      [a, b] = estAxes(a, b);                 // same clamp as the 3D ellipses (M6)
      ctx.fillStyle = 'rgba(103,232,249,0.18)'; ctx.strokeStyle = '#67e8f9'; ctx.lineWidth = 1.6 * px;
      ctx.beginPath(); ctx.ellipse(X(x), Y(y), Math.max(2.5 * px, a * B.sc), Math.max(2.5 * px, b * B.sc), -ang, 0, Math.PI * 2); ctx.fill(); ctx.stroke();
      ctx.fillStyle = '#67e8f9'; ctx.beginPath(); ctx.arc(X(x), Y(y), 3 * px, 0, Math.PI * 2); ctx.fill();
    };
    const done = new Set();
    const estOn = this.toggles.estimates !== false;
    // map runs: workers on the live map come from fr.map, not one machine's tracker (M1, as fx.js)
    const onMap = new Set();
    if (fr.map && m.map_nodes) for (const e of fr.map) { const wj = m.workers.findIndex((w) => w.id === m.map_nodes[e[0]]); if (wj >= 0) onMap.add(wj); }
    if (estOn && fr.est) for (const [wj, , x, y, a, b, ang] of fr.est) { if (a >= 20 || onMap.has(wj)) continue; drawEst(x, y, a, b, ang); done.add(wj); }
    if (estOn && fr.map && m.map_nodes) for (const [ni, x, y, a, b, ang] of fr.map) {
      const wj = m.workers.findIndex((w) => w.id === m.map_nodes[ni]);
      if (wj >= 0 && !done.has(wj)) drawEst(x, y, a, b, ang);
    }
    ctx.font = `${12 * px}px Segoe UI, sans-serif`;
    // worker labels: first free slot around the dot, with a leader line when moved (M1)
    const boxes = [];
    for (const w of s.workers) {
      ctx.strokeStyle = '#ffffff'; ctx.lineWidth = 2 * px;
      ctx.beginPath(); ctx.arc(X(w.x), Y(w.y), 4.5 * px, 0, Math.PI * 2); ctx.stroke();
      boxes.push({ x: X(w.x) - 5 * px, y: Y(w.y) - 5 * px, w: 10 * px, h: 10 * px });
    }
    const hit = (b) => boxes.some((q) => b.x < q.x + q.w && b.x + b.w > q.x && b.y < q.y + q.h && b.y + b.h > q.y);
    for (const w of s.workers) {
      const cx = X(w.x), cy = Y(w.y), tw = ctx.measureText(w.id).width, th = 13 * px;
      const slots = [[7, -th / 2 + 4], [-7 - tw / px, -th / 2 + 4], [-tw / px / 2, -14], [-tw / px / 2, 18], [12, -18], [12, 16], [-12 - tw / px, -18], [-12 - tw / px, 16], [20, -30], [20, 28]];
      let pick = null;
      for (const [dx, dy] of slots) {
        const b = { x: cx + dx * px, y: cy + dy * px - th + 3 * px, w: tw, h: th };
        if (b.x < 0 || b.x + b.w > W || b.y < 0 || b.y + b.h > H) continue;
        if (!hit(b)) { pick = { dx, dy, b }; break; }
      }
      if (!pick) pick = { dx: 7, dy: 4, b: { x: cx + 7 * px, y: cy - th + 7 * px, w: tw, h: th } };
      boxes.push(pick.b);
      if (Math.abs(pick.dy) > 10 || Math.abs(pick.dx) > 10) {
        ctx.strokeStyle = 'rgba(226,232,240,0.6)'; ctx.lineWidth = 1 * px;
        ctx.beginPath(); ctx.moveTo(cx, cy); ctx.lineTo(Math.min(Math.max(cx, pick.b.x), pick.b.x + pick.b.w), pick.b.y + pick.b.h / 2); ctx.stroke();
      }
      ctx.fillStyle = '#e2e8f0'; ctx.fillText(w.id, pick.b.x, pick.b.y + th - 3 * px);
    }
    // scale bar 10 m
    ctx.strokeStyle = '#e2e8f0'; ctx.lineWidth = 2 * px;
    const sx = 10 * px, sy = H - 10 * px;
    ctx.beginPath(); ctx.moveTo(sx, sy); ctx.lineTo(sx + 10 * B.sc, sy); ctx.stroke();
    ctx.fillStyle = '#e2e8f0'; ctx.fillText('10 m', sx, sy - 5 * px);
  }

  // ---------------------------------------------------------------- JOS-3 chart

  _chart(view) {
    const c = this.curve;
    if (!c) return;
    const cv = this.chartCanvas;
    const dpr = Math.min(2, window.devicePixelRatio || 1);
    const W = Math.round(cv.clientWidth * dpr), H = Math.round(cv.clientHeight * dpr);
    if (!W || !H) return;
    if (cv.width !== W || cv.height !== H) { cv.width = W; cv.height = H; }
    const ctx = cv.getContext('2d');
    const px = dpr * Math.max(1, (parseFloat(getComputedStyle(document.documentElement).fontSize) || 16) / 16);   // canvas text and lines grow with the HUD
    const cm = c.meta, cu = c.curve;
    const mins = cu.minute, sp = cu.S_p;
    const lo = Math.floor(Math.min(cm.S_p_healthy, cm.S_p_min) - 1), hi = Math.ceil(cm.S_p_max + 1);
    const L = 40 * px, R = 10 * px, T = 10 * px, Bm = 24 * px;
    const X = (mn) => L + ((mn - mins[0]) / (mins[mins.length - 1] - mins[0])) * (W - L - R);
    const Y = (v) => T + (1 - (v - lo) / (hi - lo)) * (H - T - Bm);
    ctx.clearRect(0, 0, W, H);
    ctx.font = `${12 * px}px Segoe UI, sans-serif`;
    ctx.strokeStyle = 'rgba(255,255,255,0.1)'; ctx.fillStyle = '#b4c0cc'; ctx.lineWidth = px;
    for (let v = Math.ceil(lo); v <= hi; v += 2) { ctx.beginPath(); ctx.moveTo(L, Y(v)); ctx.lineTo(W - R, Y(v)); ctx.stroke(); ctx.fillText(`${v} m`, 2 * px, Y(v) + 4 * px); }
    for (let mn = 0; mn <= mins[mins.length - 1]; mn += 60) ctx.fillText(`${mn} min`, X(mn) - 14 * px, H - 6 * px);
    // removed / fall shading
    ctx.fillStyle = 'rgba(148,163,184,0.18)';
    let anyRemoved = false;
    for (let i = 0; i < mins.length; i++) if (cu.removed && cu.removed[i]) { anyRemoved = true; ctx.fillRect(X(mins[i]) - px, T, 2 * px, H - T - Bm); }
    if (anyRemoved) {                                   // legend for the grey band (m8)
      ctx.fillStyle = 'rgba(148,163,184,0.45)'; ctx.fillRect(L + 6 * px, T + 3 * px, 12 * px, 10 * px);
      ctx.fillStyle = '#cbd5e1'; ctx.fillText('worker removed (rest / fall)', L + 22 * px, T + 12 * px);
    }
    // healthy line
    ctx.setLineDash([5 * px, 4 * px]); ctx.strokeStyle = '#94a3b8'; ctx.lineWidth = 1.5 * px;
    ctx.beginPath(); ctx.moveTo(L, Y(cm.S_p_healthy)); ctx.lineTo(W - R, Y(cm.S_p_healthy)); ctx.stroke(); ctx.setLineDash([]);
    ctx.fillStyle = '#94a3b8'; ctx.fillText('healthy', W - R - 46 * px, Y(cm.S_p_healthy) + 14 * px);
    // curve coloured by risk
    ctx.lineWidth = 2.4 * px;
    for (let i = 1; i < mins.length; i++) {
      if (sp[i] == null || sp[i - 1] == null) continue;
      ctx.strokeStyle = RISK_HEX[cu.risk[i]] || '#22d3ee';
      ctx.beginPath(); ctx.moveTo(X(mins[i - 1]), Y(sp[i - 1])); ctx.lineTo(X(mins[i]), Y(sp[i])); ctx.stroke();
    }
    // samples
    const cur = view.data.meta.jos3 && view.data.meta.jos3.minute;
    const lblBoxes = [];
    for (const [mn, label, key] of cm.samples || []) {
      const i = mins.indexOf(mn);
      if (i < 0) continue;
      const isCur = key === view.key || mn === cur;
      ctx.fillStyle = isCur ? '#ffffff' : 'rgba(255,255,255,0.6)';
      ctx.beginPath(); ctx.arc(X(mn), Y(sp[i]), (isCur ? 6 : 4) * px, 0, Math.PI * 2); ctx.fill();
      if (isCur) { ctx.strokeStyle = '#0b0f14'; ctx.lineWidth = 2 * px; ctx.stroke(); }
      // label above the curve with a short leader line (below it when there is no room) (m8)
      const txt = `${label} ${sp[i].toFixed(1)} m`, tw = ctx.measureText(txt).width;
      const x0 = X(mn), y0 = Y(sp[i]);
      let ly = y0 - 22 * px;
      if (ly < T + 26 * px) ly = y0 + 30 * px;
      const lx = Math.max(L + 2 * px, Math.min(W - R - tw, x0 - tw / 2));
      // a label that would cover an earlier one moves to the other side of the curve
      const hitL = (y) => lblBoxes.some((b) => lx < b.x + b.w + 4 * px && lx + tw > b.x - 4 * px && y - 12 * px < b.y + 4 * px && y + 4 * px > b.y - 12 * px);
      if (hitL(ly)) ly = ly < y0 ? y0 + 30 * px : y0 - 22 * px;
      if (hitL(ly)) ly = Math.min(H - Bm - 2 * px, ly + 18 * px);
      lblBoxes.push({ x: lx, y: ly, w: tw });
      ctx.strokeStyle = 'rgba(226,232,240,0.55)'; ctx.lineWidth = px;
      ctx.beginPath(); ctx.moveTo(x0, y0 + (ly < y0 ? -7 : 7) * px); ctx.lineTo(Math.min(Math.max(x0, lx), lx + tw), ly < y0 ? ly + 3 * px : ly - 12 * px); ctx.stroke();
      ctx.fillStyle = 'rgba(11,15,20,0.75)'; ctx.fillRect(lx - 2 * px, ly - 12 * px, tw + 4 * px, 16 * px);
      ctx.fillStyle = '#e2e8f0';
      ctx.fillText(txt, lx, ly);
    }
  }
}
