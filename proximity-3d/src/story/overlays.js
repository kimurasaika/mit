// story/overlays.js - DOM of the story film's 2D insets (?present=story, BUILD-SPEC 5 / 4.7 / 8).
//
//   const ov = new StoryOverlays(app);   // root <div id="px-story-ov"> (z-index 46, below #px-footer 50)
//   ov.setShot({ bandScreen: { side: 'R' }, phone: { side: 'R' } });   // shot.ov: {overlayId: params}
//   ov.update(ctx);                      // every frame (ctx = BUILD-SPEC 4.7)
//   ov.clear();                          // nothing shown
//
// ctx = { T, lt, u, dur, t, shot, standin, views [{side 'L'|'R'|'C', key, data, state, rect, safety}],
//         project(viewIdx, x, y, h) -> {x, y, on} (CSS px), story {noband, rest, fall}, agg, curve, r1, map16 }
//
// Overlay ids and params: bandScreen {side, run?}, phone {side, run?}, helpRipple {side, run?},
// helpLines {side, run?}, machineTag {side, i, mode 'stop'|'slow'|'e1'}, restChip {side, run?},
// timeAlone {side, run?}, jos3Inset {side?}, nameCard {side?}, spChart {side?}, rawStream {},
// dashboard {}, heatLayer {side?}, mapCounter {side?, speed?}, crewBars {side?, t?}, privacy {}.
// `run` ('noband' | 'rest' | 'fall') picks ctx.story[run] when the view's data carries no
// meta.story (stand-in data); otherwise the view's own meta.story is used.
//
// Everything drawn here is a 2D overlay with its tag chip; nothing is added to the three.js scene.
// All numbers and texts come from overlay_model.js (pure, node-tested) and the data. Pure in ctx:
// no clocks, no CSS transitions (same ctx -> same picture).

import * as M from './overlay_model.js';
import { injectOverlayCss } from './overlays_css.js';

const SVGNS = 'http://www.w3.org/2000/svg';
export const OVERLAY_IDS = ['bandScreen', 'phone', 'helpRipple', 'helpLines', 'machineTag', 'restChip', 'timeAlone',
  'jos3Inset', 'nameCard', 'spChart', 'rawStream', 'dashboard', 'heatLayer', 'mapCounter', 'crewBars', 'privacy'];

// keys composed at run time: the offline dist must carry no literal story data key (story/standin.js)
const RUN_BY_KEY = Object.fromEntries(['noband', 'rest', 'fall'].map((r) => [['story', r].join('_'), r]));
// last resort for stand-in data without `run`: which run the WITH side shows in these shots
const REST_SHOTS = new Set(['S05', 'S06', 'S07', 'S16']);
const RISK_COLOR = { ok: '#22c55e', caution: '#eab308', warning: '#f97316', danger: '#ef4444', unknown: '#94a3b8' };
const num = (v) => typeof v === 'number' && Number.isFinite(v);
const r1 = (v) => Math.round(v * 10) / 10;
const px = (v) => `${Math.round(v * 10) / 10}px`;

/** heat colour for a level 0..1 (olive -> amber -> orange -> red) */
export function heatColor(level, alpha = 1) {
  const stops = [[63, 74, 42], [161, 98, 7], [234, 88, 12], [220, 38, 38]];
  const x = Math.max(0, Math.min(1, level)) * (stops.length - 1);
  const i = Math.min(stops.length - 2, Math.floor(x)), f = x - i;
  const c = stops[i].map((a, k) => Math.round(a + (stops[i + 1][k] - a) * f));
  return `rgba(${c[0]},${c[1]},${c[2]},${alpha})`;
}

export class StoryOverlays {
  constructor(app) {
    this.app = app || null;
    this.ov = {};
    this.items = {};
    this._standin = new WeakMap();   // story meta -> stand-in health rows (JOS-3 replay)
    this._warned = new Set();
    this.doc = typeof document !== 'undefined' ? document : null;
    if (!this.doc) return;
    injectOverlayCss(this.doc);
    let root = this.doc.getElementById('px-story-ov');
    if (!root) {
      root = this.doc.createElement('div');
      root.id = 'px-story-ov';
      this.doc.body.appendChild(root);
    }
    root.innerHTML = '';
    this.root = root;
    this.svg = this.doc.createElementNS(SVGNS, 'svg');
    this.svg.setAttribute('class', 'sov-svg');
    this.defs = this.doc.createElementNS(SVGNS, 'defs');
    this.svg.appendChild(this.defs);
    root.appendChild(this.svg);
    this._defsKey = '';
  }

  /** shot.ov of the shot entered: {overlayId: params | true} */
  setShot(ov) {
    this.ov = {};
    for (const [id, p] of Object.entries(ov || {})) if (p) this.ov[id] = p === true ? {} : p;
    for (const id of Object.keys(this.items)) if (!(id in this.ov)) this._hide(id);
  }

  clear() {
    this.ov = {};
    for (const id of Object.keys(this.items)) this._hide(id);
  }

  update(ctx) {
    if (!this.root || !ctx) return;
    const W = (typeof window !== 'undefined' && window.innerWidth) || 1920;
    const H = (typeof window !== 'undefined' && window.innerHeight) || 1080;
    this.fs = Math.max(11, (H / 1080) * 18);
    this.root.style.fontSize = px(this.fs);
    this.svg.setAttribute('viewBox', `0 0 ${W} ${H}`);
    this._clips(ctx, W, H);
    for (const [id, p] of Object.entries(this.ov)) {
      const fn = this['_' + id];
      if (typeof fn !== 'function') { this._warn(id, `unknown overlay "${id}"`); continue; }
      let on = false;
      try { on = fn.call(this, ctx, p, this._item(id)) !== false; } catch (e) { this._warn(id, e); on = false; }
      if (!on) this._hide(id);
    }
  }

  // ------------------------------------------------------------------------------ plumbing

  _warn(id, e) {
    if (this._warned.has(id)) return;
    this._warned.add(id);
    console.warn(`[story overlays] ${id}:`, e);
  }

  _item(id) {
    let it = this.items[id];
    if (!it) {
      const box = this.doc.createElement('div');
      box.className = 'sov-box';
      box.dataset.ov = id;
      this.root.appendChild(box);
      const g = this.doc.createElementNS(SVGNS, 'g');
      g.setAttribute('data-ov', id);
      this.svg.appendChild(g);
      it = this.items[id] = { box, g, html: null, svg: null };
    }
    it.box.classList.add('on');
    it.g.style.display = '';
    return it;
  }

  _hide(id) {
    const it = this.items[id];
    if (!it) return;
    it.box.classList.remove('on');
    it.g.style.display = 'none';
  }

  _html(it, html) { if (it.html !== html) { it.box.innerHTML = html; it.html = html; } }
  _svgHtml(it, s, clipSide) {
    const key = s + '|' + (clipSide || '');
    if (it.svg === key) return;
    it.svg = key;
    it.g.innerHTML = s;
    if (clipSide) it.g.setAttribute('clip-path', `url(#sov-clip-${clipSide})`);
    else it.g.removeAttribute('clip-path');
  }

  /** one clipPath per view rect (sov-clip-L / -R / -C) */
  _clips(ctx, W, H) {
    const parts = (ctx.views || []).map((v) => {
      const r = v.rect || { x: 0, y: 0, w: W, h: H };
      return `<clipPath id="sov-clip-${v.side || 'C'}"><rect x="${r.x}" y="${r.y}" width="${r.w}" height="${r.h}"/></clipPath>`;
    }).join('');
    const marker = '<marker id="sov-arrow" viewBox="0 0 10 10" refX="8" refY="5" markerWidth="5" markerHeight="5" orient="auto-start-reverse"><path d="M0,0 L10,5 L0,10 z" fill="#fb7185"/></marker>';
    const key = parts;
    if (key !== this._defsKey) { this.defs.innerHTML = parts + marker; this._defsKey = key; }
  }

  /** the view of a side (params.side, default the first view) + its story / hero / health */
  _side(ctx, p) {
    const views = ctx.views || [];
    let i = p && p.side ? views.findIndex((v) => v.side === p.side) : 0;
    if (i < 0) i = p.side === 'C' || views.length === 1 ? 0 : -1;
    const v = i >= 0 ? views[i] : null;
    const W = (typeof window !== 'undefined' && window.innerWidth) || 1920;
    const H = (typeof window !== 'undefined' && window.innerHeight) || 1080;
    const rect = (v && v.rect) || { x: 0, y: 0, w: W, h: H };
    const story = v ? this._story(ctx, v, p || {}) : null;
    const meta = v && v.data && v.data.meta;
    const j = story && meta ? M.heroIndex(story, meta) : -1;
    return { v, i, rect, story, j, state: v && v.state, side: (v && v.side) || 'C' };
  }

  _story(ctx, v, p) {
    const m = v.data && v.data.meta;
    if (m && m.story) return m.story;
    const S = ctx.story || {};
    let run = p.run || v.run || RUN_BY_KEY[v.key];
    if (!run) run = v.side === 'L' ? 'noband' : REST_SHOTS.has(ctx.shot) ? 'rest' : 'fall';
    return S[run] || null;
  }

  /** health rows of the hero: the export's rows, or the JOS-3 replay for stand-in data */
  _rows(ctx, s) {
    const d = s.v && s.v.data;
    if (d && d.meta && d.meta.story) {
      const w = d.health && d.health.workers;
      return (w && s.j >= 0 && w[s.j]) || [];
    }
    if (!s.story || !ctx.curve) return [];
    let rows = this._standin.get(s.story);
    if (!rows) {
      rows = M.standinHealthRows(ctx.curve, s.story, Math.max(140, s.story.duration || 0));
      this._standin.set(s.story, rows);
    }
    return rows;
  }

  _proj(ctx, i, x, y, h = 0) {
    if (typeof ctx.project !== 'function' || i < 0 || !num(x) || !num(y)) return { x: 0, y: 0, on: false };
    const q = ctx.project(i, x, y, h) || {};
    return { x: q.x, y: q.y, on: !!q.on && num(q.x) && num(q.y) };
  }

  /** first on-screen projection of (x, y) over the heights hs (a tag drops lower when its top is cut) */
  _projFirst(ctx, i, x, y, hs) {
    for (const h of hs) { const q = this._proj(ctx, i, x, y, h); if (q.on) return q; }
    return { x: 0, y: 0, on: false };
  }

  /** place an inset box: anchor 'tr' (top-right of the rect), 'tl', 'mr' (right, at fy of the height), 'c' (centre top) */
  _place(box, rect, anchor, { dy = 4.2, fy = 0.5, dx = 1.2 } = {}) {
    const f = this.fs;
    let x, y, tr;
    if (anchor === 'tl') { x = rect.x + dx * f; y = rect.y + dy * f; tr = ''; }
    else if (anchor === 'mr') { x = rect.x + rect.w - dx * f; y = rect.y + rect.h * fy; tr = 'translate(-100%, -50%)'; }
    else if (anchor === 'c') { x = rect.x + rect.w / 2; y = rect.y + dy * f; tr = 'translateX(-50%)'; }
    else if (anchor === 'br') { x = rect.x + rect.w - dx * f; y = rect.y + rect.h - dy * f; tr = 'translate(-100%, -100%)'; }
    else { x = rect.x + rect.w - dx * f; y = rect.y + dy * f; tr = 'translateX(-100%)'; }
    box.style.transform = `translate(${px(x)}, ${px(y)}) ${tr}`;
  }

  /** estimated chip box at fs (no layout read): width from the visible text, one line high */
  _chipSize(html) {
    const text = String(html).replace(/<[^>]*>/g, '').replace(/&[a-z#0-9]+;/gi, 'x');
    return { w: (text.length * 0.5 + 2.4) * 0.86 * this.fs, h: 1.9 * 0.86 * this.fs };
  }

  /**
   * chip at screen (x, y), anchored by (ax, ay) of its own size. With `rect` the chip is kept
   * inside that view (estimated size, a margin, and the footer strip at the bottom) and the
   * placed box is returned through `out`.
   */
  _chipAt(cls, x, y, html, { ax = -0.5, ay = -1, rect = null, out = null } = {}) {
    if (rect) {
      const { w, h } = this._chipSize(html);
      const m = 0.4 * this.fs, foot = 2.2 * this.fs;
      let x0 = x + ax * w, y0 = y + ay * h;
      x0 = Math.min(Math.max(x0, rect.x + m), rect.x + rect.w - m - w);
      y0 = Math.min(Math.max(y0, rect.y + m), rect.y + rect.h - foot - h);
      if (out) Object.assign(out, { x: x0, y: y0, w, h });
      return `<div class="sov-chip ${cls}" style="transform: translate(${px(x0)}, ${px(y0)})">${html}</div>`;
    }
    return `<div class="sov-chip ${cls}" style="transform: translate(${px(x)}, ${px(y)}) translate(${ax * 100}%, ${ay * 100}%)">${html}</div>`;
  }

  /** projected ground ring (polygon) of radius R around (x, y) in view i, or '' when off screen */
  _ring(ctx, i, x, y, R, h, attrs) {
    const pts = [];
    for (let k = 0; k < 32; k++) {
      const a = (k / 32) * Math.PI * 2;
      const q = this._proj(ctx, i, x + R * Math.cos(a), y + R * Math.sin(a), h);
      if (!q.on) return '';
      pts.push(`${r1(q.x)},${r1(q.y)}`);
    }
    return `<polygon points="${pts.join(' ')}" ${attrs}/>`;
  }

  // ------------------------------------------------------------------------------ overlays

  _bandScreen(ctx, p, it) {
    const s = this._side(ctx, p);
    if (!s.story) return false;
    if (num(p.until) && ctx.t > p.until) return false;   // shot-level: clear the picture after the moment
    const dev = (s.story.hero && s.story.hero.id) || 'arm-00';
    const page = M.bandPage(s.story, this._rows(ctx, s), ctx.t, dev);
    if (page.kind === 'off') return false;
    const rows = [];
    for (let r = 0; r < page.rows.length; r++) {
      if (page.big && r === 1) continue;
      const txt = page.rows[r] == null ? '' : page.rows[r];
      rows.push(page.big && r === 0 ? `<div class="r big"><span>${M.esc(txt)}</span></div>` : `<div class="r">${M.esc(txt)}</div>`);
    }
    const ack = page.kind === 'ack' ? '<div class="sov-ack">OK pressed: the alarm stops.</div>' : '';
    // the core value (HR / core row 6) is a JOS-3 model value (the firmware marks it " SIM" itself)
    const coreShown = !page.big && page.rows[6] != null;
    const noCore = !page.big && page.rows[6] == null ? '<div class="sov-ft">core not shown: no JOS-3 run with rest</div>' : '';
    this._html(it, `<div class="sov-panel sov-band" data-level="${M.esc(page.level || '')}" data-kind="${page.kind}">`
      + `<div class="sov-hd"><span><i class="sov-led"></i>${M.esc(dev)} · band screen</span><span>${M.tagChip('FW')}${coreShown ? M.tagChip('MODEL') : ''}</span></div>`
      + `<div class="sov-oled">${rows.join('')}</div>${ack}${noCore}<div class="sov-ft">OLED text as the firmware writes it</div></div>`);
    this._place(it.box, s.rect, 'tr', { dy: p.dy ?? 4.2 });
  }

  _phone(ctx, p, it) {
    const s = this._side(ctx, p);
    const ph = M.phonePage(s.story, ctx.t);
    if (!ph.on) return false;
    this._html(it, `<div class="sov-panel sov-phone" data-stage="${ph.stage}">`
      + `<div class="sov-hd"><span>First-aider · hub screen</span>${M.tagChip('HUB')}</div>`
      + `<div class="ban">${M.esc(ph.text)}</div><div class="sov-sub">Banner text of the hub dashboard</div></div>`);
    const band = this.ov.bandScreen;
    const sameView = band && this._side(ctx, band).i === s.i;
    if (p.anchor || !sameView) this._place(it.box, s.rect, p.anchor || 'tr', { dy: p.dy ?? 4.2, fy: p.fy ?? 0.62 });
    else this._place(it.box, s.rect, 'mr', { fy: p.fy ?? 0.62 });
  }

  _helpRipple(ctx, p, it) {
    const s = this._side(ctx, p);
    const rp = M.rippleAt(s.story, ctx.t);
    if (!rp.on) return false;
    let g = '';
    for (let k = 0; k < 3; k++) {
      const ph = (rp.phase + k / 3) % 1;
      const R = 0.6 + ph * 5.4;
      g += this._ring(ctx, s.i, rp.x, rp.y, R, 0.06,
        `fill="${k === 0 ? 'rgba(251,113,133,0.10)' : 'none'}" stroke="#fb7185" stroke-width="${r1(6 - 3.5 * ph)}" stroke-opacity="${r1((1 - ph) * 100) / 100}"`);
    }
    this._svgHtml(it, g, s.side);
    // chip under the worker (lowest screen point of a 2.5 m ground circle), clear of the helpers' chips
    let c = null;
    for (let k = 0; k < 16; k++) {
      const a = (k / 16) * Math.PI * 2;
      const q = this._proj(ctx, s.i, rp.x + 2.5 * Math.cos(a), rp.y + 2.5 * Math.sin(a), 0);
      if (q.on && (!c || q.y > c.y)) c = q;
    }
    if (!c) c = this._proj(ctx, s.i, rp.x, rp.y, 0);
    this._html(it, c.on ? this._chipAt('help', c.x, c.y + 0.3 * this.fs, `HELP sent${M.tagChip('FW')}`, { ay: 0, rect: s.rect }) : '');
    it.box.style.transform = '';
  }

  _helpLines(ctx, p, it) {
    const s = this._side(ctx, p);
    const L = M.helperLines(s.story, s.state, ctx.t);
    if (!L.length) return false;
    let g = '', h = '';
    const placed = [];
    for (const l of L) {
      if (!l.from) continue;
      if (!l.arrived && l.to) {
        const a = this._proj(ctx, s.i, l.from[0], l.from[1], 1.0), b = this._proj(ctx, s.i, l.to[0], l.to[1], 0.35);
        if (a.on && b.on) {
          g += `<line x1="${r1(a.x)}" y1="${r1(a.y)}" x2="${r1(b.x)}" y2="${r1(b.y)}" stroke="#fb7185" stroke-width="3" stroke-dasharray="10 7" marker-end="url(#sov-arrow)"/>`;
        }
      }
      const c = this._proj(ctx, s.i, l.from[0], l.from[1], 2.1);
      if (!c.on) continue;
      const html = `${M.esc(l.label)}${M.tagChip('SIM')}`;
      let y = c.y;
      for (let tries = 0; tries < 6; tries++) {
        const b = {};
        this._chipAt('', c.x, y, html, { rect: s.rect, out: b });
        const hit = placed.find((q) => b.x < q.x + q.w && q.x < b.x + b.w && b.y < q.y + q.h && q.y < b.y + b.h);
        if (!hit) break;
        y = hit.y - 0.25 * this.fs;   // move above the chip it hits
      }
      const b = {};
      h += this._chipAt(l.arrived ? 'arrived' : 'help', c.x, y, html, { rect: s.rect, out: b });
      placed.push(b);
    }
    this._svgHtml(it, g, s.side);
    this._html(it, h);
    it.box.style.transform = '';
  }

  _machineTag(ctx, p, it) {
    const s = this._side(ctx, p);
    if (!s.v) return false;
    const i = num(p.i) ? p.i : (s.story && s.story.machine && num(s.story.machine.i) ? s.story.machine.i : 0);
    const m = M.machineTag(s.v.data, s.state, i, s.state && num(s.state.t) ? s.state.t : ctx.t, p.mode || 'stop');
    if (!m.on) return false;
    let hTag = m.h;
    const av = this.app && this.app.views && this.app.views[s.i];
    if (av && av.actors && typeof av.actors.tagHeight === 'function') { try { hTag = av.actors.tagHeight(i); } catch (e) { hTag = m.h; } }
    // e1 (crane): a fixed anchor above the cab, clamped into the view, so the tag never jumps between
    // heights and stays off the hook line; other modes drop lower when the top is cut off
    const hCab = num(p.h) ? p.h : Math.min(hTag, 4.5);
    const a = p.mode === 'e1' ? this._proj(ctx, s.i, m.x, m.y, hCab) : this._projFirst(ctx, s.i, m.x, m.y, [hTag, hTag * 0.6, Math.min(2, hTag * 0.4)]);
    if (p.mode === 'e1' ? !(num(a.x) && num(a.y)) : !a.on) return false;
    const col = m.cmd === 2 ? '#ef4444' : m.cmd === 1 ? '#f59e0b' : null;
    let g = '';
    if (col) {
      const pulse = 0.5 + 0.5 * Math.sin((ctx.T || 0) * Math.PI * 2 * (m.cmd === 2 ? 2.2 : 1.2));
      const b = this._proj(ctx, s.i, m.x, m.y, p.mode === 'e1' ? hCab * 0.8 : hTag * 0.82);
      const R = this.fs * (1.6 + 0.9 * pulse);
      if (b.on) g = `<circle cx="${r1(b.x)}" cy="${r1(b.y)}" r="${r1(R)}" fill="${col}" fill-opacity="${r1(0.1 + 0.18 * pulse)}" stroke="${col}" stroke-width="2.5" stroke-opacity="${r1(0.35 + 0.5 * pulse)}"/>`;
    }
    // slow mode: pin the worker the decision names (proxsim reason), so "worker at 17.5 m" points at him
    let pin = '';
    if (p.mode === 'slow' && m.cmd === 1 && m.why && m.why.worker) {
      const ws = s.v.data.meta.workers || [];
      const j = ws.findIndex((w) => w.id === m.why.worker);
      const w = j >= 0 && s.state && s.state.workers[j];
      if (w) {
        const q = this._proj(ctx, s.i, w.x, w.y, 1.0), top = this._proj(ctx, s.i, w.x, w.y, 2.4);
        if (q.on && top.on) {
          g += this._ring(ctx, s.i, w.x, w.y, 1.2, 0.08, 'fill="none" stroke="#f59e0b" stroke-width="3"');
          pin = this._chipAt('slow', top.x, top.y, `${M.esc(m.why.worker)} · ${M.esc(m.why.rText)} m${M.tagChip('SIM')}`, { rect: s.rect });
        }
      }
    }
    this._svgHtml(it, g, s.side);
    this._html(it, this._chipAt(m.cmd === 2 ? 'stop' : m.cmd === 1 ? 'slow' : '', a.x, a.y - 0.6 * this.fs, `${M.esc(m.text)}${M.tagChip('SIM')}`, { rect: s.rect }) + pin);
    it.box.style.transform = '';
  }

  _restChip(ctx, p, it) {
    const s = this._side(ctx, p);
    const rc = M.restChip(s.story, ctx.t);
    if (!rc.on) return false;
    const w = s.state && s.j >= 0 ? s.state.workers[s.j] : null;
    const x = w ? w.x : rc.x, y = w ? w.y : rc.y;
    const a = this._projFirst(ctx, s.i, x, y, [1.95, 1.4, 0.9]);
    if (!a.on) return false;
    this._html(it, this._chipAt('rest', a.x, a.y, `${M.esc(rc.text)}${M.tagChip('SIM')}`, { rect: s.rect }));
    this._svgHtml(it, '', null);
    it.box.style.transform = '';
  }

  _timeAlone(ctx, p, it) {
    const s = this._side(ctx, p);
    const ta = M.timeAlone(s.story, ctx.t);
    if (!ta.on) return false;
    this._html(it, `<div class="sov-panel sov-alone"><span class="sov-num">${M.esc(ta.text)}</span>${M.tagChip('SIM')}</div>`);
    this._place(it.box, s.rect, p.anchor || 'tr', { dy: p.dy ?? 4.2 });
    // pin: a ring on the ground where he lies, so the counter belongs to someone on screen
    let g = '';
    const lie = s.story && (s.story.lying_xy || s.story.fall_xy);
    if (p.pin && lie && ctx.t >= s.story.fall_at + 1.0) {
      const ring = this._ring(ctx, s.i, lie[0], lie[1], 1.6, 0.08, 'fill="none" stroke="#fca5a5" stroke-width="3" stroke-dasharray="7 5"');
      const a = this._proj(ctx, s.i, lie[0], lie[1], 0.08);
      if (ring && a.on) {
        const R = s.rect, f = this.fs;
        const bx = R.x + R.w - 1.2 * f - 7 * f, by = R.y + 4.2 * f + 2.3 * f;   // under the counter panel
        g = ring + `<line x1="${r1(bx)}" y1="${r1(by)}" x2="${r1(a.x)}" y2="${r1(a.y)}" stroke="#fca5a5" stroke-width="2" stroke-opacity="0.75"/>`;
      }
    }
    this._svgHtml(it, g, g ? s.side : null);
  }

  _jos3Inset(ctx, p, it) {
    const s = this._side(ctx, p);
    const minute = s.story ? M.shiftMinute(s.story, ctx.t) : 2 * (ctx.t || 0);
    const js = M.jos3Series(ctx.curve, minute);
    if (!js.pts.length) return false;
    const Wc = 400, Hc = 170, L = 40, R = 14, Tp = 12, B = 26;
    const m1 = Math.max(p.m1 || 140, Math.ceil(minute / 20) * 20);
    const c0 = 36.8, c1 = 39.8;
    const X = (m) => L + ((m - 0) / m1) * (Wc - L - R), Y = (c) => Tp + (1 - (c - c0) / (c1 - c0)) * (Hc - Tp - B);
    let g = '';
    for (const c of [37, 38, 39]) g += `<line x1="${L}" x2="${Wc - R}" y1="${r1(Y(c))}" y2="${r1(Y(c))}" stroke="#334155" stroke-width="1"/><text x="${L - 6}" y="${r1(Y(c) + 5)}" font-size="14" text-anchor="end">${c}°</text>`;
    for (let m = 0; m <= m1; m += 60) g += `<text x="${r1(X(m))}" y="${Hc - 5}" font-size="14" text-anchor="middle">${M.fmtClock(480 + m)}</text>`;
    // the curve, one segment per risk level (colours of the band LED)
    let seg = [], risk = null;
    const flush = () => { if (seg.length > 1) g += `<polyline points="${seg.join(' ')}" fill="none" stroke="${RISK_COLOR[risk] || '#94a3b8'}" stroke-width="3" stroke-linejoin="round"/>`; };
    for (const [m, c, rk] of js.pts) {
      const pt = `${r1(X(m))},${r1(Y(c))}`;
      if (rk !== risk) { if (seg.length) seg.push(pt); flush(); seg = [pt]; risk = rk; } else seg.push(pt);
    }
    flush();
    const now = js.now;
    if (now && num(now.core)) g += `<circle cx="${r1(X(now.minute))}" cy="${r1(Y(now.core))}" r="6" fill="#fff"/><text x="${r1(Math.min(Wc - 62, X(now.minute) + 8))}" y="${r1(Y(now.core) - 10)}" font-size="16" font-weight="700" fill="#fff" style="fill:#fff">${now.core.toFixed(1)} °C</text>`;
    this._html(it, `<div class="sov-panel sov-chart"><div class="sov-hd"><span class="sov-ttl">Core temperature (JOS-3 model)</span>${M.tagChip('MODEL')}</div>`
      + `<svg viewBox="0 0 ${Wc} ${Hc}">${g}</svg><div class="sov-sub">Nobody sees this curve. Not even him.</div></div>`);
    this._place(it.box, s.rect, p.anchor || 'tr', { dy: p.dy ?? 4.2 });
  }

  _nameCard(ctx, p, it) {
    const s = this._side(ctx, p);
    const nc = M.nameCard(s.story);
    if (!nc) return false;
    const w = s.state && s.j >= 0 ? s.state.workers[s.j] : null;
    const a = w ? this._proj(ctx, s.i, w.x, w.y, 1.95) : { on: false };
    const card = `<div class="sov-panel sov-name"><b>${M.esc(nc.title)}</b>${M.tagChip('SIM')}<div class="sov-sub">${M.esc(nc.sub)}</div></div>`;
    const r = s.rect;
    if (a.on && a.x > r.x && a.x < r.x + r.w && a.y > r.y && a.y < r.y + r.h) {
      const f = this.fs;
      const cx = Math.min(r.x + r.w - 14 * f, a.x + 2.2 * f), cy = Math.max(r.y + 4 * f, a.y - 4.2 * f);
      this._html(it, `<div class="sov-abs" style="transform: translate(${px(cx)}, ${px(cy)})">${card}</div>`);
      this._svgHtml(it, `<line x1="${r1(a.x)}" y1="${r1(a.y)}" x2="${r1(cx)}" y2="${r1(cy + 1.6 * f)}" stroke="#e2e8f0" stroke-width="2" stroke-opacity="0.8"/><circle cx="${r1(a.x)}" cy="${r1(a.y)}" r="4" fill="#e2e8f0"/>`, s.side);
      it.box.style.transform = '';
    } else {
      this._html(it, card);
      this._svgHtml(it, '', null);
      this._place(it.box, r, 'tl', { dy: p.dy ?? 8 });
    }
  }

  _spChart(ctx, p, it) {
    const s = this._side(ctx, p);
    const sp = M.spSeries(ctx.curve);
    if (!sp.pts.length) return false;
    const Wc = 400, Hc = 180, L = 46, R = 14, Tp = 16, B = 26;
    const m1 = sp.pts[sp.pts.length - 1][0];
    const y0 = Math.floor((sp.healthy ?? sp.min) - 0.6), y1 = Math.ceil(sp.max + 0.6);
    const X = (m) => L + (m / m1) * (Wc - L - R), Y = (v) => Tp + (1 - (v - y0) / (y1 - y0)) * (Hc - Tp - B);
    let g = '';
    for (let v = Math.ceil(y0); v <= y1; v += 2) g += `<line x1="${L}" x2="${Wc - R}" y1="${r1(Y(v))}" y2="${r1(Y(v))}" stroke="#334155"/><text x="${L - 6}" y="${r1(Y(v) + 5)}" font-size="14" text-anchor="end">${v} m</text>`;
    for (let m = 0; m <= m1; m += 60) g += `<text x="${r1(X(m))}" y="${Hc - 5}" font-size="14" text-anchor="middle">${M.fmtClock(480 + m)}</text>`;
    if (num(sp.healthy)) g += `<line x1="${L}" x2="${Wc - R}" y1="${r1(Y(sp.healthy))}" y2="${r1(Y(sp.healthy))}" stroke="#22c55e" stroke-width="2" stroke-dasharray="6 5"/><text x="${Wc - R}" y="${r1(Y(sp.healthy) + 18)}" font-size="14" text-anchor="end" style="fill:#86efac">${sp.healthy.toFixed(1)} m healthy</text>`;
    g += `<polyline points="${sp.pts.map(([m, v]) => `${r1(X(m))},${r1(Y(v))}`).join(' ')}" fill="none" stroke="#f59e0b" stroke-width="3" stroke-linejoin="round"/>`;
    const pk = sp.pts.reduce((a, b) => (b[1] > a[1] ? b : a), sp.pts[0]);
    g += `<text x="${r1(Math.min(Wc - 50, X(pk[0])))}" y="${r1(Y(pk[1]) - 8)}" font-size="15" font-weight="700" style="fill:#fdba74">${sp.max.toFixed(1)} m</text>`;
    if (s.story) {
      const mm = Math.max(0, Math.min(m1, M.shiftMinute(s.story, ctx.t)));
      const k = Math.min(sp.pts.length - 1, Math.round(mm));
      g += `<line x1="${r1(X(mm))}" x2="${r1(X(mm))}" y1="${Tp}" y2="${Hc - B}" stroke="#fff" stroke-opacity="0.55"/><circle cx="${r1(X(mm))}" cy="${r1(Y(sp.pts[k][1]))}" r="5" fill="#fff"/>`;
    }
    const veh = String(sp.vehicle || 'tractor').replace(/-\d+$/, '');
    this._html(it, `<div class="sov-panel sov-chart"><div class="sov-hd"><span class="sov-ttl">Stop distance S<sub>p</sub> over a model shift</span><span>${M.tagChip('MODEL')}${M.tagChip('SIM')}</span></div>`
      + `<svg viewBox="0 0 ${Wc} ${Hc}">${g}</svg><div class="sov-sub">JOS-3 + proxsim · farm ${M.esc(veh)} at ${num(sp.kmh) ? Math.round(sp.kmh) : '–'} km/h</div></div>`);
    this._place(it.box, s.rect, p.anchor || 'mr', { fy: p.fy ?? 0.42 });
  }

  _rawStream(ctx, p, it) {
    const s = this._side(ctx, p);
    const T = ctx.T || 0, lt = ctx.lt || 0;
    const Wc = 440, Hc = 190, bw = 250, hubW = 62;
    const ppg = [], imu = [];
    for (let k = 0; k <= 70; k++) {
      const x = 14 + k * 3.25, ph = (k * 0.08 + T * 1.3) % 1;
      // PPG-like pulse (systolic peak + dicrotic notch) and IMU-like jitter: illustration only
      const pulse = Math.exp(-Math.pow((ph - 0.18) / 0.06, 2)) + Math.exp(-Math.pow((ph - 0.42) / 0.08, 2)) * 0.35;
      ppg.push(`${r1(x)},${r1(66 - pulse * 36)}`);
      const j = Math.sin(k * 1.7 + T * 9) * 0.5 + Math.sin(k * 0.61 + T * 4.3) * 0.35 + Math.sin(k * 3.1 + T * 13) * 0.15;
      imu.push(`${r1(x)},${r1(134 + j * 16)}`);
    }
    let g = `<rect x="3" y="4" width="${bw}" height="${Hc - 8}" rx="12" fill="#0b1220" stroke="#475569" stroke-width="2"/>`
      + `<text x="16" y="24" font-size="15" font-weight="700">PPG</text><polyline points="${ppg.join(' ')}" fill="none" stroke="#f472b6" stroke-width="2.6"/>`
      + `<text x="16" y="96" font-size="15" font-weight="700">IMU</text><polyline points="${imu.join(' ')}" fill="none" stroke="#38bdf8" stroke-width="2.4"/>`
      + `<text x="${bw / 2 + 3}" y="${Hc - 12}" font-size="14" text-anchor="middle">raw streams stay on the band</text>`
      + `<rect x="${Wc - hubW}" y="40" width="${hubW - 2}" height="110" rx="8" fill="none" stroke="#94a3b8" stroke-width="2" stroke-dasharray="5 5"/>`
      + `<text x="${Wc - hubW / 2 - 1}" y="100" font-size="15" font-weight="700" text-anchor="middle">hub</text>`;
    const toks = [['WARNING', '#f97316'], ['HELP', '#ef4444']];
    toks.forEach(([w, col], k) => {
      const f = (lt * 0.32 + k * 0.5) % 1;
      const tw = w.length * 10.5 + 14;
      const x = bw + 8 + f * (Wc - hubW - bw - 16 - tw), y = 72 + k * 50;
      const a = Math.min(1, f * 4) * Math.min(1, (1 - f) * 4);
      g += `<g opacity="${r1(a * 100) / 100}"><rect x="${r1(x)}" y="${y - 17}" width="${tw}" height="26" rx="6" fill="${col}"/><text x="${r1(x + 7)}" y="${y + 2}" font-size="15" font-weight="800" style="fill:#fff">${w}</text></g>`;
    });
    this._html(it, `<div class="sov-panel sov-raw"><div class="sov-hd"><span class="sov-ttl">Events leave the band. Raw data does not.</span>${M.tagChip('ILLUS')}</div>`
      + `<div class="sov-chart" style="width:100%"><svg viewBox="0 0 ${Wc} ${Hc}">${g}</svg></div></div>`);
    this._place(it.box, s.rect, p.anchor || 'mr', { fy: p.fy ?? 0.42 });
  }

  _dashboard(ctx, p, it) {
    const agg = ctx.agg;
    if (!agg) return false;
    const s = this._side(ctx, p);
    const G = M.heatGrid(agg), C = M.closeCalls(agg), P = M.planBreaks(agg);
    const fall = (ctx.story && ctx.story.fall) || null;
    const A = M.helpAnswer(fall);
    const cols = G.hours.length;
    let grid = `<div class="sov-grid" style="grid-template-columns: auto repeat(${cols}, 1fr)"><div></div>`;
    for (const h of G.hours) grid += `<div class="h">${String(h).padStart(2, '0')}</div>`;
    for (const r of G.rows) {
      grid += `<div class="z">${M.esc(r.name)}</div>`;
      for (const c of r.cells) {
        grid += c.suppressed ? `<div class="c sup">&lt;${G.k}</div>`
          : `<div class="c" style="background:${heatColor(G.max > 0 ? c.v / G.max : 0, 0.92)}">${Math.round(c.v)}</div>`;
      }
    }
    grid += '</div>';
    const cmax = Math.max(1, ...C.zones.map((z) => z.n));
    const bars = C.zones.length ? C.zones.map((z) => `<div class="row"><span>${M.esc(z.name)}</span><div class="bar" style="width:${r1((z.n / cmax) * 100)}%"></div><span class="sov-num">${z.n}</span></div>`).join('')
      : '<div class="muted">none in the shown cells</div>';
    const sd = agg.standin ? ' <span class="muted">(stand-in numbers)</span>' : '';
    const sl = num(agg.slice_s) ? ` · each hour = one ${Math.round(agg.slice_s)} s sample` : '';
    const heatTitle = G.col === 'heat_load'
      ? 'Heat exposure · worker-minutes × sun/shade × hour factor · zone × hour'
      : 'Worker-minutes at heat WARNING or above · zone × hour';
    const assume = G.col === 'heat_load' ? '<div class="muted">sun/shade and hour factors are design assumptions</div>' : '';
    this._html(it, `<div class="sov-panel sov-dash"><div class="sov-hd" style="font-size:1em"><span class="sov-ttl" style="font-size:1.2em">Site overview · ${G.n_shifts} simulated shifts${sl}${sd}</span>${M.tagChip('SIM')}</div>`
      + `<div class="cols"><div class="tile"><h4>${heatTitle}</h4>${grid}<div class="muted" style="margin-top:0.4em">grey = hidden: fewer than ${G.k} workers in that hour of a shift</div>${assume}</div>`
      + `<div style="display:flex;flex-direction:column;gap:0.6em"><div class="tile sov-bars"><h4>Machine close calls by zone${sl ? ' (in the samples)' : ''}</h4>${bars}${C.hidden ? `<div class="muted">+${C.hidden} in hidden cells</div>` : ''}</div>`
      + (A ? `<div class="tile">${M.esc(A.text)}</div>` : '')
      + (P ? `<div class="plan">${M.esc(P.text)}${P.why ? `<div class="muted" style="font-weight:500">${M.esc(P.why)}</div>` : ''}</div>` : '')
      + `<div class="muted">No names · no IDs · no ranking</div></div></div></div>`);
    this._place(it.box, s.rect, 'c', { dy: p.dy ?? 3.6 });
  }

  _heatLayer(ctx, p, it) {
    const agg = ctx.agg;
    if (!agg) return false;
    const s = this._side(ctx, p);
    const hp = M.heatPolys(agg);
    let g = '', h = '';
    const topId = agg.top_zone && agg.top_zone.id;
    const fmtN = (v) => Math.round(v).toLocaleString('en-US');
    const kk = agg.k_min ?? 5;
    // the zones the supervisor sees: tint = heat exposure (same unit as the S17 grid), label = that
    // total + close calls; places only (no per-worker points). A zone with no cell at k or above is
    // drawn grey with no number. Labels are placed biggest first and pushed down off each other.
    const placed = [];
    const order = hp.zones.slice().sort((a, b) => (b.value - a.value) || (a.hidden - b.hidden));
    for (const z of order) {
      if (!z.rect || !(z.hidden || z.value > 0 || z.close > 0)) continue;
      const [x0, y0, x1, y1] = z.rect;
      const q = [[x0, y0], [x1, y0], [x1, y1], [x0, y1]].map(([x, y]) => this._proj(ctx, s.i, x, y, 0.05));
      if (q.some((c) => !c.on)) continue;
      const pts = q.map((c) => `${r1(c.x)},${r1(c.y)}`).join(' ');
      if (z.hidden) g += `<polygon points="${pts}" fill="rgba(148,163,184,0.18)" stroke="#94a3b8" stroke-width="2" stroke-dasharray="8 6"/>`;
      else {
        const a = 0.18 + 0.5 * z.level;
        g += `<polygon points="${pts}" fill="${heatColor(z.level, r1(a * 100) / 100)}" stroke="${heatColor(z.level, 0.95)}" stroke-width="2"/>`;
      }
      // the top zone's label sits in its south part, clear of the shade callout and the tent
      const ly = z.id === topId ? y0 + (y1 - y0) * 0.2 : (y0 + y1) / 2;
      const c = this._proj(ctx, s.i, (x0 + x1) / 2, ly, 0.5);
      if (!c.on) continue;
      const cc = z.close > 0 ? ` · <span class="sov-num">${fmtN(z.close)}</span> close call${Math.round(z.close) === 1 ? '' : 's'}` : '';
      const html = z.hidden ? `${M.esc(z.name)} · hidden: fewer than ${kk} workers`
        : `${M.esc(z.name)} · <span class="sov-num">${fmtN(z.value)}</span> ${M.esc(hp.unit)}${cc}`;
      const { w, h: ch } = this._chipSize(html);
      let y = c.y;
      const hit = (yy) => placed.some((b) => Math.abs(b.x - c.x) < (b.w + w) / 2 + 0.3 * this.fs && Math.abs(b.y - yy) < (b.h + ch) / 2 + 0.2 * this.fs);
      for (let n = 0; n < 6 && hit(y); n++) y += ch + 0.3 * this.fs;
      placed.push({ x: c.x, y, w, h: ch });
      h += this._chipAt(z.hidden ? 'muted' : '', c.x, y, html, { ay: -0.5 });
    }
    const co = hp.callout;
    if (co && co.from) {
      const a = this._proj(ctx, s.i, co.from[0], co.from[1], 0.2);
      if (co.target) {
        const [x0, y0, x1, y1] = co.target;
        const tx = Math.max(x0, Math.min(x1, co.from[0])), ty = Math.max(y0, Math.min(y1, co.from[1]));
        const b = this._proj(ctx, s.i, tx, ty, 0.2);
        if (a.on && b.on) g += `<line x1="${r1(a.x)}" y1="${r1(a.y)}" x2="${r1(b.x)}" y2="${r1(b.y)}" stroke="#38bdf8" stroke-width="3" stroke-dasharray="9 7"/><circle cx="${r1(b.x)}" cy="${r1(b.y)}" r="5" fill="#38bdf8"/>`;
      }
      if (a.on) h += this._chipAt('rest', a.x, a.y - 0.6 * this.fs, `${M.esc(co.text)}${M.tagChip('SIM')}`, { ay: -1 });
    }
    // tent sketch (illustration of the fix, not simulated) in the hottest zone after 60 % of the shot
    const tz = agg.top_zone && hp.zones.find((z) => z.id === agg.top_zone.id);
    if (tz && tz.rect && (ctx.u || 0) > 0.6) {
      const [x0, y0, x1, y1] = tz.rect;
      // in the north-east part of the zone, clear of its label (south) and the callout (centre)
      const cx = x0 + (x1 - x0) * 0.75, cy = y0 + (y1 - y0) * 0.72;
      const P = (x, y, z) => this._proj(ctx, s.i, x, y, z);
      const c = [P(cx - 4, cy - 2.5, 0), P(cx + 4, cy - 2.5, 0), P(cx + 4, cy + 2.5, 0), P(cx - 4, cy + 2.5, 0)];
      const top = [P(cx - 4, cy, 3.2), P(cx + 4, cy, 3.2)];
      if ([...c, ...top].every((q) => q.on)) {
        const L = (a, b) => `<line x1="${r1(a.x)}" y1="${r1(a.y)}" x2="${r1(b.x)}" y2="${r1(b.y)}"/>`;
        g += `<polygon points="${[c[0], top[0], top[1], c[1]].map((q) => `${r1(q.x)},${r1(q.y)}`).join(' ')}" fill="rgba(224,242,254,0.16)"/><polygon points="${[c[3], top[0], top[1], c[2]].map((q) => `${r1(q.x)},${r1(q.y)}`).join(' ')}" fill="rgba(224,242,254,0.10)"/>`;
        g += `<g stroke="#e0f2fe" stroke-width="3" stroke-dasharray="7 5" fill="none">${L(c[0], top[0])}${L(c[3], top[0])}${L(c[1], top[1])}${L(c[2], top[1])}${L(top[0], top[1])}${L(c[0], c[1])}${L(c[3], c[2])}</g>`;
        h += this._chipAt('', top[1].x, top[1].y, `shade tent (sketch)${M.tagChip('ILLUS')}`);
      }
    }
    h += `<div class="sov-chip" style="transform: translate(${px(s.rect.x + s.rect.w - 1.2 * this.fs)}, ${px(s.rect.y + 4.2 * this.fs)}) translateX(-100%)">Zone totals · ${agg.n_shifts ?? '–'} simulated shifts · k = ${agg.k_min ?? 5}${M.tagChip('SIM')}</div>`;
    this._svgHtml(it, g, s.side);
    this._html(it, h);
    it.box.style.transform = '';
  }

  _mapCounter(ctx, p, it) {
    const s = this._side(ctx, p);
    const meta = s.v && s.v.data && s.v.data.meta;
    const sm = meta && meta.sitemap;
    if (!sm) return false;
    const mc = M.mapCount(sm, ctx.t);
    const smap = meta.story_map || null;
    const speed = num(p.speed) ? p.speed : smap && num(smap.speedup_hint) ? smap.speedup_hint : null;
    const note = '';   // 'routes random (seeded)' is the Director's note chip (no duplicate)
    this._html(it, `<div class="sov-panel sov-map"><div class="sov-hd"><span>UWB site map</span>${M.tagChip('SIM')}</div>`
      + `<div class="big sov-num">${Math.round(mc.m2)} m²</div><div class="sov-num">${Math.round(mc.t)} s${speed ? ` · ×${r1(speed)}` : ''}</div>${note}</div>`);
    this._place(it.box, s.rect, p.anchor || 'tr', { dy: p.dy ?? 4.2 });
  }

  _crewBars(ctx, p, it) {
    const s = this._side(ctx, p);
    const own = s.v && s.v.data && s.v.data.meta && s.v.data.meta.sitemap;
    const src = (own && own.by_crew) || (ctx.map16 && ctx.map16.meta.sitemap && ctx.map16.meta.sitemap.by_crew)
      || (ctx.r1 && ctx.r1.meta.sitemap && ctx.r1.meta.sitemap.by_crew);
    if (!src) return false;
    const t = p.t === Infinity ? Infinity : num(p.t) ? p.t : ctx.t;   // Infinity = the last row
    const bars = M.crewBars(src, t);
    if (!bars.length) return false;
    const mx = Math.max(1, ...bars.map((b) => b.m2));
    const tt = Math.max(...bars.map((b) => b.t));
    this._html(it, `<div class="sov-panel sov-crew"><div class="sov-hd"><span class="sov-ttl">Mapped area by crew size · ${Math.round(tt)} s</span>${M.tagChip('SIM')}</div>`
      + bars.map((b) => `<div class="row"><span>${b.n} armbands</span><div class="bar" style="width:${r1((b.m2 / mx) * 100)}%"></div><span class="sov-num">${Math.round(b.m2)} m²</span></div>`).join('')
      + '<div class="sov-sub">same site, same seed</div></div>');
    this._place(it.box, s.rect, p.anchor || 'mr', { fy: p.fy ?? 0.45 });
  }

  _privacy(ctx, p, it) {
    const s = this._side(ctx, p);
    const k = (ctx.agg && ctx.agg.k_min) || 5;
    this._html(it, `<div class="sov-panel sov-priv"><div class="sov-ttl">The band sends events, not tracks.${M.tagChip('CONCEPT')}</div><ul>`
      + '<li>The map keeps places, not people.</li><li>Supervisors see zone × hour totals only.</li>'
      + `<li>A cell shows only with ${k} or more workers in that hour of a shift (k = ${k}).</li>`
      + '<li>Positions are computed live for the map and HELP routing, never stored per person.</li><li>A person is shown only during HELP.</li></ul></div>');
    this._place(it.box, s.rect, p.anchor || 'br', { dy: p.dy ?? 7.5 });
  }
}
