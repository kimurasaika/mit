// mode.js - the always-visible LIVE DATA / SIMULATION switch at the top centre (SANDBOX.md
// "Live data or simulation (the switch)"). One bar: two big choices, a truthful badge that says what
// the 3D view shows (SIMULATION / LIVE / REPLAY of a live run) and, when needed, one small card
// (connecting, pick the armband, errors, the end of a live run).
//
//   cleanHubUrl(u), resolveHubUrl(search, stored), hubStore(storage), pickArmband(armbands),
//   screenMode({...}), hubErrorText(url, lastError, http), endedText(st), offlineReason(kind, err),
//   startingText(dev, site)                          pure, node-tested (tools/test_sandbox.mjs)
//   new ModeBar(h).mount(parent); bar.render(screen, view, avail); bar.dispose()      (DOM only)
//   new LiveSwitch(deps): goLive(), goSim(), pick(dev), stop(), retry(url), frame(screen, {driving}),
//     onLiveEnded(st, o), target(), view(), reset(), dispose()      (controller: no DOM, no fetch)
//
// index.js wires LiveSwitch to code that already exists (hubConnect, driveRun, liveCancel,
// finishLive, showRun, startLivePoll). LIVE DATA = connect the hub (the URL comes from ?hub=, else
// the remembered one, else http://127.0.0.1:8081; never probed, never at page load), auto-pick
// the armband (the single real board, else the single online band, else ask) and start "Drive
// with band" in path mode (follow walk, camera follows, buzz on). Stop ends it; the run is then
// shown as a REPLAY, paused at its last frame. On the construction site the band drives one
// worker of the crew (default arm-09) and the nearest crew walk over when it falls (ASSIST).
//
// Nothing binds at import or in a constructor: mount() builds the DOM (createElement + textContent
// only; the test DOM stub has no innerHTML parser, setAttribute, getBoundingClientRect or
// style.setProperty, so every such call is guarded). No three.js import.
// Simulation only. Not safety-certified.

import { DRIVE_SENTENCE } from './drive.js';

export { DRIVE_SENTENCE };
export const LIVE_DEFAULT_HUB_URL = 'http://127.0.0.1:8081';
export const HUB_URL_KEY = 'px3d.hub.url.v1';
export const ONLINE_MAX_S = 10;          // an armband with telemetry at most this old is "online"
export const POLL_MS = 500;              // GET /api/hub/status while going live
export const CONNECT_WAIT_MS = 6000;     // not connected this long after the click: error card
export const NO_BAND_HINT_MS = 10000;    // waiting this long for a band: the "switched on?" hint
export const START_WAIT_MS = 20000;      // starting this long: "Still starting…"
export const STOP_WAIT_MS = 30000;       // stopping this long without an end: give up (idle)
export const ERROR_POLL_MS = 1000;       // the error card keeps polling the same URL at 1 Hz
export const BADGE = { sim: 'SIMULATION (scripted)', replay: 'REPLAY of a live run (not live)' };
export const DISCLAIMER = 'Simulation only. Not safety-certified.';
export const BUSY_TEXT = 'Another run is in progress (another tab, or Run simulation). Wait for it to end, then press LIVE DATA.';
export const TYPE_URL_TEXT = 'Type the hub as http://<ip>:<port>, for example http://127.0.0.1:8081.';
export const GONE_TEXT = 'The live run is gone (the server restarted?). Press LIVE DATA to start again.';
const REPLAY_TAIL = '. You are watching a REPLAY: nothing on screen is live now.';

// ------------------------------------------------------------------ pure helpers

/**
 * A hub URL -> 'http://<lowercase host>:<port>' or null. The same shape rules as the server's
 * validate_hub_url (tools/server.py): http:// only; host localhost, a dotted IPv4 or [::1]; port
 * 1-65535 (80 when missing); no path except '/'; no ? # % @ \ spaces or control characters; at
 * most 100 characters. The server still checks the address range (private LAN / loopback).
 */
export function cleanHubUrl(u) {
  if (typeof u !== 'string') return null;
  const s = u.trim();
  if (!s || s.length > 100) return null;
  for (let i = 0; i < s.length; i++) { const c = s.charCodeAt(i); if (c <= 32 || c >= 127) return null; }
  if (/[\\%@?#]/.test(s)) return null;
  if (!/^http:\/\//i.test(s)) return null;
  const rest = s.slice(7);
  const k = rest.indexOf('/');
  const netloc = k < 0 ? rest : rest.slice(0, k);
  if (k >= 0 && rest.slice(k + 1)) return null;
  const m = /^(localhost|\d{1,3}(?:\.\d{1,3}){3}|\[::1\])(?::(\d{1,5}))?$/i.exec(netloc);
  if (!m) return null;
  const host = m[1].toLowerCase();
  if (/^\d/.test(host) && host.split('.').some((o) => +o > 255 || (o.length > 1 && o[0] === '0'))) return null;
  const port = m[2] != null ? +m[2] : 80;
  if (!(port >= 1 && port <= 65535)) return null;
  return 'http://' + host + ':' + port;
}

/**
 * The hub URL LIVE DATA uses: ?hub= > the remembered one > LIVE_DEFAULT_HUB_URL. Never probes.
 * -> {url, from: 'param' | 'saved' | 'default', badParam: null | the raw ?hub= value}. An invalid
 * ?hub= sets badParam (url is then the saved or default one, for the URL field).
 */
export function resolveHubUrl(search, stored) {
  let q = null;
  try { q = new URLSearchParams(search || ''); } catch (_) { q = null; }
  const saved = cleanHubUrl(stored);
  const fall = saved ? { url: saved, from: 'saved' } : { url: LIVE_DEFAULT_HUB_URL, from: 'default' };
  if (q && q.has('hub')) {
    const raw = q.get('hub');
    const c = cleanHubUrl(raw);
    if (c) return { url: c, from: 'param', badParam: null };
    return { ...fall, badParam: raw == null ? '' : raw };
  }
  return { ...fall, badParam: null };
}

function defaultStorage() {
  try { return typeof localStorage !== 'undefined' ? localStorage : null; } catch (_) { return null; }
}

/** the remembered hub URL (localStorage HUB_URL_KEY): only cleanHubUrl values are stored or read */
export function hubStore(storage = defaultStorage()) {
  return {
    get() {
      try { return storage ? cleanHubUrl(storage.getItem(HUB_URL_KEY)) : null; } catch (_) { return null; }
    },
    set(url) {
      const c = cleanHubUrl(url);
      if (!c || !storage) return false;
      try { storage.setItem(HUB_URL_KEY, c); return true; } catch (_) { return false; }
    },
  };
}

/**
 * GET /api/hub/status armbands -> which band LIVE DATA drives:
 * {dev | null, why: 'real' | 'only' | 'many' | 'none', list: [{dev, sim, online, demo, stale_s}]}.
 * online = not stale and fresh telemetry (stale_s <= ONLINE_MAX_S). The single online real board
 * (sim false) wins; else the single online band (sim true, or null from an older hub / firmware);
 * two or more: ask (never a surprise pick). The list is real boards first, then by dev.
 */
export function pickArmband(armbands) {
  const list = [];
  for (const [dev, a] of Object.entries(armbands && typeof armbands === 'object' ? armbands : {})) {
    if (!a || typeof a !== 'object') continue;
    const s = a.stale_s == null || !Number.isFinite(+a.stale_s) ? null : +a.stale_s;
    list.push({ dev, sim: a.sim === true ? true : a.sim === false ? false : null, online: !a.stale && s != null && s <= ONLINE_MAX_S, demo: !!(a.band && a.band.demo), stale_s: s });
  }
  const rank = (x) => (x.sim === false ? 0 : x.sim === null ? 1 : 2);
  list.sort((a, b) => rank(a) - rank(b) || (a.dev < b.dev ? -1 : a.dev > b.dev ? 1 : 0));
  const on = list.filter((x) => x.online);
  const real = on.filter((x) => x.sim === false);
  if (real.length === 1) return { dev: real[0].dev, why: 'real', list };
  if (real.length > 1) return { dev: null, why: 'many', list };
  if (on.length === 1) return { dev: on[0].dev, why: 'only', list };
  return { dev: null, why: on.length ? 'many' : 'none', list };
}

/**
 * What the 3D view shows now (recomputed every frame) -> {kind: 'sim' | 'live' | 'live-run' |
 * 'replay', text, cls}. driving + loaded: the drive's live view; liveRun: the panel's non-drive
 * Live run (body.sbx-live); appKey 'sandbox' with sandbox.live / meta.live: a live run's replay.
 */
export function screenMode(o = {}) {
  const dev = o.dev || 'the armband';
  if (o.driving && o.loaded) {
    if (o.manual) return { kind: 'live', text: 'LIVE - manual speed (test, not the band)', cls: 'live' };
    if (o.simBand === true) return { kind: 'live', text: `LIVE - speed from ${dev} (simulated armband)`, cls: 'live' };
    return { kind: 'live', text: `LIVE - speed from ${dev}`, cls: 'live' };
  }
  if (!o.driving && o.liveRun) return { kind: 'live-run', text: `LIVE RUN - health from ${dev}`, cls: 'live' };
  const d = o.dict;
  if (o.appKey === 'sandbox' && d && ((d.sandbox && d.sandbox.live) || (d.meta && d.meta.live))) return { kind: 'replay', text: BADGE.replay, cls: 'replay' };
  return { kind: 'sim', text: BADGE.sim, cls: 'sim' };
}

/** plain words for a hub that is not connected (last_error of the feed) or a refused request */
export function hubErrorText(url, lastError, http = null) {
  const h = http || {};
  if (h.status === 400) return 'That hub address is not allowed: ' + (h.error || 'invalid URL');
  if (h.status === 429) return BUSY_TEXT;
  const e = lastError == null ? '' : String(lastError);
  if (/refused|10061/i.test(e)) return `No hub is running at ${url}. Start the hub, then press Connect.`;
  if (/timed? ?out|10060/i.test(e)) return `The hub at ${url} does not answer (timed out). Start the hub, then press Connect.`;
  if (/HTTP \d|status line|JSON|not an event stream|HTTP header too long|chunked/i.test(e)) return `${url} answers, but it is not a SafeDor hub. Check the address (Change hub URL).`;
  return `Cannot reach the hub at ${url}. Start the hub, then press Connect.`;
}

/** the ended card: live_status {t, duration, cancelled, warnings} -> one line */
export function endedText(st) {
  const s = st || {};
  const w = s.warnings;
  const n = w ? Math.max(0, Math.round(+w.sent || 0)) : 0;
  const f = w ? Math.max(0, Math.round(+w.failed || 0)) : 0;
  const buzz = w ? ` · ${n} buzz${n === 1 ? '' : 'es'} sent${f ? `, ${f} failed` : ''}` : ' · no buzz';
  const t = Number.isFinite(+s.t) && s.t != null ? (+s.t).toFixed(1) : '?';
  if (!s.cancelled && s.duration != null && Number.isFinite(+s.duration)) return `Live run ended at the time limit (${(+s.duration).toFixed(0)} s)${buzz}${REPLAY_TAIL}`;
  return `Live run stopped at ${t} s${buzz}${REPLAY_TAIL}`;
}

// only shown with a server that cannot drive the construction site (no /api/ping hub.drive_bases)
export const LIVE_OFF_CONSTRUCTION = 'Live data runs on the farm scenes. The construction site is simulation only for now.';

/**
 * the starting card: site null (farm) -> the scenario walk; site {worker, n} (construction drive)
 * -> which crew member the band walks and that the n nearest crew come to help on a fall
 */
export function startingText(dev, site = null) {
  if (site) return `Starting: ${dev} walks ${site.worker || 'arm-09'} on the construction site (camera follows, buzz on). On a fall the ${site.n || 2} nearest crew walk over to help (simulated).`;
  return `Starting: ${dev} walks the worker along the scenario walk (camera follows, buzz on)…`;
}

/** why LIVE DATA is off: 'file' | 'noserver' | 'proxsim' | 'nohub' | 'construction' (an old server) */
export function offlineReason(kind, err) {
  if (kind === 'construction') return LIVE_OFF_CONSTRUCTION;
  if (kind === 'file') return 'This page was opened as a file, so live data is off. Open the desktop shortcut (start-demo.cmd) instead.';
  if (kind === 'proxsim') return 'The local server could not load the simulator: ' + (err || 'unknown error');
  if (kind === 'nohub') return 'This server has no live hub or drive support. Update tools/server.py.';
  return 'Live data needs the local server. Close this page and open the desktop shortcut (start-demo.cmd).';
}

/** chip text of one armband of pickArmband().list */
export function chipText(b) {
  return `${b.dev}${b.sim === false ? ' · real board' : b.sim === true ? ' · simulated' : ''}${b.demo ? ' · DEMO' : ''}`;
}

// ------------------------------------------------------------------ CSS (injected once by mount)
const CSS = `
.px-mode { position: fixed; z-index: 33; top: 0.4rem; left: calc(min(36rem, 44vw) + 2rem); right: calc(min(25rem, 32vw) + 2rem); margin: 0 auto;
  width: min(30rem, calc(100vw - min(36rem, 44vw) - min(25rem, 32vw) - 4rem)); box-sizing: border-box; display: flex; flex-direction: column; gap: 0.3rem; padding: 0.35rem;
  background: rgba(9, 13, 19, 0.9); border: 1px solid var(--line, rgba(255,255,255,0.14)); border-radius: 0.6rem; font-size: 1rem; line-height: 1.25; pointer-events: auto;
  color: var(--text, #f1f5f9); box-shadow: 0 0.3rem 1rem rgba(0,0,0,0.35); }
@media (max-width: 1400px) {
  .px-mode { left: calc(min(31rem, 42vw) + 2rem); width: min(30rem, calc(100vw - min(31rem, 42vw) - min(25rem, 32vw) - 4rem)); }
}
body:has(.hud-tr.fleet-on) .px-mode { right: calc(min(31rem, 40vw) + 2rem); width: min(30rem, calc(100vw - min(36rem, 44vw) - min(31rem, 40vw) - 4rem)); }
/* a fleet panel leaves only ~250 px between the columns below 1400 px: LIVE DATA / SIMULATION were
   clipped (bar 105-123 px tall at 1280x800 and 1240x700). Centred fallback there, the cards move under it. */
@media (max-width: 1400px) {
  body:has(.hud-tr.fleet-on) .px-mode { left: 50%; right: auto; margin: 0; transform: translateX(-50%); width: min(30rem, 94vw); }
  body.px-mode-on:not(.px-presenting):has(.hud-tr.fleet-on) .hud-tl, body.px-mode-on:not(.px-presenting):has(.hud-tr.fleet-on) .hud-tr,
  body.px-mode-on:not(.px-presenting):has(.hud-tr.fleet-on) .sbx { top: calc(var(--px-mode-bottom, 5rem) + 0.4rem); }
}
@media (max-width: 1239px) {
  .px-mode { left: 50%; right: auto; margin: 0; transform: translateX(-50%); width: min(30rem, 94vw); }
  body:has(.hud-tr.fleet-on) .px-mode { right: auto; width: min(30rem, 94vw); }
  body.px-mode-on:not(.px-presenting) .hud-tl, body.px-mode-on:not(.px-presenting) .hud-tr, body.px-mode-on:not(.px-presenting) .sbx { top: calc(var(--px-mode-bottom, 5rem) + 0.4rem); }
}
body.px-presenting .px-mode { display: none !important; }
.px-mode button { font: inherit; color: var(--text, #f1f5f9); cursor: pointer; }
.px-mode .pm-row1 { display: flex; gap: 0.35rem; }
.px-mode .pm-row1 button { flex: 1 1 0; min-width: 0; font-size: 1.1rem; font-weight: 800; letter-spacing: 0.04em; padding: 0.32rem 0.9rem; border: 2px solid; border-radius: 0.5rem; white-space: nowrap; }
.px-mode .pm-live { background: rgba(239,68,68,0.12); border-color: #ef4444; }
.px-mode .pm-live.on { background: #dc2626; color: #fff; border-color: #fecaca; }
.px-mode .pm-live.pending { background: rgba(245,158,11,0.18); border-color: #f59e0b; }
.px-mode .pm-live.off { opacity: 0.5; cursor: help; }
.px-mode .pm-sim { background: rgba(148,163,184,0.1); border-color: #64748b; }
.px-mode .pm-sim.on { background: #e2e8f0; color: #0f172a; }
.px-mode .pm-row1 .pm-stop { flex: none; background: #b91c1c; border-color: #fca5a5; font-weight: 800; }
/* !important: .pm-card / .pm-chips / .pm-btns / .pm-urlrow / .pm-disc set display later with the same specificity */
.px-mode .hide { display: none !important; }
.px-mode .pm-badge { display: flex; align-items: center; justify-content: center; gap: 0.4rem; min-width: 0; font-size: 1rem; font-weight: 800; white-space: nowrap;
  padding: 0.15rem 0.5rem; border-radius: 0.35rem; }
/* the badge wraps rather than cut "(simulated armband)" off in a narrow bar */
.px-mode .pm-btext { white-space: normal; overflow-wrap: anywhere; text-align: center; min-width: 0; }
.px-mode .pm-dot { flex: none; width: 0.6rem; height: 0.6rem; border-radius: 50%; background: currentColor; }
.px-mode .pm-badge.sim { background: #e2e8f0; color: #0f172a; }
.px-mode .pm-badge.live { background: #dc2626; color: #fff; }
.px-mode .pm-badge.replay { background: #fbbf24; color: #1c1917; }
.px-mode .pm-card { display: flex; flex-direction: column; gap: 0.25rem; font-size: 0.92rem; line-height: 1.3; padding: 0.1rem 0.15rem 0.05rem; }
.px-mode .pm-msg.err { color: #fca5a5; } .px-mode .pm-msg.warn { color: #fde68a; }
.px-mode .pm-details, .px-mode .pm-note, .px-mode .pm-disc { color: var(--muted, #b4c0cc); }
.px-mode .pm-details { overflow-wrap: anywhere; }
.px-mode .pm-chips, .px-mode .pm-btns { display: flex; flex-wrap: wrap; gap: 0.35rem; }
.px-mode .pm-card button { font-size: 0.92rem; padding: 0.2rem 0.6rem; border-radius: 0.4rem; background: rgba(255,255,255,0.08); border: 1px solid rgba(255,255,255,0.22); }
.px-mode .pm-card button:hover { background: rgba(255,255,255,0.16); }
.px-mode .pm-card button.primary { background: #0e7490; border-color: #22d3ee; font-weight: 700; }
.px-mode .pm-chips button { font-weight: 700; border-color: #22d3ee; }
.px-mode .pm-urlrow { display: flex; flex-wrap: wrap; align-items: center; gap: 0.35rem; }
.px-mode .pm-url { width: 13rem; max-width: 100%; box-sizing: border-box; font: inherit; font-size: 0.92rem; color: var(--text, #f1f5f9); background: rgba(255,255,255,0.07);
  border: 1px solid var(--line, rgba(255,255,255,0.14)); border-radius: 0.4rem; padding: 0.12rem 0.35rem; }
.px-mode .pm-sim-line { color: #fde68a; font-weight: 700; }
.px-mode .pm-disc { font-size: 0.85rem; display: flex; flex-wrap: wrap; align-items: baseline; gap: 0.2rem 0.7rem; }
.px-mode .pm-card button.pm-link { background: none; border: none; padding: 0; color: #67e8f9; text-decoration: underline; font-size: 0.85rem; }
@media (max-width: 1500px), (max-height: 860px) {
  .px-mode .pm-row1 button { font-size: 0.95rem; padding: 0.22rem 0.6rem; }
  .px-mode .pm-badge { font-size: 0.9rem; }
  .px-mode .pm-card { font-size: 0.85rem; }
}
/* 1240-1400 px: the bar is only ~280-320 px wide; LIVE DATA + SIMULATION + ■ Stop must still fit */
@media (max-width: 1400px) {
  .px-mode .pm-row1 button { font-size: 0.85rem; letter-spacing: 0; padding: 0.22rem 0.25rem; }
  .px-mode .pm-row1 .pm-stop { padding: 0.22rem 0.4rem; }
}
/* the bar takes the top centre: what sat there moves under it (measured --px-mode-bottom) */
body.px-mode-on:not(.px-presenting) .hud-banner, body.px-mode-on:not(.px-presenting) .hud-toast, body.px-mode-on:not(.px-presenting) .compare-strip,
body.px-mode-on:not(.px-presenting) .sbx-drive-ov { top: calc(var(--px-mode-bottom, 5rem) + 0.4rem); }
@media (min-width: 1240px) {
  body.px-mode-on:not(.px-presenting):not(.sbx-open) .sbx-drive-ov { left: calc(min(36rem, 44vw) + 2rem); right: calc(min(25rem, 32vw) + 2rem); margin: 0 auto;
    width: auto; max-width: 40rem; transform: none; }
  body.px-mode-on:not(.px-presenting):not(.sbx-open):has(.hud-tr.fleet-on) .sbx-drive-ov { right: calc(min(31rem, 40vw) + 2rem); }
}
@media (min-width: 1240px) and (max-width: 1400px) {
  body.px-mode-on:not(.px-presenting):not(.sbx-open) .sbx-drive-ov { left: calc(min(31rem, 42vw) + 2rem); }
}
body.px-mode-on.sbx-drive .hud-toast { display: none !important; }
@media (max-height: 700px) {
  body.px-mode-on .sbx-drive-ov .dv-extra { display: none; }
}
/* what the screen shows: a red frame while live, amber for the replay of a live run */
body.px-mode-live::after, body.px-mode-replay::after { content: ''; position: fixed; inset: 0; border: 0.3rem solid #ef4444; pointer-events: none; z-index: 55; }
body.px-mode-replay::after { border-color: #f59e0b; }
body.px-presenting::after { display: none; }
`;

const attr = (e, k, v) => {
  if (!e) return;
  try {
    if (v == null || v === false) { if (typeof e.removeAttribute === 'function') e.removeAttribute(k); } else if (typeof e.setAttribute === 'function') e.setAttribute(k, String(v));
  } catch (_) { /* cosmetic */ }
};
const blurEl = (e) => { if (e && typeof e.blur === 'function') try { e.blur(); } catch (_) { /* cosmetic */ } };

function mk(tag, cls, text) {
  const e = document.createElement(tag);
  if (cls) e.className = cls;
  if (text != null) e.textContent = text;
  return e;
}

// ------------------------------------------------------------------ ModeBar (DOM)
/**
 * The bar. h: {onLive, onSim, onStop, onCancel, onPick(dev), onConnect(url), onAgain, onWatch,
 * onAdvanced, onClose}. render(screen, view, avail) rewrites the DOM only when one of them changed.
 * Fields for tests: root, btnLive, btnSim, btnStop, badge, badgeText, card, msg, details, note,
 * chipBtns, cardBtns, urlRow, urlInp, simLine, disc, linkUrl, linkAdv.
 */
export class ModeBar {
  constructor(h = {}) {
    this.h = h;
    this.root = null;
    this.sig = '';
    this.urlOpen = false;
    this.cardKind = null;
    this.chipBtns = [];
    this.cardBtns = [];
    this._mAt = 0;
    this._bottom = null;
    this._onResize = () => this.measure();
  }

  _call(name, ...a) { const f = this.h[name]; if (typeof f === 'function') try { return f(...a); } catch (e) { console.warn('[mode]', name, e && e.message); } return undefined; }

  _btn(cls, text, title, fn) {
    const b = mk('button', cls, text);
    if (title) b.title = title;
    b.type = 'button';
    b.addEventListener('click', () => { blurEl(b); fn(); });
    return b;
  }

  mount(parent = document.body) {
    if (this.root) return this;
    if (!document.getElementById || !document.getElementById('px-mode-css')) {
      const st = document.createElement('style'); st.id = 'px-mode-css'; st.textContent = CSS;
      if (document.head && document.head.appendChild) document.head.appendChild(st);
      this.css = st;
    }
    const R = (this.root = mk('div', 'px-mode'));
    const r1 = (this.row1 = mk('div', 'pm-row1'));
    attr(r1, 'role', 'radiogroup'); attr(r1, 'aria-label', 'Data source');
    this.btnLive = this._btn('pm-live', 'LIVE DATA', 'Real armband: connect to the hub, pick the band and walk the worker live. Speed comes from the band.', () => this._call('onLive'));
    this.btnSim = this._btn('pm-sim', 'SIMULATION', 'Scripted scenarios, What if… runs and the presentation. Click again for the Scenarios list.', () => this._call('onSim'));
    this.btnStop = this._btn('pm-stop hide', '■ Stop', 'End the live run. It is then shown as a replay, paused at the end.', () => this._call('onStop'));
    for (const b of [this.btnLive, this.btnSim]) attr(b, 'role', 'radio');
    r1.appendChild(this.btnLive); r1.appendChild(this.btnSim); r1.appendChild(this.btnStop);
    R.appendChild(r1);
    this.badge = mk('span', 'pm-badge sim');
    attr(this.badge, 'role', 'status'); attr(this.badge, 'aria-live', 'polite');
    this.badge.appendChild(mk('span', 'pm-dot'));
    this.badgeText = this.badge.appendChild(mk('span', 'pm-btext', BADGE.sim));
    R.appendChild(this.badge);
    // row 3: the card
    const C = (this.card = mk('div', 'pm-card hide'));
    this.msg = C.appendChild(mk('span', 'pm-msg', ''));
    this.details = C.appendChild(mk('div', 'pm-details hide', ''));
    this.note = C.appendChild(mk('div', 'pm-note hide', ''));
    this.chips = C.appendChild(mk('div', 'pm-chips hide'));
    this.btns = C.appendChild(mk('div', 'pm-btns hide'));
    this.urlRow = C.appendChild(mk('div', 'pm-urlrow hide'));
    this.urlInp = mk('input', 'pm-url');
    this.urlInp.type = 'text'; this.urlInp.placeholder = LIVE_DEFAULT_HUB_URL; this.urlInp.title = 'The SafeDor hub: http://<ip>:<port>';
    attr(this.urlInp, 'aria-label', 'Hub URL');
    this.urlInp.addEventListener('keydown', (e) => {
      if (!e) return;
      if (e.key === 'Enter') { if (e.preventDefault) e.preventDefault(); this._connect(); }
      else if (e.key === 'Escape') { if (e.preventDefault) e.preventDefault(); this.urlOpen = false; blurEl(this.urlInp); this._rerender(); }
    });
    this.urlRow.appendChild(this.urlInp);
    this.btnUrlGo = this.urlRow.appendChild(this._btn('primary', 'Connect', 'Connect the sandbox server to this hub', () => this._connect()));
    this.simLine = C.appendChild(mk('div', 'pm-sim-line hide', DRIVE_SENTENCE));
    this.disc = C.appendChild(mk('div', 'pm-disc hide'));
    this.discText = this.disc.appendChild(mk('span', null, DISCLAIMER));
    this.linkUrl = this.disc.appendChild(this._btn('pm-link', 'Change hub URL', 'Type another hub address', () => this._toggleUrl(this._last && this._last[1].card && this._last[1].card.urlValue)));
    this.linkAdv = this.disc.appendChild(this._btn('pm-link', 'Advanced (What if…)', 'Open the What if panel: Health source, Live run, Drive with band', () => this._call('onAdvanced')));
    R.appendChild(C);
    if (parent && parent.appendChild) parent.appendChild(R);
    if (document.body && document.body.classList) document.body.classList.add('px-mode-on');
    if (typeof window !== 'undefined' && typeof window.addEventListener === 'function') window.addEventListener('resize', this._onResize);
    return this;
  }

  _connect() { this._call('onConnect', String(this.urlInp.value || '').trim()); }

  _toggleUrl(value) {
    this.urlOpen = !this.urlOpen;
    if (this.urlOpen && !String(this.urlInp.value || '').trim()) this.urlInp.value = value || '';
    this._rerender();
    if (this.urlOpen && typeof this.urlInp.focus === 'function') try { this.urlInp.focus(); } catch (_) { /* cosmetic */ }
  }

  _rerender() { this.sig = ''; if (this._last) this.render(...this._last); }

  /** screen = screenMode(), view = LiveSwitch.view(), avail = {ok, kind, err}; returns true when it wrote */
  render(screen, view, avail) {
    if (!this.root) return false;
    const sc = screen || { kind: 'sim', text: BADGE.sim, cls: 'sim' };
    const v = view || { state: 'idle', sel: null, pending: false, stop: false, card: null };
    const av = avail || { ok: true };
    this._last = [sc, v, av];
    const c = v.card || null;
    const kind = c ? c.kind : null;
    if (kind !== this.cardKind) { this.cardKind = kind; this.urlOpen = !!(c && c.url); this._urlFill = this.urlOpen; }
    const sig = JSON.stringify([sc.text, sc.cls, v, av, this.urlOpen]);
    const changed = sig !== this.sig;
    if (changed) {
      this.sig = sig;
      this._write(sc, v, av);
    }
    const now = Date.now();
    if (changed || now - this._mAt >= 1000) { this._mAt = now; this.measure(); }
    return changed;
  }

  _write(sc, v, av) {
    const L = this.btnLive, M = this.btnSim;
    const liveOn = v.sel === 'live', simOn = v.sel === 'sim';
    L.classList.toggle('on', liveOn); L.classList.toggle('pending', !!v.pending && !liveOn); L.classList.toggle('off', !av.ok);
    M.classList.toggle('on', simOn);
    attr(L, 'aria-checked', liveOn ? 'true' : 'false'); attr(M, 'aria-checked', simOn ? 'true' : 'false');
    attr(L, 'aria-busy', v.pending && !liveOn ? 'true' : null);
    attr(L, 'aria-disabled', av.ok ? null : 'true');
    L.title = av.ok ? 'Real armband: connect to the hub, pick the band and walk the worker live. Speed comes from the band.' : offlineReason(av.kind, av.err);
    this.btnStop.classList.toggle('hide', !v.stop);
    this.badgeText.textContent = sc.text;
    this.badge.className = 'pm-badge ' + (sc.cls || 'sim');
    this._writeCard(v.card);
  }

  _writeCard(c) {
    const C = this.card;
    if (!c) { C.classList.add('hide'); this.chipBtns = []; this.cardBtns = []; return; }
    if (this._urlFill) { this._urlFill = false; this.urlInp.value = c.urlValue || ''; }
    C.classList.remove('hide');
    this.msg.textContent = c.msg || '';
    this.msg.className = 'pm-msg' + (c.cls ? ' ' + c.cls : '');
    this.details.textContent = c.details || ''; this.details.classList.toggle('hide', !c.details);
    this.note.textContent = c.note || ''; this.note.classList.toggle('hide', !c.note);
    // chips (armbands) and buttons: rebuilt only when the card changed (render's signature)
    if (this.chips.replaceChildren) this.chips.replaceChildren(); else this.chips.innerHTML = '';
    this.chipBtns = (c.chips || []).map((ch) => {
      const b = this._btn('pm-chip', ch.text, 'The worker wears ' + ch.dev, () => this._call('onPick', ch.dev));
      b.dataset.dev = ch.dev;
      this.chips.appendChild(b);
      return b;
    });
    this.chips.classList.toggle('hide', !this.chipBtns.length);
    if (this.btns.replaceChildren) this.btns.replaceChildren(); else this.btns.innerHTML = '';
    const act = { cancel: 'onCancel', close: 'onClose', again: 'onAgain', watch: 'onWatch' };
    this.cardBtns = (c.btns || []).map((x) => {
      const fn = x.id === 'connect' ? () => this._call('onConnect', this.urlOpen ? String(this.urlInp.value || '').trim() : (c.urlValue || ''))
        : x.id === 'url' ? () => this._toggleUrl(c.urlValue)
          : () => this._call(act[x.id] || 'onCancel');
      const b = this._btn(x.primary ? 'primary' : '', x.text, x.title || '', fn);
      b.dataset.id = x.id;
      this.btns.appendChild(b);
      return b;
    });
    this.btns.classList.toggle('hide', !this.cardBtns.length);
    if (this.urlOpen && !this.urlInp.value) this.urlInp.value = c.urlValue || '';
    this.urlRow.classList.toggle('hide', !this.urlOpen);
    const live = c.kind !== 'off';
    this.simLine.classList.toggle('hide', !live || c.drive === false);
    this.disc.classList.toggle('hide', !live);
    // the error card has its own [Change hub URL] button: no second, identical link under it
    this.linkUrl.classList.toggle('hide', (c.btns || []).some((x) => x.id === 'url'));
  }

  /** the bar's bottom edge -> body style --px-mode-bottom (what sits under the bar uses it) */
  measure() {
    this.measureBottom();
    if (!this.root || typeof this.root.getBoundingClientRect !== 'function') return null;
    let b;
    try { b = Math.round(this.root.getBoundingClientRect().bottom); } catch (_) { return null; }
    if (!Number.isFinite(b) || b <= 0 || b === this._bottom) return b;
    this._bottom = b;
    const st = document.body && document.body.style;
    if (st && typeof st.setProperty === 'function') try { st.setProperty('--px-mode-bottom', b + 'px'); } catch (_) { /* cosmetic */ }
    return b;
  }

  /**
   * height of the HUD's bottom bar (toolbar + timeline, measured from the viewport bottom to its top
   * edge) -> body style --hud-bottom-h: the map stack and the menus sit above it at any toolbar height
   * (hud.js writes the same value on the HUD root every frame; this one covers the page outside it)
   */
  measureBottom() {
    if (typeof document === 'undefined' || typeof document.querySelector !== 'function' || typeof window === 'undefined') return null;
    const hb = document.querySelector('.hud-bottom');
    if (!hb || typeof hb.getBoundingClientRect !== 'function') return null;
    let h;
    try { const r = hb.getBoundingClientRect(); if (!(r.height > 0)) return null; h = Math.round((window.innerHeight || 0) - r.top); } catch (_) { return null; }
    if (!Number.isFinite(h) || h <= 0 || h === this._hudBottom) return h;
    this._hudBottom = h;
    const st = document.body && document.body.style;
    if (st && typeof st.setProperty === 'function') try { st.setProperty('--hud-bottom-h', h + 'px'); } catch (_) { /* cosmetic */ }
    return h;
  }

  dispose() {
    if (typeof window !== 'undefined' && typeof window.removeEventListener === 'function') window.removeEventListener('resize', this._onResize);
    if (this.root && this.root.remove) this.root.remove();
    if (this.css && this.css.remove) this.css.remove();
    this.root = null; this.css = null;
    const body = document.body;
    if (body && body.classList) for (const c of ['px-mode-on', 'px-mode-live', 'px-mode-replay']) body.classList.remove(c);
    if (body && body.style && typeof body.style.removeProperty === 'function') try { body.style.removeProperty('--px-mode-bottom'); } catch (_) { /* cosmetic */ }
  }
}

// ------------------------------------------------------------------ LiveSwitch (controller)
const POLL_STATES = new Set(['connecting', 'waiting', 'pick', 'error']);
const PENDING_STATES = new Set(['connecting', 'waiting', 'pick', 'starting']);
const B = {
  cancel: { id: 'cancel', text: 'Cancel' },
  close: { id: 'close', text: 'Close' },
  again: { id: 'again', text: '▶ Start live again', primary: true },
  watch: { id: 'watch', text: '▶ Watch the replay' },
  connect: { id: 'connect', text: 'Connect', primary: true },
  url: { id: 'url', text: 'Change hub URL' },
};

/**
 * The LIVE DATA / SIMULATION state machine. No DOM and no fetch: everything goes through deps =
 * {ready() -> Promise (the install-time connect), available() -> {ok, kind, err},
 *  getStatus() -> {ok, status, json} (GET /api/hub/status), connect(url) -> {ok, status, json}
 *  (POST /api/hub/connect, health source untouched), onStatus(json), attach() (follow a live run
 *  already in progress), startDrive(dev) -> {ok} | {ok: false, status, error, live?},
 *  cancel() (POST /api/hub/live_cancel), prepare(), toSim(), toggleMenu(), watchReplay(),
 *  openPanel(), showLive() (a drive runs but another scene is on screen: show its live view again),
 *  siteDrive() -> null | {worker, n} (the construction drive's starting card),
 *  store: hubStore(), search: string | () => string, now, setTimeout, clearTimeout}.
 * States: idle, off, badparam, connecting, waiting, pick, starting, running, stopping, ended, error.
 */
export class LiveSwitch {
  constructor(deps = {}) {
    this.d = deps;
    this.want = 'sim';
    this.state = 'idle';
    this.gen = 0;
    this.url = null;
    this.dev = null;
    this.card = null;
    this.typed = null;          // a URL typed into the card (Change hub URL) wins in this page
    this.discard = false;       // SIMULATION cancelled a live run: its end is discarded, never shown
    this.startOk = false;       // starting: the live run is already on the server (reply ok / attach)
    this.screen = { kind: 'sim', text: BADGE.sim, cls: 'sim' };
    this.t = { poll: 0, start: 0, stop: 0 };
    this.disposed = false;
    this.now = deps.now || (() => Date.now());
    this.setT = deps.setTimeout || ((f, ms) => setTimeout(f, ms));
    this.clearT = deps.clearTimeout || ((h) => clearTimeout(h));
  }

  _search() { const s = this.d.search; return typeof s === 'function' ? s() : s || ''; }
  _store() { return this.d.store || { get: () => null, set: () => false }; }
  _dep(name, ...a) { const f = this.d[name]; if (typeof f !== 'function') return undefined; try { return f(...a); } catch (e) { console.warn('[mode]', name, e && e.message); return undefined; } }

  _clear(which) {
    for (const k of which || Object.keys(this.t)) if (this.t[k]) { this.clearT(this.t[k]); this.t[k] = 0; }
  }

  _set(state, card) {
    this.state = state;
    this.card = card || null;
    if (!POLL_STATES.has(state)) this._clear(['poll']);
    if (state !== 'starting') this._clear(['start']);
    if (state !== 'stopping') this._clear(['stop']);
  }

  /** o.drive false: the panel's non-drive Live run (scripted motion, health from the band): the card
   * leaves out the drive sentence "Position is simulated; speed comes from the band." (not true there) */
  _card(kind, msg, o = {}) {
    return { kind, msg, cls: o.cls || '', details: o.details || '', note: o.note || '', chips: o.chips || [], btns: o.btns || [], url: !!o.url, urlValue: o.urlValue || this.url || this.target(), drive: o.drive !== false };
  }

  /** the URL goLive would use now (no I/O) */
  target() {
    if (this.typed) return this.typed;
    return resolveHubUrl(this._search(), this._store().get()).url;
  }

  /** LIVE DATA (also Start live again / Connect) */
  async goLive(urlOverride) {
    if (this.disposed) return;
    // a second LIVE click while going live / stopping changes nothing (Connect passes a URL)
    if (!urlOverride && (PENDING_STATES.has(this.state) || this.state === 'stopping')) return;
    // running, but another scene is on screen (Scenarios menu / Compare during a drive): back to
    // the live view; the run itself goes on
    if (!urlOverride && this.state === 'running') {
      const k0 = this.screen && this.screen.kind;
      if (k0 !== 'live' && k0 !== 'live-run') this._dep('showLive');
      return;
    }
    this._clear();
    const g = ++this.gen;
    this.want = 'live';
    this.discard = false;
    this.startOk = false;
    try { await this.d.ready(); } catch (_) { /* available() says why */ }
    if (g !== this.gen || this.disposed) return;
    const av = this._dep('available') || { ok: true };
    if (!av.ok) { this._set('off', this._card('off', offlineReason(av.kind, av.err), { cls: 'err', btns: [B.close] })); return; }
    const k = this.screen && this.screen.kind;
    if (k === 'live' || k === 'live-run') { this._set('running', k === 'live-run' ? this._runCard() : null); return; }
    this._dep('prepare');
    let url = urlOverride ? cleanHubUrl(urlOverride) : null;
    if (!url) {
      if (this.typed) url = this.typed;
      else {
        const r = resolveHubUrl(this._search(), this._store().get());
        if (r.badParam != null) {
          this.url = r.url;
          this._set('badparam', this._card('badparam', `The hub address in the page link (?hub=) is not valid: "${r.badParam}". Use http://<ip>:<port>, for example http://127.0.0.1:8081.`, { cls: 'err', btns: [B.cancel], url: true, urlValue: r.url }));
          return;
        }
        url = r.url;
      }
    }
    this.url = url;
    this.dev = null;
    this.t0 = this.now();
    this.lostAt = null;
    this._set('connecting', this._card('connecting', `Going live: connecting to the hub at ${url}…`, { btns: [B.cancel] }));
    let st = null;
    try { st = await this.d.getStatus(); } catch (_) { st = null; }
    if (g !== this.gen || this.disposed) return;
    const sj = st && st.ok && st.json && typeof st.json === 'object' ? st.json : null;
    if (sj) this._dep('onStatus', sj);
    if (sj && sj.session && sj.url === url) {
      this._hub(sj);                                     // that session is up already: no POST
    } else {
      let c = null;
      try { c = await this.d.connect(url); } catch (e) { c = { ok: false, status: 0, json: { error: e && e.message } }; }
      if (g !== this.gen || this.disposed) return;
      c = c || { ok: false, status: 0, json: {} };
      const j = c.json || {};
      if (c.ok) { this._dep('onStatus', j); this._hub(j); }
      else if (c.status === 400) { this._error(hubErrorText(url, null, { status: 400, error: j.error }), null, { hub: false }); return; }
      else if (c.status === 409) { this._attaching(); return; }   // a live run is in progress: frame() takes over
      else if (c.status && c.status !== 0) { this._error('Could not start live: ' + (j.error || 'HTTP ' + c.status), null, { hub: false }); return; }
      // status 0 (busy / network): keep polling; the CONNECT_WAIT_MS rule decides
    }
    if (POLL_STATES.has(this.state)) this._schedule(g);
  }

  _schedule(g) {
    this._clear(['poll']);
    if (this.disposed || g !== this.gen || !POLL_STATES.has(this.state)) return;
    this.t.poll = this.setT(() => { this.t.poll = 0; this._poll(g); }, this.state === 'error' ? ERROR_POLL_MS : POLL_MS);
  }

  async _poll(g) {
    if (this.disposed || g !== this.gen || !POLL_STATES.has(this.state)) return;
    let st = null;
    try { st = await this.d.getStatus(); } catch (_) { st = null; }
    if (this.disposed || g !== this.gen || !POLL_STATES.has(this.state)) return;
    const j = st && st.ok && st.json && typeof st.json === 'object' ? st.json : null;
    if (j) this._dep('onStatus', j);
    this._hub(j || { session: false, connected: false, last_error: null });
    this._schedule(g);
  }

  /** one hub status (connect reply or poll) while connecting / waiting / pick / error */
  _hub(j) {
    if (!POLL_STATES.has(this.state)) return;
    const mine = !!(j && j.session && j.url === this.url);
    const now = this.now();
    if (mine && j.connected) {
      this.lostAt = null;
      this._store().set(j.url);
      const p = pickArmband(j.armbands);
      if (this.state === 'pick') {
        if (p.why === 'none') this._waiting(p, now);
        else this._set('pick', this._pickCard(p));
        return;
      }
      if (p.dev) { this._start(p.dev); return; }
      if (p.why === 'many') { this._set('pick', this._pickCard(p)); return; }
      this._waiting(p, now);
      return;
    }
    // not connected (yet), or the session is gone / another URL
    if (this.state === 'connecting') {
      if (now - this.t0 >= CONNECT_WAIT_MS) this._error(hubErrorText(this.url, j && j.last_error), j && j.last_error);
      return;
    }
    if (this.state === 'waiting' || this.state === 'pick') {
      if (this.lostAt == null) this.lostAt = now;
      else if (now - this.lostAt > CONNECT_WAIT_MS) this._error(`The hub at ${this.url} stopped answering. Start the hub, then press Connect.`, j && j.last_error);
      return;
    }
    if (this.state === 'error' && this.card && this.card.kind === 'error' && this.errHub) {
      const m = hubErrorText(this.url, j && j.last_error);
      if (m !== this.card.msg) this.card = { ...this.card, msg: m, details: j && j.last_error ? 'Details: ' + j.last_error : '' };
    }
  }

  _waiting(p, now) {
    if (this.state !== 'waiting') { this.waitAt = now; this.lostAt = null; }
    const off = p.list.filter((x) => !x.online).map((x) => x.dev);
    const hint = now - this.waitAt >= NO_BAND_HINT_MS;
    this._set('waiting', this._card('waiting', hint ? 'Hub connected, but no armband is sending data. Is the band switched on and on the same Wi-Fi as the hub?' : 'Hub connected. Waiting for an armband to send data…',
      { cls: hint ? 'warn' : '', note: off.length ? 'Not sending now: ' + off.join(', ') : '', btns: [B.cancel] }));
  }

  _pickCard(p) {
    const on = p.list.filter((x) => x.online);
    const allSim = on.length > 0 && on.every((x) => x.sim === true);
    return this._card('pick', 'Which armband does the worker wear?', { chips: on.map((x) => ({ dev: x.dev, text: chipText(x) })), note: allSim ? 'No real board found: these are simulated armbands.' : '', btns: [B.cancel] });
  }

  _runCard() { return this._card('running', 'The 3D view shows this run when it ends.', { drive: false }); }

  /** a live run already runs on the server (409 / another tab): show it, frame() moves to running */
  _attaching() {
    this._set('starting', this._card('starting', 'A live run is already in progress on this server: showing it…', { btns: [B.cancel] }));
    this.startOk = true;                                 // Cancel / SIMULATION now ends that run
    this._dep('attach');
  }

  _error(msg, raw, { hub = true } = {}) {
    this.errHub = hub;
    this._set('error', this._card('error', msg, { cls: 'err', details: raw ? 'Details: ' + raw : '', btns: [B.connect, B.url, B.cancel] }));
    if (hub && this.url) this._schedule(this.gen);      // keeps polling the same URL at 1 Hz
  }

  /** an armband chip (pick card) */
  pick(dev) {
    if (this.state !== 'pick' || !dev) return;
    this._start(dev);
  }

  async _start(dev) {
    const g = this.gen;
    this.dev = dev;
    this.want = 'live';
    this.startOk = false;
    this._set('starting', this._card('starting', startingText(dev, this._dep('siteDrive') || null), { btns: [B.cancel] }));
    this.t.start = this.setT(() => {
      this.t.start = 0;
      if (g === this.gen && this.state === 'starting' && this.card) this.card = { ...this.card, msg: 'Still starting… the server is preparing the live run.' };
    }, START_WAIT_MS);
    let res = null;
    try { res = await this.d.startDrive(dev); } catch (e) { res = { ok: false, status: 0, error: e && e.message }; }
    res = res || { ok: false, status: 0, error: 'no reply' };
    if (this.disposed) return;
    if (g !== this.gen) { if (res.ok) { this.discard = true; this._dep('cancel'); } return; }   // cancelled while starting: never shown
    if (this.state !== 'starting') return;                              // frame() / an end took over
    if (res.ok) { this.startOk = true; return; }                        // frame() sees the live view
    if (res.live) { this._attaching(); return; }                       // a live run started elsewhere
    this._error(res.status === 429 ? BUSY_TEXT : 'Could not start live: ' + (res.error || 'HTTP ' + res.status), null, { hub: false });
  }

  /** ■ Stop (the bar) or the drive card's Stop */
  stop() {
    if (this.disposed) return;
    this.gen++;
    this._clear();
    this._set('stopping', this._card('stopping', 'Stopping… saving the live run.'));
    this._stopTimer();
    this._dep('cancel');
  }

  _stopTimer() {
    this._clear(['stop']);
    const g = this.gen;
    this.t.stop = this.setT(() => {
      this.t.stop = 0;
      if (g !== this.gen || this.state !== 'stopping') return;
      if (this.want === 'sim') this._dep('toSim');
      this.discard = false;                             // no end came: never drop a later run's end
      this._set('idle', null);
    }, STOP_WAIT_MS);
  }

  /** SIMULATION */
  goSim() {
    if (this.disposed) return;
    const s = this.state;
    const k = this.screen && this.screen.kind;
    this.gen++;
    this._clear();
    this.want = 'sim';
    // running / stopping, or starting once the run is on the server (its frames are on the way):
    // cancel it; finishLive discards it (no replay)
    if (s === 'running' || s === 'stopping' || (s === 'starting' && this.startOk)) {
      this.startOk = false;
      this.discard = true;
      this._set('stopping', null);
      this._stopTimer();
      this._dep('cancel');
      return;
    }
    if (s === 'ended' || k === 'replay') { this._set('idle', null); this._dep('toSim'); return; }
    if (s === 'idle' && !this.card) { this._dep('toggleMenu'); return; }
    this._set('idle', null);                            // a flow or a card: cancelled (the hub session stays)
  }

  /** the card's Connect (URL field or the current URL) */
  retry(url) {
    if (this.disposed) return false;
    const raw = url == null || url === '' ? this.url || this.target() : url;
    const c = cleanHubUrl(raw);
    if (!c) {
      const base = this.card || this._card('error', '', { btns: [B.connect, B.cancel] });
      this.card = { ...base, msg: TYPE_URL_TEXT, cls: 'err', url: true };
      return false;
    }
    if (url != null && url !== '') this.typed = c;
    this.goLive(c);
    return true;
  }

  /**
   * every frame: what the screen shows (screenMode). o.driving: a drive's live view still runs
   * (another scene may be on screen: the Scenarios menu / Compare during a drive), so 'running'
   * stays (■ Stop shown) while the badge says what is on screen.
   */
  frame(screen, o = {}) {
    if (!screen) return;
    this.screen = screen;
    if (this.disposed) return;
    const live = screen.kind === 'live' || screen.kind === 'live-run';
    if (live && this.discard) {                         // SIMULATION was pressed: never back to live
      if (this.state !== 'stopping') { this._set('stopping', null); this._stopTimer(); }
    } else if (live && this.state !== 'running' && this.state !== 'stopping') {
      this._clear(['poll', 'start']);
      this.want = 'live';
      this.startOk = false;
      this._set('running', screen.kind === 'live-run' ? this._runCard() : null);
    } else if (live && this.state === 'running') {
      const want = screen.kind === 'live-run';
      if (want !== !!this.card) this.card = want ? this._runCard() : null;
    } else if (!live && this.state === 'running' && !(o && o.driving)) {
      this._set('stopping', this._card('stopping', 'Stopping… saving the live run.'));
      this._stopTimer();
    } else if (this.state === 'ended' && screen.kind === 'sim') {
      this._set('idle', null);
    }
  }

  /** finishLive: o = {shown} | {discarded} | {none} | {error} */
  onLiveEnded(st, o = {}) {
    if (this.disposed) return;
    const s = this.state;
    this._clear(['stop', 'start']);
    const was = this.discard;
    this.discard = false;
    if (o.discarded || was || this.want === 'sim') { this._set('idle', null); return; }
    if (o.none) {
      if (s === 'running' || s === 'stopping' || s === 'starting') this._error(GONE_TEXT, null, { hub: false });
      else if (s !== 'idle') this._set('idle', null);
      return;
    }
    if (o.error) { this._error('The live run failed: ' + o.error, null, { hub: false }); return; }
    if (o.shown) { this._set('ended', this._card('ended', endedText(st), { btns: [B.again, B.watch], drive: o.drive !== false })); return; }
    this._set('idle', null);
  }

  /** finishLive asks: drop this run's end (SIMULATION was pressed, or the start was cancelled) */
  discarding() { return this.discard || this.want === 'sim'; }

  /** for ModeBar.render */
  view() {
    const s = this.state;
    const k = this.screen ? this.screen.kind : 'sim';
    const liveScr = k === 'live' || k === 'live-run';
    const sel = liveScr ? 'live' : k === 'sim' && (s === 'idle' || s === 'off') ? 'sim' : null;
    return { state: s, sel, pending: PENDING_STATES.has(s) && !liveScr, stop: s === 'running', card: this.card };
  }

  /** presentation start: no flow, no card (the run itself is the caller's) */
  reset() {
    this.gen++;
    this._clear();
    this._set('idle', null);
  }

  dispose() {
    this.reset();
    this.disposed = true;
  }
}
