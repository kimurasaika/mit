// test_mode_e2e.mjs - headless-Chrome end-to-end test of the LIVE DATA / SIMULATION switch
// (src/sandbox/mode.js, SANDBOX.md "Live data or simulation (the switch)") against a real
// tools/server.py and the test FakeHub (tools/fakehub_cli.py), both started here on free ports.
//
//   cd proximity-3d
//   node tools/test_mode_e2e.mjs [--page dev|dist|both] [--angle d3d11|swiftshader] [--shots DIR]
//        [--only A,B,C,D,E,F,G]
//
// --page: dev = index.html (the dev entry), dist = dist/proxsim-3d.html (the desktop shortcut's
// build; it must be newer than every src/ file: run node tools/build.mjs first), both (default).
// Screenshots: --shots DIR (default $TEMP/px3d/mode), names <page>-<what>-<w>.png.
//
// Flows per page:
//   A (1536x639) first view = SIMULATION; LIVE DATA = one click: connecting -> auto-pick of the one
//     real board (arm-fab0, sim false) next to a simulated band (arm-02) -> LIVE badge, red frame,
//     drive card with the exact sentence; the worker walks while the band's act is high and stands
//     while it is low (FakeHub 'set <dev> act <v>'); ■ Stop -> REPLAY (amber), paused at its last
//     frame, not walking; Start live again (no second connect); the drive card's Stop; Watch the
//     replay; SIMULATION -> back to the last scripted scene with loop on; SIMULATION during a live
//     run discards the run (no replay).
//   B the remembered hub URL (no ?hub=, never clicked); hub down (a closed free port) -> the plain
//     error text "... Start the hub, then press Connect." with the badge still SIMULATION.
//   C (1280x800) two simulated bands, no real board -> the picker with "No real board found"; pick
//     one -> LIVE "(simulated armband)" -> Stop -> paused REPLAY; two real boards -> the picker.
//   D layout only: 1920x1080 and 1100x700 (the centred fallback).
//   E (dist only) offline file:// -> LIVE dimmed; a click shows the reason, no network call.
//   A-E open the farm crossing (scenario=crossing): the first view without a scenario is the
//   construction site (F, G).
//   F the construction site (no scenario in the URL = the default first view) at 1536x639, 1280x800,
//     1240x700 and 1100x700: the bar clear of the HUD columns, the big site map and the toolbar; the
//     widest live bar (forced) <= 110 px; LIVE DATA on there (the server's hub.drive_bases), not
//     dimmed, no construction reason.
//   G (1536x639) LIVE DATA on the construction site: one click -> LIVE, the drive card, arm-09 walks
//     (live_status base construction_site), the health card on arm-09, the card's path line is the
//     site walk, no crowd anchor labelled "surveyed"; Fall (test) at t = 14 s -> within 2 s two helper
//     labels "... coming to help · N m · N s", the fallen label "FALL: 2 coming", the card line
//     "Help: ... · simulated" with the labels' numbers, two help lines (fx beams); later "with you" /
//     "HELP: ... with you" (in the follow camera too, above the toolbar);
//     Fall (test) off -> normal labels; ■ Stop -> REPLAY, scrub to the walk over -> the same labels
//     from the final export; SIMULATION -> construction_site. app.loadRun for the live start and
//     the replay < 1.5 s each (the site on screen is kept).
// Every step: page errors 0, console errors 0. Every layout check measures the bar against .hud-tl,
// .hud-tr, the toolbar and the drive card, and that the worker is on screen and not covered.
//
// SAFETY: never contacts 127.0.0.1:8080 / 8081 (real hubs) or 8765 (the owner's sandbox server);
// those ports are refused for every process started here. Every page that clicks LIVE DATA carries
// ?hub=<the FakeHub URL>, and LIVE DATA / Start live again are clicked only after asserting
// mode.sw.target() equals that URL. No serial port. Nothing is written into the project.
// Simulation only. Not safety-certified.

import { spawn, spawnSync } from 'node:child_process';
import { createServer } from 'node:net';
import { existsSync, mkdirSync, readdirSync, statSync, writeFileSync } from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { launch, withLock, toUrl, parseArgs, PX_TMP } from './cdp.mjs';

const ROOT = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..');
const REFUSED = new Set([8080, 8081, 8765]);
const SENTENCE = 'Position is simulated; speed comes from the band.';
const LIVE_OFF_SITE = 'Live data runs on the farm scenes. The construction site is simulation only for now.';
const DISC = 'Simulation only. Not safety-certified.';
const BADGE_SIM = 'SIMULATION (scripted)';
const BADGE_REPLAY = 'REPLAY of a live run (not live)';
const HUB_KEY = 'px3d.hub.url.v1';
const PY = process.env.PX_PYTHON || 'python';
const ALLOWED_HUB_REQ = new Set(['GET /api/state', 'GET /api/stream', 'POST /api/cmd']);

const a = parseArgs(process.argv.slice(2), ['help']);
if (a.help) {
  console.error(fileURLToPath(import.meta.url) + '\n' + 'node tools/test_mode_e2e.mjs [--page dev|dist|both] [--angle d3d11|swiftshader] [--shots DIR] [--only A,B,C,D,E,F,G]');
  process.exit(2);
}
const PAGES = a.page === 'dev' ? ['dev'] : a.page === 'dist' ? ['dist'] : ['dev', 'dist'];
const ONLY = new Set(String(a.only || 'A,B,C,D,E,F,G').toUpperCase().split(',').map((s) => s.trim()).filter(Boolean));
const SHOTS = path.resolve(a.shots || path.join(PX_TMP, 'mode'));
if (!path.relative(ROOT, SHOTS).startsWith('..') && !path.isAbsolute(path.relative(ROOT, SHOTS))) {
  console.error('[e2e] --shots must be outside the project folder: ' + SHOTS);
  process.exit(2);
}
const sleep = (ms) => new Promise((r) => setTimeout(r, ms));

// ------------------------------------------------------------------ checks
let pass = 0, fail = 0;
const failures = [];
let where = '';
function check(name, ok, detail = '') {
  if (ok) { pass++; return true; }
  fail++;
  const line = `${where}: ${name}${detail !== '' ? ' -- ' + (typeof detail === 'string' ? detail : JSON.stringify(detail)) : ''}`;
  failures.push(line);
  console.log('FAIL ' + line);
  return false;
}
class Abort extends Error {}
function must(name, ok, detail = '') { if (!check(name, ok, detail)) throw new Abort(name); }

// ------------------------------------------------------------------ processes
const procs = new Set();
function killTree(p) {
  if (!p || p.exitCode !== null) return;
  try { spawnSync('taskkill', ['/PID', String(p.pid), '/T', '/F'], { stdio: 'ignore' }); } catch { /* gone */ }
}
process.on('exit', () => { for (const p of procs) killTree(p); });

function freePort() {
  return new Promise((resolve, reject) => {
    const s = createServer();
    s.on('error', reject);
    s.listen(0, '127.0.0.1', () => { const p = s.address().port; s.close(() => resolve(p)); });
  });
}
async function safePort() {
  for (let i = 0; i < 20; i++) { const p = await freePort(); if (!REFUSED.has(p)) return p; }
  throw new Error('no free port outside 8080 / 8081 / 8765');
}
function portOf(url) { const m = /^http:\/\/127\.0\.0\.1:(\d+)$/.exec(url || ''); return m ? +m[1] : null; }
function assertSafeUrl(url, what) {
  const p = portOf(url);
  if (!p || REFUSED.has(p)) throw new Error(`refusing ${what} ${url} (only 127.0.0.1 on a free port; never 8080 / 8081 / 8765)`);
}

function lineReader(stream) {
  const lines = [];
  let buf = '';
  stream.setEncoding('utf8');
  stream.on('data', (d) => {
    buf += d;
    let i;
    while ((i = buf.indexOf('\n')) >= 0) { lines.push(buf.slice(0, i).replace(/\r$/, '')); buf = buf.slice(i + 1); }
  });
  return {
    lines,
    async wait(re, ms, from = 0) {
      const t0 = Date.now();
      for (;;) {
        for (let k = from; k < lines.length; k++) { const m = re.exec(lines[k]); if (m) return m; }
        if (Date.now() - t0 > ms) return null;
        await sleep(25);
      }
    },
  };
}

/** python -B tools/fakehub_cli.py on a free port -> {url, set(dev, key, v), quit() -> [[m, p]]} */
async function startFakeHub(devs, sim = []) {
  const args = ['-B', 'tools/fakehub_cli.py', '--devs', devs.join(','), '--period', '0.1'];
  if (sim.length) args.push('--sim', sim.join(','));
  const p = spawn(PY, args, { cwd: ROOT, stdio: ['pipe', 'pipe', 'pipe'], windowsHide: true, env: { ...process.env, PYTHONDONTWRITEBYTECODE: '1' } });
  procs.add(p);
  const out = lineReader(p.stdout);
  let err = '';
  p.stderr.setEncoding('utf8'); p.stderr.on('data', (d) => { err += d; });
  const m = await out.wait(/^FAKEHUB (http:\/\/127\.0\.0\.1:\d+)$/, 20000);
  if (!m) { killTree(p); throw new Error('fakehub_cli did not start: ' + (out.lines.join(' | ') + ' ' + err).slice(-800)); }
  const url = m[1];
  assertSafeUrl(url, 'fake hub');
  return {
    url, devs, sim, proc: p,
    async set(dev, key, value) {
      const from = out.lines.length;
      p.stdin.write(`set ${dev} ${key} ${JSON.stringify(value)}\n`);
      const r = await out.wait(new RegExp(`^(SET ${dev} ${key}|ERROR .*)$`), 5000, from);
      if (!r || !r[0].startsWith('SET')) throw new Error('fake hub set failed: ' + (r ? r[0] : 'no reply'));
    },
    async quit() {
      if (p.exitCode !== null) return null;
      const from = out.lines.length;
      try { p.stdin.end('quit\n'); } catch { /* closed */ }
      const r = await out.wait(/^REQUESTS (.*)$/, 15000, from);
      await new Promise((res) => { if (p.exitCode !== null) return res(); const t = setTimeout(res, 5000); p.on('exit', () => { clearTimeout(t); res(); }); });
      killTree(p); procs.delete(p);
      return r ? JSON.parse(r[1]) : null;
    },
  };
}

/** python -B tools/server.py --port <free> --quiet -> {url, stop()} */
async function startServer() {
  const port = await safePort();
  const p = spawn(PY, ['-B', 'tools/server.py', '--port', String(port), '--quiet'], { cwd: ROOT, stdio: ['ignore', 'pipe', 'pipe'], windowsHide: true, env: { ...process.env, PYTHONDONTWRITEBYTECODE: '1' } });
  procs.add(p);
  let log = '';
  p.stdout.setEncoding('utf8'); p.stderr.setEncoding('utf8');
  p.stdout.on('data', (d) => { log += d; }); p.stderr.on('data', (d) => { log += d; });
  const url = `http://127.0.0.1:${port}`;
  assertSafeUrl(url, 'server');
  const t0 = Date.now();
  for (;;) {
    try {
      const r = await fetch(url + '/api/ping', { signal: AbortSignal.timeout(1500) });
      const j = await r.json();
      if (j && j.ok && j.proxsim && j.proxsim.ok) break;
    } catch { /* not yet */ }
    if (p.exitCode !== null || Date.now() - t0 > 60000) { killTree(p); throw new Error('server did not start: ' + log.slice(-1500)); }
    await sleep(250);
  }
  return {
    url, proc: p,
    async api(pth, body) {
      const r = await fetch(url + pth, body === undefined ? { signal: AbortSignal.timeout(8000) }
        : { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(body), signal: AbortSignal.timeout(15000) });
      return { status: r.status, json: await r.json().catch(() => null) };
    },
    stop() { killTree(p); procs.delete(p); },
  };
}

function newestSrcMtime() {
  let t = 0, file = '';
  const walk = (d) => {
    for (const f of readdirSync(d, { withFileTypes: true })) {
      const p = path.join(d, f.name);
      if (f.isDirectory()) walk(p);
      else if (/\.(js|css)$/.test(f.name)) { const m = statSync(p).mtimeMs; if (m > t) { t = m; file = p; } }
    }
  };
  walk(path.join(ROOT, 'src'));
  return { t, file };
}

// ------------------------------------------------------------------ in-page helpers
const PAGE_LIB = `(() => {
  const q = (s) => document.querySelector(s);
  const r = (el) => {
    if (!el) return null;
    const b = el.getBoundingClientRect(), cs = getComputedStyle(el);
    return { l: Math.round(b.left), t: Math.round(b.top), r: Math.round(b.right), b: Math.round(b.bottom), w: Math.round(b.width), h: Math.round(b.height),
      vis: cs.display !== 'none' && cs.visibility !== 'hidden' && +cs.opacity > 0 && b.width > 0 && b.height > 0 };
  };
  const M = () => window.__px.sandbox.mode;
  // shown = really rendered (computed style of the element and its parents), not just the class
  const shown = (el) => { for (let e = el; e && e !== document.body; e = e.parentElement) { if (getComputedStyle(e).display === 'none') return false; } return !!el; };
  if (!window.__e2eFetch) {
    const f = window.fetch.bind(window);
    window.__e2eFetch = [];
    window.fetch = (u, o) => { window.__e2eFetch.push(((o && o.method) || 'GET') + ' ' + String(u)); return f(u, o); };
  }
  window.__e2e = {
    rects() {
      return { bar: r(q('.px-mode')), tl: r(q('.hud-tl')), tr: r(q('.hud-tr')), toolbar: r(q('#hud .toolbar')), bottom: r(q('#hud .hud-bottom')),
        br: r(q('#hud .hud-br')), drive: r(q('.sbx-drive-ov')), panel: r(q('.sbx')), toast: r(q('.hud-toast')), banner: r(q('.hud-banner')),
        vw: innerWidth, vh: innerHeight };
    },
    info() {
      const m = M(), s = m.screen(), pb = __px.app.playback, bar = m.bar;
      const after = getComputedStyle(document.body, '::after');
      return { kind: s.kind, badge: bar.badgeText.textContent, badgeCls: bar.badge.className, state: m.sw.state, want: m.sw.want,
        card: shown(bar.card) ? bar.card.textContent : null, msg: shown(bar.msg) ? bar.msg.textContent : '', note: shown(bar.note) ? bar.note.textContent : '',
        chips: bar.chipBtns.filter(shown).map((b) => b.textContent), btns: bar.cardBtns.filter(shown).map((b) => b.dataset.id),
        urlRow: shown(bar.urlRow), details: shown(bar.details) ? bar.details.textContent : '', linkUrl: shown(bar.linkUrl),
        simLine: shown(bar.simLine) ? bar.simLine.textContent : '', disc: shown(bar.disc) ? bar.discText.textContent : '',
        live: bar.btnLive.className, sim: bar.btnSim.className, stop: shown(bar.btnStop),
        body: document.body.className, frame: after.content !== 'none' && after.content !== 'normal' ? after.borderTopColor : null,
        key: __px.app.key, playing: pb.playing, loop: pb.loop, t: pb.t, tMin: pb.tMin, tMax: pb.tMax,
        target: m.sw.target(), hubField: __px.sandbox.panel.hubUrl.value, saved: localStorage.getItem(${JSON.stringify(HUB_KEY)}),
        healthMode: __px.sandbox.panel.healthMode, drive: !!(q('.sbx-drive-ov') && q('.sbx-drive-ov').classList.contains('on')),
        driveText: q('.sbx-drive-ov') ? q('.sbx-drive-ov').textContent : '', toast: q('.hud-toast') ? getComputedStyle(q('.hud-toast')).display : null,
        footer: q('#px-footer') ? q('#px-footer').textContent : '', open: __px.sandbox.panel.isOpen() };
    },
    /** worker i: sim pose + screen points (feet, chest, head) on the canvas */
    worker(i = 0) {
      const app = __px.app, v = app.views && app.views[0];
      const w = v && v.state && v.state.workers[i];
      if (!w) return null;
      const cam = app.camera, V = cam.position.constructor, rc = app.renderer.domElement.getBoundingClientRect();
      const pts = [0.1, 1.0, 1.7].map((h) => { const p = new V(w.x, h, -w.y).project(cam); return { x: Math.round(rc.left + (p.x + 1) / 2 * rc.width), y: Math.round(rc.top + (1 - p.y) / 2 * rc.height), z: p.z }; });
      return { x: w.x, y: w.y, speed: w.speed, pts };
    },
    startLog() {
      const L = (window.__e2eLog = []);
      let last = '';
      const f = () => {
        if (window.__e2eLog !== L) return;
        try {
          const m = M(), s = m.screen();
          const e = { state: m.sw.state, kind: s.kind, live: m.bar.btnLive.className, msg: shown(m.bar.card) ? m.bar.msg.textContent : '', badge: m.bar.badgeText.textContent };
          const k = JSON.stringify(e);
          if (k !== last) { last = k; L.push(e); }
        } catch (_) { /* next frame */ }
        requestAnimationFrame(f);
      };
      requestAnimationFrame(f);
      return true;
    },
    log() { return window.__e2eLog || []; },
    /** bar texts that do not fit their box (cut off): the row-1 buttons, the badge, card buttons / chips */
    clipped() {
      const bar = M().bar, out = [];
      for (const e of [bar.btnLive, bar.btnSim, bar.btnStop, bar.badgeText, ...bar.cardBtns, ...bar.chipBtns]) {
        if (!shown(e)) continue;
        if (e.scrollWidth > e.clientWidth + 1 || e.scrollHeight > e.clientHeight + 2) out.push(e.textContent + ' ' + e.scrollWidth + '>' + e.clientWidth);
      }
      return out;
    },
    /** the widest bar the switch can show (live, simulated band, ■ Stop) without any network: layout only */
    forceLive() {
      const m = M();
      m.bar.render({ kind: 'live', text: 'LIVE - speed from arm-fab0 (simulated armband)', cls: 'live' }, { state: 'running', sel: 'live', pending: false, stop: true, card: null }, { ok: true });
      return { rects: window.__e2e.rects(), clipped: window.__e2e.clipped() };
    },
    /** the help walk on screen: assist labels, the fallen label, the drive card line, help lines last frame */
    assist() {
      const txt = (sel) => [...document.querySelectorAll(sel)].filter(shown).map((e) => e.textContent);
      const v = __px.app.views && __px.app.views[0], B = v && v.fx && v.fx.beams;
      if (B && !B.__e2e) {
        // count the help lines (dashed, head 1, amber / green) of each frame
        const push = B.push.bind(B), end = B.end.bind(B), H = (B.__e2e = { n: 0, last: 0 });
        B.push = (A, Bv, head, alpha, dashed, w, c) => { if (head === 1 && dashed === 1 && c && /^(fbbf24|22c55e)$/.test(c.getHexString())) H.n++; return push(A, Bv, head, alpha, dashed, w, c); };
        B.end = () => { H.last = H.n; H.n = 0; return end(); };
      }
      const help = q('.sbx-drive-ov .dv-help');
      return { helpers: txt('.lbl .badge.assist'), fallen: txt('.lbl .badge.danger.alert'), card: help && shown(help) ? help.textContent : '',
        lines: B && B.__e2e ? B.__e2e.last : -1, beams: B ? B.n : -1, t: __px.app.playback.t, key: __px.app.key };
    },
    /** the HUD's label placement of the last frame (texts of every label in view, also those the
     *  declutter hid), for failure details and the anchor texts */
    labelItems(re) {
      const L = __px.app.hud.labels, r = re ? new RegExp(re) : null;
      return { maxY: Math.round(L.maxY), avoid: (L.avoid || []).map((A) => [A.left, A.top, A.right, A.bottom].map(Math.round)),
        items: L.items.filter((it) => !r || r.test(it.e.firstChild.className)).map((it) => ({ txt: it.e.textContent, prio: it.prio, box: [it.l, it.t + it.dy, it.r, it.b + it.dy].map(Math.round), shown: shown(it.e) })) };
    },
    /** app.loadRun timings (ms) from now on */
    timeLoads() {
      const app = __px.app;
      window.__e2eLoads = [];
      if (!app.__e2eLoadRun) {
        const f = app.loadRun.bind(app);
        app.__e2eLoadRun = true;
        app.loadRun = (d, k, o) => { const t0 = performance.now(); const r = f(d, k, o); (window.__e2eLoads || []).push({ k, ms: Math.round(performance.now() - t0), keep: !!(o && o.keepSiteLayout), live: !!(o && o.live) }); return r; };
      }
      return true;
    },
    click(sel) { const e = q(sel); if (!e) return false; e.click(); return true; },
    cardBtn(id) { const b = M().bar.cardBtns.find((x) => x.dataset.id === id); if (!b) return false; b.click(); return true; },
    chip(dev) { const b = M().bar.chipBtns.find((x) => x.dataset.dev === dev); if (!b) return false; b.click(); return true; },
  };
  return true;
})()`;

const hit = (A, B) => !!(A && B && A.vis && B.vis && A.l < B.r - 0.5 && B.l < A.r - 0.5 && A.t < B.b - 0.5 && B.t < A.b - 0.5);
const inView = (A, R) => !!(A && A.vis && A.l >= 0 && A.t >= 0 && A.r <= R.vw && A.b <= R.vh);
const inside = (p, A) => !!(A && A.vis && p.x >= A.l && p.x <= A.r && p.y >= A.t && p.y <= A.b);

// ------------------------------------------------------------------ main
const t00 = Date.now();
mkdirSync(SHOTS, { recursive: true });
if (PAGES.includes('dist')) {
  const dist = path.join(ROOT, 'dist/proxsim-3d.html');
  const src = newestSrcMtime();
  if (!existsSync(dist) || statSync(dist).mtimeMs < src.t) {
    console.error(`[e2e] dist/proxsim-3d.html is older than ${path.relative(ROOT, src.file)}: run node tools/build.mjs first`);
    process.exit(1);
  }
}

let server = null;
const hubs = [];
const shots = [];
try {
  server = await startServer();
  const hub1 = await startFakeHub(['arm-fab0', 'arm-02'], ['arm-02']);
  hubs.push(hub1);
  console.log(`[e2e] server ${server.url}, fake hub ${hub1.url} (arm-fab0 real, arm-02 simulated), pages ${PAGES.join(', ')}, shots ${SHOTS}`);

  await withLock('browser', async () => {
    const { page, close } = await launch({ w: 1536, h: 639, angle: a.angle, quiet: true });
    const E = (expr) => page.evaluate(expr);
    let nErr = 0, nCon = 0;
    const noErrors = (step) => {
      const e = page.errors.slice(nErr), c = page.consoleErrors.slice(nCon);
      nErr = page.errors.length; nCon = page.consoleErrors.length;
      check(`${step}: page errors 0`, e.length === 0, e.join(' | '));
      check(`${step}: console errors 0`, c.length === 0, c.join(' | '));
    };
    const size = async (w, h) => { await page.send('Emulation.setDeviceMetricsOverride', { width: w, height: h, deviceScaleFactor: 1, mobile: false }); await sleep(150); };
    const waitFor = async (expr, ms) => {
      const t0 = Date.now();
      for (;;) {
        const v = await E(expr);
        if (v) return v;
        if (Date.now() - t0 > ms) return false;
        await sleep(100);
      }
    };
    const info = () => E('__e2e.info()');
    const shot = async (name) => {
      await page.waitFrames(3);
      const f = path.join(SHOTS, name);
      writeFileSync(f, await page.screenshot());
      shots.push(f);
    };
    /** open a page of the server (or a file URL) and wait for the sandbox + its connect() */
    const open = async (url, { online = true } = {}) => {
      await page.goto(url);
      await page.waitReady(90000);
      must('sandbox installed with the mode bar', await E('!!(window.__px.sandbox && window.__px.sandbox.mode && document.querySelector(".px-mode"))'));
      await E(PAGE_LIB);
      if (online) must('sandbox connected to the local server', await waitFor('__px.sandbox.online() && __px.sandbox.mode.available().ok', 20000));
      await page.waitFrames(5);
    };
    /** the ONLY way this test presses LIVE DATA / Start live again: after asserting the target URL */
    const clickLive = async (expect, how = 'bar', { reach = true } = {}) => {
      assertSafeUrl(expect, 'LIVE target');
      if (reach) for (const h of hubs) if (h.url === expect) h.used = true;
      const tgt = await E('__px.sandbox.mode.sw.target()');
      must(`target() before the LIVE click is the fake hub ${expect}`, tgt === expect, tgt);
      assertSafeUrl(tgt, 'LIVE target');
      await E('__e2e.startLog()');
      const ok = how === 'again' ? await E('__e2e.cardBtn("again")') : await E('__e2e.click(".px-mode .pm-live")');
      must(`clicked ${how === 'again' ? '▶ Start live again' : 'LIVE DATA'}`, ok);
    };
    /** layout: the bar against the HUD columns, the toolbar, the drive card; the worker on screen */
    const layout = async (label, { drive = false, worker = false, centred = false } = {}) => {
      const R = await E('__e2e.rects()');
      check(`${label}: bar inside the viewport`, inView(R.bar, R), R.bar);
      check(`${label}: bar does not overlap .hud-tl`, !hit(R.bar, R.tl), { bar: R.bar, tl: R.tl });
      check(`${label}: bar does not overlap .hud-tr`, !hit(R.bar, R.tr), { bar: R.bar, tr: R.tr });
      check(`${label}: bar does not overlap the toolbar`, !hit(R.bar, R.toolbar), { bar: R.bar, toolbar: R.toolbar });
      const cl = await E('__e2e.clipped()');
      check(`${label}: no bar text is cut off`, cl.length === 0, cl);
      if (centred) check(`${label}: bar centred`, Math.abs((R.bar.l + R.bar.r) / 2 - R.vw / 2) < 2, R.bar);
      if (drive) {
        check(`${label}: drive card visible`, R.drive && R.drive.vis, R.drive);
        check(`${label}: drive card inside the viewport`, inView(R.drive, R), R.drive);
        check(`${label}: drive card does not overlap the bar`, !hit(R.drive, R.bar), { drive: R.drive, bar: R.bar });
        check(`${label}: bar bottom <= drive card top`, R.bar.b <= R.drive.t, { bar: R.bar.b, drive: R.drive.t });
        check(`${label}: drive card does not overlap .hud-tl`, !hit(R.drive, R.tl), { drive: R.drive, tl: R.tl });
        check(`${label}: drive card does not overlap .hud-tr`, !hit(R.drive, R.tr), { drive: R.drive, tr: R.tr });
        check(`${label}: drive card does not overlap the toolbar`, !hit(R.drive, R.toolbar), { drive: R.drive, toolbar: R.toolbar });
      }
      if (worker) {
        const w = await E('__e2e.worker(0)');
        const covers = { bar: R.bar, drive: drive ? R.drive : null, tl: R.tl, tr: R.tr, bottom: R.bottom, br: R.br };
        const where_ = (p) => {
          const out = [];
          if (p.z < -1 || p.z > 1 || p.x < 0 || p.y < 0 || p.x > R.vw || p.y > R.vh) out.push(`off screen ${p.x},${p.y}`);
          for (const [k, A] of Object.entries(covers)) if (inside(p, A)) out.push(`under ${k} at ${p.x},${p.y}`);
          return out;
        };
        const [feet, chest, head] = w.pts.map(where_);
        check(`${label}: the worker's chest and head are on screen and not covered`, chest.length === 0 && head.length === 0, [...chest, ...head].join('; '));
        // the follow camera (camera.js) keeps the worker low: at 639 px the feet can sit under the toolbar
        if (feet.length) console.log(`WARN ${where} ${label}: the worker's feet are ${feet.join('; ')} (follow camera framing)`);
      }
      return R;
    };
    const workerSample = async () => E('(() => { const w = __e2e.worker(0); return { x: w.x, y: w.y, speed: w.speed, t: __px.app.playback.t }; })()');
    const pageUrl = (P, q) => `${server.url}/${P === 'dist' ? 'dist/proxsim-3d.html' : 'index.html'}?${q}`;

    try {
      for (const P of PAGES) {
        const tag = P;
        // ================================================================ A: the main flow, 1536x639
        if (ONLY.has('A')) {
          where = `${tag} A`;
          console.log(`[e2e] ${where}: main flow at 1536x639`);
          try {
            await size(1536, 639);
            // dev and dist share the server's origin: start each page with no remembered hub URL
            await page.send('Storage.clearDataForOrigin', { origin: server.url, storageTypes: 'local_storage' });
            await open(pageUrl(P, `scenario=crossing&warm=0&hub=${encodeURIComponent(hub1.url)}`));
            let I = await info();
            check('first view: badge SIMULATION (scripted)', I.badge === BADGE_SIM && /\bsim\b/.test(I.badgeCls), I.badge);
            check('first view: SIMULATION lit, LIVE not', /\bon\b/.test(I.sim) && !/\bon\b/.test(I.live), { sim: I.sim, live: I.live });
            check('first view: no card, no URL row, no Stop, no screen frame', I.card === null && !I.urlRow && !I.stop && I.frame === null, I);
            check('first view: footer "Simulation only. Not safety-certified."', I.footer.includes(DISC), I.footer);
            check('first view: localStorage empty (fresh profile)', I.saved === null, I.saved);
            // the panel's hub field: the server's session URL (an earlier page left one), else ?hub=
            const hs0 = await server.api('/api/hub/status');
            const field0 = hs0.json && hs0.json.session && hs0.json.url ? hs0.json.url : hub1.url;
            check('first view: hub field = the server session URL, else the ?hub= URL', I.hubField === field0, { field: I.hubField, want: field0 });
            check('first view: target() = the ?hub= URL', I.target === hub1.url, I.target);
            const hm0 = I.healthMode;
            await layout('sim 1536', { worker: false });
            await shot(`${tag}-sim-1536.png`);
            noErrors('first view');

            // ---- LIVE DATA: one click
            await clickLive(hub1.url);
            const live1 = await waitFor('__px.sandbox.mode.screen().kind === "live"', 15000);
            must('LIVE within 15 s of one click', live1, await info());
            await page.waitFrames(3);
            I = await info();
            const L = await E('__e2e.log()');
            const states = [...new Set(L.map((x) => x.state))];
            check('flow: connecting -> starting -> running, no picker (one real board)', states.includes('connecting') && states.includes('starting') && states.includes('running') && !states.includes('pick') && !states.includes('error'), states.join(' > '));
            check('flow: LIVE showed .pending while going live', L.some((x) => /\bpending\b/.test(x.live)), L.map((x) => x.live).join(' | '));
            check('flow: the connecting card names the fake hub', L.some((x) => x.msg === `Going live: connecting to the hub at ${hub1.url}…`), [...new Set(L.map((x) => x.msg))].join(' | '));
            check('flow: the starting card names arm-fab0', L.some((x) => x.msg.startsWith('Starting: arm-fab0 walks the worker')), [...new Set(L.map((x) => x.msg))].join(' | '));
            check('LIVE badge: exactly "LIVE - speed from arm-fab0" (real board picked over simulated arm-02)', I.badge === 'LIVE - speed from arm-fab0' && /\blive\b/.test(I.badgeCls), I.badge);
            check('LIVE lit, SIMULATION not, ■ Stop shown, no card (the drive card is the live card)', /\bon\b/.test(I.live) && !/\bon\b/.test(I.sim) && I.stop && I.card === null, I);
            check('body.px-mode-live + red frame', /\bpx-mode-live\b/.test(I.body) && I.frame === 'rgb(239, 68, 68)', { body: I.body, frame: I.frame });
            check('state running, want live', I.state === 'running' && I.want === 'live', I.state);
            check('remembered URL = the fake hub', I.saved === hub1.url, I.saved);
            check('Health source unchanged', I.healthMode === hm0, { before: hm0, after: I.healthMode });
            check('the What if panel is closed', I.open === false);
            check('drive card shown with the exact sentence', I.drive && I.driveText.includes(SENTENCE), I.driveText.slice(0, 200));
            check('the toast is hidden while driving', I.toast === 'none', I.toast);
            const hs = await server.api('/api/hub/status');
            check('server session = the fake hub, connected', hs.json && hs.json.url === hub1.url && hs.json.connected === true, hs.json && hs.json.url);
            check('hub rows: arm-fab0 sim false, arm-02 sim true', hs.json && hs.json.armbands && hs.json.armbands['arm-fab0'] && hs.json.armbands['arm-fab0'].sim === false && hs.json.armbands['arm-02'] && hs.json.armbands['arm-02'].sim === true, hs.json && hs.json.armbands);
            const ls = await server.api('/api/hub/live_status');
            check('live_status: drive mode path, dev arm-fab0, running', ls.json && ls.json.running && ls.json.drive && ls.json.drive.mode === 'path' && ls.json.dev === 'arm-fab0', ls.json && { running: ls.json.running, dev: ls.json.dev, drive: ls.json.drive });
            const fl = await E('__e2eFetch.filter((x) => /hub\\/(connect|live_run)/.test(x))');
            check('one connect + one live_run were posted', fl.filter((x) => /connect/.test(x)).length === 1 && fl.filter((x) => /live_run/.test(x)).length === 1, fl);
            noErrors('LIVE');

            // ---- the band walks the worker (act 0.1), stands (act 0), walks again
            await sleep(3000);
            const w0 = await workerSample();
            await sleep(1000);
            const w1 = await workerSample();
            const moved = Math.hypot(w1.x - w0.x, w1.y - w0.y);
            check('act high: the worker walks (speed > 0, moved > 0.3 m in 1 s)', w1.speed > 0 && moved > 0.3, { w0, w1, moved });
            const ls2 = await server.api('/api/hub/live_status');
            check('act high: live_status drive.speed > 0, source band', ls2.json && ls2.json.drive && ls2.json.drive.speed > 0 && ls2.json.drive.source === 'band', ls2.json && ls2.json.drive);
            await layout('live 1536', { drive: true, worker: true });
            await shot(`${tag}-live-1536.png`);
            await hub1.set('arm-fab0', 'act', 0.0);
            const still = await waitFor('(() => { const w = __e2e.worker(0); return w && w.speed < 0.02; })()', 8000);
            check('act low: the 3D worker stops within 8 s', !!still, await workerSample());
            await sleep(400);
            const s0 = await workerSample();
            await sleep(1000);
            const s1 = await workerSample();
            check('act low: the worker stands (moved < 0.05 m in 1 s, live time runs)', Math.hypot(s1.x - s0.x, s1.y - s0.y) < 0.05 && s1.t > s0.t + 0.5, { s0, s1 });
            const ls3 = await server.api('/api/hub/live_status');
            check('act low: live_status drive.speed 0', ls3.json && ls3.json.drive && ls3.json.drive.speed === 0, ls3.json && ls3.json.drive);
            check('act low: badge still LIVE', (await info()).badge === 'LIVE - speed from arm-fab0');
            await hub1.set('arm-fab0', 'act', 0.1);
            const again = await waitFor('(() => { const w = __e2e.worker(0); return w && w.speed > 0.3; })()', 8000);
            check('act high again: the worker walks again within 8 s', !!again, await workerSample());
            noErrors('band act');

            // ---- a scripted scene picked during the drive (Scenarios menu): the badge says so, the
            // run goes on (■ Stop stays); LIVE DATA brings the live view back (no new connect / run)
            await E('window.__e2eFetch.length = 0');
            must('picked the crossing scene from the Scenarios menu', await E('(() => { __px.app.hud.h.onScenario("crossing"); return __px.app.key === "crossing"; })()'));
            await page.waitFrames(5);
            I = await info();
            check('scene during a drive: badge SIMULATION, no red frame, neither segment lit', I.badge === BADGE_SIM && I.kind === 'sim' && I.frame === null && !/px-mode-live/.test(I.body) && !/\bon\b/.test(I.live) && !/\bon\b/.test(I.sim), I);
            check('scene during a drive: still running, ■ Stop shown, drive card on', I.state === 'running' && I.stop && I.drive, { state: I.state, stop: I.stop, drive: I.drive });
            await clickLive(hub1.url);
            must('LIVE DATA -> the live view again within 5 s', await waitFor('__px.sandbox.mode.screen().kind === "live" && __px.app.key === "sandbox"', 5000), await info());
            await page.waitFrames(5);
            I = await info();
            check('back to live: LIVE badge, red frame, running', I.badge === 'LIVE - speed from arm-fab0' && I.frame === 'rgb(239, 68, 68)' && I.state === 'running', I);
            const flBack = await E('__e2eFetch.filter((x) => /hub\\/(connect|live_run)/.test(x))');
            check('back to live: no connect, no new live run', flBack.length === 0, flBack);
            const wb0 = await workerSample();
            await sleep(1000);
            const wb1 = await workerSample();
            check('back to live: the worker walks on (live time runs)', wb1.t > wb0.t + 0.5 && Math.hypot(wb1.x - wb0.x, wb1.y - wb0.y) > 0.3, { wb0, wb1 });
            noErrors('scene during a drive');

            // ---- ■ Stop -> REPLAY paused at its last frame
            await E('__e2e.startLog()');
            must('clicked ■ Stop', await E('__e2e.click(".px-mode .pm-stop")'));
            const rep = await waitFor('__px.sandbox.mode.screen().kind === "replay" && __px.sandbox.mode.sw.state === "ended"', 20000);
            must('REPLAY + ended within 20 s of Stop', rep, await info());
            await page.waitFrames(5);
            I = await info();
            check('replay badge: exactly "REPLAY of a live run (not live)" (amber)', I.badge === BADGE_REPLAY && /\breplay\b/.test(I.badgeCls), I.badge);
            check('body.px-mode-replay + amber frame', /\bpx-mode-replay\b/.test(I.body) && !/\bpx-mode-live\b/.test(I.body) && I.frame === 'rgb(245, 158, 11)', { body: I.body, frame: I.frame });
            check('replay: paused at the last frame, loop off', I.playing === false && I.t >= I.tMax - 0.05 && I.loop === false, { playing: I.playing, t: I.t, tMax: I.tMax, loop: I.loop });
            check('replay: neither LIVE nor SIMULATION lit, Stop hidden', !/\bon\b/.test(I.live) && !/\bon\b/.test(I.sim) && !I.stop, I);
            check('ended card: "Live run stopped at" ... "REPLAY"', I.msg.startsWith('Live run stopped at') && I.msg.includes('REPLAY'), I.msg);
            check('ended card: Start live again + Watch the replay, no URL row, the Change hub URL link', I.btns.join() === 'again,watch' && !I.urlRow && I.linkUrl, { btns: I.btns, urlRow: I.urlRow, link: I.linkUrl });
            check('ended card: the exact sentence + disclaimer', I.simLine === SENTENCE && I.disc === DISC, { s: I.simLine, d: I.disc });
            check('the drive card is gone', !I.drive);
            check('the Stop went through stopping', (await E('__e2e.log()')).some((x) => x.state === 'stopping'));
            const r0 = await workerSample();
            await sleep(1200);
            const r1 = await workerSample();
            check('replay: the worker does not keep walking (same pose and time after 1.2 s)', r0.x === r1.x && r0.y === r1.y && r0.t === r1.t, { r0, r1 });
            await layout('replay 1536', { worker: false });
            await shot(`${tag}-replay-1536.png`);
            noErrors('Stop');

            // ---- Start live again (the session is up: no second connect), then the drive card's Stop
            await E('window.__e2eFetch.length = 0');
            await clickLive(hub1.url, 'again');
            must('LIVE again within 15 s', await waitFor('__px.sandbox.mode.screen().kind === "live"', 15000), await info());
            I = await info();
            check('again: badge LIVE - speed from arm-fab0, state running', I.badge === 'LIVE - speed from arm-fab0' && I.state === 'running', I);
            const fl2 = await E('__e2eFetch.filter((x) => /hub\\/(connect|live_run)/.test(x))');
            check('again: no second connect (session reused), one live_run', !fl2.some((x) => /connect/.test(x)) && fl2.filter((x) => /live_run/.test(x)).length === 1, fl2);
            await sleep(1500);
            must('clicked the drive card Stop', await E('__e2e.click(".sbx-drive-ov button.stop")'));
            must('drive-card Stop -> REPLAY + ended within 20 s', await waitFor('__px.sandbox.mode.screen().kind === "replay" && __px.sandbox.mode.sw.state === "ended"', 20000), await info());
            I = await info();
            check('drive-card Stop: paused at the end, loop off', I.playing === false && I.t >= I.tMax - 0.05 && I.loop === false, I);
            noErrors('Start live again');

            // ---- Watch the replay: from the start, once
            must('clicked Watch the replay', await E('__e2e.cardBtn("watch")'));
            await sleep(800);
            I = await info();
            check('Watch the replay: playing, loop off, from the start', I.playing === true && I.loop === false && I.t < I.tMax - 0.1, I);
            check('Watch the replay: still REPLAY', I.badge === BADGE_REPLAY, I.badge);

            // ---- SIMULATION: back to the last scripted scene
            must('clicked SIMULATION', await E('__e2e.click(".px-mode .pm-sim")'));
            await page.waitFrames(3);
            I = await info();
            check('SIMULATION: badge SIMULATION (scripted), crossing, loop on, playing', I.badge === BADGE_SIM && I.key === 'crossing' && I.loop === true && I.playing === true, I);
            check('SIMULATION: no px-mode frame class, no card, idle, SIMULATION lit', !/px-mode-(live|replay)/.test(I.body) && I.frame === null && I.card === null && I.state === 'idle' && /\bon\b/.test(I.sim), I);
            noErrors('SIMULATION');

            // ---- SIMULATION during a live run discards it
            await clickLive(hub1.url);
            must('LIVE (3rd run) within 15 s', await waitFor('__px.sandbox.mode.screen().kind === "live"', 15000), await info());
            await sleep(1500);
            await E('__e2e.startLog()');
            must('clicked SIMULATION during live', await E('__e2e.click(".px-mode .pm-sim")'));
            must('back to SIMULATION within 15 s', await waitFor('(() => { const m = __px.sandbox.mode; return m.screen().kind === "sim" && m.sw.state === "idle"; })()', 15000), await info());
            await page.waitFrames(3);
            I = await info();
            const L2 = await E('__e2e.log()');
            check('discard: no replay was ever shown', !L2.some((x) => x.kind === 'replay' || x.state === 'ended'), L2.map((x) => x.state + '/' + x.kind).join(' > '));
            check('discard: crossing, loop on, no card, no frame', I.key === 'crossing' && I.loop === true && I.card === null && I.frame === null && I.badge === BADGE_SIM, I);
            const ls4 = await server.api('/api/hub/live_status');
            check('discard: the server run ended (cancelled)', ls4.json && (ls4.json.none || (ls4.json.done && ls4.json.cancelled)), ls4.json && { done: ls4.json.done, cancelled: ls4.json.cancelled, none: ls4.json.none });
            noErrors('discard');
          } catch (e) { if (!(e instanceof Abort)) throw e; }
        }

        // ================================================================ B: remembered URL, hub down
        if (ONLY.has('B')) {
          where = `${tag} B`;
          console.log(`[e2e] ${where}: remembered URL + hub down`);
          try {
            await size(1536, 639);
            // the remembered URL: never clicked here (a page without ?hub=)
            await open(pageUrl(P, 'scenario=crossing&warm=0'));
            let I = await info();
            if (ONLY.has('A')) {
              check('no ?hub=: target() = the remembered fake hub', I.target === hub1.url, I.target);
              check('no ?hub=: hub field = the remembered fake hub', I.hubField === hub1.url, I.hubField);
            } else check('no ?hub=: target() is the remembered or the 8081 default (never clicked)', I.target === (I.saved || 'http://127.0.0.1:8081'), I.target);
            noErrors('remembered URL');
            // hub down: a free port that nothing listens on
            const closed = `http://127.0.0.1:${await safePort()}`;
            await open(pageUrl(P, `scenario=crossing&warm=0&hub=${encodeURIComponent(closed)}`));
            const saved0 = (await info()).saved;
            await clickLive(closed);
            const err = await waitFor('__px.sandbox.mode.sw.state === "error"', 10000);
            must('error card within 10 s', err, await info());
            await page.waitFrames(3);
            I = await info();
            check('hub down: plain text ends with "Start the hub, then press Connect."', I.msg.endsWith('Start the hub, then press Connect.'), I.msg);
            // Windows does not refuse a closed loopback port at once (SYN retries ~2 s) and hub_bridge
            // gives up after 1.5 s, so a stopped local hub usually reads as "timed out" (refused is rarer)
            check('hub down: the refused or the timed-out sentence for that URL', [`No hub is running at ${closed}. Start the hub, then press Connect.`,
              `The hub at ${closed} does not answer (timed out). Start the hub, then press Connect.`].includes(I.msg), I.msg);
            check('hub down: Details line with the raw hub error', /^Details: .*(refused|10061|timed? ?out|10060)/i.test(I.details), I.details);
            check('hub down: Connect / Change hub URL / Cancel, URL row closed, no second Change hub URL link', I.btns.join() === 'connect,url,cancel' && !I.urlRow && !I.linkUrl, { btns: I.btns, urlRow: I.urlRow, link: I.linkUrl });
            check('hub down: the exact sentence + disclaimer on the card', I.simLine === SENTENCE && I.disc === DISC, I);
            check('hub down: badge still SIMULATION (scripted), no frame', I.badge === BADGE_SIM && I.frame === null, I.badge);
            check('hub down: the remembered URL is unchanged', I.saved === saved0, { before: saved0, after: I.saved });
            await layout('error 1536');
            await shot(`${tag}-error-1536.png`);
            must('clicked SIMULATION on the error card', await E('__e2e.click(".px-mode .pm-sim")'));
            await page.waitFrames(3);
            I = await info();
            check('SIMULATION closes the error: idle, no card', I.state === 'idle' && I.card === null, I);
            noErrors('hub down');
          } catch (e) { if (!(e instanceof Abort)) throw e; }
        }

        // ================================================================ C: pick + layout, 1280x800
        if (ONLY.has('C')) {
          where = `${tag} C`;
          console.log(`[e2e] ${where}: picker + live at 1280x800`);
          const hubSim = await startFakeHub(['arm-02', 'arm-03'], ['arm-02', 'arm-03']);
          const hubReal = await startFakeHub(['arm-fab0', 'arm-fab1']);
          hubs.push(hubSim, hubReal);
          try {
            await size(1280, 800);
            await open(pageUrl(P, `scenario=crossing&warm=0&hub=${encodeURIComponent(hubSim.url)}`));
            await layout('sim 1280');
            await clickLive(hubSim.url);
            must('picker within 15 s (two simulated bands)', await waitFor('__px.sandbox.mode.sw.state === "pick"', 15000), await info());
            await page.waitFrames(3);
            let I = await info();
            check('pick: "Which armband does the worker wear?"', I.msg === 'Which armband does the worker wear?', I.msg);
            check('pick: 2 chips "· simulated"', I.chips.length === 2 && I.chips.join() === 'arm-02 · simulated,arm-03 · simulated', I.chips);
            check('pick: "No real board found: these are simulated armbands."', I.note === 'No real board found: these are simulated armbands.', I.note);
            check('pick: the exact sentence + disclaimer, badge SIMULATION', I.simLine === SENTENCE && I.disc === DISC && I.badge === BADGE_SIM, I);
            check('pick: LIVE pending, not lit', /\bpending\b/.test(I.live) && !/\bon\b/.test(I.live), I.live);
            await layout('pick 1280');
            await shot(`${tag}-pick-1280.png`);
            must('clicked the arm-03 chip', await E('__e2e.chip("arm-03")'));
            must('LIVE within 15 s of the chip', await waitFor('__px.sandbox.mode.screen().kind === "live"', 15000), await info());
            await sleep(2500);
            I = await info();
            check('LIVE badge: "LIVE - speed from arm-03 (simulated armband)"', I.badge === 'LIVE - speed from arm-03 (simulated armband)', I.badge);
            check('1280: drive card with the sentence', I.drive && I.driveText.includes(SENTENCE));
            check('1280: the toast is hidden while driving', I.toast === 'none', I.toast);
            await layout('live 1280', { drive: true, worker: true });
            await shot(`${tag}-live-1280.png`);
            must('clicked ■ Stop', await E('__e2e.click(".px-mode .pm-stop")'));
            must('REPLAY + ended within 20 s', await waitFor('__px.sandbox.mode.screen().kind === "replay" && __px.sandbox.mode.sw.state === "ended"', 20000), await info());
            await page.waitFrames(3);
            I = await info();
            check('1280 replay: paused at the end, loop off, amber', I.playing === false && I.t >= I.tMax - 0.05 && I.loop === false && I.frame === 'rgb(245, 158, 11)', I);
            await layout('replay 1280');
            await shot(`${tag}-replay-1280.png`);
            noErrors('pick simulated');
            // two real boards: the picker, no "No real board" note; Cancel
            await open(pageUrl(P, `scenario=crossing&warm=0&hub=${encodeURIComponent(hubReal.url)}`));
            await clickLive(hubReal.url);
            must('picker within 15 s (two real boards)', await waitFor('__px.sandbox.mode.sw.state === "pick"', 15000), await info());
            // the card is drawn on the next frames after the state change: wait for both chips
            await waitFor('__e2e.info().chips.length >= 2', 5000);
            await page.waitFrames(3);
            I = await info();
            check('pick: 2 chips "· real board", no note', I.chips.join() === 'arm-fab0 · real board,arm-fab1 · real board' && I.note === '', { chips: I.chips, note: I.note });
            must('clicked Cancel', await E('__e2e.cardBtn("cancel")'));
            await page.waitFrames(3);
            I = await info();
            check('Cancel: idle, no card, badge SIMULATION', I.state === 'idle' && I.card === null && I.badge === BADGE_SIM, I);
            check('no live run was started by the picker', !(await E('__e2eFetch.some((x) => /live_run/.test(x))')));
            noErrors('pick real');
          } catch (e) { if (!(e instanceof Abort)) throw e; }
        }

        // ================================================================ D: layout only
        if (ONLY.has('D')) {
          where = `${tag} D`;
          console.log(`[e2e] ${where}: layout 1920x1080 + 1100x700`);
          try {
            await size(1920, 1080);
            await open(pageUrl(P, 'scenario=crossing&warm=0'));
            await layout('1920');
            await shot(`${tag}-layout-1920.png`);
            await size(1100, 700);
            await page.waitFrames(5);
            await E('__px.sandbox.mode.bar.measure()');
            await page.waitFrames(3);
            await layout('1100 fallback', { centred: true });
            await shot(`${tag}-layout-1100.png`);
            // the widest live bar (badge "(simulated armband)" + ■ Stop), rendered without a run
            for (const [w, h] of [[1240, 700], [1280, 800], [1536, 639], [1100, 700]]) {
              await size(w, h);
              await page.waitFrames(3);
              const f = await E('__e2e.forceLive()');
              const R = f.rects;
              check(`forced live bar ${w}x${h}: no text cut off`, f.clipped.length === 0, f.clipped);
              check(`forced live bar ${w}x${h}: inside the viewport, clear of .hud-tl / .hud-tr / toolbar`, inView(R.bar, R) && !hit(R.bar, R.tl) && !hit(R.bar, R.tr) && !hit(R.bar, R.toolbar), { bar: R.bar, tl: R.tl, tr: R.tr });
              check(`forced live bar ${w}x${h}: at most 3 lines tall (<= 110 px)`, R.bar.h <= 110, R.bar);
            }
            await E('__px.sandbox.mode.syncMode()');
            noErrors('layout');
          } catch (e) { if (!(e instanceof Abort)) throw e; }
        }

        // ================================================================ F: the construction site (default first view)
        if (ONLY.has('F')) {
          where = `${tag} F`;
          console.log(`[e2e] ${where}: construction site, 4 sizes, LIVE DATA on (drive_bases)`);
          try {
            await size(1536, 639);
            // no scenario in the URL: the default first view. The server drives the construction site
            // (hub.drive_bases), so LIVE DATA turns on once the sandbox reached it
            const ping = await server.api('/api/ping');
            check('server: hub.drive_bases has construction_site', !!(ping.json && ping.json.hub && Array.isArray(ping.json.hub.drive_bases) && ping.json.hub.drive_bases.includes('construction_site')), ping.json && ping.json.hub);
            await open(pageUrl(P, `warm=0&hub=${encodeURIComponent(hub1.url)}`), { online: false });
            must('the sandbox reached the local server', await waitFor('__px.sandbox.online()', 20000));
            check('construction: LIVE DATA available after connect', !!(await waitFor('__px.sandbox.mode.available().ok', 20000)), await E('__px.sandbox.mode.available()'));
            await page.waitFrames(5);
            let I = await info();
            check('default first view: construction_site', I.key === 'construction_site', I.key);
            check('construction: badge SIMULATION (scripted), no card', I.badge === BADGE_SIM && I.card === null, I);
            check('construction: footer "Simulation only. Not safety-certified."', I.footer.includes(DISC), I.footer);
            check('construction: LIVE not dimmed', !/\boff\b/.test(I.live), I.live);
            check('construction: LIVE title is not the construction reason', (await E('document.querySelector(".px-mode .pm-live").title')) !== LIVE_OFF_SITE);
            for (const [w, h] of [[1536, 639], [1280, 800], [1240, 700], [1100, 700]]) {
              await size(w, h);
              await page.waitFrames(5);
              await E('__px.sandbox.mode.bar.measure()');
              await page.waitFrames(3);
              const R = await layout(`site ${w}x${h}`);
              check(`site ${w}x${h}: bar clear of the big site map`, !hit(R.bar, R.br), { bar: R.bar, br: R.br });
              check(`site ${w}x${h}: big site map above the toolbar`, R.br && R.toolbar && R.br.b <= R.toolbar.t + 0.5, { br: R.br, toolbar: R.toolbar });
              await shot(`${tag}-site-${w}.png`);
              const f = await E('__e2e.forceLive()');
              const Q = f.rects;
              check(`site forced live bar ${w}x${h}: no text cut off`, f.clipped.length === 0, f.clipped);
              check(`site forced live bar ${w}x${h}: clear of .hud-tl / .hud-tr / map / toolbar`, inView(Q.bar, Q) && !hit(Q.bar, Q.tl) && !hit(Q.bar, Q.tr) && !hit(Q.bar, Q.br) && !hit(Q.bar, Q.toolbar), { bar: Q.bar, tl: Q.tl, tr: Q.tr, br: Q.br });
              check(`site forced live bar ${w}x${h}: at most 3 lines tall (<= 110 px)`, Q.bar.h <= 110, Q.bar);
              await E('__px.sandbox.mode.syncMode()');
            }
            await size(1536, 639);
            await page.waitFrames(3);
            check('construction: no live run started by the layout checks', !(await E('__e2eFetch.some((x) => /live_run|api.hub.(connect|stream)/.test(x))')));
            noErrors('construction');
          } catch (e) { if (!(e instanceof Abort)) throw e; }
        }

        // ================================================================ G: LIVE DATA on the construction site + the help walk
        if (ONLY.has('G')) {
          where = `${tag} G`;
          console.log(`[e2e] ${where}: construction drive, Fall (test), helpers, replay`);
          try {
            await size(1536, 639);
            const ls0 = await server.api('/api/hub/live_status');
            must('no live run before G', ls0.json && !ls0.json.running, ls0.json);
            await hub1.set('arm-fab0', 'act', 0.1);                // the band walks
            await open(pageUrl(P, `warm=0&hub=${encodeURIComponent(hub1.url)}`));
            let I = await info();
            must('default first view: construction_site with LIVE DATA on', I.key === 'construction_site' && !/\boff\b/.test(I.live), { key: I.key, live: I.live });
            await E('__e2e.timeLoads()');
            await E('window.__e2eFetch.length = 0');
            // ---- LIVE DATA: one click
            await clickLive(hub1.url);
            must('LIVE within 15 s of one click', await waitFor('__px.sandbox.mode.screen().kind === "live"', 15000), await info());
            await page.waitFrames(3);
            I = await info();
            const L = await E('__e2e.log()');
            check('site: the starting card names arm-09 and the help walk', L.some((x) => x.msg.startsWith('Starting: arm-fab0 walks arm-09 on the construction site (camera follows, buzz on). On a fall the 2 nearest crew walk over')), [...new Set(L.map((x) => x.msg))].join(' | '));
            check('site: LIVE badge "LIVE - speed from arm-fab0", red frame, running', I.badge === 'LIVE - speed from arm-fab0' && I.frame === 'rgb(239, 68, 68)' && I.state === 'running', I);
            check('site: drive card with the exact sentence', I.drive && I.driveText.includes(SENTENCE), I.driveText.slice(0, 200));
            check('site: the live view is the sandbox run', I.key === 'sandbox', I.key);
            const lsA = await server.api('/api/hub/live_status');
            check('site: live_status base construction_site, worker arm-09, drive path on worker 8', lsA.json && lsA.json.running && lsA.json.base === 'construction_site' && lsA.json.worker === 'arm-09' && lsA.json.drive && lsA.json.drive.mode === 'path' && lsA.json.drive.worker_index === 8, lsA.json && { base: lsA.json.base, worker: lsA.json.worker, drive: lsA.json.drive });
            const flA = await E('__e2eFetch.filter((x) => /hub\\/(connect|live_run)/.test(x))');
            check('site: one live_run posted', flA.filter((x) => /live_run/.test(x)).length === 1, flA);
            const ld1 = await E('window.__e2eLoads');
            check('site: live start loadRun keeps the site and takes < 1.5 s', ld1.length >= 1 && ld1[0].live && ld1[0].keep && ld1[0].ms < 1500, ld1);
            check('site: big site map off while live', (await E('!!__px.app.hud.mapBig')) === false);
            noErrors('site LIVE');
            await sleep(2500);
            const g0 = await E('(() => { const w = __e2e.worker(8); return w && { x: w.x, y: w.y, speed: w.speed, t: __px.app.playback.t }; })()');
            await sleep(1000);
            const g1 = await E('(() => { const w = __e2e.worker(8); return w && { x: w.x, y: w.y, speed: w.speed, t: __px.app.playback.t }; })()');
            check('site: arm-09 walks (moved > 0.3 m in 1 s)', g0 && g1 && Math.hypot(g1.x - g0.x, g1.y - g0.y) > 0.3, { g0, g1 });
            const A0 = await E('__e2e.assist()');
            check('site: no help walk before the fall (no assist labels, no help lines, no card line)', A0.helpers.length === 0 && A0.fallen.length === 0 && A0.lines === 0 && A0.card === '', A0);
            const HC = await E('(() => { const q = (c) => { const e = document.querySelector(".health-card " + c); return e ? e.textContent : null; }; return { id: q(".hc-id"), src: q(".hc-src") }; })()');
            check('site: the health card shows the driven worker arm-09 and its band source (no class name)', /^Worker arm-09 /.test(HC.id || '') && /driven live/.test(HC.src || '') && !/_\w+Health/.test(HC.src || ''), HC);
            const pathTxt = await E('(() => { const e = document.querySelector(".sbx-drive-ov .dv-path"); return e ? e.textContent : null; })()');
            check('site: the card\'s path line is the site walk (no farm crossing point)', /^Following arm-09's scripted work walk/.test(pathTxt || '') && !/crossing point/.test(pathTxt || ''), pathTxt);
            // the whole site in view for the labels (the live view only sets the follow camera at its start)
            await E('(() => { __px.app.setCam("top", { cut: true }); return true; })()');
            await page.waitFrames(5);
            // the live frames carry no site map: the crowd anchors (meta.anchors_unknown) are not "surveyed"
            // (the label texts of every anchor in view, also those the declutter hides in this camera)
            const AN = await E(`(() => { const m = __px.app.views[0].data.meta, crowd = m.anchors_unknown || [];
              const t = __e2e.labelItems('alabel').items.map((x) => x.txt);
              return { crowd, sitemap: !!m.sitemap, labels: t, wrong: t.filter((x) => crowd.some((id) => x.startsWith(id + ' · surveyed'))), crowdTxt: t.filter((x) => crowd.some((id) => x.startsWith(id + ' '))) }; })()`);
            check('site live (no site map): no crowd anchor labelled "surveyed"; they read "· crowd anchor"', AN.crowd.length > 0 && !AN.sitemap && AN.wrong.length === 0 && AN.crowdTxt.length > 0 && AN.crowdTxt.every((x) => / · crowd anchor$/.test(x)), AN);
            // fall at about t = 15 s: the 2 nearest crew are then about 20 m walk away (a visible walk);
            // an early fall (t = 4 s) has a helper 3.6 m away that arrives within 2 s
            must('live run reached t = 14 s', await waitFor('__px.app.playback.t >= 14', 25000), await E('__px.app.playback.t'));
            // ---- Fall (test) on
            must('clicked Fall (test)', await E('(() => { const b = [...document.querySelectorAll(".sbx-drive-ov button")].find((x) => x.textContent === "Fall (test)"); if (!b) return false; b.click(); return b.classList.contains("on"); })()'));
            const going = '(() => { const a = __e2e.assist(); return a.helpers.filter((s) => / coming to help · \\d+ m · \\d+ s$/.test(s)).length === 2 && a.fallen.includes("FALL: 2 coming") ? a : false; })()';
            let A1 = await waitFor(going, 2000);
            check('fall: within 2 s two "coming to help · N m · N s" labels + "FALL: 2 coming"', !!A1, A1 || { assist: await E('__e2e.assist()'), labels: await E('__e2e.labelItems("assist|danger")') });
            if (!A1) A1 = await waitFor(going, 6000);
            must('fall: the help walk on screen within 8 s', !!A1, await E('__e2e.assist()'));
            check('fall: helper labels are "arm-NN coming to help · N m · N s"', A1.helpers.every((s) => /^arm-\d\d coming to help · \d+ m · \d+ s$/.test(s)), A1.helpers);
            check('fall: the card line "Help: ... · simulated"', /^Help: arm-\d\d .+, arm-\d\d .+ · simulated$/.test(A1.card), A1.card);
            check('fall: two help lines drawn (fx beams)', A1.lines === 2, A1);
            // the card's help line and the helper labels come from the same (displayed) frame
            let agree = 0, seen = 0;
            for (let k = 0; k < 10; k++) {
              const a = await E('__e2e.assist()');
              const lab = a.helpers.map((x) => /^(arm-\d\d) coming to help · (\d+) m · (\d+) s$/.exec(x)).filter(Boolean);
              if (lab.length && a.card) { seen++; if (lab.every((g) => a.card.includes(`${g[1]} ${g[2]} m (${g[3]} s)`))) agree++; }
              await sleep(100);
            }
            check('fall: card help line = the helper labels (same m / s) in >= 9 of 10 samples', seen >= 5 && agree >= seen - 1, { seen, agree });
            const lsF = await server.api('/api/hub/live_status');
            const da = lsF.json && lsF.json.drive && lsF.json.drive.assist;
            check('fall: live_status drive.assist down, target arm-09, 2 helpers', !!(da && da.down === true && da.target && da.target.worker === 'arm-09' && Array.isArray(da.helpers) && da.helpers.length === 2), da);
            await shot(`${tag}-site-help-going-top.png`);
            noErrors('fall');
            // ---- later: "with you"
            const withYou = '(() => { const a = __e2e.assist(); return a.helpers.some((s) => / with you$/.test(s)) && a.fallen.some((s) => /^HELP: arm-\\d\\d(, arm-\\d\\d)? with you( · 1 coming)?$/.test(s)) ? a : false; })()';
            const A2 = await waitFor(withYou, 40000);
            check('fall: later "arm-NN with you" + "HELP: arm-NN with you"', !!A2, await E('__e2e.assist()'));
            if (A2) check('arrived: a green help line stays (2 lines while down)', A2.lines === 2, A2);
            await E('(() => { __px.app.setCam("follow", { cut: true }); return true; })()');
            await page.waitFrames(5);
            const FF = await E(`(() => { const e = [...document.querySelectorAll('.lbl .badge.danger.alert')].find((x) => x.offsetParent !== null);
              const tb = document.querySelector('.hud-bottom'), r = e && e.getBoundingClientRect(), b = tb && tb.getBoundingClientRect();
              return { text: e ? e.textContent : null, bottom: r ? r.bottom : null, bar: b ? b.top : null }; })()`);
            if (!FF.text) {
              FF.labels = await E('__e2e.labelItems("assist|danger")');
              FF.proj = await E(`(() => { const app = __px.app, v = app.views[0], w = v.state.workers[8], P = new (app.camera.position.constructor)(w.x, 0.9, -w.y).project(app.camera); return { w: [w.x, w.y, w.fallen], p: [P.x, P.y, P.z].map((x) => +x.toFixed(3)), cam: app.camera.position.toArray().map((x) => +x.toFixed(2)) }; })()`);
            }
            check('follow camera: the fallen worker\'s label stays on screen above the toolbar', !!FF.text && /^HELP: /.test(FF.text) && (FF.bar == null || FF.bottom <= FF.bar + 1), FF);
            await shot(`${tag}-site-help-with-you-follow.png`);
            await E('(() => { __px.app.setCam("top", { cut: true }); return true; })()');
            // ---- Fall (test) off: the helpers walk back, labels back to normal
            must('clicked Fall (test) off', await E('(() => { const b = [...document.querySelectorAll(".sbx-drive-ov button")].find((x) => x.textContent === "Fall (test)"); if (!b) return false; b.click(); return !b.classList.contains("on"); })()'));
            const off = await waitFor('(() => { const a = __e2e.assist(); return a.helpers.length === 0 && a.fallen.length === 0 && a.card === "" && a.lines === 0 ? a : false; })()', 6000);
            check('fall off: no assist labels, no help lines, no card line within 6 s', !!off, await E('__e2e.assist()'));
            noErrors('help walk');
            // ---- ■ Stop -> REPLAY; scrub to the fall
            await E('window.__e2eLoads = []');
            must('clicked ■ Stop', await E('__e2e.click(".px-mode .pm-stop")'));
            must('REPLAY + ended within 30 s of Stop', await waitFor('__px.sandbox.mode.screen().kind === "replay" && __px.sandbox.mode.sw.state === "ended"', 30000), await info());
            await page.waitFrames(5);
            I = await info();
            check('replay: badge REPLAY, paused at the end', I.badge === BADGE_REPLAY && I.playing === false && I.t >= I.tMax - 0.05, I);
            const ld2 = await E('window.__e2eLoads');
            check('replay: loadRun keeps the site and takes < 1.5 s', ld2.length >= 1 && ld2[ld2.length - 1].keep && ld2[ld2.length - 1].ms < 1500, ld2);
            check('replay: big site map back on (the scene default)', (await E('!!__px.app.hud.mapBig')) === true);
            const fallAt = await E(`(() => { const d = __px.app.views[0].data, M = d.meta.assist;
              // the middle of the stretch where both helpers walk over (the first frames can sit under the
              // decision banner of an earlier stop, which hides a label)
              const go = d.frames.filter((f) => f.assist && f.assist.down && f.assist.h.length === 2 && f.assist.h.every((r) => r[M.cols.indexOf('state')] === 0));
              const fr = go[Math.floor(go.length / 2)];
              return fr ? { t: fr.t, ids: fr.assist.h.map((r) => d.meta.workers[r[M.cols.indexOf('worker')]].id), sitemap: !!d.meta.sitemap, ep: (((d.sandbox || {}).live || {}).assist || []).length } : null; })()`);
            must('replay: the final export has frames with the help walk', !!fallAt, fallAt);
            check('replay: the final export has the site map and one assist episode', fallAt.sitemap && fallAt.ep === 1, fallAt);
            await E(`(() => { const pb = __px.app.playback; pb.playing = false; pb.seek(${fallAt.t}); __px.app.frame(0); return true; })()`);
            // the replay is a new view with its own Fx: hook its beams first, then let frames draw
            await E('__e2e.assist()');
            await page.waitFrames(4);
            const A3 = await waitFor('(() => { const a = __e2e.assist(); return a.helpers.length === 2 && a.fallen.length === 1 && a.lines >= 0 ? a : false; })()', 3000);
            check('replay at the fall: two helper labels + the fallen label from the export', !!A3, await E('__e2e.assist()'));
            if (A3) {
              check('replay at the fall: the same helpers as the export rows, "coming to help"', fallAt.ids.every((id) => A3.helpers.some((s) => s.startsWith(id + ' coming to help · '))), { ids: fallAt.ids, labels: A3.helpers });
              check('replay at the fall: "FALL: 2 coming"', A3.fallen[0] === 'FALL: 2 coming', A3.fallen);
              check('replay at the fall: two help lines', A3.lines === 2, A3);
            }
            await shot(`${tag}-site-replay-fall.png`);
            noErrors('site replay');
            // ---- SIMULATION -> back to the construction site
            must('clicked SIMULATION', await E('__e2e.click(".px-mode .pm-sim")'));
            must('SIMULATION -> construction_site within 15 s', await waitFor('__px.app.key === "construction_site" && __px.sandbox.mode.screen().kind === "sim"', 15000), await info());
            I = await info();
            check('back to the site: badge SIMULATION (scripted), LIVE DATA still on', I.badge === BADGE_SIM && !/\boff\b/.test(I.live), I);
            noErrors('site SIMULATION');
          } catch (e) { if (!(e instanceof Abort)) throw e; }
          // G leaves the server connected to hub1: drop that session so the next page's A starts
          // with exactly one connect (as on the first page); a run left by a failed step is cancelled first
          const lsE = await server.api('/api/hub/live_status');
          if (lsE.json && lsE.json.running) {
            await server.api('/api/hub/live_cancel', {});
            for (let k = 0; k < 60; k++) { const q = await server.api('/api/hub/live_status'); if (!(q.json && q.json.running)) break; await sleep(500); }
          }
          const dc = await server.api('/api/hub/disconnect', {});
          check('G: POST /api/hub/disconnect ok (the next page starts without a hub session)', dc.status === 200, dc);
        }
      }

      // ================================================================ E: offline file:// (dist)
      if (ONLY.has('E') && PAGES.includes('dist')) {
        where = 'dist E';
        console.log(`[e2e] ${where}: offline file://`);
        try {
          await size(1536, 639);
          await open(toUrl(path.join(ROOT, 'dist/proxsim-3d.html')) + `?scenario=crossing&warm=0&hub=${encodeURIComponent(hub1.url)}`, { online: false });
          await waitFor('__px.sandbox.mode.available().ok === false', 5000);
          await page.waitFrames(3);
          let I = await info();
          check('file://: LIVE dimmed (.off) with the reason as title', /\boff\b/.test(I.live) && (await E('document.querySelector(".px-mode .pm-live").title')).includes('opened as a file'), I.live);
          await clickLive(hub1.url, 'bar', { reach: false });
          await page.waitFrames(3);
          I = await info();
          check('file://: a click shows the off card "opened as a file"', I.state === 'off' && I.msg.includes('opened as a file'), I.msg);
          check('file://: the off card has only Close, no live sentence', I.btns.join() === 'close' && I.simLine === '', I);
          const net = await E('[...window.__e2eFetch, ...performance.getEntriesByType("resource").filter((e) => /^(fetch|xmlhttprequest)$/.test(e.initiatorType)).map((e) => e.name)]');
          check('file://: no network call at all', net.length === 0, net);
          await shot('dist-offline-1536.png');
          must('clicked Close', await E('__e2e.cardBtn("close")'));
          await page.waitFrames(2);
          check('file://: Close -> idle, no card', (await info()).card === null);
          noErrors('offline');
        } catch (e) { if (!(e instanceof Abort)) throw e; }
      }
    } finally {
      await close();
    }
  });
} catch (e) {
  fail++;
  failures.push(`${where}: crashed: ${e && e.stack || e}`);
  console.log('FAIL crashed: ' + (e && e.stack || e));
} finally {
  where = 'teardown';
  if (server) {
    try {
      const d = await server.api('/api/hub/disconnect', {});
      check('POST /api/hub/disconnect ok', d.status === 200, d);
    } catch (e) { check('POST /api/hub/disconnect', false, e.message); }
  }
  for (const h of hubs) {
    const reqs = await h.quit().catch(() => null);
    check(`fake hub ${h.devs.join(',')} reported its requests`, Array.isArray(reqs), reqs);
    if (Array.isArray(reqs)) {
      const bad = reqs.map((r) => r.join(' ')).filter((r) => !ALLOWED_HUB_REQ.has(r));
      check(`fake hub ${h.devs.join(',')}: only GET /api/state, GET /api/stream, POST /api/cmd`, bad.length === 0, bad);
      if (h.used) check(`fake hub ${h.devs.join(',')}: was read (GET /api/stream)`, reqs.some((r) => r[0] === 'GET' && r[1] === '/api/stream'), reqs);
      else check(`fake hub ${h.devs.join(',')}: unused, so never contacted`, reqs.length === 0, reqs);
    }
  }
  if (server) server.stop();
  for (const p of procs) killTree(p);
}

console.log(`test_mode_e2e: ${pass} passed, ${fail} failed (${PAGES.join(' + ')}, ${((Date.now() - t00) / 1000).toFixed(0)} s)`);
for (const f of shots) console.log('shot ' + f);
if (fail) { for (const f of failures.slice(0, 60)) console.log('FAIL ' + f); process.exit(1); }
