// cdp.mjs - tiny headless-Chrome driver shared by snap.mjs and capture.mjs.
// Launches chrome-headless-shell (HyperFrames cache), talks the DevTools protocol over Node 24's
// global WebSocket, no npm packages. One browser at a time machine-wide (lock dir in $TEMP/px3d).

import { spawn, spawnSync } from 'node:child_process';
import { existsSync, readdirSync, mkdirSync, rmSync, statSync, utimesSync } from 'node:fs';
import { tmpdir } from 'node:os';
import path from 'node:path';
import { pathToFileURL } from 'node:url';

export const PX_TMP = path.join(process.env.TEMP || tmpdir(), 'px3d');
const wait = (ms) => new Promise((r) => setTimeout(r, ms));

/** Newest COMPLETE chrome-headless-shell in the HyperFrames cache (env PX_CHROME overrides). */
export function findChrome() {
  if (process.env.PX_CHROME && existsSync(process.env.PX_CHROME)) return process.env.PX_CHROME;
  const base = 'C:/Users/User/.cache/hyperframes/chrome/chrome-headless-shell';
  const ver = (d) => d.replace(/^\D+/, '').split('.').map(Number);
  const ok = existsSync(base)
    ? readdirSync(base).filter((d) => existsSync(`${base}/${d}/chrome-headless-shell-win64/icudtl.dat`)
      && existsSync(`${base}/${d}/chrome-headless-shell-win64/chrome-headless-shell.exe`))
    : [];
  ok.sort((a, b) => { const x = ver(a), y = ver(b); for (let i = 0; i < 4; i++) if ((x[i] || 0) !== (y[i] || 0)) return (y[i] || 0) - (x[i] || 0); return 0; });
  if (!ok.length) throw new Error('No complete chrome-headless-shell under ' + base);
  return `${base}/${ok[0]}/chrome-headless-shell-win64/chrome-headless-shell.exe`;
}

/** file path or URL -> URL (query string allowed after a path: "dist/x.html?cam=top"). */
export function toUrl(target) {
  if (/^(https?|file|about|data):/i.test(target)) return target;
  const q = target.indexOf('?');
  const p = q >= 0 ? target.slice(0, q) : target;
  const query = q >= 0 ? target.slice(q) : '';
  return pathToFileURL(path.resolve(p)).href + query;
}

/** Simple argv parser: --key value / --flag ; positional args in _ */
export function parseArgs(argv, flags = []) {
  const out = { _: [] };
  for (let i = 0; i < argv.length; i++) {
    const a = argv[i];
    if (a.startsWith('--')) {
      const k = a.slice(2);
      if (flags.includes(k)) out[k] = true;
      else out[k] = argv[++i];
    } else out._.push(a);
  }
  return out;
}

/** Machine-wide lock (mkdir). Stale after 10 min without a heartbeat. */
export async function withLock(name, fn, { maxWaitMs = 30 * 60 * 1000 } = {}) {
  mkdirSync(PX_TMP, { recursive: true });
  const dir = path.join(PX_TMP, name + '.lock');
  const t0 = Date.now();
  let said = false;
  for (;;) {
    try { mkdirSync(dir); break; } catch {
      try { if (Date.now() - statSync(dir).mtimeMs > 10 * 60 * 1000) { rmSync(dir, { recursive: true, force: true }); continue; } } catch {}
      if (Date.now() - t0 > maxWaitMs) throw new Error(`lock ${dir} busy > ${maxWaitMs / 60000} min`);
      if (!said) { console.error(`[px] waiting for lock ${dir} (another browser job is running)`); said = true; }
      await wait(1000);
    }
  }
  const beat = setInterval(() => { try { const n = new Date(); utimesSync(dir, n, n); } catch {} }, 30 * 1000);
  try { return await fn(); } finally {
    clearInterval(beat);
    rmSync(dir, { recursive: true, force: true });
  }
}

class CDP {
  constructor(ws) {
    this.ws = ws;
    this.id = 0;
    this.pending = new Map();
    this.handlers = new Set();
    ws.addEventListener('message', (ev) => {
      const msg = JSON.parse(typeof ev.data === 'string' ? ev.data : Buffer.from(ev.data).toString('utf8'));
      if (msg.id !== undefined) {
        const p = this.pending.get(msg.id);
        if (!p) return;
        this.pending.delete(msg.id);
        if (msg.error) p.reject(new Error(`${p.method}: ${msg.error.message} ${msg.error.data || ''}`));
        else p.resolve(msg.result);
      } else {
        for (const h of this.handlers) h(msg);
      }
    });
    ws.addEventListener('close', () => {
      for (const p of this.pending.values()) p.reject(new Error('CDP socket closed'));
      this.pending.clear();
    });
  }
  send(method, params = {}, sessionId) {
    const id = ++this.id;
    const msg = { id, method, params };
    if (sessionId) msg.sessionId = sessionId;
    return new Promise((resolve, reject) => {
      this.pending.set(id, { resolve, reject, method });
      this.ws.send(JSON.stringify(msg));
    });
  }
  on(fn) { this.handlers.add(fn); return () => this.handlers.delete(fn); }
}

/**
 * Launch headless Chrome and open one page.
 * opts: { w=1920, h=1080, angle='d3d11'|'swiftshader', quiet=false }
 * Returns { page, close() } where page has goto/evaluate/waitReady/waitFrames/screenshot/errors.
 */
export async function launch(opts = {}) {
  const w = +opts.w || 1920;
  const h = +opts.h || 1080;
  const angle = opts.angle || 'd3d11';
  const chrome = findChrome();
  const profile = path.join(PX_TMP, `chrome-profile-${process.pid}-${Date.now()}`);
  mkdirSync(profile, { recursive: true });
  const gpu = angle === 'swiftshader'
    ? ['--use-gl=angle', '--use-angle=swiftshader', '--enable-unsafe-swiftshader']
    : ['--use-gl=angle', `--use-angle=${angle}`, '--enable-gpu', '--ignore-gpu-blocklist', '--enable-gpu-rasterization',
      '--force_high_performance_gpu']; // laptop: prefer the discrete GPU over the integrated one
  const args = [
    '--remote-debugging-port=0', `--user-data-dir=${profile}`,
    '--no-first-run', '--no-default-browser-check', '--mute-audio', '--hide-scrollbars',
    `--window-size=${w},${h}`, '--force-device-scale-factor=1',
    '--disable-background-timer-throttling', '--disable-renderer-backgrounding',
    '--disable-backgrounding-occluded-windows', '--allow-file-access-from-files',
    '--disable-extensions', '--disable-component-update', '--disable-sync',
    ...gpu, 'about:blank',
  ];
  const proc = spawn(chrome, args, { stdio: ['ignore', 'ignore', 'pipe'], windowsHide: true });
  const wsUrl = await new Promise((resolve, reject) => {
    let buf = '';
    const t = setTimeout(() => reject(new Error('Chrome did not print a DevTools URL in 20 s:\n' + buf.slice(-2000))), 20000);
    proc.stderr.on('data', (d) => {
      buf += d.toString();
      const m = buf.match(/DevTools listening on (ws:\/\/\S+)/);
      if (m) { clearTimeout(t); resolve(m[1]); }
    });
    proc.on('exit', (c) => { clearTimeout(t); reject(new Error(`Chrome exited (${c}) before DevTools was ready:\n` + buf.slice(-2000))); });
  });
  proc.stderr.resume();
  const ws = new WebSocket(wsUrl);
  await new Promise((resolve, reject) => { ws.addEventListener('open', resolve, { once: true }); ws.addEventListener('error', () => reject(new Error('WebSocket error ' + wsUrl)), { once: true }); });
  const cdp = new CDP(ws);
  const { targetId } = await cdp.send('Target.createTarget', { url: 'about:blank', width: w, height: h });
  const { sessionId } = await cdp.send('Target.attachToTarget', { targetId, flatten: true });
  const S = (method, params) => cdp.send(method, params, sessionId);

  const errors = [];       // uncaught exceptions + failed loads (fatal for snap)
  const consoleErrors = []; // console.error (printed, not fatal)
  const loadWaiters = new Set();
  const quiet = !!opts.quiet;
  cdp.on((msg) => {
    if (msg.sessionId !== sessionId) return;
    const p = msg.params || {};
    switch (msg.method) {
      case 'Runtime.exceptionThrown': {
        const e = p.exceptionDetails || {};
        const text = (e.exception && (e.exception.description || e.exception.value)) || e.text || 'exception';
        const where = e.url ? ` (${e.url.split('/').pop()}:${e.lineNumber + 1}:${e.columnNumber + 1})` : '';
        errors.push(text + where);
        console.error('[page error] ' + text + where);
        break;
      }
      case 'Runtime.consoleAPICalled': {
        const text = (p.args || []).map((a) => a.value !== undefined ? String(a.value) : (a.description || a.type)).join(' ');
        if (p.type === 'error' || p.type === 'assert') { consoleErrors.push(text); console.error('[console.error] ' + text); }
        else if (p.type === 'warning') {
          // D3D shader-compiler precision notes from ANGLE are harmless noise
          if (!quiet && !/warning X4122|Program Info Log: (\(\d+,[\d-]+\): warning X\d+[^\n]*\n?)+$/.test(text)) console.error('[console.warn] ' + text);
        }
        else if (!quiet) console.log('[console] ' + text);
        break;
      }
      case 'Log.entryAdded': {
        const e = p.entry || {};
        if (e.level === 'error') {
          const text = `${e.source}: ${e.text}${e.url ? ' ' + e.url : ''}`;
          if (e.source === 'network') errors.push(text); else consoleErrors.push(text);
          console.error('[log.error] ' + text);
        }
        break;
      }
      case 'Inspector.targetCrashed':
        errors.push('renderer crashed');
        console.error('[page error] renderer crashed');
        break;
      case 'Page.loadEventFired':
        for (const f of loadWaiters) f();
        loadWaiters.clear();
        break;
      default:
    }
  });
  await S('Page.enable');
  await S('Runtime.enable');
  await S('Log.enable');
  await S('Inspector.enable').catch(() => {});
  await S('Emulation.setDeviceMetricsOverride', { width: w, height: h, deviceScaleFactor: 1, mobile: false });

  const page = {
    errors, consoleErrors, send: S,
    async goto(url, timeoutMs = 60000) {
      const loaded = new Promise((resolve, reject) => {
        const t = setTimeout(() => reject(new Error('page load timeout ' + url)), timeoutMs);
        loadWaiters.add(() => { clearTimeout(t); resolve(); });
      });
      const r = await S('Page.navigate', { url });
      if (r.errorText) throw new Error(`navigate ${url}: ${r.errorText}`);
      await loaded;
    },
    async evaluate(expression, { awaitPromise = true } = {}) {
      const r = await S('Runtime.evaluate', { expression, awaitPromise, returnByValue: true, userGesture: true });
      if (r.exceptionDetails) {
        const e = r.exceptionDetails;
        throw new Error('evaluate failed: ' + ((e.exception && e.exception.description) || e.text) + '\n  in: ' + expression.slice(0, 200));
      }
      return r.result ? r.result.value : undefined;
    },
    /** Wait until `expr` (default window.__px?.ready) is truthy. */
    async waitReady(timeoutMs = 60000, expr = '!!(window.__px && window.__px.ready)') {
      const t0 = Date.now();
      for (;;) {
        if (errors.length) throw new Error('page error before ready: ' + errors[0]);
        if (await page.evaluate(expr, { awaitPromise: false })) return Date.now() - t0;
        if (Date.now() - t0 > timeoutMs) throw new Error(`timeout ${timeoutMs} ms waiting for ${expr}`);
        await wait(100);
      }
    },
    /** Let the page render n animation frames. */
    async waitFrames(n = 3) {
      await page.evaluate(`new Promise((r) => { let k = ${n | 0}; const f = () => (--k <= 0 ? r(true) : requestAnimationFrame(f)); requestAnimationFrame(f); })`);
    },
    /** PNG (default) or JPEG screenshot -> Buffer. */
    async screenshot({ format = 'png', quality = 92 } = {}) {
      const params = { format, fromSurface: true, captureBeyondViewport: false };
      if (format === 'jpeg') params.quality = quality;
      const r = await S('Page.captureScreenshot', params);
      return Buffer.from(r.data, 'base64');
    },
    /** WebGL renderer string (to confirm GPU vs SwiftShader). */
    async glRenderer() {
      return page.evaluate(`(() => { try { const c = document.createElement('canvas'); const gl = c.getContext('webgl2') || c.getContext('webgl');
        const d = gl.getExtension('WEBGL_debug_renderer_info'); return d ? gl.getParameter(d.UNMASKED_RENDERER_WEBGL) : gl.getParameter(gl.RENDERER); } catch (e) { return 'no webgl: ' + e.message; } })()`, { awaitPromise: false });
    },
  };

  async function close() {
    try { await cdp.send('Browser.close'); } catch {}
    try { ws.close(); } catch {}
    await new Promise((r) => { if (proc.exitCode !== null) return r(); const t = setTimeout(r, 3000); proc.on('exit', () => { clearTimeout(t); r(); }); });
    if (proc.exitCode === null) {
      try { spawnSync('taskkill', ['/PID', String(proc.pid), '/T', '/F'], { stdio: 'ignore' }); } catch {}
    }
    for (let i = 0; i < 10; i++) {
      try { rmSync(profile, { recursive: true, force: true }); break; } catch { await wait(300); }
    }
  }
  return { page, close, chrome };
}

/** Run the per-shot JS in this order: setTime(t), setCam(cam), js. All optional; each may return a promise. */
export async function applyShot(page, shot) {
  const parts = [];
  if (shot.t !== undefined) parts.push(`await window.__px.setTime(${Number(shot.t)});`);
  if (shot.cam !== undefined) parts.push(`await window.__px.setCam(${JSON.stringify(shot.cam)});`);
  if (shot.js) parts.push(shot.js.trim().endsWith(';') ? shot.js : shot.js + ';');
  if (!parts.length) return;
  await page.evaluate(`(async () => { ${parts.join('\n')} })()`);
}
