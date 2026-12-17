// capture.mjs - render a frame sequence of a proximity-3d page for video (headless Chrome, CDP).
//
//   node tools/capture.mjs <page> --t0 0 --t1 14 [--fps 30] (--out DIR | --mp4 FILE.mp4)
//        [--cam chase] [--setup "<js once after ready>"] [--js "<js per frame, `t` is defined>"]
//        [--w 1920] [--h 1080] [--angle d3d11|swiftshader] [--frames 2] [--format png|jpeg]
//        [--quality 95] [--crf 18] [--timeout 60000] [--quiet]
//
// Frame i is the picture at t = t0 + i / fps (i = 0 .. round((t1 - t0) * fps) - 1): setTime(t) ->
// per-frame js -> wait `frames` animation frames -> screenshot. --out writes DIR/frame_000001.png ...
// (1-based, ffmpeg-friendly: ffmpeg -framerate 30 -i DIR/frame_%06d.png ...); --mp4 pipes the
// frames straight into ffmpeg (H.264, yuv420p, crf 18, +faststart). The page must expose
// window.__px = { ready, setTime(t), setCam(name) }. Heavy job: takes the machine-wide browser lock.
// Exit codes as snap.mjs (3 = page errors, 4 = not ready).

import { mkdirSync, readFileSync, writeFileSync, readdirSync } from 'node:fs';
import { spawn } from 'node:child_process';
import path from 'node:path';
import { launch, withLock, toUrl, parseArgs, applyShot } from './cdp.mjs';

const a = parseArgs(process.argv.slice(2), ['quiet', 'help']);
if (a.help || !a._[0] || a.t1 === undefined || (!a.out && !a.mp4)) {
  console.error(readFileSync(new URL(import.meta.url)).toString().split('\n').filter((l) => l.startsWith('//')).map((l) => l.slice(3)).join('\n'));
  process.exit(2);
}
const url = toUrl(a._[0]);
const fps = +a.fps || 30;
const t0 = +a.t0 || 0;
const t1 = +a.t1;
const n = Math.max(1, Math.round((t1 - t0) * fps));
const frames = a.frames !== undefined ? +a.frames : 2;
const format = a.format === 'jpeg' ? 'jpeg' : 'png';
const timeout = +a.timeout || 60000;

function startFfmpeg(file) {
  mkdirSync(path.dirname(path.resolve(file)), { recursive: true });
  const args = ['-y', '-loglevel', 'error', '-f', 'image2pipe', '-framerate', String(fps),
    '-c:v', format === 'png' ? 'png' : 'mjpeg', '-i', '-',
    '-c:v', 'libx264', '-preset', 'medium', '-crf', String(a.crf || 18), '-pix_fmt', 'yuv420p',
    '-movflags', '+faststart', '-r', String(fps), path.resolve(file)];
  const p = spawn('ffmpeg', args, { stdio: ['pipe', 'inherit', 'inherit'] });
  let failed = null;
  const done = new Promise((resolve, reject) => {
    p.on('error', (e) => { failed = e; reject(e); });
    p.on('close', (c) => (c === 0 ? resolve() : reject(failed = new Error('ffmpeg exited ' + c))));
  });
  done.catch(() => {});
  p.stdin.on('error', (e) => { failed = failed || e; });
  const write = (buf) => new Promise((resolve, reject) => {
    if (failed) return reject(failed);
    if (p.stdin.write(buf)) resolve(); else p.stdin.once('drain', resolve);
  });
  return { write, end: async () => { p.stdin.end(); await done; } };
}

let code = 0;
try {
  await withLock('browser', async () => {
    const { page, close } = await launch({ w: a.w, h: a.h, angle: a.angle, quiet: a.quiet });
    let ff = null;
    try {
      await page.goto(url, Math.max(timeout, 60000));
      try {
        const ms = await page.waitReady(timeout);
        console.error(`[capture] ready in ${ms} ms, WebGL: ${await page.glRenderer()}`);
      } catch (e) {
        console.error('[capture] ' + e.message);
        code = page.errors.length ? 3 : 4;
        return;
      }
      if (a.setup) await page.evaluate(`(async () => { ${a.setup} })()`);
      if (a.out) {
        mkdirSync(path.resolve(a.out), { recursive: true });
        const old = readdirSync(path.resolve(a.out)).filter((f) => /^frame_\d+\.(png|jpg)$/.test(f));
        if (old.length) console.error(`[capture] note: ${a.out} already has ${old.length} frame files (overwritten where numbers match)`);
      }
      if (a.mp4) ff = startFfmpeg(a.mp4);
      const tStart = Date.now();
      for (let i = 0; i < n; i++) {
        const t = +(t0 + i / fps).toFixed(6);
        await applyShot(page, { t, cam: i === 0 ? a.cam : undefined, js: a.js ? `const t = ${t}; ${a.js}` : undefined });
        await page.waitFrames(frames);
        const img = await page.screenshot({ format, quality: +a.quality || 95 });
        if (ff) await ff.write(img);
        else writeFileSync(path.join(path.resolve(a.out), `frame_${String(i + 1).padStart(6, '0')}.${format === 'png' ? 'png' : 'jpg'}`), img);
        if (page.errors.length) { code = 3; break; }
        if (!a.quiet && ((i + 1) % fps === 0 || i === n - 1)) {
          const el = (Date.now() - tStart) / 1000;
          console.error(`[capture] ${i + 1}/${n} frames, t=${t.toFixed(2)} s, ${(el / (i + 1) * 1000).toFixed(0)} ms/frame, ETA ${((n - i - 1) * el / (i + 1)).toFixed(0)} s`);
        }
      }
      if (ff) { await ff.end(); ff = null; console.log(path.resolve(a.mp4)); }
      else console.log(path.resolve(a.out));
    } finally {
      if (ff) { try { await ff.end(); } catch {} }
      await close();
    }
  });
} catch (e) {
  console.error('[capture] ' + (e.stack || e.message));
  code = code || 1;
}
process.exit(code);
