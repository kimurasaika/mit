// render_story.mjs - render the ?present=story film (or some shots of it) to an mp4 with its synthesised
// sound (BUILD-SPEC 6, 9).
//
//   node tools/render_story.mjs [--from S01 --to S24] [--out out/story/safeflow-story.mp4]
//        [--w 1920 --h 1080 --fps 30] [--allow-standin] [--qa DIR] [--crf 18]
//        [--page "index.html?present=story&warm=0&sandbox=0&render=1"] [--t0 T --t1 T] [--cues FILE] [--no-audio]
//        [--no-qa | --qa-only] [--keep] [--quiet]
//
// 1. Starts its own static server: python -B -m http.server <free port> --bind 127.0.0.1 --directory <proximity-3d>
//    (never 8080 / 8081 / 8765).
// 2. Writes cues.json (tools/story_cues.mjs; --cues FILE uses a given sheet), then mix.wav (tools/story_audio.py).
// 3. Preflight in ONE headless Chrome (browser lock): reads __px.presentation(); in story mode refuses when
//    __px.story.standin is true unless --allow-standin, and checks that the page's cue sheet equals cues.json;
//    QA frame at every shot midpoint in range -> DIR/<shot>.jpg + contact.jpg (default %TEMP%/px3d/story-qa):
//    footer #px-footer visible with both honesty lines (DOM + pixels), no visible STAND-IN chip (unless allowed).
// 4. node tools/capture.mjs "<page>" --t0 T0 --t1 T1 --fps --w --h --js "__px.setPresentationTime(t)" --mp4 <tmp>
//    (~0.15-0.3 s per frame: the full 208 s = 6240 frames take ~15-30 min; run it in the background).
// 5. Mux: ffmpeg -i video -ss T0 -t (T1-T0) -i mix.wav -c:v copy -c:a aac -b:a 192k -shortest (+ colour tags
//    BT.601 matrix / BT.709 primaries, as capture.mjs encodes them).
// 6. A full story film also gets its Thai subtitles as a sidecar <film>.th.srt (tools/story_srt.mjs).
// 7. Stops the server, deletes the intermediates; a full-film render into out/story/ keeps only the newest mp4 there.
//    A partial render (not S01..S24) without --out goes to %TEMP%/px3d/story-partial-<from>-<to>.mp4.
// --page / --t0 / --t1 / --cues allow a test on another presentation (e.g. "index.html?present=1&warm=0&sandbox=0").
// --qa-only stops after the preflight (QA frames + contact sheet, shot list printed; no audio, no capture).
// Exit: 0 ok, 1 error, 2 usage, 3 page errors, 5 refused (stand-in data), 6 QA failed.

import { spawn, spawnSync } from 'node:child_process';
import { existsSync, mkdirSync, readFileSync, readdirSync, rmSync, renameSync, statSync, writeFileSync } from 'node:fs';
import http from 'node:http';
import net from 'node:net';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { launch, withLock, parseArgs, PX_TMP } from './cdp.mjs';

const ROOT = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..');
const OUT_DIR = path.join(ROOT, 'out', 'story');
const BLOCKED_PORTS = new Set([8080, 8081, 8765]);
const a = parseArgs(process.argv.slice(2), ['allow-standin', 'no-audio', 'no-qa', 'qa-only', 'keep', 'quiet', 'help']);
if (a.help) {
  console.error(readFileSync(new URL(import.meta.url)).toString().split('\n').filter((l) => l.startsWith('//')).map((l) => l.slice(3)).join('\n'));
  process.exit(2);
}
const W = +a.w || 1920, H = +a.h || 1080, FPS = +a.fps || 30;
// render=1: the story layer hides presenter-only bits (progress bar) in the captured picture
const PAGE = a.page || 'index.html?present=story&warm=0&sandbox=0&render=1';
const STORY = /[?&]present=story(&|$)/.test(PAGE);
const log = (m) => console.error('[render_story] ' + m);
const wait = (ms) => new Promise((r) => setTimeout(r, ms));

class Exit extends Error { constructor(code, msg) { super(msg); this.code = code; } }

/** a free 127.0.0.1 port that is not one of the hub / sandbox ports */
async function freePort() {
  for (let k = 0; k < 20; k++) {
    const p = await new Promise((resolve, reject) => {
      const s = net.createServer();
      s.once('error', reject);
      s.listen(0, '127.0.0.1', () => { const { port } = s.address(); s.close(() => resolve(port)); });
    });
    if (!BLOCKED_PORTS.has(p)) return p;
  }
  throw new Error('no free port');
}

/** GET -> { status, type } (body drained); null on a connection error */
function head(url) {
  return new Promise((resolve) => {
    const req = http.get(url, { timeout: 1500 }, (res) => {
      res.resume();
      res.on('end', () => resolve({ status: res.statusCode, type: res.headers['content-type'] || '' }));
    });
    req.on('timeout', () => { req.destroy(); resolve(null); });
    req.on('error', () => resolve(null));
  });
}

/** own static server for the page; resolves { url, stop() } once index.html answers */
async function startServer() {
  const port = await freePort();
  const proc = spawn('python', ['-B', '-m', 'http.server', String(port), '--bind', '127.0.0.1', '--directory', ROOT],
    { stdio: ['ignore', 'ignore', 'ignore'], windowsHide: true });
  let exited = null;
  proc.on('exit', (c) => { exited = c; });
  const base = `http://127.0.0.1:${port}/`;
  const t0 = Date.now();
  for (;;) {
    if (exited !== null) throw new Error(`http.server exited (${exited}) on port ${port}`);
    const r = await head(base + 'index.html');
    if (r && r.status === 200) {
      const js = await head(base + 'src/main.js');
      const ct = (js && js.type) || '';
      if (!/javascript/i.test(ct)) log(`warning: src/main.js is served as "${ct}" (module scripts need a JavaScript MIME type)`);
      break;
    }
    if (Date.now() - t0 > 15000) { proc.kill(); throw new Error('http.server did not answer in 15 s'); }
    await wait(150);
  }
  const stop = () => {
    if (exited !== null) return;
    try { proc.kill(); } catch {}
    try { spawnSync('taskkill', ['/PID', String(proc.pid), '/T', '/F'], { stdio: 'ignore' }); } catch {}
  };
  return { base, port, stop };
}

function run(cmd, args, { quiet = false } = {}) {
  return new Promise((resolve, reject) => {
    const p = spawn(cmd, args, { stdio: ['ignore', 'pipe', quiet ? 'pipe' : 'inherit'], windowsHide: true, cwd: ROOT });
    let out = '', err = '';
    p.stdout.on('data', (d) => { out += d; });
    if (quiet) p.stderr.on('data', (d) => { err += d; });
    p.on('error', reject);
    p.on('close', (c) => resolve({ code: c, out, err }));
  });
}

const sameCues = (x, y) => {
  const norm = (d) => JSON.stringify({
    cues: (d.cues || []).map((c) => [Math.round(c.T * 1000), c.id, c.side, c.gain_db]),
    beds: (d.beds || []).map((b) => [Math.round(b.T0 * 1000), Math.round(b.T1 * 1000), b.id, b.side, b.gain_db]),
  });
  return norm(x) === norm(y);
};

/** footer strip pixels of a QA frame: max / mean luma of the bottom 26 px (white text on a dark bar) */
function stripStats(jpg) {
  const r = spawnSync('ffmpeg', ['-hide_banner', '-i', jpg, '-vf', `crop=iw:26:0:ih-26,signalstats,metadata=print:file=-`, '-f', 'null', '-'],
    { encoding: 'utf8' });
  const g = (k) => { const m = (r.stdout || '').match(new RegExp(`lavfi\\.signalstats\\.${k}=([\\d.]+)`)); return m ? +m[1] : null; };
  return { ymax: g('YMAX'), yavg: g('YAVG') };
}

/** preflight: shots, stand-in flag, page cue sheet, QA frames (one browser) */
async function preflight(url, { qaDir, cuesDoc, range }) {
  return withLock('browser', async () => {
    const { page, close } = await launch({ w: W, h: H, quiet: true });
    try {
      await page.goto(url, 60000);
      const ms = await page.waitReady(90000);
      log(`page ready in ${ms} ms, WebGL: ${await page.glRenderer()}`);
      const pres = await page.evaluate('window.__px.presentation()', { awaitPromise: false });
      if (!pres || !pres.shots || !pres.shots.length) throw new Error('__px.presentation() has no shots');
      let standin = false, pageCues = null;
      if (STORY) {
        const st = await page.evaluate(`(() => { const s = window.__px.story; if (!s) return null;
          const v = (x) => (typeof x === 'function' ? x() : x);
          return { standin: !!v(s.standin), cues: s.cues ? v(s.cues) : null }; })()`, { awaitPromise: false });
        if (!st) throw new Error('__px.story is missing: ?present=story is not wired in this build');
        if (pres.shots.length !== 24 || pres.shots[0].id !== 'S01' || pres.shots[23].id !== 'S24') {
          throw new Error(`?present=story shows ${pres.shots.length} shots (${pres.shots.slice(0, 3).map((s) => s.id).join(', ')}...), expected S01..S24`);
        }
        standin = st.standin;
        pageCues = st.cues;
        if (standin && !a['allow-standin']) throw new Exit(5, 'the page plays STAND-IN data (__px.story.standin): refused. Pass --allow-standin for a review render.');
      }
      // range
      const starts = [];
      let acc = 0;
      for (const s of pres.shots) { starts.push(acc); acc += s.dur; }
      const dur = acc;
      const idx = (id) => { const i = pres.shots.findIndex((s) => s.id === id); if (i < 0) throw new Exit(2, `no shot ${id}`); return i; };
      let T0, T1, from = null, to = null;
      if (range.t0 !== undefined || range.t1 !== undefined) {
        T0 = Math.max(0, +range.t0 || 0); T1 = Math.min(dur, range.t1 !== undefined ? +range.t1 : dur);
      } else {
        const i0 = range.from ? idx(range.from) : 0, i1 = range.to ? idx(range.to) : pres.shots.length - 1;
        if (i1 < i0) throw new Exit(2, `--to ${range.to} is before --from ${range.from}`);
        from = pres.shots[i0].id; to = pres.shots[i1].id;
        T0 = starts[i0]; T1 = starts[i1] + pres.shots[i1].dur;
      }
      if (!(T1 > T0)) throw new Exit(2, `empty range ${T0}..${T1}`);
      // QA frames
      const qa = [];
      if (qaDir) {
        mkdirSync(qaDir, { recursive: true });
        for (const f of readdirSync(qaDir)) if (/^\d\d_.*\.jpg$|^contact\.jpg$/.test(f)) rmSync(path.join(qaDir, f), { force: true });
        let k = 0;
        pres.shots.forEach((s, i) => {
          const a0 = starts[i], a1 = a0 + s.dur;
          if (a1 <= T0 + 1e-6 || a0 >= T1 - 1e-6) return;
          const lo = Math.max(a0, T0), hi = Math.min(a1, T1);
          qa.push({ id: s.id, T: +((lo + hi) / 2).toFixed(3), n: ++k });
        });
        for (const q of qa) {
          await page.evaluate(`window.__px.setPresentationTime(${q.T})`);
          await page.waitFrames(3);
          q.dom = await page.evaluate(`(() => {
            const f = document.getElementById('px-footer');
            const out = { footer: false, why: 'no #px-footer', standinChip: false };
            if (f) {
              const cs = getComputedStyle(f), rc = f.getBoundingClientRect();
              const txt = f.innerText || '';
              const lines = /Simulation only\\. Not safety-certified\\./.test(txt) && /comes from the proxsim Python simulator/.test(txt);
              const vis = cs.display !== 'none' && cs.visibility !== 'hidden' && +cs.opacity >= 0.9
                && rc.width >= innerWidth * 0.9 && rc.height >= 12 && rc.top >= 0 && rc.bottom <= innerHeight + 1;
              const z = parseInt(cs.zIndex, 10);
              out.footer = vis && lines && z >= 50;
              out.why = !vis ? 'hidden or off-screen' : !lines ? 'honesty lines missing' : z < 50 ? 'z-index ' + cs.zIndex : '';
            }
            const chip = document.getElementById('px-story-standin');
            if (chip) { const cs = getComputedStyle(chip), rc = chip.getBoundingClientRect();
              out.standinChip = cs.display !== 'none' && cs.visibility !== 'hidden' && +cs.opacity > 0.05 && rc.width > 0 && rc.height > 0; }
            return out; })()`, { awaitPromise: false });
          const img = await page.screenshot({ format: 'jpeg', quality: 85 });
          q.file = path.join(qaDir, `${String(q.n).padStart(2, '0')}_${q.id}_${q.T.toFixed(2)}.jpg`);
          writeFileSync(q.file, img);
        }
      }
      if (page.errors.length) throw new Exit(3, 'page errors: ' + page.errors.slice(0, 3).join(' | '));
      return { pres, dur, T0, T1, from, to, standin, pageCues, qa, consoleErrors: page.consoleErrors.slice() };
    } finally {
      await close();
    }
  });
}

function contactSheet(qa, qaDir) {
  if (!qa.length) return null;
  const cols = Math.min(6, qa.length), rows = Math.ceil(qa.length / cols);
  const list = path.join(qaDir, 'contact_inputs.txt');
  // concat demuxer with one image per entry; each tile labelled by the file order (names carry shot + T)
  writeFileSync(list, qa.map((q) => `file '${q.file.replace(/\\/g, '/').replace(/'/g, "'\\''")}'\nduration 1`).join('\n') + '\n');
  const out = path.join(qaDir, 'contact.jpg');
  const font = 'C\\:/Windows/Fonts/tahoma.ttf';
  const label = existsSync('C:/Windows/Fonts/tahoma.ttf') ? `,drawtext=fontfile='${font}':text='%{n}':x=8:y=8:fontsize=28:fontcolor=white:box=1:boxcolor=black@0.6` : '';
  const vf = `scale=480:270${label},tile=${cols}x${rows}:padding=4:color=0x202020`;
  let r = spawnSync('ffmpeg', ['-y', '-hide_banner', '-loglevel', 'error', '-f', 'concat', '-safe', '0', '-i', list, '-vf', vf, '-frames:v', '1', '-q:v', '3', out], { encoding: 'utf8' });
  if (r.status !== 0 && label) {
    r = spawnSync('ffmpeg', ['-y', '-hide_banner', '-loglevel', 'error', '-f', 'concat', '-safe', '0', '-i', list, '-vf', `scale=480:270,tile=${cols}x${rows}:padding=4:color=0x202020`, '-frames:v', '1', '-q:v', '3', out], { encoding: 'utf8' });
  }
  rmSync(list, { force: true });
  return r.status === 0 ? out : null;
}

async function main() {
  const work = path.join(PX_TMP, `story-render-${process.pid}`);
  mkdirSync(work, { recursive: true });
  let server = null;
  const cleanup = () => {
    if (server) { server.stop(); server = null; }
    if (!a.keep) rmSync(work, { recursive: true, force: true });
  };
  process.on('SIGINT', () => { cleanup(); process.exit(130); });
  process.on('exit', () => { if (server) server.stop(); if (!a.keep) { try { rmSync(work, { recursive: true, force: true }); } catch {} } });
  const tStart = Date.now();
  try {
    server = await startServer();
    log(`static server ${server.base} (pid-owned, stopped at the end)`);
    // 2. cues + audio
    let cuesFile = null, cuesDoc = null;
    if (!a['no-audio']) {
      if (a.cues) cuesFile = path.resolve(a.cues);
      else {
        cuesFile = path.join(work, 'cues.json');
        const r = await run('node', [path.join(ROOT, 'tools', 'story_cues.mjs'), '--out', cuesFile], { quiet: !!a.quiet });
        if (r.code !== 0) throw new Error('story_cues.mjs failed');
      }
      cuesDoc = JSON.parse(readFileSync(cuesFile, 'utf8'));
      if (STORY && cuesDoc.standin && !a['allow-standin']) {
        throw new Exit(5, `the story data is incomplete (stand-ins for ${(cuesDoc.missing || []).join(', ')}): refused. Pass --allow-standin for a review render.`);
      }
    }
    // 3. preflight (browser)
    const url = server.base + PAGE.replace(/^\/+/, '');
    const qaDir = a['no-qa'] ? null : path.resolve(a.qa || path.join(PX_TMP, 'story-qa'));
    const pf = await preflight(url, { qaDir, cuesDoc, range: { from: a.from, to: a.to, t0: a.t0, t1: a.t1 } });
    log(`range ${pf.from ? pf.from + '..' + pf.to + ' = ' : ''}T ${pf.T0}..${pf.T1} s of ${pf.dur} s (${Math.round((pf.T1 - pf.T0) * FPS)} frames)`);
    if (STORY && cuesDoc && !a.cues) {
      if (Math.abs(cuesDoc.duration - pf.dur) > 1e-6) throw new Error(`cue sheet duration ${cuesDoc.duration} != page ${pf.dur}`);
      if (pf.pageCues && !sameCues(pf.pageCues, cuesDoc)) throw new Error('the page cue sheet (__px.story.cues()) differs from story_cues.mjs: page and node read different data');
      if (!pf.pageCues) log('warning: __px.story.cues is not available: page cue sheet not cross-checked');
    }
    // QA verdict
    let qaFail = [];
    if (qaDir) {
      for (const q of pf.qa) {
        const px = stripStats(q.file);
        q.px = px;
        const pixOk = px.ymax !== null && px.ymax >= 170 && px.yavg !== null && px.yavg <= 120;
        if (!q.dom.footer) qaFail.push(`${q.id} T=${q.T}: footer ${q.dom.why}`);
        else if (!pixOk) qaFail.push(`${q.id} T=${q.T}: footer strip pixels YMAX ${px.ymax} YAVG ${px.yavg}`);
        if (q.dom.standinChip && !a['allow-standin']) qaFail.push(`${q.id} T=${q.T}: STAND-IN chip visible`);
      }
      const sheet = contactSheet(pf.qa, qaDir);
      log(`QA: ${pf.qa.length} frames, footer ok ${pf.qa.filter((q) => q.dom.footer).length}/${pf.qa.length}, stand-in chip on ${pf.qa.filter((q) => q.dom.standinChip).length}` + (sheet ? `, contact sheet ${sheet}` : ''));
      if (pf.consoleErrors.length) log(`page console.error x${pf.consoleErrors.length}: ${pf.consoleErrors.slice(0, 2).join(' | ')}`);
      if (qaFail.length) {
        for (const f of qaFail) log('QA FAIL ' + f);
        throw new Exit(6, 'QA failed: nothing rendered');
      }
    }
    if (a['qa-only']) {
      let acc = 0;
      for (const s of pf.pres.shots) { console.log(`${s.id}\t${acc.toFixed(3)}\t${(acc + s.dur).toFixed(3)}\t${s.scenario || ''}\t${s.label || ''}`); acc += s.dur; }
      return 0;
    }
    // audio mix (only after the preflight passed: no 15 s of synthesis for a refused render)
    let mix = null;
    if (cuesDoc) {
      mix = path.join(work, 'mix.wav');
      const r = await run('python', ['-B', path.join(ROOT, 'tools', 'story_audio.py'), '--cues', cuesFile, '--out', mix], { quiet: !!a.quiet });
      if (r.code !== 0) throw new Error('story_audio.py failed');
      try { const info = JSON.parse(r.out.trim().split('\n').pop()); log(`audio ${info.lufs} LUFS, peak ${info.peak_dbfs} dBFS`); } catch {}
    }
    // 4. capture
    const full = pf.from === pf.pres.shots[0].id && pf.to === pf.pres.shots[pf.pres.shots.length - 1].id;
    let out = a.out ? path.resolve(a.out)
      : (full && STORY ? path.join(OUT_DIR, 'safeflow-story.mp4') : path.join(PX_TMP, `story-partial-${pf.from || pf.T0}-${pf.to || pf.T1}.mp4`));
    if (!full && path.resolve(path.dirname(out)) === path.resolve(OUT_DIR)) log('warning: a partial render in out/story/ (partials belong in scratch / %TEMP%)');
    const video = path.join(work, 'video.mp4');
    const cap = await run('node', [path.join(ROOT, 'tools', 'capture.mjs'), url, '--t0', String(pf.T0), '--t1', String(pf.T1), '--fps', String(FPS),
      '--w', String(W), '--h', String(H), '--js', '__px.setPresentationTime(t)', '--mp4', video, '--crf', String(a.crf || 18)].concat(a.quiet ? ['--quiet'] : []));
    if (cap.code !== 0) throw new Exit(cap.code === 3 ? 3 : 1, `capture.mjs exited ${cap.code}`);
    // 5. mux
    mkdirSync(path.dirname(out), { recursive: true });
    const tmpOut = out.replace(/\.mp4$/i, '') + `.part-${process.pid}.mp4`;
    const tags = ['-bsf:v', 'h264_metadata=colour_primaries=1:transfer_characteristics=1:matrix_coefficients=6:video_full_range_flag=0'];
    const args = ['-y', '-hide_banner', '-loglevel', 'error', '-i', video];
    if (mix) args.push('-ss', String(pf.T0), '-t', String(pf.T1 - pf.T0), '-i', mix, '-map', '0:v:0', '-map', '1:a:0', '-c:v', 'copy', '-c:a', 'aac', '-b:a', '192k', '-shortest');
    else args.push('-map', '0:v:0', '-c:v', 'copy');
    args.push(...tags, '-movflags', '+faststart', tmpOut);
    const m = spawnSync('ffmpeg', args, { encoding: 'utf8' });
    if (m.status !== 0) throw new Error('ffmpeg mux failed: ' + (m.stderr || '').slice(-500));
    renameSync(tmpOut, out);
    // Thai subtitles as a sidecar next to a full story film (the picture is unchanged)
    if (full && STORY) {
      const srt = out.replace(/\.mp4$/i, '') + '.th.srt';
      const r = await run('node', [path.join(ROOT, 'tools', 'story_srt.mjs'), '--out', srt], { quiet: !!a.quiet });
      log(r.code === 0 ? `Thai subtitles: ${srt}` : 'warning: story_srt.mjs failed (no .srt)');
    }
    // keep only the newest full-film mp4 in out/story/ (a partial render never deletes the film)
    if (full && STORY && path.resolve(path.dirname(out)) === path.resolve(OUT_DIR)) {
      for (const f of readdirSync(OUT_DIR)) if (/\.(mp4|th\.srt)$/i.test(f) && path.join(OUT_DIR, f) !== out && path.join(OUT_DIR, f) !== out.replace(/\.mp4$/i, '') + '.th.srt') rmSync(path.join(OUT_DIR, f), { force: true });
    }
    const pr = spawnSync('ffprobe', ['-v', 'error', '-show_entries', 'format=duration:stream=codec_type,width,height,r_frame_rate', '-of', 'compact', out], { encoding: 'utf8' });
    log(`done in ${((Date.now() - tStart) / 1000).toFixed(0)} s: ${out} (${(statSync(out).size / 1e6).toFixed(1)} MB)\n${(pr.stdout || '').trim()}`);
    console.log(out);
    return 0;
  } finally {
    cleanup();
  }
}

main().then((c) => process.exit(c || 0)).catch((e) => {
  log(e instanceof Exit ? e.message : (e.stack || e.message));
  process.exit(e instanceof Exit ? e.code : 1);
});
