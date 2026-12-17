// test_story_director.mjs - checks of the ?present=story Director (BUILD-SPEC sections 4 and 10).
//
//   node tools/test_story_director.mjs                 pure (node only): shot list, timing segments,
//                                                      invert round trip, cue sheet, stand-in path,
//                                                      no literal story data key in the director code
//   node tools/test_story_director.mjs --page [--baseline <json>] [--frames <dir>]
//        (default baseline: tools/baseline_present.json; the page check FAILS when it is missing)
//        + one headless Chrome on an own static server (free port, stopped after): 24 shots / 208 s,
//          same picture state for the same T (10 values, two orders), &shot= deep link, the grade
//          reset on stop, ?present=1 (9 shots) and ?present=farm (13 shots) unchanged (compared with
//          --baseline when given), no page error and no console.error.
//          --frames <dir>: a JPEG of 12 story times into <dir> (keep it outside the project).
//
// Exit code 0 when every check passes.

import { readFileSync, existsSync, readdirSync, mkdirSync, writeFileSync } from 'node:fs';
import path from 'node:path';
import vm from 'node:vm';
import net from 'node:net';
import { spawn } from 'node:child_process';
import { fileURLToPath, pathToFileURL } from 'node:url';

const ROOT = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..');
const imp = (rel) => import(pathToFileURL(path.join(ROOT, rel)).href);
const argv = process.argv.slice(2);
const flag = (k) => argv.includes(k);
const opt = (k) => { const i = argv.indexOf(k); return i >= 0 ? argv[i + 1] : null; };

let fails = 0, passes = 0;
function ok(cond, msg, extra) {
  if (cond) { passes++; return true; }
  fails++;
  console.error('FAIL ' + msg + (extra !== undefined ? ' ' + JSON.stringify(extra).slice(0, 400) : ''));
  return false;
}
const near = (a, b, e = 1e-6) => Math.abs(a - b) <= e;

// ------------------------------------------------------------------ pure

const SK = (n) => ['story', n].join('_');
const DURS = [6, 6, 10, 11, 6, 10, 11, 7, 5, 8, 10, 13, 8, 14, 7, 8, 9, 9, 12, 6, 8, 10, 7, 7];
const CUE_IDS = new Set(['amb_site', 'pulse_synth', 'whoosh', 'heartbeat', 'thud_fall', 'lp_sweep', 'engine_backhoe', 'rewind',
  'buzz_warning', 'buzz_danger', 'music_rise', 'click_ok', 'engine_rpm_down', 'hyd_brake', 'beep_countdown', 'beep_help',
  'buzz_help', 'footsteps_run', 'music_resolve', 'ping_anchor', 'tick_map', 'pad_warm', 'engine_crane', 'beeper_machine',
  'buzz_proximity', 'impact', 'chime']);

function loadData(ctx, file) { vm.runInContext(readFileSync(file, 'utf8'), ctx); }

/** a minimal app for story/standin.js: { data } with the given data files loaded */
function fakeApp(files) {
  const ctx = { window: {} };
  vm.createContext(ctx);
  for (const f of files) if (existsSync(f)) loadData(ctx, f);
  return { data: ctx.window.PX_DATA || {} };
}

async function pure() {
  const T = await imp('src/story/timing.js');
  const SI = await imp('src/story/standin.js');
  // shot list
  ok(T.SHOTS.length === 24, 'SHOTS has 24 shots', T.SHOTS.length);
  ok(T.SHOTS.every((s, i) => s.id === `S${String(i + 1).padStart(2, '0')}`), 'shot ids S01..S24');
  ok(T.SHOTS.every((s, i) => s.dur === DURS[i]), 'shot durations as the storyboard', T.SHOTS.map((s) => s.dur));
  ok(T.TOTAL === 208, 'total 208 s', T.TOTAL);

  const base = [path.join(ROOT, 'data/construction_site.js'), path.join(ROOT, 'data/jos3_curve.js')];
  const storyDir = path.join(ROOT, 'data/story');
  const storyFiles = existsSync(storyDir) ? readdirSync(storyDir).filter((f) => f.endsWith('.js')).map((f) => path.join(storyDir, f)) : [];
  const variants = [['stand-in', fakeApp(base)]];
  if (storyFiles.length) variants.push(['data/story', fakeApp([...base, ...storyFiles])]);

  for (const [name, app] of variants) {
    const inp = SI.storyInputs(app);
    if (name === 'stand-in') {
      ok(inp.standin === true, `[${name}] stand-in flag set`);
      ok(inp.runs.R3n.standin && inp.runs.R3n.key === 'construction_site', `[${name}] R3n falls back to construction_site`, inp.runs.R3n.key);
      ok(inp.runs.R4.story && inp.runs.R4.story.hero && inp.runs.R4.story.hero.name === 'Min', `[${name}] stand-in hero`);
      ok(Array.isArray(inp.runs.R4.story.band_events) && inp.runs.R4.story.band_events.length > 0, `[${name}] stand-in band_events`);
      ok(inp.missing.includes(SK('fall')) && inp.missing.includes(SK('shifts')), `[${name}] missing lists the story keys`, inp.missing);
      ok(inp.aggStandin && inp.agg && inp.agg.standin === true, `[${name}] stand-in story_shifts`);
    } else {
      for (const role of ['R2', 'R3n', 'R3', 'R4']) {
        const want = SI.RUN_KEYS[role];
        if (app.data[want]) ok(inp.runs[role].real && !inp.runs[role].standin && inp.runs[role].key === want, `[${name}] ${role} uses ${want}`);
      }
      if (inp.runs.R4.real) ok(inp.S.fall && inp.S.fall.standin === false, `[${name}] R4 story meta from proxsim`);
    }
    const timing = T.storyTiming(inp.S);
    const k = T.storyTimes(inp.S);
    ok(timing.length === 24 && near(timing.reduce((a, s) => a + s.dur, 0), 208), `[${name}] timing 24 shots / 208 s`);
    let T0 = 0;
    for (const s of timing) {
      ok(near(s.T0, T0), `[${name}] ${s.id} T0 cumulative`, [s.T0, T0]);
      T0 += s.dur;
      const g = s.segs;
      ok(g.length > 0 && near(g[0].x0, 0) && near(g[g.length - 1].x1, s.dur), `[${name}] ${s.id} segments cover 0..dur`, g);
      for (let q = 1; q < g.length; q++) ok(near(g[q].x0, g[q - 1].x1), `[${name}] ${s.id} segments contiguous`);
      for (const q of g) ok(Number.isFinite(q.t0) && Number.isFinite(q.t1) && q.t0 >= -1e-9 && q.t1 >= -1e-9, `[${name}] ${s.id} sim times finite, >= 0`, q);
      // sim time along the shot: monotonic except the S05 rewind; holds constant
      let prev = null;
      for (let i = 0; i <= 200; i++) {
        const x = (s.dur * i) / 200;
        const t = T.simAt(s, x);
        if (prev != null && !(s.id === 'S05' && x <= g[0].x1 + 1e-9)) {
          if (!ok(t >= prev - 1e-9, `[${name}] ${s.id} sim time monotonic`, [x, prev, t])) break;
        }
        prev = t;
      }
      for (const q of g) if (q.t0 === q.t1) ok(near(T.simAt(s, (q.x0 + q.x1) / 2), q.t0), `[${name}] ${s.id} hold segment holds`);
      // invert round trip on every moving segment
      for (const q of g) {
        if (q.t0 === q.t1) continue;
        for (let i = 0; i <= 20; i++) {
          const x = q.x0 + ((q.x1 - q.x0) * i) / 20;
          const t = T.simAt(s, x);
          const xi = T.invert(s, t);
          if (!ok(xi != null && near(T.simAt(s, xi), t, 1e-5), `[${name}] ${s.id} invert round trip`, [x, t, xi])) break;
        }
      }
    }
    // key beats land inside their shots
    const by = Object.fromEntries(timing.map((s) => [s.id, s]));
    ok(T.invert(by.S06, k.tW) != null, `[${name}] S06 shows t_warning`);
    ok(T.invert(by.S07, k.tD) != null, `[${name}] S07 shows t_danger`);
    ok(T.invert(by.S10, k.tStop) != null, `[${name}] S10 shows the machine stop`, [k.F, k.tStop]);
    ok(T.invert(by.S12, k.A1) != null, `[${name}] S12 shows the first helper arriving`, [k.H, k.A1]);
    ok(T.invert(by.S19, k.E1) != null, `[${name}] S19 shows E1`);
    // cue sheet
    const cues = T.storyCues(timing, inp.S);
    ok(cues.v === 1 && near(cues.duration, 208), `[${name}] cue sheet header`);
    ok(cues.cues.length > 20 && cues.beds.length > 5, `[${name}] cue sheet has cues and beds`, [cues.cues.length, cues.beds.length]);
    for (const c of cues.cues) {
      if (!ok(CUE_IDS.has(c.id) && c.T >= 0 && c.T <= 208 && ['L', 'R', 'C'].includes(c.side) && Number.isFinite(c.gain_db) && /^S\d\d$/.test(c.shot), `[${name}] cue valid`, c)) break;
    }
    for (let i = 1; i < cues.cues.length; i++) if (!ok(cues.cues[i].T >= cues.cues[i - 1].T, `[${name}] cues sorted`)) break;
    for (const b of cues.beds) if (!ok(CUE_IDS.has(b.id) && b.T0 >= 0 && b.T1 <= 208 + 1e-9 && b.T1 > b.T0, `[${name}] bed valid`, b)) break;
    const warn = cues.cues.find((c) => c.id === 'buzz_warning' && c.shot === 'S06');
    ok(warn && near(T.simAt(by.S06, warn.T - by.S06.T0), k.tW, 2e-3), `[${name}] S06 warning buzz on t_warning`, warn);
    const imp_ = cues.cues.find((c) => c.id === 'impact');
    ok(imp_ && imp_.shot === 'S19' && imp_.side === 'L', `[${name}] impact cue on the WITHOUT side of S19`, imp_);
  }

  // no literal story data key in the director lane (the dist must not carry one)
  const lane = ['src/director.js', 'src/story/timing.js', 'src/story/standin.js', 'src/story/bundle.js', 'src/story/split.js',
    'src/story/director-story.js', 'src/story/cards.js', 'src/story/caption.js', 'src/story/style.js'];
  for (const f of lane) {
    const txt = readFileSync(path.join(ROOT, f), 'utf8');
    // code only: esbuild drops the comments
    const code = txt.replace(/\/\*[\s\S]*?\*\//g, '').replace(/(^|[^:'"`\\])\/\/.*$/gm, '$1');
    ok(!/story_(noband|rest|fall|map16|shifts|manifest)/.test(code), `${f}: no literal story data key`, (code.match(/.*story_(noband|rest|fall|map16|shifts|manifest).*/) || [])[0]);
  }
  // the hero name: only in the stand-in table (and the data)
  for (const f of lane.filter((x) => x !== 'src/story/standin.js')) ok(!/\bMin\b(?! clearance)/.test(readFileSync(path.join(ROOT, f), 'utf8')), `${f}: no hero name literal`);
}

// ------------------------------------------------------------------ page

const freePort = () => new Promise((r) => { const s = net.createServer(); s.listen(0, '127.0.0.1', () => { const p = s.address().port; s.close(() => r(p)); }); });

async function readyLoop(page, timeoutMs = 180000) {
  const t0 = Date.now();
  for (;;) {
    const bad = page.errors.filter((e) => !/data\/story\//.test(e));
    if (bad.length) throw new Error('page error before ready: ' + bad[0]);
    if (await page.evaluate('!!(window.__px && window.__px.ready)', { awaitPromise: false })) return Date.now() - t0;
    if (Date.now() - t0 > timeoutMs) throw new Error('timeout waiting for __px.ready');
    await new Promise((r) => setTimeout(r, 150));
  }
}

const SAMPLE_JS = (T) => `(() => { const r = window.__px.present(${T}); const s = window.__px.state(); const cap = document.querySelector('.hud-caption');
  return JSON.stringify({ r, key: s && s.key, compare: s && s.compare, t: s && s.t,
    v: s && s.vehicles.map((q) => [q.id, +q.x.toFixed(4), +q.y.toFixed(4), q.cmd]),
    w: s && s.workers.map((q) => [q.id, +q.x.toFixed(4), +q.y.toFixed(4), q.alert]),
    cap: cap && cap.classList.contains('on') ? cap.textContent : null }); })()`;

const STORY_JS = (T) => `(() => { const px = window.__px, app = px.app; const r = px.present(${T});
  // innerText: only what is shown (hidden overlay boxes keep the text of an earlier shot)
  const q = (sel) => { const e = document.querySelector(sel); return e ? e.innerText : null; };
  const op = (sel) => { const e = document.querySelector(sel); return e ? e.style.opacity : null; };
  const vs = app.views.map((v) => { const st = v.timeline.sample(Math.min(app.playback.t, v.tMax)); return [v.key,
    st.workers.map((w) => [+w.x.toFixed(4), +w.y.toFixed(4), w.alert, w.alertCmd]), st.vehicles.map((x) => [+x.x.toFixed(4), +x.y.toFixed(4), x.cmd])]; });
  const cam = app.camera ? [app.camera.position.x, app.camera.position.y, app.camera.position.z, app.camera.fov].map((x) => +(+x).toFixed(4)) : null;
  return JSON.stringify({ r, t: +app.playback.t.toFixed(6), views: vs, cam, grade: app.post && app.post.grade,
    cap: q('#px-story-ui .sty-cap'), capO: op('#px-story-ui .sty-cap'), ui: q('#px-story-ui'), fade: op('#px-story-fade'),
    ov: q('#px-story-ov'), standin: !!document.querySelector('#px-story-standin') && document.querySelector('#px-story-standin').style.display !== 'none' }); })()`;

async function pageChecks() {
  const { launch, withLock } = await imp('tools/cdp.mjs');
  const bFile = opt('--baseline') || path.join(ROOT, 'tools', 'baseline_present.json');
  ok(existsSync(bFile), `page: baseline ${path.relative(ROOT, bFile)} exists (?present=1 / ?present=farm unchanged check)`);
  const baseline = existsSync(bFile) ? JSON.parse(readFileSync(bFile, 'utf8')) : null;
  const framesDir = opt('--frames');
  const port = await freePort();
  const srv = spawn('python', ['-B', '-m', 'http.server', String(port), '--bind', '127.0.0.1', '--directory', ROOT], { stdio: 'ignore', windowsHide: true });
  await new Promise((r) => setTimeout(r, 1200));
  const url = (q) => `http://127.0.0.1:${port}/index.html?${q}`;
  try {
    await withLock('browser', async () => {
      const { page, close } = await launch({ w: 1280, h: 720, quiet: true });
      try {
        // ---- story
        await page.goto(url('present=story&warm=0'), 120000);
        await readyLoop(page);
        await page.waitFrames(3);
        const P = JSON.parse(await page.evaluate('JSON.stringify(window.__px.presentation())'));
        ok(P.shots.length === 24, 'page: 24 story shots', P.shots.length);
        ok(near(P.duration, 208), 'page: story 208 s', P.duration);
        ok(P.shots.every((s, i) => s.id === `S${String(i + 1).padStart(2, '0')}` && s.label === ''), 'page: shot ids, step chip label empty');
        const st = JSON.parse(await page.evaluate('JSON.stringify({ t: window.__px.story.timing().length, c: window.__px.story.cues().cues.length, s: window.__px.story.shots().length, standin: window.__px.story.standin, missing: window.__px.story.missing, bundle: window.PX_STORY_BUNDLE })'));
        ok(st.t === 24 && st.s === 24 && st.c > 20, 'page: __px.story timing / cues / shots', st);
        console.log(`  story bundle: loaded ${st.bundle ? st.bundle.loaded.length : 0}, missing [${st.bundle ? st.bundle.missing.join(', ') : '?'}], modules ${JSON.stringify(st.bundle && st.bundle.modules)}, stand-in ${st.standin} [${(st.missing || []).join(', ')}]`);
        // determinism: same T -> same state, whatever came before
        const Ts = [0.4, 13.5, 26.0, 37.2, 52.5, 61.0, 74.9, 95.0, 165.0, 205.5];
        const A = {}, B = {};
        for (const t of Ts) A[t] = await page.evaluate(STORY_JS(t));
        for (const t of [...Ts].reverse()) B[t] = await page.evaluate(STORY_JS(t));
        const diffKeys = (x, y) => { const a = JSON.parse(x), b = JSON.parse(y); return Object.keys(a).filter((k) => JSON.stringify(a[k]) !== JSON.stringify(b[k])).map((k) => [k, JSON.stringify(a[k]).slice(0, 160), JSON.stringify(b[k]).slice(0, 160)]); };
        for (const t of Ts) ok(A[t] === B[t], `page: story T=${t} deterministic`, A[t] === B[t] ? null : diffKeys(A[t], B[t]));
        const at = (t) => JSON.parse(A[t]);
        ok(at(0.4).r.id === 'S01' && at(205.5).r.id === 'S24', 'page: S01 / S24 at the ends');
        ok(at(37.2).r.id === 'S05' && at(37.2).views.length === 2 && at(37.2).grade.splitX === 0.5 && at(37.2).grade.satL === 0, 'page: split shot grade (S05)', at(37.2).grade);
        ok(at(13.5).r.id === 'S03' && at(13.5).views.length === 1 && at(13.5).grade.splitX === -1, 'page: single shot grade (S03)', at(13.5).grade);
        ok(at(0.4).cap === null || at(0.4).cap === '', 'page: no caption on the title');
        ok(at(26.0).r.id === 'S04' && /Nobody is told/.test(at(26.0).cap || ''), 'page: S04 caption', at(26.0).cap);
        ok(at(95.0).r.id === 'S12' && /HELP/.test(at(95.0).cap || ''), 'page: S12 caption', at(95.0).cap);
        ok(/Simulation only/.test(await page.evaluate("document.getElementById('px-footer') ? document.getElementById('px-footer').textContent : ''")), 'page: footer truth visible text');
        if (framesDir) {
          mkdirSync(framesDir, { recursive: true });
          for (const t of [3, 9, 16, 26, 33, 40, 50, 62, 70, 80, 92, 100, 111, 120, 130, 140, 148, 162, 173, 182, 190, 197, 205]) {
            await page.evaluate(`window.__px.present(${t})`);
            await page.waitFrames(2);
            writeFileSync(path.join(framesDir, `story-T${String(t).padStart(3, '0')}.jpg`), await page.screenshot({ format: 'jpeg', quality: 80 }));
          }
          console.log('  frames ->', framesDir);
        }
        // stop resets the grade and removes the story layer
        const stop = JSON.parse(await page.evaluate(`(() => { window.__px.stopPresentation(); const g = window.__px.app.post.grade;
          return JSON.stringify({ g, ui: !!document.getElementById('px-story-ui'), body: document.body.classList.contains('px-story') }); })()`));
        ok(stop.g.sat === 1 && stop.g.splitX === -1 && stop.g.satL === 1 && !stop.ui && !stop.body, 'page: stop resets grade + story layer', stop);
        const errs = page.errors.filter((e) => !/data\/story\//.test(e));
        ok(errs.length === 0, 'page: story no page errors', errs);
        ok(page.consoleErrors.length === 0, 'page: story no console.error', page.consoleErrors);
        // deep link
        page.errors.length = 0; page.consoleErrors.length = 0;
        await page.goto(url('present=story&shot=S06&warm=0'), 120000);
        await readyLoop(page);
        await page.waitFrames(3);
        const dl = JSON.parse(await page.evaluate('JSON.stringify({ i: window.__px.app.director.i, id: window.__px.app.director.shots[window.__px.app.director.i].id, T: window.__px.app.director.T })'));
        ok(dl.id === 'S06', 'page: &shot=S06 deep link', dl);
        ok(page.consoleErrors.length === 0, 'page: deep link no console.error', page.consoleErrors);
        // ---- the classic storyboards
        for (const mode of ['1', 'farm']) {
          page.errors.length = 0; page.consoleErrors.length = 0;
          await page.goto(url(`present=${mode}&warm=0`), 120000);
          await page.waitReady(120000);
          await page.waitFrames(3);
          const PP = JSON.parse(await page.evaluate('JSON.stringify(window.__px.presentation())'));
          ok(PP.shots.length === (mode === '1' ? 9 : 13), `page: ?present=${mode} shot count`, PP.shots.length);
          const TT = [0.5, 3, 7.3, 12, 20, 33, 41, 50, 58, PP.duration - 0.5];
          const samples = [];
          for (const t of TT) samples.push(JSON.parse(await page.evaluate(SAMPLE_JS(t))));
          if (baseline && baseline.modes[mode]) {
            const bm = baseline.modes[mode];
            ok(JSON.stringify(PP) === JSON.stringify(bm.presentation), `page: ?present=${mode} shot list = baseline`);
            ok(JSON.stringify(samples) === JSON.stringify(bm.samples), `page: ?present=${mode} samples = baseline`,
              samples.map((s, i) => (JSON.stringify(s) === JSON.stringify(bm.samples[i]) ? '=' : i)).join(''));
          }
          ok(page.errors.length === 0 && page.consoleErrors.length === 0, `page: ?present=${mode} no errors`, [page.errors, page.consoleErrors]);
          console.log(`  ?present=${mode}: ${PP.shots.length} shots ${PP.duration.toFixed(2)} s`);
        }
      } finally { await close(); }
    });
  } finally { srv.kill(); }
}

await pure();
console.log(`pure: ${passes} passed, ${fails} failed`);
if (flag('--page')) {
  const p0 = passes, f0 = fails;
  try { await pageChecks(); } catch (e) { ok(false, 'page run: ' + (e && e.message)); }
  console.log(`page: ${passes - p0} passed, ${fails - f0} failed`);
}
console.log(fails ? `FAILED (${fails})` : `OK (${passes} checks)`);
process.exit(fails ? 1 : 0);
