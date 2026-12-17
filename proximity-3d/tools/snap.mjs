// snap.mjs - deterministic screenshots of a proximity-3d page with headless Chrome (CDP, no npm).
//
//   node tools/snap.mjs <page> [--shots shots.json | --shots '<json>'] [--out DIR]
//        [--w 1920] [--h 1080] [--angle d3d11|swiftshader] [--timeout 60000] [--frames 3]
//        [--ready "<js expr>"] [--eval "<js run once after ready>"] [--quiet] [--strict]
//
// <page>: a file path (dist/proxsim-3d.html?scenario=crossing) or a URL (http://127.0.0.1:8765/index.html).
// Shots: JSON list of { "name": "crossing-12s", "t": 12.5, "cam": "chase", "js": "...", "frames": 3,
//   "waitMs": 0 }. Per shot: setTime(t) -> setCam(cam) -> js -> wait `frames` animation frames
//   (+ waitMs) -> PNG <out>/<name>.png. No --shots = one shot "snap" of the page as loaded.
// The page must set window.__px.ready = true when it can render (override with --ready).
// Exit codes: 0 ok; 2 usage; 3 page errors (uncaught exception / failed load; --strict also
// counts console.error); 4 not ready in time; 1 other failure.
// Output: one line per PNG path; console errors from the page go to stderr.
// One browser at a time machine-wide (lock $TEMP/px3d/browser.lock).

import { mkdirSync, readFileSync, writeFileSync, existsSync } from 'node:fs';
import path from 'node:path';
import { launch, withLock, toUrl, parseArgs, applyShot, PX_TMP } from './cdp.mjs';

const a = parseArgs(process.argv.slice(2), ['quiet', 'strict', 'help']);
if (a.help || !a._[0]) {
  console.error(readFileSync(new URL(import.meta.url)).toString().split('\n').filter((l) => l.startsWith('//')).map((l) => l.slice(3)).join('\n'));
  process.exit(2);
}
const url = toUrl(a._[0]);
const outDir = path.resolve(a.out || path.join(PX_TMP, 'snap'));
let shots = [{ name: 'snap' }];
if (a.shots) {
  const src = existsSync(a.shots) ? readFileSync(a.shots, 'utf8') : a.shots;
  shots = JSON.parse(src);
  if (!Array.isArray(shots)) shots = [shots];
}
const timeout = +a.timeout || 60000;
const defaultFrames = a.frames !== undefined ? +a.frames : 3;

let code = 0;
try {
  await withLock('browser', async () => {
    const { page, close } = await launch({ w: a.w, h: a.h, angle: a.angle, quiet: a.quiet });
    try {
      mkdirSync(outDir, { recursive: true });
      await page.goto(url, Math.max(timeout, 60000)); // --timeout is for readiness
      try {
        const ms = await page.waitReady(timeout, a.ready);
        if (!a.quiet) console.error(`[snap] ready in ${ms} ms, WebGL: ${await page.glRenderer()}`);
      } catch (e) {
        console.error('[snap] ' + e.message);
        code = page.errors.length ? 3 : 4;
        return;
      }
      if (a.eval) await page.evaluate(`(async () => { ${a.eval} })()`);
      for (let i = 0; i < shots.length; i++) {
        const s = shots[i];
        const name = (s.name || `shot-${String(i + 1).padStart(2, '0')}`).replace(/[^\w.-]+/g, '_');
        await applyShot(page, s);
        await page.waitFrames(s.frames !== undefined ? s.frames : defaultFrames);
        if (s.waitMs) await new Promise((r) => setTimeout(r, s.waitMs));
        const png = await page.screenshot();
        const file = path.join(outDir, name + '.png');
        writeFileSync(file, png);
        console.log(file);
      }
      if (page.errors.length || (a.strict && page.consoleErrors.length)) code = 3;
    } finally {
      await close();
    }
  });
} catch (e) {
  console.error('[snap] ' + (e.stack || e.message));
  code = code || 1;
}
process.exit(code);
