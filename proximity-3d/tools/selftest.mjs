// selftest.mjs - end-to-end test of the model pipeline: Blender -> export_pxm.py -> PXM ->
// build.mjs (single-file HTML) -> loader.js -> headless Chrome screenshots + numeric checks.
//
//   node tools/selftest.mjs [--angle d3d11|swiftshader] [--skip-blender] [--w 1600] [--h 900]
//
// Everything goes to $TEMP/px3d/selftest/ (models, test.html, test-dist.html, shot PNGs).
// Exit 0 = all checks pass and no page errors. Look at the PNGs too (normals, glass, skinning).

import { spawnSync } from 'node:child_process';
import { mkdirSync, writeFileSync } from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { launch, withLock, toUrl, parseArgs, applyShot, PX_TMP } from './cdp.mjs';

const ROOT = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..');
const BLENDER = 'C:/Users/User/Desktop/My Project/_tools/blender-5.2.3-windows-x64/blender.exe';
const a = parseArgs(process.argv.slice(2), ['skip-blender']);
const OUT = path.join(PX_TMP, 'selftest');
const MODELS = path.join(OUT, 'models');
mkdirSync(MODELS, { recursive: true });

function run(cmd, args, label) {
  const r = spawnSync(cmd, args, { encoding: 'utf8', cwd: ROOT, maxBuffer: 64 * 1024 * 1024 });
  const text = (r.stdout || '') + (r.stderr || '');
  const lines = text.split(/\r?\n/).filter((l) => /\[(export_pxm|selftest_scene|build)\]|Error|Traceback|WARNING/i.test(l));
  console.log(`--- ${label}\n${lines.join('\n')}`);
  if (r.status !== 0) { console.error(text.slice(-3000)); throw new Error(`${label} failed (${r.status})`); }
}

if (!a['skip-blender']) {
  run(BLENDER, ['-b', '--factory-startup', '--python-exit-code', '1', '--python', path.join(ROOT, 'blender/selftest_scene.py'),
    '--', '--out', MODELS, '--blend', path.join(OUT, 'selftest.blend')], 'blender export');
}

writeFileSync(path.join(OUT, 'test.html'), `<!doctype html>
<html lang="en"><head><meta charset="utf-8"><title>PXM self-test</title>
<style>html,body{margin:0;height:100%;overflow:hidden;background:#000}canvas{display:block}</style></head>
<body>
  <!-- px:assets -->
  <!-- /px:assets -->
  <script type="module" src="test_main.js"></script>
</body></html>
`);
const dist = path.join(OUT, 'test-dist.html');
run(process.execPath, [path.join(ROOT, 'tools/build.mjs'), '--entry', 'tools/test_main.js', '--html', path.join(OUT, 'test.html'),
  '--models', MODELS, '--data', 'none', '--out', dist], 'build');

const shots = [
  { name: 'st-persp', t: 1, cam: 'persp' },
  { name: 'st-persp2', t: 1, cam: 'persp2' },
  { name: 'st-front', t: 1, cam: 'front' },
  { name: 'st-left', t: 1, cam: 'left' },
  { name: 'st-top', t: 1, cam: 'top' },
  { name: 'st-arm-close', t: 1, cam: 'closeArm' },
  { name: 'st-rest', t: 0, cam: 'persp' },
];
let code = 0;
await withLock('browser', async () => {
  const { page, close } = await launch({ w: a.w || 1600, h: a.h || 900, angle: a.angle, quiet: true });
  try {
    await page.goto(toUrl(dist));
    await page.waitReady(60000);
    console.log('--- WebGL: ' + await page.glRenderer());
    const res = await page.evaluate('window.__px.results', { awaitPromise: false });
    console.log(`--- checks: ${res.checks.filter((c) => c.ok).length}/${res.checks.length} pass`);
    for (const c of res.checks) console.log(`${c.ok ? 'PASS' : 'FAIL'}  ${c.name}${c.got ? `  got ${JSON.stringify(c.got)} want ${JSON.stringify(c.want)}` : c.info !== '' && c.info !== undefined ? `  (${c.info})` : ''}`);
    if (!res.pass) code = 1;
    for (const s of shots) {
      await applyShot(page, s);
      await page.waitFrames(3);
      const f = path.join(OUT, s.name + '.png');
      writeFileSync(f, await page.screenshot());
      console.log(f);
    }
    if (page.errors.length) { console.error('page errors:', page.errors); code = code || 3; }
  } finally {
    await close();
  }
});
console.log(code === 0 ? 'SELFTEST PASS' : 'SELFTEST FAIL');
process.exit(code);
