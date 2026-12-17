// build.mjs - bundle proximity-3d into ONE offline HTML file (double-click, no server).
//
//   node tools/build.mjs [--entry src/main.js] [--html index.html] [--out dist/proxsim-3d.html]
//        [--models assets/models] [--data data] [--no-minify] [--dev-only] [--no-dev-refresh] [--quiet]
//
// 1. Refreshes the asset block of the dev entry (--html) between
//      <!-- px:assets -->  ...  <!-- /px:assets -->
//    with one classic <script src> per assets/models/*.js and data/*.js (sorted), so the dev page
//    (tools/serve.py + index.html) always loads every model and scenario. The block is inserted
//    before the first module script if the markers are missing.
// 2. Bundles --entry with esbuild (IIFE, three.js inlined, es2022, minified).
// 3. Writes --out: the dev HTML with <link rel=stylesheet> inlined as <style>, the asset block
//    inlined as classic <script>s, and the entry module script replaced by the inline bundle.
// Step 1 only writes the dev HTML back when every asset folder is inside the HTML's folder (so a
// build with --models <temp dir> never points index.html at temp files); --no-dev-refresh skips it.
// --dev-only: only step 1. Paths are relative to the proximity-3d folder unless absolute.
// "--data none" / "--models none" skip that folder.

import { readFileSync, writeFileSync, readdirSync, existsSync, mkdirSync, rmSync, statSync } from 'node:fs';
import { spawnSync } from 'node:child_process';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { parseArgs, PX_TMP } from './cdp.mjs';

const ROOT = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..');
const ESBUILD_DIR = 'C:/Users/User/Desktop/My Project/02-Software/calorie-line-bot/node_modules';
const ESBUILD_EXE = `${ESBUILD_DIR}/@esbuild/win32-x64/esbuild.exe`;
const ESBUILD_CMD = `${ESBUILD_DIR}/.bin/esbuild.cmd`;

const a = parseArgs(process.argv.slice(2), ['no-minify', 'dev-only', 'no-dev-refresh', 'quiet', 'help']);
if (a.help) {
  console.error(readFileSync(new URL(import.meta.url)).toString().split('\n').filter((l) => l.startsWith('//')).map((l) => l.slice(3)).join('\n'));
  process.exit(2);
}
const abs = (p) => path.resolve(path.isAbsolute(p) ? p : path.join(ROOT, p));
const entry = abs(a.entry || 'src/main.js');
const htmlPath = abs(a.html || 'index.html');
const outPath = abs(a.out || 'dist/proxsim-3d.html');
const dirs = [a.models || 'assets/models', a.data || 'data'].filter((d) => d !== 'none').map(abs);
const log = (...x) => { if (!a.quiet) console.log('[build]', ...x); };

const posix = (p) => p.split(path.sep).join('/');
const escHtml = (s) => s.replace(/&/g, '&amp;').replace(/"/g, '&quot;');
// inline JS/CSS must not close its own tag early
const safeScript = (s) => s.replace(/<\/script/gi, '<\\/script');
const safeStyle = (s) => s.replace(/<\/style/gi, '<\\/style');

function assetFiles() {
  const out = [];
  for (const d of dirs) {
    if (!existsSync(d)) continue;
    for (const f of readdirSync(d).filter((x) => x.endsWith('.js')).sort()) out.push(path.join(d, f));
  }
  return out;
}

const BLOCK_RE = /([ \t]*)<!--\s*px:assets\s*-->[\s\S]*?<!--\s*\/px:assets\s*-->/;

function refreshDevHtml(html, files) {
  const htmlDir = path.dirname(htmlPath);
  const tag = (f) => `<script src="${escHtml(posix(path.relative(htmlDir, f)))}"></script>`;
  const m = html.match(BLOCK_RE);
  const indent = m ? m[1] : '  ';
  const block = `${indent}<!-- px:assets -->\n${files.map((f) => indent + tag(f)).join('\n')}${files.length ? '\n' : ''}${indent}<!-- /px:assets -->`;
  if (m) return html.replace(BLOCK_RE, () => block);
  const mod = html.search(/<script[^>]*type=["']module["']/i);
  if (mod >= 0) return html.slice(0, mod) + block.trimStart() + '\n  ' + html.slice(mod);
  return html.replace(/<\/body>/i, () => block + '\n</body>');
}

function esbuild(entryFile, outFile) {
  const args = [entryFile, '--bundle', '--format=iife', '--target=es2022', '--charset=utf8',
    '--legal-comments=eof', '--log-level=warning', `--outfile=${outFile}`];
  if (!a['no-minify']) args.push('--minify');
  let r;
  if (existsSync(ESBUILD_EXE)) {
    r = spawnSync(ESBUILD_EXE, args, { encoding: 'utf8' });
  } else {
    const q = (s) => `"${s}"`;
    r = spawnSync('cmd.exe', ['/d', '/s', '/c', `"${q(ESBUILD_CMD)} ${args.map(q).join(' ')}"`],
      { encoding: 'utf8', windowsVerbatimArguments: true });
  }
  if (r.stdout) process.stdout.write(r.stdout);
  if (r.stderr) process.stderr.write(r.stderr);
  if (r.status !== 0) throw new Error(`esbuild failed (${r.status ?? r.error})`);
}

// ------------------------------------------------------------------ main
if (!existsSync(htmlPath)) { console.error('[build] missing dev HTML ' + htmlPath); process.exit(1); }
const files = assetFiles();
let html = readFileSync(htmlPath, 'utf8');
const refreshed = refreshDevHtml(html, files);
const inside = dirs.every((d) => !path.relative(path.dirname(htmlPath), d).startsWith('..'));
if (refreshed !== html) {
  if (!a['no-dev-refresh'] && inside) { writeFileSync(htmlPath, refreshed); log(`updated asset block in ${posix(path.relative(ROOT, htmlPath))} (${files.length} files)`); }
  else log(`dev HTML left unchanged (${a['no-dev-refresh'] ? '--no-dev-refresh' : 'asset folders outside its folder'})`);
}
html = refreshed;
if (a['dev-only']) process.exit(0);

if (!existsSync(entry)) { console.error('[build] missing entry ' + entry); process.exit(1); }
mkdirSync(PX_TMP, { recursive: true });
const tmpBundle = path.join(PX_TMP, `bundle-${process.pid}.js`);
const t0 = Date.now();
esbuild(entry, tmpBundle);
const bundle = readFileSync(tmpBundle, 'utf8');
rmSync(tmpBundle, { force: true });

const htmlDir = path.dirname(htmlPath);
let out = html;

// replace regex matches that are NOT inside <!-- comments --> (index.html documents its own tags)
function replaceOutsideComments(src, re, fn) {
  const masked = src.replace(/<!--[\s\S]*?-->/g, (c) => ' '.repeat(c.length));
  const hits = [...masked.matchAll(re)];
  let res = src;
  for (let i = hits.length - 1; i >= 0; i--) {
    const h = hits[i];
    res = res.slice(0, h.index) + fn(src.slice(h.index, h.index + h[0].length), h, hits) + res.slice(h.index + h[0].length);
  }
  return res;
}

// 1. entry module script -> placeholder (before anything is inlined, so inlined text cannot confuse it)
const PLACEHOLDER = '\u0000PX_BUNDLE\u0000';
let placed = false;
{
  const masked = out.replace(/<!--[\s\S]*?-->/g, (c) => ' '.repeat(c.length));
  const tags = [...masked.matchAll(/<script\b[^>]*type=["']module["'][^>]*>\s*<\/script>/gi)];
  const target = tags.find((m) => {
    const src = (m[0].match(/src=["']([^"']+)["']/i) || [])[1];
    return src && path.resolve(htmlDir, src.split('?')[0]) === entry;
  }) || tags[0];
  if (target) { out = out.slice(0, target.index) + PLACEHOLDER + out.slice(target.index + target[0].length); placed = true; }
}
if (!placed) out = out.replace(/<\/body>/i, () => PLACEHOLDER + '\n</body>');

// 2. stylesheets -> <style>
out = replaceOutsideComments(out, /<link\b[^>]*rel=["']stylesheet["'][^>]*>/gi, (tag) => {
  const href = (tag.match(/href=["']([^"']+)["']/i) || [])[1];
  if (!href || /^(https?:)?\/\//i.test(href)) return tag;
  const f = path.resolve(htmlDir, href.split('?')[0]);
  if (!existsSync(f)) { console.error('[build] warning: stylesheet not found ' + f); return tag; }
  return `<style>/* ${href} */\n${safeStyle(readFileSync(f, 'utf8'))}\n</style>`;
});
out = out.replace(/<head>/i, (h) => `${h}\n<meta name="px-build" content="${new Date().toISOString()}">`);

// 3. asset block -> inline classic scripts
let assetBytes = 0;
out = out.replace(BLOCK_RE, (_, indent) => files.map((f) => {
  const src = readFileSync(f, 'utf8');
  assetBytes += src.length;
  return `${indent}<script>/* ${posix(path.relative(ROOT, f))} */\n${safeScript(src)}\n</script>`;
}).join('\n'));

// 4. placeholder -> inline bundle (split/join: no $-pattern surprises)
const inlineBundle = `<script>/* bundle of ${posix(path.relative(ROOT, entry))} (three.js r184 inlined, MIT, see vendor/THREE-LICENSE.txt) */\n${safeScript(bundle)}\n</script>`;
out = out.split(PLACEHOLDER).join(inlineBundle);

mkdirSync(path.dirname(outPath), { recursive: true });
writeFileSync(outPath, out);
const mb = (n) => (n / 1048576).toFixed(2) + ' MB';
log(`${posix(path.relative(ROOT, outPath)) || outPath}: ${mb(statSync(outPath).size)} (bundle ${mb(bundle.length)}, ${files.length} asset scripts ${mb(assetBytes)}) in ${Date.now() - t0} ms`);
console.log(outPath);
