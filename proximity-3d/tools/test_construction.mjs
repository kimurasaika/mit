// test_construction.mjs - headless-Chrome acceptance test of the construction site scene
// (SPEC: construction site, UI acceptance 1-8) on the built single-file page over file://, no server.
//
//   cd proximity-3d
//   node tools/test_construction.mjs [--page dist/proxsim-3d.html] [--angle d3d11|swiftshader]
//        [--only 1,2,3,4,5,6,7,8,9] [--shots DIR] [--print-times]
//
//   1 no URL parameters: the first view is construction_site (theme construction), the site is shown
//     and the farm houses / crops are not, playing from t = 0
//   2 construction -> crossing -> construction, 3 times: farm / site visibility swaps back and forth,
//     the visible mesh count of each scene is the same every time, and so are the GPU geometry and
//     texture counts (renderer.info.memory): nothing leaks per switch
//   3 every meta.vehicles[].kind has its PXM model (no placeholder box, no console.error)
//   4 site map: 0 cells at t = 0; at t = 15 / 30 / 60 the drawn cells equal the proxsim series
//     ((walk + drive + shared) m² / cell², +-1 %); seek 50 -> 30 draws the same map as 0 -> 30
//   5 backhoe tool nodes = lerp(min, max, tool_a/b/c) (+-1 deg) at 3 digging times; crane pendulum
//     pivot = the data swing, no clamp (+-1 deg) at E1 + 2 s
//   6 layout at 1536x639, 1280x800, 1240x700, 1100x700: top-left cards, machine panel, map panel,
//     mode bar, toolbar and timeline do not overlap; no clipped text; key M opens the big map inside
//     the viewport above the toolbar and closes it again; key T toggles the truth overlay; the event
//     toast / banner never covers the big map panel (E1 + 0.2 s, E2 + 0.2 s)
//   7 draw calls <= 1600 at t = 45, default orbit, 1280x800 (warning above 1300)
//   8 0 page errors, 0 console errors, no "Beams cap" warning (every step above)
//   9 anchors: scenario_meta.site.border_anchors = 4 surveyed anchors at the hoarding corners, each
//     on a floodlight mast; every anchor is built on its host (site.anchor_hosts); the big map draws
//     the site border through the corners (purple pixels on the west and east border lines)
//
// --print-times: only print the encounter times of window.__px.encounters() as JSON
//   ({"e1":..,"e2":..,"e3":..,"firstLocated":..}) and exit 0.
// --shots DIR: also write PNGs of the main states (outside the project; delete them when reviewed).
//
// SAFETY: file:// only, no server, no network port, no serial port. Nothing is written into the project.
// Simulation only. Not safety-certified.

import { existsSync, mkdirSync, statSync, readdirSync, writeFileSync } from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { launch, withLock, toUrl, parseArgs } from './cdp.mjs';

const ROOT = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..');
const a = parseArgs(process.argv.slice(2), ['print-times', 'help']);
if (a.help) {
  console.error('node tools/test_construction.mjs [--page dist/proxsim-3d.html] [--angle d3d11|swiftshader] [--only 1,..,9] [--shots DIR] [--print-times]');
  process.exit(2);
}
const PAGE = path.resolve(a.page ? (path.isAbsolute(a.page) ? a.page : path.join(ROOT, a.page)) : path.join(ROOT, 'dist/proxsim-3d.html'));
const ONLY = new Set(String(a.only || '1,2,3,4,5,6,7,8,9').split(',').map((s) => s.trim()).filter(Boolean));
const SHOTS = a.shots ? path.resolve(a.shots) : null;
if (SHOTS && !path.relative(ROOT, SHOTS).startsWith('..')) { console.error('[construction] --shots must be outside the project folder'); process.exit(2); }
const SIZES = [[1536, 639], [1280, 800], [1240, 700], [1100, 700]];
const DRAW_MAX = 1600, DRAW_WARN = 1300;

// ------------------------------------------------------------------ checks
let pass = 0, fail = 0, skip = 0;
const failures = [], skips = [];
let where = '';
function check(name, ok, detail = '') {
  if (ok) { pass++; return true; }
  fail++;
  const line = `${where}: ${name}${detail !== '' ? ' -- ' + (typeof detail === 'string' ? detail : JSON.stringify(detail)) : ''}`;
  failures.push(line);
  console.log('FAIL ' + line);
  return false;
}
function skipped(name, why) { skip++; skips.push(`${where}: ${name} -- ${why}`); console.log(`SKIP ${where}: ${name} -- ${why}`); }

// console.warn recorder (cdp.mjs prints warnings but keeps only errors)
const WARN_HOOK = `window.__pxWarns = []; (function () { const w = console.warn.bind(console);
  console.warn = function (...x) { try { window.__pxWarns.push(x.map((q) => String(q && q.message || q)).join(' ')); } catch (e) {} return w(...x); }; })();`;

async function open(w, h, query = '?warm=0') {
  const b = await launch({ w, h, angle: a.angle || 'd3d11', quiet: true });
  await b.page.send('Page.addScriptToEvaluateOnNewDocument', { source: WARN_HOOK });
  await b.page.goto(toUrl(PAGE + query));
  await b.page.waitReady(120000);
  await b.page.waitFrames(4);
  return b;
}

const ev = (page, js) => page.evaluate(js);

/** page errors, console errors and the Beams cap warning so far (criterion 8) */
async function clean(page, label) {
  const warns = await ev(page, 'window.__pxWarns || []');
  check(`${label}: no page errors`, page.errors.length === 0, page.errors.slice(0, 3));
  check(`${label}: no console errors`, page.consoleErrors.length === 0, page.consoleErrors.slice(0, 3));
  check(`${label}: no Beams cap warning`, !warns.some((w) => /Beams cap|shapes cap/i.test(w)), warns.filter((w) => /cap/i.test(w)));
}

async function shot(page, name) {
  if (!SHOTS) return;
  mkdirSync(SHOTS, { recursive: true });
  writeFileSync(path.join(SHOTS, name + '.png'), await page.screenshot());
}

// in-page helpers (string, evaluated once per page)
const HELPERS = `(() => {
  const app = __px.app;
  const chain = (o) => { for (let q = o; q; q = q.parent) if (!q.visible) return false; return true; };
  const named = (n) => { const out = []; app.scene.traverse((o) => { if (o.name === n) out.push(o); }); return out; };
  const anyVisible = (n) => named(n).some((g) => { if (!chain(g)) return false; let vis = false; g.traverse((o) => { if ((o.isMesh || o.isInstancedMesh) && chain(o) && (o.count == null || o.count > 0)) vis = true; }); return vis; });
  const meshes = () => { let n = 0; app.scene.traverse((o) => { if (o.isMesh && chain(o)) n++; }); return n; };
  const qmul = (a, b) => ({ x: a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y, y: a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x, z: a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w, w: a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z });
  const qconj = (q) => ({ x: -q.x, y: -q.y, z: -q.z, w: q.w });
  const qrot = (q, v) => { const p = qmul(qmul(q, { x: v.x, y: v.y, z: v.z, w: 0 }), qconj(q)); return { x: p.x, y: p.y, z: p.z }; };
  /** signed angle (rad) of node o from its rest pose about the model-space axis ax (loader.rotateFromRest) */
  const angleFromRest = (o, ax) => {
    const u = o.userData; const d = qmul(o.quaternion, qconj(u.restQuat));
    const axp = qrot(u.parentRestInv, ax); const n = Math.hypot(axp.x, axp.y, axp.z) || 1;
    const s = (d.x * axp.x + d.y * axp.y + d.z * axp.z) / n;
    let ang = 2 * Math.atan2(s, d.w); if (ang > Math.PI) ang -= 2 * Math.PI; if (ang < -Math.PI) ang += 2 * Math.PI; return ang;
  };
  const drawCalls = () => { const r = app.renderer; const ar = r.info.autoReset; r.info.autoReset = false; r.info.reset(); app.frame(0); const c = r.info.render.calls; r.info.autoReset = ar; r.info.reset(); return c; };
  /** the map panel's pixels; diff(a, b) = share of pixels that differ by more than 8 per channel
   *  (GPU canvas anti-aliasing flips a few edge pixels between two identical draws) */
  const grab = () => { const c = document.querySelector('.minimap canvas'); return c && c.width ? { w: c.width, h: c.height, d: c.getContext('2d').getImageData(0, 0, c.width, c.height).data.slice() } : null; };
  const diff = (A, B) => { if (!A || !B || A.w !== B.w || A.h !== B.h) return 1; let n = 0; for (let i = 0; i < A.d.length; i += 4) if (Math.abs(A.d[i] - B.d[i]) > 8 || Math.abs(A.d[i + 1] - B.d[i + 1]) > 8 || Math.abs(A.d[i + 2] - B.d[i + 2]) > 8) n++; return n / (A.d.length / 4); };
  window.__ct = { app, chain, named, anyVisible, meshes, angleFromRest, drawCalls, grab, diff };
  return true;
})()`;

// ------------------------------------------------------------------ 1-5, 7, 8 at 1280x800
async function core() {
  where = 'core 1280x800';
  const { page, close } = await open(1280, 800);
  try {
    await ev(page, HELPERS);
    // 1 first view
    if (ONLY.has('1')) {
      const s = await ev(page, `(() => { const app = __ct.app, v = app.views[0]; return { key: app.key, theme: v.theme, t: app.playback.t, playing: app.playback.playing,
        site: app.env.siteStatic ? __ct.chain(app.env.siteStatic) : null, houses: __ct.anyVisible('houses'), crops: __ct.anyVisible('crops'), mapBig: app.hud.mapBigOn,
        menu0: (document.querySelector('.menu h4') || {}).textContent }; })()`);
      check('1 first view is construction_site', s.key === 'construction_site', s.key);
      check('1 theme construction', s.theme === 'construction', s.theme);
      check('1 playing from t = 0', s.playing && s.t < 3, s);
      check('1 menu: construction group first', s.menu0 === 'Construction site (UWB map)', s.menu0);
      check('1 big site map on', s.mapBig === true);
      if (s.site == null) skipped('1 site group visible', 'env.siteStatic not present (MODELS env theme not delivered)');
      else check('1 site group visible', s.site === true);
      check('1 farm houses hidden', s.houses === false);
      check('1 crops hidden', s.crops === false);
      await shot(page, 'c1-first-view');
    }
    // 3 models
    if (ONLY.has('3')) {
      const r = await ev(page, `(() => { const v = __ct.app.views[0]; return { ph: v.actors.placeholders || [], kinds: v.data.meta.vehicles.map((q) => q.kind),
        models: v.data.meta.vehicles.map((q) => !!(window.PX_MODELS && window.PX_MODELS[q.model || q.kind])) }; })()`);
      check('3 every kind has its PXM model', r.models.every(Boolean), r);
      check('3 no placeholder vehicle', r.ph.length === 0, r.ph);
      check('3 no console.error', page.consoleErrors.length === 0, page.consoleErrors.slice(0, 3));
    }
    // 4 site map
    if (ONLY.has('4')) {
      const r = await ev(page, `(() => {
        const app = __ct.app; const v = app.views[0]; const sm = v.data.meta.sitemap;
        if (!sm) return { none: true };
        const L = v.fx.siteLayer; const sc = sm.series_cols || []; const ci = (n) => sc.indexOf(n);
        const at = (t) => { __px.setTime(t); return L.count; };
        const ser = (t) => { const row = (sm.series || []).filter((q) => q[0] <= t + 1e-6).pop(); if (!row) return null;
          return ((row[ci('walk_m2')] || 0) + (row[ci('drive_m2')] || 0) + (row[ci('shared_m2')] || 0)) / (sm.cell * sm.cell); };
        const out = { c0: at(0), rows: [] };
        for (const t of [15, 30, 60]) out.rows.push({ t, drawn: at(t), series: ser(t) });
        __px.setMapBig(true);
        __px.setTime(0); __px.setTime(30); const p30 = __ct.grab(); const n30 = L.count; const st30 = document.querySelector('.mm-stats').textContent;
        __px.setTime(50); __px.setTime(30); const p30b = __ct.grab(); const n30b = L.count; const st30b = document.querySelector('.mm-stats').textContent;
        return { ...out, pdiff: __ct.diff(p30, p30b), n30, n30b, st30, st30b };
      })()`);
      if (r.none) check('4 meta.sitemap present', false);
      else {
        check('4 no cells at t = 0', r.c0 === 0, r.c0);
        for (const q of r.rows) {
          if (q.series == null) { check(`4 series row at t = ${q.t}`, false, q); continue; }
          check(`4 cells at t = ${q.t} equal the series (+-1 %)`, Math.abs(q.drawn - q.series) <= Math.max(1, q.series * 0.01), q);
        }
        check('4 seek 50 -> 30 = 0 -> 30 (cells)', r.n30 === r.n30b, [r.n30, r.n30b]);
        check('4 seek 50 -> 30 = 0 -> 30 (panel picture, < 0.1 % pixels differ)', r.pdiff < 0.001, r.pdiff);
        check('4 seek 50 -> 30 = 0 -> 30 (stats line)', r.st30 === r.st30b, [r.st30, r.st30b]);
      }
    }
    // 5 tool nodes and the crane pendulum
    if (ONLY.has('5')) {
      const r = await ev(page, `(() => {
        const app = __ct.app; const v = app.views[0]; const m = v.data.meta;
        const bi = m.vehicles.findIndex((q) => q.kind === 'backhoe_loader'), ci = m.vehicles.findIndex((q) => q.kind === 'wrecking_crane');
        const cols = m.cols.v, ti = cols.indexOf('task_idx'); const dig = m.task_names.indexOf('dig');
        const out = { tools: [], crane: null, bi, ci };
        const bh = v.actors.vehicles[bi];
        const digT = v.data.frames.filter((f) => f.v[bi][ti] === dig).map((f) => f.t);
        const pick = digT.length ? [digT[Math.floor(digT.length * 0.2)], digT[Math.floor(digT.length * 0.5)], digT[Math.floor(digT.length * 0.8)]] : [];
        const AX = { x: { x: 1, y: 0, z: 0 }, y: { x: 0, y: 1, z: 0 }, z: { x: 0, y: 0, z: 1 } };
        for (const t of pick) {
          __px.setTime(t);
          const s = v.state.vehicles[bi];
          for (const tl of (bh && bh.tools) || []) {
            const ex = tl.extra; const val = tl.key === 'a' ? s.toolA : tl.key === 'b' ? s.toolB : s.toolC;
            const lo = +ex.min || 0, hi = ex.max != null ? +ex.max : lo; const want = lo + (hi - lo) * Math.min(1, Math.max(0, val || 0));
            const got = __ct.angleFromRest(tl.obj, AX[String(ex.axis || 'z').toLowerCase()] || AX.z);
            out.tools.push({ t, node: tl.obj.name, key: tl.key, want: want * 180 / Math.PI, got: got * 180 / Math.PI });
          }
        }
        out.nTools = bh && bh.tools ? bh.tools.length : 0; out.digTimes = pick;
        const E = __px.encounters();
        const cr = v.actors.vehicles[ci];
        if (E && E.e1 != null && cr && cr.pivot) {
          __px.setTime(E.e1 + 2);
          const sw = v.state.vehicles[ci].swing || 0;
          out.crane = { t: E.e1 + 2, want: sw * 180 / Math.PI, got: __ct.angleFromRest(cr.pivot, AX.z) * 180 / Math.PI, L: cr.L, specL: (m.vehicles[ci].pendulum || {}).L };
        }
        return out;
      })()`);
      if (r.bi < 0 || r.ci < 0) check('5 backhoe and crane in the data', false, r);
      if (!r.nTools) skipped('5 backhoe tool nodes', 'no tool nodes on the backhoe model (placeholder: MODELS backhoe_loader not loaded)');
      else {
        check('5 3 digging times', r.digTimes.length === 3, r.digTimes);
        for (const q of r.tools) check(`5 tool ${q.node} (${q.key}) at ${q.t.toFixed(2)} s`, Math.abs(q.want - q.got) <= 1, q);
      }
      if (!r.crane) skipped('5 crane pivot = data swing', 'no pendulum pivot (placeholder: MODELS wrecking_crane not loaded) or no E1');
      else {
        check('5 crane pivot = data swing (no clamp)', Math.abs(r.crane.want - r.crane.got) <= 1, r.crane);
        if (r.crane.specL) check('5 crane cable length = data pendulum.L', Math.abs(r.crane.L - r.crane.specL) < 1e-6, r.crane);
      }
    }
    // 9 anchors on their hosts, the site border through the surveyed corners
    if (ONLY.has('9')) {
      const r = await ev(page, `(() => {
        const app = __ct.app, m = app.views[0].data.meta, site = m.scenario_meta.site;
        const unknown = new Set(m.anchors_unknown || []), pos = new Map(m.anchors.map((q) => [q[0], q]));
        const hd = site.hoarding.rect, corners = [[hd[0], hd[1]], [hd[2], hd[1]], [hd[2], hd[3]], [hd[0], hd[3]]];
        const border = (site.border_anchors || []).map((id, k) => { const q = pos.get(id); return { id, surveyed: !!q && !unknown.has(id), d: q ? Math.hypot(q[1] - corners[k][0], q[2] - corners[k][1]) : 99, host: (site.anchor_hosts[id] || {}).host }; });
        const g = app.env.anchorGroup;
        const built = g ? g.children.map((o) => ({ id: o.userData.anchorId, host: o.userData.host, mast: (o.userData.parts || []).includes('flood_mast'), meshes: o.children.filter((c) => c.isMesh).length })) : [];
        __px.setMapBig(true); __px.setTime(30); app.frame(0);
        const cv = document.querySelector('.minimap canvas'), D = app.hud.siteDraw, sd = app.hud.sitePanel && app.hud.sitePanel.sd;
        const purple = (sx, sy) => { if (!cv || !D) return false; const X = D.map.x + (sx - sd.x0) * D.sc, Y = D.map.y + D.map.h - (sy - sd.y0) * D.sc;
          const d = cv.getContext('2d').getImageData(Math.round(X) - 2, Math.round(Y) - 2, 5, 5).data;
          for (let i = 0; i < d.length; i += 4) if (d[i] > 140 && d[i + 2] > 190 && d[i + 1] < 175) return true; return false; };
        const bx = sd && sd.border ? sd.border : null;
        return { border, built, n: m.anchors.length, hosts: site.anchor_hosts, sdBorder: bx,
          west: bx ? purple(bx[0][0], 36) : false, east: bx ? purple(bx[1][0], 30) : false };
      })()`);
      check('9 four border anchors', r.border.length === 4, r.border);
      check('9 border anchors are surveyed, at the hoarding corners (< 1 m), on masts', r.border.every((q) => q.surveyed && q.d < 1 && q.host === 'mast'), r.border);
      check('9 every anchor built on its host', r.built.length === r.n && r.built.every((q) => r.hosts[q.id] && q.host === r.hosts[q.id].host), r.built.filter((q) => !r.hosts[q.id] || q.host !== r.hosts[q.id].host));
      check('9 corner anchors carry a floodlight mast', r.border.every((b) => (r.built.find((q) => q.id === b.id) || {}).mast), r.built.filter((q) => q.host === 'mast'));
      check('9 each anchor baked to 2 meshes (host + module, blinking LED)', r.built.every((q) => q.meshes === 2), r.built.filter((q) => q.meshes !== 2));
      check('9 map panel border = the 4 surveyed corners', r.sdBorder && r.sdBorder.length === 4, r.sdBorder);
      check('9 map panel draws the border (west and east lines)', r.west && r.east, { west: r.west, east: r.east });
      await shot(page, 'c9-border');
    }
    // 7 draw calls
    if (ONLY.has('7')) {
      const c = await ev(page, `(() => { __px.setCam('orbit'); __px.setTime(45); __ct.drawCalls(); return __ct.drawCalls(); })()`);
      check(`7 draw calls <= ${DRAW_MAX} at t = 45 (default orbit, 1280x800)`, c <= DRAW_MAX, c);
      if (c > DRAW_WARN) console.log(`WARN ${where}: draw calls ${c} > ${DRAW_WARN}`);
      else console.log(`[construction] draw calls at t = 45: ${c}`);
      await shot(page, 'c7-t45');
    }
    // 2 scene switches
    if (ONLY.has('2')) {
      const r = await ev(page, `(() => {
        const out = [];
        const look = () => { const app = __ct.app; app.frame(0); const mem = app.renderer.info.memory;
          return { key: app.key, site: app.env.siteStatic ? __ct.chain(app.env.siteStatic) : null, houses: __ct.anyVisible('houses'), crops: __ct.anyVisible('crops'), meshes: __ct.meshes(), geo: mem.geometries, tex: mem.textures }; };
        __px.setScenario('construction_site'); __px.setTime(10); out.push(look());
        for (let i = 0; i < 3; i++) {
          __px.setScenario('crossing'); __px.setTime(10); out.push(look());
          __px.setScenario('construction_site'); __px.setTime(10); out.push(look());
        }
        return out;
      })()`);
      const site = r.filter((q) => q.key === 'construction_site'), farm = r.filter((q) => q.key === 'crossing');
      check('2 crossing shows the farm (houses visible)', farm.every((q) => q.houses), farm);
      if (site[0].site == null) skipped('2 site / farm swap', 'env.siteStatic not present (MODELS env theme not delivered)');
      else {
        check('2 crossing hides the site', farm.every((q) => q.site === false), farm);
        check('2 construction shows the site, hides houses / crops', site.every((q) => q.site === true && !q.houses && !q.crops), site);
      }
      check('2 visible meshes stable (construction)', site.every((q) => q.meshes === site[0].meshes), site.map((q) => q.meshes));
      check('2 visible meshes stable (crossing)', farm.every((q) => q.meshes === farm[0].meshes), farm.map((q) => q.meshes));
      check('2 GPU memory stable per switch (no leak)', farm.every((q) => q.geo === farm[0].geo && q.tex === farm[0].tex) && site.slice(1).every((q) => q.geo === site[1].geo && q.tex === site[1].tex),
        { crossing: farm.map((q) => [q.geo, q.tex]), site: site.map((q) => [q.geo, q.tex]) });
    }
    await clean(page, '8');
  } finally { await close(); }
}

// ------------------------------------------------------------------ 6 layout
const LAYOUT = `(() => {
  const W = innerWidth, H = innerHeight;
  const vis = (e) => { if (!e) return null; const cs = getComputedStyle(e); if (cs.display === 'none' || cs.visibility === 'hidden') return null;
    for (let q = e; q && q !== document.body; q = q.parentElement) if (getComputedStyle(q).display === 'none') return null;
    const r = e.getBoundingClientRect(); return r.width > 0 && r.height > 0 ? { l: r.left, t: r.top, r: r.right, b: r.bottom } : null; };
  const els = { tl: document.querySelector('.hud-tl'), tr: document.querySelector('.hud-tr'), map: document.querySelector('.hud-br .minimap'),
    mode: document.querySelector('.px-mode'), toolbar: document.querySelector('.hud-bottom .toolbar'), timeline: document.querySelector('.hud-bottom .timeline') };
  const R = {}; for (const [k, e] of Object.entries(els)) R[k] = vis(e);
  // top-left / top-right as the union of their visible cards
  for (const k of ['tl', 'tr']) { const box = els[k]; if (!R[k] || !box) continue; let u = null;
    for (const c of box.children) { const r = vis(c); if (!r) continue; u = u ? { l: Math.min(u.l, r.l), t: Math.min(u.t, r.t), r: Math.max(u.r, r.r), b: Math.max(u.b, r.b) } : r; } R[k] = u; }
  const over = [];
  const keys = Object.keys(R).filter((k) => R[k]);
  for (let i = 0; i < keys.length; i++) for (let j = i + 1; j < keys.length; j++) {
    const A = R[keys[i]], B = R[keys[j]];
    if (keys[i] === 'toolbar' && keys[j] === 'timeline') continue;
    const ox = Math.min(A.r, B.r) - Math.max(A.l, B.l), oy = Math.min(A.b, B.b) - Math.max(A.t, B.t);
    if (ox > 1 && oy > 1) over.push(keys[i] + '/' + keys[j]);
  }
  const clipped = [];
  for (const k of ['tl', 'tr', 'map', 'mode', 'toolbar']) {
    const root = els[k]; if (!root || !R[k]) continue;
    for (const e of [root, ...root.querySelectorAll('*')]) {
      if (!vis(e) || e.tagName === 'CANVAS' || e.clientWidth === 0) continue;
      if (e.scrollWidth > e.clientWidth + 1 && getComputedStyle(e).overflowX !== 'visible') clipped.push((e.className || e.tagName) + ': ' + (e.textContent || '').trim().slice(0, 40));
      else if (e.scrollWidth > e.clientWidth + 1 && !e.children.length) clipped.push((e.className || e.tagName) + ': ' + (e.textContent || '').trim().slice(0, 40));
    }
  }
  return { W, H, R, over, clipped, big: __px.app.hud.mapBigOn, truth: !!__px.app.hud.truth };
})()`;

async function layout() {
  for (const [w, h] of SIZES) {
    where = `layout ${w}x${h}`;
    const { page, close } = await open(w, h);
    try {
      const key = (k) => ev(page, `(() => { window.dispatchEvent(new KeyboardEvent('keydown', { key: '${k}', bubbles: true })); __px.app.frame(0); __px.app.frame(0); return true; })()`);
      await ev(page, '__px.setTime(30)');
      await page.waitFrames(3);
      const big = await ev(page, LAYOUT);
      check('6 big map on by default', big.big === true);
      check('6 big map: nothing overlaps', big.over.length === 0, big.over);
      check('6 big map: no clipped text', big.clipped.length === 0, big.clipped.slice(0, 5));
      const M = big.R.map, T = big.R.toolbar;
      check('6 big map inside the viewport', M && M.l >= 0 && M.t >= 0 && M.r <= big.W + 0.5 && M.b <= big.H + 0.5, M);
      check('6 big map above the toolbar', M && T && M.b <= T.t + 0.5, { map: M, toolbar: T });
      await shot(page, `c6-big-${w}x${h}`);
      // event toast / banner with the big map: in the left half, clear of the map panel
      const enc = await ev(page, '__px.encounters()');
      for (const [name, te] of [['E1', enc && enc.e1], ['E2', enc && enc.e2]]) {
        if (te == null) { skipped(`6 toast at ${name}`, 'encounter not in the data'); continue; }
        await ev(page, `__px.setTime(${te + 0.2})`);
        await page.waitFrames(3);
        const q = await ev(page, `(() => { const r = (e) => { if (!e || getComputedStyle(e).display === 'none') return null; const b = e.getBoundingClientRect(); return b.width > 0 ? { l: b.left, t: b.top, r: b.right, b: b.bottom } : null; };
          return { toast: r(document.querySelector('.hud-toast')), banner: r(document.querySelector('.hud-banner')), br: r(document.querySelector('.hud-br')), big: __px.app.hud.mapBigOn }; })()`);
        const hit = (A, B) => !!(A && B && Math.min(A.r, B.r) - Math.max(A.l, B.l) > 1 && Math.min(A.b, B.b) - Math.max(A.t, B.t) > 1);
        check(`6 toast shown at ${name} + 0.2 s`, !!q.toast, q);
        check(`6 toast / banner clear of the big map at ${name}`, q.big && !hit(q.toast, q.br) && !hit(q.banner, q.br), q);
      }
      await ev(page, '__px.setTime(30)');
      await page.waitFrames(2);
      await key('m');
      await page.waitFrames(3);
      const dock = await ev(page, LAYOUT);
      check('6 M closes the big map', dock.big === false);
      check('6 docked: nothing overlaps', dock.over.length === 0, dock.over);
      check('6 docked: no clipped text', dock.clipped.length === 0, dock.clipped.slice(0, 5));
      check('6 docked map above the toolbar', dock.R.map && dock.R.toolbar && dock.R.map.b <= dock.R.toolbar.t + 0.5, dock.R);
      await shot(page, `c6-docked-${w}x${h}`);
      await key('m');
      const again = await ev(page, LAYOUT);
      check('6 M opens the big map again', again.big === true);
      await key('t');
      const tr1 = await ev(page, '!!__px.app.hud.truth');
      await key('t');
      const tr2 = await ev(page, '!!__px.app.hud.truth');
      check('6 T toggles the truth overlay', tr1 === true && tr2 === false, [tr1, tr2]);
      await clean(page, '8');
    } finally { await close(); }
  }
}

// ------------------------------------------------------------------ main
async function printTimes() {
  const { page, close } = await open(1280, 800);
  try { process.stdout.write(JSON.stringify(await ev(page, '__px.encounters()')) + '\n'); }
  finally { await close(); }
}

async function main() {
  if (!existsSync(PAGE)) { console.error('[construction] page not found: ' + PAGE + ' (run node tools/build.mjs first)'); process.exit(2); }
  // a stale dist would test old code: it must be newer than every src file
  if (!a.page) {
    const t = statSync(PAGE).mtimeMs;
    const walk = (d) => readdirSync(d, { withFileTypes: true }).flatMap((e) => (e.isDirectory() ? walk(path.join(d, e.name)) : [path.join(d, e.name)]));
    const newer = walk(path.join(ROOT, 'src')).filter((f) => statSync(f).mtimeMs > t);
    if (newer.length) { console.error('[construction] dist is older than ' + newer.slice(0, 3).map((f) => path.relative(ROOT, f)).join(', ') + ': run node tools/build.mjs'); process.exit(2); }
  }
  if (a['print-times']) { await withLock('chrome', printTimes); return; }
  await withLock('chrome', async () => {
    if (['1', '2', '3', '4', '5', '7', '8', '9'].some((k) => ONLY.has(k))) await core();
    if (ONLY.has('6')) await layout();
  });
  console.log(`\n[construction] ${pass} passed, ${fail} failed, ${skip} skipped`);
  if (skips.length) console.log('skipped:\n  ' + skips.join('\n  '));
  if (failures.length) console.log('failures:\n  ' + failures.join('\n  '));
  process.exit(fail ? 1 : 0);
}

main().catch((e) => { console.error('[construction] ' + (e && e.stack || e)); process.exit(1); });
