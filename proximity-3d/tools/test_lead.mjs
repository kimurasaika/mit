// test_lead.mjs - the site-lead view of the 3D site (?lead=1, the judge page's "3D site" tab).
//
//   cd proximity-3d
//   node tools/build.mjs            (the page part tests dist/proxsim-3d.html)
//   node tools/test_lead.mjs [--page dist/proxsim-3d.html] [--angle d3d11|swiftshader] [--unit]
//
// Part 1 (node, no browser): src/lead/status.js on the construction_site data (data/construction_site.js):
//   every second of the 60 s run gives 16 rows; the status counts, the activity counts and the
//   zone counts each add up to 16; a worker a machine slows / stops for is "close"; risk 2 / 3 ->
//   "break" (risk 1 = caution stays OK); fallen -> "fell" + activity "down" and beats every other
//   status; the card line has the documented shape and no body data (core, HR, skin, WBGT);
//   filters and the headline.
// Part 2 (headless Chrome, file://, no server): ?lead=1&warm=0 at 1536x864 and 1280x720:
//   developer panels hidden (top-left card, machine card, toolbar, timeline, sandbox), the lead
//   panels shown inside the viewport and not overlapping each other; the footer and the
//   "Simulated" labels stay; the summary strip equals info().counts and adds up to 16; hover over
//   a worker (pointer events on the canvas) shows the card; a click pins + follows, the pinned card
//   docks under the summary strip (not on it, not on the right column) with its leader line, Esc
//   lets go, a click on empty ground lets go, a camera change (setCam orbit) lets go; the drive's
//   follow pin (setCam('follow')) is let go as soon as the screen is not live (SIMULATION); a
//   status filter dims the other workers (they stay visible), the On site tile clears every
//   filter; a tall mode bar (the REPLAY card) keeps the view buttons and the machines on screen;
//   the view toggles off and on again (L key and __px.lead.on) and gives the developer layers back;
//   without ?lead the page is the plain view with a "Site lead view" button that enters the mode;
//   0 page errors and 0 console errors.
//   --unit: only part 1.
//
// SAFETY: file:// only, no server, no network port, no serial port. Nothing is written into the project.
// Simulation only. Not safety-certified.

import path from 'node:path';
import { existsSync } from 'node:fs';
import { pathToFileURL, fileURLToPath } from 'node:url';
import { launch, withLock, toUrl, parseArgs } from './cdp.mjs';

const ROOT = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..');
const a = parseArgs(process.argv.slice(2), ['unit', 'help']);
if (a.help) { console.error('node tools/test_lead.mjs [--page dist/proxsim-3d.html] [--angle d3d11|swiftshader] [--unit]'); process.exit(2); }
const PAGE = path.resolve(a.page ? (path.isAbsolute(a.page) ? a.page : path.join(ROOT, a.page)) : path.join(ROOT, 'dist/proxsim-3d.html'));
const imp = (p) => import(pathToFileURL(path.join(ROOT, p)).href);
const sleep = (ms) => new Promise((r) => setTimeout(r, ms));

let pass = 0, fail = 0;
const failures = [];
let where = '';
function check(name, ok, detail = '') {
  if (ok) { pass++; return true; }
  fail++;
  failures.push(`${where}: ${name}${detail !== '' ? ' -- ' + (typeof detail === 'string' ? detail : JSON.stringify(detail)) : ''}`);
  return false;
}

// ------------------------------------------------------------------ part 1: status.js
const BODY = /\b(core|heart|hr|bpm|skin|wbgt|°c|temperature|psi)\b/i;
const CARD = /^Worker \d+ · [^·]+ · [^·]+ · (OK|Needs a break|Fell down|Close call) · (Walking|Working|Resting|Down|Walking to help)( · near (Backhoe|Crane) [A-Z]+\d+( \((SLOW|STOP), \d+ m\)|, \d+ m))?$/;

async function unit() {
  where = 'unit';
  globalThis.window = globalThis.window || {};
  await imp('data/construction_site.js');
  const data = window.PX_DATA && window.PX_DATA.construction_site;
  if (!check('data/construction_site.js loads', !!data)) return;
  const { Timeline } = await imp('src/timeline.js');
  const S = await imp('src/lead/status.js');
  const tl = new Timeline(data), meta = tl.meta;
  const zones = S.siteZones(meta);
  check('zones: the camp is the rest area', zones.some((z) => z.id === 'camp' && /rest/i.test(z.name)), zones.map((z) => z.name));
  let closeSeen = 0, cards = 0;
  for (let t = 0; t <= 60; t += 1) {
    const s = tl.sample(Math.min(t, tl.tEnd));
    const rows = S.leadRows(s, meta, { zones });
    const n = S.countRows(rows);
    const st = n.ok + n.break + n.fell + n.close, ac = n.walking + n.working + n.resting + n.down;
    const zn = Object.values(n.zones).reduce((x, y) => x + y, 0);
    check(`t=${t}: 16 rows, statuses / activities / zones add up to 16`, rows.length === 16 && st === 16 && ac === 16 && zn === 16, { st, ac, zn });
    s.vehicles.forEach((v) => {
      if (v.worst >= 0 && v.cmd >= 1) {
        closeSeen++;
        const r = rows[v.worst];
        check(`t=${t}: worker ${r.id} acted on by ${v.id} (${v.cmd}) is a close call`, r.status === 'close' || r.status === 'fell' || r.status === 'break', r.status);
      }
    });
    for (const r of rows) {
      const line = S.cardLine(r);
      cards++;
      if (!CARD.test(line)) { check(`t=${t}: card line shape`, false, line); break; }
      if (BODY.test(line)) { check(`t=${t}: no body data in the card`, false, line); break; }
      // SLOW / STOP on a card only for the worker the machine acts on (else distance only)
      if (/\((SLOW|STOP),/.test(line) && !(r.machine && r.machine.acts)) { check(`t=${t}: SLOW / STOP named only for the worker it acts on`, false, line); break; }
    }
    // the headline's rest = the summary strip's counts (never on_site - k)
    const hl = S.headline(rows, s, meta);
    if (hl.status !== 'ok' && !(hl.sub || '').startsWith(`${n.ok} OK`)) check(`t=${t}: headline sub starts with the OK count`, false, { hl, ok: n.ok });
  }
  check('the run has close calls (machines slow / stop for people)', closeSeen > 0, closeSeen);
  check('card lines checked', cards === 61 * 16, cards);

  // synthetic statuses on one sampled state (copied rows, the timeline's state object is reused)
  const s = tl.sample(20);
  const clone = { ...s, frame: null, workers: s.workers.map((w) => ({ ...w })), vehicles: s.vehicles.map((v) => ({ ...v, worst: -1, cmd: 0, failsafe: false })) };
  const row = (j) => S.leadRows(clone, meta, { zones })[j];
  check('no machine acting, risk 0: OK', row(3).status === 'ok', row(3));
  clone.workers[3].risk = 1; check('risk 1 (caution) stays OK', row(3).status === 'ok');
  clone.workers[3].risk = 2; check('risk 2 -> Needs a break', row(3).status === 'break');
  clone.workers[3].risk = 3; check('risk 3 -> Needs a break', row(3).status === 'break');
  clone.vehicles[0].worst = 3; clone.vehicles[0].cmd = 2;
  check('break beats close call', row(3).status === 'break');
  clone.workers[3].risk = 0;
  check('machine STOP for the worker -> Close call', row(3).status === 'close' && /STOP/.test(S.cardLine(row(3))), S.cardLine(row(3)));
  clone.workers[3].fallen = true; clone.workers[3].risk = 3;
  check('fallen -> Fell down, activity Down, beats break and close', row(3).status === 'fell' && row(3).activity === 'down', row(3));
  clone.workers[3].fallen = false; clone.workers[3].falling = true;
  check('falling -> Fell down', row(3).status === 'fell');
  clone.workers[3].falling = false; clone.workers[3].risk = 0; clone.vehicles[0].worst = -1; clone.vehicles[0].cmd = 0;
  clone.workers[5].speed = 1.2; check('1.2 m/s -> Walking', row(5).act === 'walking');
  clone.workers[5].speed = 0; const r5 = row(5);
  check('still, outside the camp -> Working or Resting by place', r5.zone === 'camp' ? r5.act === 'resting' || r5.act === 'working' : r5.act === 'working', r5);
  // safety off (crossing_nosafety style): no close calls
  const rowsOff = S.leadRows({ ...clone, vehicles: clone.vehicles.map((v) => ({ ...v, worst: 2, cmd: 2 })) }, { ...meta, safety: false }, { zones });
  check('safety off: no close calls', rowsOff.every((r) => r.status !== 'close'));
  // filters
  const rows = S.leadRows(tl.sample(20), meta, { zones });
  check('filter all matches every row', rows.every((r) => S.matches(r, { status: 'all' })) && !S.filterOn({ status: 'all' }));
  const z = rows[0].zone;
  check('zone filter', rows.filter((r) => S.matches(r, { status: 'all', zone: z })).length === S.countRows(rows).zones[z] && S.filterOn({ zone: z }));
  check('activity filter', rows.filter((r) => S.matches(r, { activity: 'walking' })).length === S.countRows(rows).walking);
  // headline
  const okRows = rows.map((r) => ({ ...r, status: 'ok' }));
  check('headline: all OK', S.headline(okRows).text === 'All 16 workers are OK', S.headline(okRows));
  const one = okRows.map((r, j) => (j === 4 ? { ...r, status: 'fell' } : r));
  check('headline: a fall comes first', S.headline(one).status === 'fell' && /^Worker \d+ fell down/.test(S.headline(one).text), S.headline(one));
  // break + close on the same screen: the headline's rest agrees with the OK and Close calls tiles
  const bc = okRows.map((r, j) => (j === 8 ? { ...r, status: 'break' } : j === 2 ? { ...r, status: 'close' } : r));
  const hbc = S.headline(bc), nbc = S.countRows(bc);
  check('headline break + close: "14 OK · 1 close call" (= tiles)', hbc.status === 'break' && hbc.sub === '14 OK · 1 close call' && nbc.ok === 14 && nbc.close === 1, hbc);
  const hcc = S.headline(okRows.map((r, j) => (j < 3 ? { ...r, status: 'close' } : r)));
  check('headline 3 close calls: "13 OK"', hcc.sub === '13 OK' && /^3 close calls/.test(hcc.text), hcc);
  const hf = S.headline(okRows.map((r, j) => (j === 4 ? { ...r, status: 'fell' } : j === 5 ? { ...r, status: 'break' } : r)));
  check('headline fall + break: "14 OK · 1 needs a break"', hf.status === 'fell' && hf.sub === '14 OK · 1 needs a break', hf);
  // machine text: SLOW / STOP only when the machine acts on this worker
  check('machineText acts', S.machineText({ name: 'Backhoe BH1', cmd: 'SLOW', r: 7.2, acts: true }) === 'near Backhoe BH1 (SLOW, 7 m)');
  check('machineText not acting: distance only', S.machineText({ name: 'Crane CR1', cmd: 'SLOW', r: 16.6, acts: false }) === 'near Crane CR1, 17 m');
  // names
  check('workerName', S.workerName('arm-09') === 'Worker 9' && S.workerName('worker-12') === 'Worker 12' && S.workerName('arm-fab0') === 'arm-fab0');
  // the real band has one name in every tab (judge-view/team-bridge.js ALIAS arm-fab0 -> arm-26)
  check('bandName: arm-fab0 -> Worker 26, unknown band -> null', S.bandName('arm-fab0') === 'Worker 26' && S.bandName('arm-02') === null && S.bandName(null) === null);
  const lv = S.leadRows(tl.sample(20), meta, { zones, liveIndex: 8, liveDev: 'arm-fab0' });
  check('live row: Worker 26 (crew id kept), the others keep their crew names', lv[8].name === 'Worker 26' && lv[8].num === 26 && lv[8].id === 'arm-09' && lv[8].live && lv[7].name === 'Worker 8' && !lv[7].live, lv[8]);
  check('live row: card line says Worker 26', /^Worker 26 · /.test(S.cardLine(lv[8])), S.cardLine(lv[8]));
  const lv2 = S.leadRows(tl.sample(20), meta, { zones, liveIndex: 8, liveDev: 'arm-02' });
  check('live row of a band without an alias keeps the crew name', lv2[8].name === 'Worker 9' && lv2[8].live, lv2[8]);
  check('crew numbers 1-16 do not collide with 26', lv.every((r) => r.j === 8 || r.num !== 26));
  check('machineName', S.machineName({ id: 'backhoe-1', kind: 'backhoe_loader' }) === 'Backhoe BH1' && S.machineName({ id: 'crane-1', kind: 'wrecking_crane' }) === 'Crane CR1');
}

// ------------------------------------------------------------------ part 2: the page
const SNAP = `(() => {
  const vis = (q) => { const e = document.querySelector(q); if (!e) return null; const cs = getComputedStyle(e); const r = e.getBoundingClientRect();
    return cs.display !== 'none' && cs.visibility !== 'hidden' && r.width > 0 && r.height > 0 ? [r.left, r.top, r.right, r.bottom].map(Math.round) : false; };
  const i = __px.lead.info();
  return {
    lead: document.body.classList.contains('px-lead'), info: { on: i.on, active: i.active, counts: i.counts, filter: i.filter, hover: i.hover, pinned: i.pinned, follow: i.follow, byDrive: i.byDrive, card: i.card,
      dims: i.rows.filter((r) => r.dim).length, rows: i.rows.map((r) => [r.j, r.status, r.dim ? 1 : 0]) },
    hidden: { tl: vis('.hud-tl'), tr: vis('.hud-tr'), bottom: vis('.hud-bottom'), sbx: vis('.sbx') },
    shown: { top: vis('.ld-top'), col: vis('.ld-col'), legend: vis('.ld-legend'), mode: vis('.px-mode'), btns: vis('.ld-btns'), footer: vis('#px-footer') },
    card: vis('.ld-card'), mach: vis('.ld-mach'), leader: vis('.ld-leader'),
    kpi: [...document.querySelectorAll('.ld-kpi')].map((k) => (k.querySelector('.v') || {}).textContent),
    footer: (document.querySelector('#px-footer') || {}).textContent || '',
    text: document.querySelector('.ld-ui') ? document.querySelector('.ld-ui').textContent : '',
    layers: { ...__px.app.layers }, W: innerWidth, H: innerHeight,
  };
})()`;
const SCREEN = (j) => `(() => { const app = __px.app, mk = app.lead.markers[${j}]; const w = app.views[0].state.workers[${j}];
  const p = (mk ? mk.pin.position.clone() : app.camera.position.clone().set(w.x, 2, -w.y)).project(app.camera);
  const g = app.camera.position.clone().set(w.x, 0.05, -w.y).project(app.camera);
  const X = (v) => (v.x * 0.5 + 0.5) * innerWidth, Y = (v) => (-v.y * 0.5 + 0.5) * innerHeight;
  return [(X(p) + X(g)) / 2, (Y(p) + Y(g)) / 2]; })()`;
const EV = (type, x, y) => `__px.app.renderer.domElement.dispatchEvent(new PointerEvent('${type}', { clientX: ${x}, clientY: ${y}, button: 0, pointerId: 1, bubbles: true }))`;
const overlap = (p, q) => p && q && p[0] < q[2] - 1 && q[0] < p[2] - 1 && p[1] < q[3] - 1 && q[1] < p[3] - 1;

async function pageTests() {
  if (!existsSync(PAGE)) { check('built page exists (node tools/build.mjs)', false, PAGE); return; }
  await withLock('browser', async () => {
    for (const [W, H] of [[1536, 864], [1280, 720]]) {
      where = `lead ${W}x${H}`;
      const { page, close } = await launch({ w: W, h: H, angle: a.angle, quiet: true });
      try {
        await page.goto(toUrl(PAGE + '?lead=1&warm=0'));
        await page.waitReady(90000);
        await page.evaluate('__px.setTime(20); __px.app.frame(0); __px.app.frame(0)');
        await page.waitFrames(3);
        await sleep(400);                 // the panels refresh at 4 Hz
        await page.waitFrames(2);
        let r = await page.evaluate(SNAP);
        check('lead mode on at boot', r.lead && r.info.on && r.info.active, r.info);
        check('developer panels hidden', Object.values(r.hidden).every((v) => v === false || v === null), r.hidden);
        check('lead panels shown', Object.values(r.shown).every((v) => Array.isArray(v)), r.shown);
        const inside = (b) => b && b[0] >= -1 && b[1] >= -1 && b[2] <= W + 1 && b[3] <= H + 1;
        check('lead panels inside the viewport', ['top', 'col', 'legend', 'mode', 'btns'].every((k) => inside(r.shown[k])), r.shown);
        const P = r.shown;
        check('lead panels do not overlap', !overlap(P.top, P.col) && !overlap(P.top, P.mode) && !overlap(P.legend, P.col) && !overlap(P.col, P.mode) && !overlap(P.btns, P.footer)
          && !overlap(P.btns, P.col) && !overlap(P.btns, P.legend), P);
        check('footer stays', /Simulation only\. Not safety-certified\./.test(r.footer), r.footer);
        check('simulated data labelled', /Simulated/.test(r.text), r.text.slice(0, 200));
        check('no body data in the lead panels', !BODY.test(r.text), r.text.match(BODY));
        const c = r.info.counts;
        check('summary adds up to 16', c.on_site === 16 && c.ok + c.break + c.fell + c.close === 16, c);
        check('summary strip = counts', JSON.stringify(r.kpi) === JSON.stringify([c.on_site, c.ok, c.break, c.fell, c.close].map(String)), { kpi: r.kpi, c });
        check('developer layers off (site map, pulses, paths)', r.layers.sitemap === false && r.layers.pulses === false && r.layers.paths === false, r.layers);

        // hover -> card
        const j = 8;
        const [x, y] = await page.evaluate(SCREEN(j));
        await page.evaluate(EV('pointermove', x, y));
        await page.waitFrames(3);
        r = await page.evaluate(SNAP);
        check('hover shows the worker card', r.info.hover === j && /Worker 9/.test(r.info.card), { hover: r.info.hover, card: r.info.card, x, y });
        check('card: status only, no body data', /Status/.test(r.info.card) && !BODY.test(r.info.card), r.info.card);
        // click -> pin + follow
        await page.evaluate(EV('pointerdown', x, y) + ';' + EV('pointerup', x, y));
        await page.waitFrames(3);
        r = await page.evaluate(SNAP);
        check('click pins and follows', r.info.pinned === j && r.info.follow === true && /Worker 9/.test(r.info.card), { pinned: r.info.pinned, follow: r.info.follow });
        await page.waitFrames(3);
        r = await page.evaluate(SNAP);
        check('pinned card docks under the summary strip, off the right column', Array.isArray(r.card) && r.card[1] >= r.shown.top[3] && !overlap(r.card, r.shown.top) && !overlap(r.card, r.shown.col), { card: r.card, top: r.shown.top, col: r.shown.col });
        check('pinned card: leader line shown', Array.isArray(r.leader), r.leader);
        await page.evaluate("window.dispatchEvent(new KeyboardEvent('keydown', { key: 'Escape', bubbles: true }))");
        await page.waitFrames(3);
        r = await page.evaluate(SNAP);
        check('Esc lets go', r.info.pinned === -1 && r.info.follow === false, r.info.pinned);
        // pin again, then a click on empty ground lets go
        await page.evaluate(`__px.lead.pin(${j})`);
        await page.waitFrames(40);
        const g = [Math.round(W * 0.35), Math.round(H * 0.92) - 60];
        const gp = await page.evaluate(`__px.lead.pick(${g[0]}, ${g[1]})`);
        if (gp === -1) {
          await page.evaluate(EV('pointerdown', g[0], g[1]) + ';' + EV('pointerup', g[0], g[1]));
          await page.waitFrames(3);
          r = await page.evaluate(SNAP);
          check('a click on empty ground lets go', r.info.pinned === -1, r.info.pinned);
        }
        await page.evaluate('__px.lead.unpin()');
        // a camera change lets go of a pinned worker (else the follow keeps the orbit centre on it)
        await page.evaluate(`__px.lead.pin(${j}); __px.app.setCam('orbit'); __px.app.frame(0)`);
        await page.waitFrames(2);
        r = await page.evaluate(SNAP);
        check('setCam(orbit) lets go of the pinned worker', r.info.pinned === -1 && r.info.follow === false, { pinned: r.info.pinned });
        // the drive's follow camera becomes a pin that lasts only while the screen is live
        await page.evaluate(`__px.app.views[0].focusW = ${j}; __px.app.setCam('follow')`);
        r = await page.evaluate(SNAP);
        check('setCam(follow) -> a drive pin', r.info.pinned === j && r.info.byDrive === true, { pinned: r.info.pinned, byDrive: r.info.byDrive });
        await sleep(700);
        await page.waitFrames(3);
        r = await page.evaluate(SNAP);
        check('drive pin let go when the screen is not live (SIMULATION)', r.info.pinned === -1 && r.info.byDrive === false, { pinned: r.info.pinned, byDrive: r.info.byDrive });
        // a tall mode bar (the hub-connected waiting card; the REPLAY card after Stop is as tall): the view
        // buttons and the machines stay on screen (state set directly: no poll timer, frame() keeps it)
        const tall = await page.evaluate(`(() => { const sb = __px.sandbox; if (!sb || !sb.mode || !sb.mode.sw) return false; const sw = sb.mode.sw;
          sw._set('waiting', sw._card('waiting', 'Hub connected, but no armband is sending data. Is the band switched on and on the same Wi-Fi as the hub?', { cls: 'warn', note: 'Not sending now: arm-fab0', btns: [{ id: 'cancel', text: 'Cancel' }] })); return true; })()`);
        check('the sandbox mode switch is there (tall bar test)', tall);
        if (tall) {
          await sleep(1300);
          await page.waitFrames(3);
          r = await page.evaluate(SNAP);
          const S2 = r.shown;
          check('tall mode bar: the bar is taller', S2.mode && S2.mode[3] - S2.mode[1] > 120, S2.mode);
          check('tall mode bar: view buttons on screen, above the footer, off the column', inside(S2.btns) && !overlap(S2.btns, S2.footer) && !overlap(S2.btns, S2.col) && S2.col[1] >= S2.mode[3], S2);
          check('tall mode bar: the machines panel still shows', Array.isArray(r.mach) && r.mach[3] - r.mach[1] >= 40 && r.mach[3] <= S2.btns[1], { mach: r.mach, btns: S2.btns });
          check('tall mode bar: no "Advanced (What if…)" link or drive sentence in the bar', await page.evaluate(`(() => { const d = document.querySelector('.px-mode .pm-disc'), l = document.querySelector('.px-mode .pm-sim-line'); return (!d || getComputedStyle(d).display === 'none') && (!l || getComputedStyle(l).display === 'none'); })()`));
          await page.evaluate(`__px.sandbox.mode.sw._set('idle', null)`);
          await sleep(1200);
        }
        // filter: dim, not hide
        await page.evaluate(`__px.lead.filter({ status: 'close' })`);
        await page.waitFrames(3);
        r = await page.evaluate(SNAP);
        const nClose = r.info.counts.close;
        check('Close call filter dims the others', r.info.dims === 16 - nClose && r.info.rows.every(([, st, d]) => (st === 'close') === !d), r.info.rows);
        const shown = await page.evaluate('__px.app.lead.group.visible && __px.app.lead.markers.filter((m) => m && m.g.visible).length');
        check('dimmed workers keep their markers (not hidden)', shown === 16, shown);
        await page.evaluate(`__px.lead.filter({ activity: 'walking' })`);
        await page.evaluate(`document.querySelector('.ld-kpi[data-k="on_site"]').click(); __px.app.frame(0)`);
        await page.waitFrames(2);
        r = await page.evaluate(SNAP);
        check('On site tile clears every filter (status and activity)', r.info.filter.status === 'all' && !r.info.filter.activity && !r.info.filter.zone && r.info.dims === 0, r.info.filter);
        // toggle off / on (L key, API)
        await page.evaluate("window.dispatchEvent(new KeyboardEvent('keydown', { key: 'l', bubbles: true })); __px.app.frame(0)");
        await page.waitFrames(3);
        r = await page.evaluate(SNAP);
        check('L leaves the lead view: developer panels back', !r.lead && !r.info.active && Array.isArray(r.hidden.bottom), { lead: r.lead, bottom: r.hidden.bottom });
        check('developer layers restored', r.layers.sitemap === true, r.layers);
        await page.evaluate('__px.lead.on(true)');
        await page.waitFrames(3);
        r = await page.evaluate(SNAP);
        check('__px.lead.on(true) enters again', r.lead && r.info.active && r.layers.sitemap === false);
        check('0 page errors', page.errors.length === 0, page.errors.slice(0, 3));
        check('0 console errors', page.consoleErrors.length === 0, page.consoleErrors.slice(0, 3));
      } finally { await close(); }
    }
    // plain view: unchanged, with the button
    where = 'plain 1536x864';
    const { page, close } = await launch({ w: 1536, h: 864, angle: a.angle, quiet: true });
    try {
      await page.goto(toUrl(PAGE + '?warm=0'));
      await page.waitReady(90000);
      await page.evaluate('__px.setTime(20); __px.app.frame(0)');
      await page.waitFrames(3);
      let r = await page.evaluate(SNAP);
      check('plain view: no lead mode', !r.lead && !r.info.on && !r.info.active && r.shown.top === false, { lead: r.lead, on: r.info.on });
      check('plain view: toolbar / timeline and the site map layer shown', Array.isArray(r.hidden.bottom) && r.layers.sitemap === true, { hidden: r.hidden, sitemap: r.layers.sitemap });
      const btn = await page.evaluate("(() => { const b = document.querySelector('.hud .toolbar button.ld-enter'); return b && b.offsetParent ? b.textContent : null; })()");
      check('plain view: "Site lead view" button', btn === 'Site lead view', btn);
      await page.evaluate("document.querySelector('.hud .toolbar button.ld-enter').click(); __px.app.frame(0)");
      await page.waitFrames(3);
      r = await page.evaluate(SNAP);
      check('the button enters the lead view', r.lead && r.info.active, r.info);
      check('0 page errors', page.errors.length === 0, page.errors.slice(0, 3));
      check('0 console errors', page.consoleErrors.length === 0, page.consoleErrors.slice(0, 3));
    } finally { await close(); }
  });
}

await unit();
if (!a.unit) await pageTests();
for (const f of failures) console.error('FAIL ' + f);
console.log(`[lead] ${pass} passed, ${fail} failed`);
process.exit(fail ? 1 : 0);
