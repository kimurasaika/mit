// test_story.mjs - node tests of the story film's 2D insets (?present=story, BUILD-SPEC section 5).
//
//   cd proximity-3d
//   node tools/test_story.mjs [--verbose]
//
// OVERLAYS section (src/story/overlay_model.js, overlays.js, overlays_css.js, actors_story.js):
//   1 every pure model function on inline fixtures (the planned numbers of BUILD-SPEC 2.1)
//   2 firmware texts byte-equal to armband-system/firmware (armband_app.cpp 995-998 / 1014-1104,
//     fall_flow.h 87-91, fall_flow.cpp leftS, config.h VIB_* / ACK_CLICK_WINDOW_MS) and the hub
//     banner texts equal to armband-system/hub/web/app.js:20-22 (the FALL_TEXT functions are
//     evaluated from the source); cfmt() cross-checked against Python's C-style % formatting
//   3 k = 5 suppression (kSuppress) against data/story/story_shifts.js cells when present
//   4 the model functions on data/story/*.js when present (real exports, same schema)
//   5 data/jos3_curve.js and data/construction_site.js (read only) through the model
//   6 no hero-name literal in the overlay files (the name is read from meta.story.hero)
// Reads only. Writes nothing. No browser, no server, no network.

import assert from 'node:assert/strict';
import { readFileSync, existsSync } from 'node:fs';
import { spawnSync } from 'node:child_process';
import path from 'node:path';
import vm from 'node:vm';
import { fileURLToPath, pathToFileURL } from 'node:url';

const ROOT = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..');
const ARM = path.resolve(ROOT, '..', 'armband-system');
const VERBOSE = process.argv.includes('--verbose');
const M = await import(pathToFileURL(path.join(ROOT, 'src/story/overlay_model.js')).href);

let pass = 0, fail = 0, skip = 0;
const fails = [];
async function test(name, fn) {
  try {
    const r = await fn();
    if (r === 'skip') { skip++; console.log(`  skip  ${name}`); return; }
    pass++;
    if (VERBOSE) console.log(`  ok    ${name}`);
  } catch (e) {
    fail++;
    fails.push(name);
    console.log(`  FAIL  ${name}\n        ${String((e && e.message) || e).split('\n').join('\n        ')}`);
  }
}

/** load data/*.js files (classic scripts assigning window.PX_DATA[...]) in a vm context */
function loadData(files) {
  const window = { PX_DATA: {} };
  const ctx = vm.createContext({ window });
  for (const f of files) vm.runInContext(readFileSync(f, 'utf8'), ctx, { filename: f });
  // plain objects of this realm (deepStrictEqual compares prototypes)
  return JSON.parse(JSON.stringify(window));
}

// ------------------------------------------------------------------------------- fixtures

const HERO = { id: 'arm-10', j: 1, name: 'Min', role: 'Labourer', origin: 'Myanmar migrant worker' };
const CLOCK = { shift_start_min: 480, min_per_s: 2.0, label: 'time-lapse · model' };
const TIMERS = { fall_check_s: 15, fall_countdown_s: 30 };
const FALL = { v: 1, run: 'fall', seed: 0, standin: true, hero: HERO, clock: CLOCK, t_warning: 25.5, t_danger: 61.0, t_peak: 69.5,
  fall_at: 69.5, fall_event_t: 70.5, fall_xy: [52.7, 2.23], lying_xy: [53.25, 2.18], fall_dir: -0.088, ok_press: [26.5, 62.0],
  ok_prompt_t: 85.5, help_t: 115.5, rest: null,
  helpers: [{ id: 'arm-16', j: 3, t_start: 115.5, t_arrive: 133, walk_m: 28, straight_m: 22, stop_xy: [53.2, 1.3] },
    { id: 'arm-11', j: 2, t_start: 115.5, t_arrive: 124, walk_m: 13.6, straight_m: 10.1, stop_xy: [53.3, 3.1] }],
  machine: { id: 'backhoe-1', i: 0, t_stop: 70.5, latched: true }, drop_x: 61, duration: 141, timers: TIMERS };
const REST = { ...FALL, run: 'rest', fall_at: null, fall_event_t: null, fall_xy: null, lying_xy: null, ok_press: [], ok_prompt_t: null,
  help_t: null, helpers: [], machine: null, rest: { t_go: 62.0, t_arrive: 86.4, walk_m: 31.7, xy: [42, 32], zone: 'rebar_yard' } };
const NOBAND = { ...FALL, run: 'noband', ok_press: [], helpers: [], machine: null };
// hero health rows [t, risk, psi, core, hr, state, alertness, fall] (step function)
const ROWS = [[0, 'unknown', null, 37.1, null, 'worn', null, 0], [0.5, 'caution', 1.8, 36.98, 100, 'working', null, 0],
  [25.5, 'warning', 3.8, 37.95, null, 'working', null, 0], [61, 'danger', 6, 38.57, null, 'working', null, 0],
  [70.5, 'danger', 6.2, 38.61, null, 'working', null, 1]];
const AGG = { kind: 'story_shifts', v: 1, k_min: 5, seed0: 100, n_shifts: 5, hours: [8, 9, 10, 11, 12, 13, 14, 15],
  zones: [{ id: 'laydown', name: 'Laydown', rect: [30, 2, 47, 16], roofed: false }, { id: 'earthworks', name: 'Pit', rect: [47, 2, 86, 16], roofed: false },
    { id: 'rebar_yard', name: 'Rebar shed', rect: [34, 30, 44, 38], roofed: true }],
  cols: ['n_workers', 'heat_warn', 'heat_min', 'close_calls'],
  cells: { laydown: [[9, 0, 0, 0], [9, 1, 4, 1], [10, 2, 9, 0], [11, 3, 20, 2], [10, 3, 26, 0], [12, 5, 41, 1], [12, 6, 44, 0], [9, 2, 30, 0]],
    earthworks: [[6, 0, 0, 3], [6, 1, 2, 2], null, [7, 1, 6, 1], [6, 2, 11, 0], [8, 3, 18, 2], [7, 2, 15, 1], null],
    rebar_yard: [null, null, [5, 0, 0, 0], [5, 0, 3, 0], null, [6, 1, 5, 0], null, null] },
  close_call_pts: [[58.4, 0.3, 'STOP'], [54.1, 2.3, 'SLOW']], totals: { heat_warn: 37, heat_min: 234, close_calls: 16 },
  top_zone: { id: 'laydown', name: 'Laydown', hours: [13, 14], shade_walk_m: 27.3, shade_target: 'rebar_yard', from_xy: [44, 3] },
  assumptions: [], note: 'Simulated shifts. Places, not people. Zone x hour totals only.' };

console.log('[test_story] OVERLAYS');

// ------------------------------------------------------------------------------ 1. printf

await test('cfmt: firmware formats (hand-checked C printf results)', () => {
  assert.equal(M.cfmt('%-8.8s %7s', 'arm-10', 'WARNING'), 'arm-10   WARNING');
  assert.equal(M.cfmt('%-8.8s %7s', 'arm-10', 'DANGER'), 'arm-10    DANGER');
  assert.equal(M.cfmt('%-8.8s %7s', 'arm-10-long', 'OK'), 'arm-10-l      OK');
  assert.equal(M.cfmt('FALL?%3d', 15), 'FALL? 15');
  assert.equal(M.cfmt('FALL?%3d', 0), 'FALL?  0');
  assert.equal(M.cfmt('OK?%5d', 30), 'OK?   30');
  assert.equal(M.cfmt('Core %5.2f C%s', Math.fround(37.95), ''), 'Core 37.95 C');
  assert.equal(M.cfmt('Core %5.2f C%s', Math.fround(9.5), ''), 'Core  9.50 C');
  assert.equal(M.cfmt('%4.1f', Math.fround(3.8)), ' 3.8');
  assert.equal(M.cfmt('%4.1f', Math.fround(10)), '10.0');
  assert.equal(M.cfmt('%5.2f', 37.125), '37.12');      // exact tie -> even (C)
  assert.equal(M.cfmt('%5.2f', 37.375), '37.38');
  assert.equal(M.cfmt('%d%%', 5), '5%');
  assert.equal(M.row16('0123456789abcdefXYZ'), '0123456789abcdef');
});

await test('cfmt == Python C-style % formatting (same values, float32 inputs)', () => {
  const vals = [36.98, 37.95, 38.57, 39.54, 37.125, 0.05, 9.995, 38.16, 38.175, 10, 3.8, 4.4, 6, 9.95, 0.25];
  const cases = [['%-8.8s %7s', ['arm-10', 'WARNING']], ['%-8.8s %7s', ['arm-10', 'OK']], ['%-8.8s %7s', ['a-very-long-id', 'DANGER']],
    ...[0, 1, 9, 10, 15, 99, 100].map((n) => ['FALL?%3d', [n]]), ...[0, 1, 9, 30, 12345, 123456].map((n) => ['OK?%5d', [n]]),
    ...vals.map((v) => ['Core %5.2f C%s', [Math.fround(v), '']]), ...vals.map((v) => ['%4.1f', [Math.fround(v)]]),
    ['PSI%s %s', [' 3.8', '']], ['PSI%s %s', [' ---', 'moderate']],
    ...[0, 61, 99.5, 104, 180].map((v) => ['%3.0f', [Math.fround(v)]]), ['Act %-8s', ['--']], ['Act %-8s', ['moderate']],
    ['HR %s C%s%s', ['---', '38.0', ' SIM']], ['HR %s C%s%s', ['104', '--.-', '']]];
  const py = 'import json,sys\nc=json.load(sys.stdin)\nprint(json.dumps([f % tuple(a) for f, a in c]))';
  const r = spawnSync('python', ['-B', '-c', py], { input: JSON.stringify(cases), encoding: 'utf8' });
  if (r.error || r.status !== 0) { console.log('        (python not available: ' + ((r.error && r.error.message) || r.stderr) + ')'); return 'skip'; }
  const want = JSON.parse(r.stdout);
  cases.forEach(([f, a], i) => assert.equal(M.cfmt(f, ...a), want[i], `${f} ${JSON.stringify(a)}`));
});

// --------------------------------------------------------------------- 2. firmware + hub texts

const armOk = existsSync(path.join(ARM, 'firmware/lib/core/armband_app.cpp'));
const lines = (f) => readFileSync(path.join(ARM, f), 'utf8').split(/\r?\n/);
/** 1-based line numbers where a C string literal "s" occurs */
const litLines = (L, s) => L.map((l, i) => (l.includes(JSON.stringify(s)) ? i + 1 : 0)).filter(Boolean);

await test('FW: risk words armband_app.cpp:1010-1013 and the page formats in composePage (1029-1126)', () => {
  if (!armOk) return 'skip';
  const L = lines('firmware/lib/core/armband_app.cpp');
  assert.match(L[1009], /case Risk::Caution: return "CAUTION";/);
  assert.match(L[1010], /case Risk::Warning: return "WARNING";/);
  assert.match(L[1011], /case Risk::Danger: return "DANGER";/);
  assert.match(L[1012], /default: return "OK";/);
  assert.deepEqual(M.FW.risk, { caution: 'CAUTION', warning: 'WARNING', danger: 'DANGER' });
  assert.equal(M.FW.riskDefault, 'OK');
  const start = L.findIndex((l) => l.startsWith('void ArmbandApp::composePage('));
  let end = start; while (end < L.length && L[end] !== '}') end++;
  assert.ok(start + 1 >= 1029 && start + 1 <= 1033, `composePage starts at ${start + 1}, cited 1029`);
  // every page format literal lies in the cited lines 1029-1126 (the function runs on to ${end + 1})
  const inPage = (s, lo = 1029, hi = Math.min(1126, end + 1)) => {
    const at = litLines(L, s).filter((n) => n >= lo && n <= hi);
    assert.ok(at.length, `"${s}" not in armband_app.cpp ${lo}-${hi}`);
    return at;
  };
  assert.equal(inPage(M.FW.head)[0], 1035);
  assert.ok(inPage(M.FW.buttonOk).includes(1084), '"Button: OK" row 1 at 1084');
  assert.ok(inPage(M.FW.act).includes(1093), '"Act %-8s" row 3 at 1093');
  assert.ok(inPage(M.FW.actNone).includes(1093));
  assert.ok(inPage(M.FW.hrCore).includes(1116), '"HR %s C%s%s" row 6 at 1116');
  assert.ok(inPage(M.FW.hrNum).includes(1110) && inPage(M.FW.hrNone).includes(1110));
  assert.ok(inPage(M.FW.coreNum).includes(1111) && inPage(M.FW.coreNone).includes(1111));
  assert.ok(inPage(M.FW.scnNone).includes(1125), '"1=OK 2=SOS" row 7 at 1125');
  assert.match(L[1115], /rowf\(page_\[6\], "HR %s C%s%s", hrs, cs, \(sim & \(DEMO_SIM_HR \| DEMO_SIM_CORE\)\) \? " SIM" : ""\);/);
  // the row order on the fall pages: big row 0, then rows 2, 3, 4 ("Press button" is on two pages)
  for (const [L0, idx] of [[M.FW.fallCheck, 1047], [M.FW.fallCountdown, 1052], [M.FW.fallHelp, 1057]]) {
    L0.forEach((s, k) => assert.ok(inPage(s, 1047, 1060).includes(idx + k), `"${s}" not at line ${idx + k}`));
  }
  // banner after a click OKs an alarm (onButtonClick: flash) and its time on screen
  assert.match(L[833], /flash\(now, "ALARM OK", "Alarm stopped"\);/);
  assert.deepEqual(M.FW.flashAck, ['ALARM OK', 'Alarm stopped']);
  assert.match(L.slice(10, 13).join('\n'), new RegExp(`#define DISPLAY_FLASH_MS ${M.FW.flashMs}UL`));
  assert.match(L.slice(1001, 1008).join('\n'), /vsnprintf\(dst, 17, fmt, ap\)/);   // 16 characters per row
});

await test('FW: timers fall_flow.h:87-91, leftS rounding, help beep period, Button: OK window (config.h)', () => {
  if (!armOk) return 'skip';
  const H = lines('firmware/lib/core/fall_flow.h');
  assert.match(H.slice(86, 92).join('\n'), /#define FALL_FLOW_CHECK_MS 15000UL/);
  assert.match(H.slice(86, 92).join('\n'), /#define FALL_FLOW_COUNTDOWN_MS 30000UL/);
  assert.equal(M.FW.checkMs, 15000);
  assert.equal(M.FW.countdownMs, 30000);
  const C = readFileSync(path.join(ARM, 'firmware/lib/core/fall_flow.cpp'), 'utf8');
  assert.match(C, /return \(int\)\(\(len - el \+ 999\) \/ 1000\);/);
  assert.match(C, /kHelpOnMs = 600, kHelpEveryMs = 3000;/);
  assert.equal(M.FW.helpEveryS, 3);
  const cfg = readFileSync(path.join(ARM, 'firmware/include/config.h'), 'utf8');
  const def = (n) => { const m = cfg.match(new RegExp(`#define ${n} (\\d+)U?L?\\b`)); assert.ok(m, n); return +m[1]; };
  assert.equal(def('VIB_GAP_MS'), M.FW.vib.gapMs);
  assert.equal(def('VIB_WARNING_N'), M.FW.vib.warning.n);
  assert.equal(def('VIB_WARNING_ON_MS'), M.FW.vib.warning.onMs);
  assert.equal(def('VIB_DANGER_N'), M.FW.vib.danger.n);
  assert.equal(def('VIB_DANGER_ON_MS'), M.FW.vib.danger.onMs);
  assert.equal(def('ACK_CLICK_WINDOW_MS'), M.FW.ackWindowMs);
  const A = readFileSync(path.join(ARM, 'firmware/lib/core/alarm_ack.cpp'), 'utf8');
  assert.match(A, /now - patAt_ < lengthMs\(pat_\) \+ ACK_CLICK_WINDOW_MS/);
  assert.match(A, /return \(uint32_t\)n \* \(onMs \+ VIB_GAP_MS\);/);
  assert.equal(M.ackWindowS('warning'), 4.1);
  assert.equal(M.ackWindowS('danger'), 5.55);
  // leftS = FallFlow::leftS
  assert.equal(M.leftS(15000, 0), 15);
  assert.equal(M.leftS(15000, 0.5), 15);
  assert.equal(M.leftS(15000, 13.9), 2);
  assert.equal(M.leftS(15000, 14.99), 1);
  assert.equal(M.leftS(15000, 15), 0);
  assert.equal(M.leftS(30000, 29.2), 1);
});

await test('HUB: banner texts equal hub/web/app.js:20-22 (FALL_TEXT evaluated from the source)', () => {
  const f = path.join(ARM, 'hub/web/app.js');
  if (!existsSync(f)) return 'skip';
  const L = readFileSync(f, 'utf8').split(/\r?\n/);
  const at = L.findIndex((l) => /const FALL_TEXT = \{/.test(l));
  assert.equal(at + 1, 20, 'FALL_TEXT moved from app.js:20');
  const src = L.slice(at, at + 3).join('\n');
  assert.match(src, /help: \(\) => "HELP: worker may be down" \};$/);
  const FT = new Function(src.replace(/^\s*const FALL_TEXT = /, 'return ').replace(/;\s*$/, ''))();
  for (const n of [0, 1, 7, 15, 30]) {
    assert.equal(M.HUB_TEXT.check(n), FT.check(n));
    assert.equal(M.HUB_TEXT.countdown(n), FT.countdown(n));
  }
  assert.equal(M.HUB_TEXT.help(), FT.help());
});

// ------------------------------------------------------------------------- 1. model functions

await test('bandPage: heat pages, Button: OK until the ok_press, ALARM OK banner', () => {
  let p = M.bandPage(FALL, ROWS, 25.5);
  assert.equal(p.kind, 'risk');
  // normal page (composePage): air / heat index / skin are not in the film's data (null); HR / core
  // row 6 carries the firmware's own " SIM" suffix (the core is a JOS-3 model value, DEMO_SIM_CORE)
  assert.deepEqual(p.rows, ['arm-10   WARNING', 'Button: OK', null, 'Act --      ', '', null, 'HR --- C38.0 SIM', '1=OK 2=SOS']);
  assert.equal(p.rows[6].length, 16);
  p = M.bandPage(FALL, ROWS, 26.5);   // the click: "ALARM OK" banner (big row 0) for DISPLAY_FLASH_MS 3 s
  assert.equal(p.kind, 'ack');
  assert.equal(p.big, true);
  assert.deepEqual(p.rows, ['ALARM OK', '', '', 'Alarm stopped', '', '', '', 'arm-10   WARNING']);
  assert.equal(M.bandPage(FALL, ROWS, 29.49).kind, 'ack');
  p = M.bandPage(FALL, ROWS, 29.5);
  assert.equal(p.kind, 'risk');
  assert.equal(p.rows[1], null);
  p = M.bandPage(FALL, ROWS, 61.5);
  assert.equal(p.rows[0], 'arm-10    DANGER');
  assert.equal(p.rows[1], 'Button: OK');
  assert.equal(p.rows[6], 'HR --- C38.6 SIM');
  assert.equal(M.bandPage(FALL, ROWS, 62).kind, 'ack');
  assert.equal(M.bandPage(FALL, ROWS, 62).rows[7], 'arm-10    DANGER');
  p = M.bandPage(FALL, ROWS, 10);
  assert.equal(p.rows[0], 'arm-10   CAUTION');
  assert.equal(p.rows[1], null);
  assert.equal(p.rows[6], 'HR 100 C37.0 SIM');   // HR from the fixture row (100 bpm)
  assert.equal(M.bandPage(FALL, ROWS, 0).rows[0], 'arm-10        OK');   // unknown -> riskUpper default
  for (const r of p.rows) if (r != null) assert.ok(r.length <= 16);
  // rest run: no press -> "Button: OK" for the firmware window (4.1 s warning, 5.55 s danger)
  assert.equal(M.bandPage(REST, ROWS, 29.5).rows[1], 'Button: OK');
  assert.equal(M.bandPage(REST, ROWS, 29.7).rows[1], null);
  assert.equal(M.bandPage(REST, ROWS, 66.5).rows[1], 'Button: OK');
  assert.equal(M.bandPage(REST, ROWS, 66.6).rows[1], null);
  // after he leaves for the shade no HR / core is shown (no JOS-3 run with rest)
  p = M.bandPage(REST, ROWS, 62);
  assert.equal(p.rows[0], 'arm-10    DANGER');
  assert.equal(p.rows[6], null);
  assert.equal(M.bandPage(REST, ROWS, 61.9).rows[6], 'HR --- C38.6 SIM');
  // no band
  assert.equal(M.bandPage(NOBAND, ROWS, 30).kind, 'off');
  assert.equal(M.bandPage(null, ROWS, 30).kind, 'off');
  assert.equal(M.bandPage(NOBAND, ROWS, 90).kind, 'off');
});

await test('bandPage: fall flow FALL? 15 s -> OK? 30 s -> HELP! (firmware rows, whole seconds left)', () => {
  let p = M.bandPage(FALL, ROWS, 70.5);
  assert.equal(p.kind, 'fall');
  assert.equal(p.big, true);
  assert.deepEqual(p.rows, ['FALL? 15', '', 'Stay still if', 'you need help.', 'Button: cancel', '', '', 'arm-10    DANGER']);
  assert.equal(M.bandPage(FALL, ROWS, 71).rows[0], 'FALL? 15');
  assert.equal(M.bandPage(FALL, ROWS, 84.4).rows[0], 'FALL?  2');
  assert.equal(M.bandPage(FALL, ROWS, 85.49).rows[0], 'FALL?  1');
  p = M.bandPage(FALL, ROWS, 85.5);
  assert.equal(p.kind, 'ok');
  assert.deepEqual(p.rows.slice(0, 5), ['OK?   30', '', 'Are you OK?', 'Press button', 'to cancel.']);
  assert.equal(M.bandPage(FALL, ROWS, 115.49).rows[0], 'OK?    1');
  p = M.bandPage(FALL, ROWS, 115.5);
  assert.equal(p.kind, 'help');
  assert.deepEqual(p.rows.slice(0, 5), ['HELP!', '', 'Help alert sent', 'Press button', 'to clear.']);
  assert.equal(M.bandPage(FALL, ROWS, 200).kind, 'help');
  assert.equal(M.bandPage(FALL, ROWS, 70.4).kind, 'risk');
  assert.deepEqual(M.bandPage(FALL, ROWS, 99.9), M.bandPage(FALL, ROWS, 99.9));   // pure
});

await test('phonePage: hub banner from the fall event', () => {
  assert.equal(M.phonePage(FALL, 70).on, false);
  assert.deepEqual(M.phonePage(FALL, 70.5), { on: true, stage: 'check', text: 'Fall? checking movement 15 s' });
  assert.equal(M.phonePage(FALL, 85.5).text, 'Fall detected: help in 30 s - press the band button to cancel');
  assert.equal(M.phonePage(FALL, 100).text, 'Fall detected: help in 16 s - press the band button to cancel');
  assert.equal(M.phonePage(FALL, 115.5).text, 'HELP: worker may be down');
  assert.equal(M.phonePage(NOBAND, 120).on, false);
  assert.equal(M.phonePage(REST, 120).on, false);
});

await test('rippleAt / helperLines / restChip / timeAlone', () => {
  assert.equal(M.rippleAt(FALL, 115.4).on, false);
  assert.deepEqual(M.rippleAt(FALL, 115.5), { on: true, x: 53.25, y: 2.18, age: 0, phase: 0 });
  assert.equal(M.rippleAt(FALL, 117).phase, 0.5);
  assert.equal(M.rippleAt(NOBAND, 120).on, false);
  const state = { workers: [{ x: 0, y: 0 }, { x: 53, y: 2 }, { x: 44, y: 3 }, { x: 33, y: 2.5 }] };
  assert.deepEqual(M.helperLines(FALL, state, 115), []);
  let L = M.helperLines(FALL, state, 115.5);
  assert.deepEqual(L.map((l) => l.label), ['arm-11 · HELP buzz · 13.6 m', 'arm-16 · HELP buzz · 28.0 m']);
  assert.deepEqual(L[0].from, [44, 3]);
  assert.deepEqual(L[0].to, [53.25, 2.18]);
  assert.ok(Math.abs(L[0].dist_m - Math.hypot(9.25, 0.82)) < 1e-9);
  L = M.helperLines(FALL, state, 124);
  assert.equal(L[0].label, 'there first · 8.5 s');
  assert.equal(L[0].arrived, true);
  assert.equal(L[1].arrived, false);
  assert.equal(M.helperLines(FALL, state, 133)[1].label, 'there · 17.5 s');
  assert.deepEqual(M.helperLines(NOBAND, state, 130), []);
  assert.equal(M.restChip(REST, 61.9).on, false);
  assert.equal(M.restChip(REST, 62).text, 'to shade · 31.7 m');
  assert.equal(M.restChip(REST, 86.4).text, 'resting in shade (pose not modelled)');
  assert.equal(M.restChip(FALL, 90).on, false);
  assert.equal(M.timeAlone(NOBAND, 69.4).on, false);
  assert.equal(M.timeAlone(NOBAND, 69.5 + 51.9).text, 'Time alone 0:51');
  assert.equal(M.timeAlone(NOBAND, 69.5 + 125).text, 'Time alone 2:05');
  const ta = M.timeAlone(FALL, 200);
  assert.equal(ta.text, 'Time alone 0:54');
  assert.equal(ta.stopped, true);
  assert.equal(M.timeAlone(REST, 100).on, false);
});

await test('machineTag: stop / slow / e1 texts from the sampled state and events', () => {
  const data = { meta: { vehicles: [{ id: 'backhoe-1', kind: 'backhoe_loader' }, { id: 'crane-1', kind: 'crane' }] },
    events: [[0.05, 'backhoe-1', 'GO'], [12, 'backhoe-1', 'SLOW'], [70.5, 'backhoe-1', 'STOP'], [0.05, 'crane-1', 'GO'],
      [8.25, 'crane-1', 'STOP', 'arm-09: r=13.4 < S_p=13.5 m (S_m 0.9 + S_h 2.4 + C 9.0 + Z 1.3) at v=0.7; arm-01: r=18.1 < 1.5*S_p=22.4 m at v=1.0', 152]] };
  const st = { vehicles: [{ x: 65.8, y: 9, cmd: 2, Sp: 8, rUsed: 12.3 }, { x: 46.4, y: 21, cmd: 2, Sp: 13.46, rUsed: 13.44 }] };
  let m = M.machineTag(data, st, 0, 73.7);
  assert.equal(m.text, 'backhoe-1 · STOP · holding 3.2 s');
  assert.equal(m.cmd, 2);
  assert.equal(m.h, 4);
  m = M.machineTag(data, st, 1, 8.3, 'e1');   // the decision's own numbers, not the sampled S_p 13.46
  assert.equal(m.text, 'crane-1 · STOP · heard at 13.4 m < 13.5 m');
  assert.deepEqual(m.why, { worker: 'arm-09', r: 13.4, sp: 13.5, slow: false, rText: '13.4', spText: '13.5' });
  assert.deepEqual(M.parseReason('arm-03: r=17.5 < 1.5*S_p=17.6 m at v=2.0'), { worker: 'arm-03', r: 17.5, sp: 17.6, slow: true, rText: '17.5', spText: '17.6' });
  assert.equal(M.parseReason('(at SLOW speed) arm-10: r=11.18 < S_p=11.19 m (S_m 2.42) at v=0.80').spText, '11.19');
  assert.equal(M.parseReason('arm-10: cannot self-evade and r=15.6 < 1.5*S_p=16.0 m; arm-10: health envelope').r, 15.6);
  assert.equal(M.parseReason('GO: no worker tracked near this vehicle'), null);
  assert.equal(m.h, 9);
  const st2 = { vehicles: [{ x: 90, y: 21, cmd: 1, Sp: 11.62, rUsed: 17.51 }] };
  assert.equal(M.machineTag(data, st2, 0, 41.3, 'slow').text, 'backhoe-1 · SLOW · worker at 17.5 m');
  assert.equal(M.machineTag(data, { vehicles: [{ x: 0, y: 0, cmd: 0, rUsed: null }] }, 0, 5).text, 'backhoe-1 · GO');
  assert.equal(M.machineTag(data, null, 0, 5).on, false);
});

await test('clock helpers: 08:00 + 2 min x t (S06 08:51, S07 10:02, fall 10:19)', () => {
  assert.equal(M.fmtClock(480), '08:00');
  assert.equal(M.fmtClock(531), '08:51');
  assert.equal(M.fmtClock(1439.9), '23:59');
  assert.equal(M.fmtClock(1440), '00:00');
  assert.equal(M.shiftClock(FALL, 25.5), '08:51');
  assert.equal(M.shiftClock(FALL, 61), '10:02');
  assert.equal(M.shiftClock(FALL, 69.5), '10:19');
  assert.equal(M.shiftMinute(FALL, 66), 132);
  assert.equal(M.fmtMSS(51.9), '0:51');
  assert.equal(M.fmtMSS(125), '2:05');
});

await test('supervisor aggregates: heatGrid, closeCalls, planBreaks, helpAnswer, heatPolys (inline fixture)', () => {
  // v1 fixture (no heat_load column): the grid falls back to worker-minutes at WARNING+
  const g = M.heatGrid(AGG);
  assert.deepEqual(g.hours, [8, 9, 10, 11, 12, 13, 14, 15]);
  assert.equal(g.rows.length, 3);
  assert.equal(g.col, 'heat_min');
  assert.equal(g.max, 44);
  assert.equal(g.rows[1].cells[2].suppressed, true);
  assert.equal(g.rows[2].cells.filter((c) => c.suppressed).length, 5);
  assert.deepEqual(g.rows[0].cells[6], { v: 44, heat_min: 44, n: 12, close: 0, wmin: null });
  const c = M.closeCalls(AGG);
  assert.deepEqual(c.zones.map((z) => [z.name, z.n]), [['Pit', 9], ['Laydown', 4]]);
  assert.equal(c.total, 13);            // the bars add up to the total shown
  assert.equal(c.hidden, 0);            // no agg.hidden in the fixture
  assert.deepEqual(M.planBreaks(AGG), { zone: 'laydown', name: 'Laydown', from: '13:00', to: '15:00', text: 'Plan breaks: Laydown 13:00-15:00',
    why: 'most heat exposure, hottest hours by the assumed hour factors' });
  assert.deepEqual(M.helpAnswer(FALL), { s: 8.5, text: 'First helper 8.5 s after the HELP call, 55 s after the fall · 1 simulated call' });
  assert.equal(M.helpAnswer(NOBAND), null);
  const hp = M.heatPolys(AGG);
  assert.equal(hp.zones.find((z) => z.id === 'laydown').level, 1);
  assert.equal(hp.zones.find((z) => z.id === 'laydown').value, 174);
  assert.equal(hp.callout.text, 'Laydown: nearest shade 27 m → add shade + water here');
  assert.deepEqual(hp.callout.target, [34, 30, 44, 38]);
  assert.equal(hp.diamonds.length, 0);  // places, not people: no per-worker points are drawn
  assert.deepEqual(M.heatGrid(null).rows, []);
});

await test('supervisor aggregates v2: heat exposure column, k enforced in JS, hidden counts, shade from the top zone', () => {
  const A2 = { ...AGG, v: 2, cols: ['n_workers', 'heat_warn', 'heat_min', 'close_calls', 'worker_min', 'heat_load', 'shifts'],
    zones: [...AGG.zones, { id: 'gate', name: 'Gate', rect: [18, 1, 34, 10], roofed: false }],
    // gate 09 carries n = 3 (below k): a hand-edited or stand-in agg must still not show it
    cells: { laydown: [[9, 0, 0, 2, 300, 180.0, 3], ...Array(7).fill(null)], earthworks: Array(8).fill(null),
      rebar_yard: Array(8).fill(null), gate: [null, [3, 0, 0, 5, 40, 32.0, 1], ...Array(6).fill(null)] },
    hidden: { shift_cells: 4, worker_min: 70, close_calls: 6, heat_load: 50.0 },
    top_zone: { id: 'laydown', name: 'Laydown', hours: [8, 9], by: 'heat_load', shade_walk_m: 31.4, shade_target: 'rebar_yard', shade_rect: [34, 30, 44, 38], from_xy: [38.5, 8.0] } };
  const g = M.heatGrid(A2);
  assert.equal(g.col, 'heat_load');
  assert.equal(g.unit, 'heat exposure');
  assert.deepEqual(g.rows[0].cells[0], { v: 180, heat_min: 0, n: 9, close: 2, wmin: 300 });
  assert.equal(g.rows[3].cells[1].suppressed, true, 'n = 3 cell drawn');
  const c = M.closeCalls(A2);
  assert.deepEqual(c.zones.map((z) => [z.name, z.n]), [['Laydown', 2]]);
  assert.equal(c.total, 2);
  assert.equal(c.hidden, 6);
  const hp = M.heatPolys(A2);
  assert.equal(hp.zones.find((z) => z.id === 'gate').value, 0, 'n = 3 cell summed');
  assert.equal(hp.zones.find((z) => z.id === 'laydown').close, 2);
  assert.equal(hp.unit, 'heat exposure');
  assert.deepEqual(hp.callout.from, [38.5, 8.0]);
  assert.deepEqual(hp.callout.target, [34, 30, 44, 38]);
  assert.equal(hp.callout.zone, 'laydown');
  assert.equal(hp.callout.text, 'Laydown: nearest shade 31 m → add shade + water here');
});

await test('kSuppress (k = 5): rows and plain counts', () => {
  assert.deepEqual(M.kSuppress([[4, 1, 1, 0], [5, 2, 3, 1], null, [12, 0, 0, 0]]), [null, [5, 2, 3, 1], null, [12, 0, 0, 0]]);
  assert.deepEqual(M.kSuppress([3, 5, 7, null]), [null, 5, 7, null]);
  assert.deepEqual(M.kSuppress([4, 6], 6), [null, 6]);
  for (const z of Object.keys(AGG.cells)) assert.deepEqual(M.kSuppress(AGG.cells[z], AGG.k_min), AGG.cells[z]);
});

await test('tagChip / nameCard / heroIndex / esc', () => {
  for (const t of M.TAGS) assert.match(M.tagChip(t), new RegExp(`^<span class="sov-tag" data-tag="${t}" title="[^"]+">${t}</span>$`));
  assert.deepEqual(M.TAGS, ['SIM', 'MODEL', 'FW', 'HUB', 'CITED', 'CONCEPT', 'ILLUS']);
  assert.throws(() => M.tagChip('MOCK'));
  assert.deepEqual(M.nameCard(FALL), { title: 'Min · labourer', sub: 'arm-10 · Myanmar migrant worker' });
  assert.equal(M.nameCard({ hero: { id: 'arm-10', name: 'Aung', role: 'Labourer' } }).title, 'Aung · labourer');
  assert.equal(M.nameCard(null), null);
  const meta = { workers: [{ id: 'arm-01' }, { id: 'arm-10' }], story: FALL };
  assert.equal(M.heroIndex(FALL, meta), 1);
  assert.equal(M.heroIndex(FALL, { workers: [{ id: 'arm-10' }] }), 0);
  assert.equal(M.esc('<a & "b">'), '&lt;a &amp; &quot;b&quot;&gt;');
});

// ------------------------------------------------------------------- 5. real top-level data (read only)

const D = loadData([path.join(ROOT, 'data/jos3_curve.js'), path.join(ROOT, 'data/construction_site.js')]).PX_DATA;

await test('jos3Series / spSeries / standinHealthRows on data/jos3_curve.js', () => {
  const curve = D.jos3_curve;
  let s = M.jos3Series(curve, 51);
  assert.equal(s.now.risk, 'warning');
  assert.equal(s.now.core, 37.95);
  assert.equal(s.pts.length, 52);
  s = M.jos3Series(curve, 122);
  assert.equal(s.now.risk, 'danger');
  assert.equal(s.now.core, 38.57);
  s = M.jos3Series(curve, 50.5);
  assert.equal(s.pts.length, 52);
  assert.ok(Math.abs(s.now.core - (37.92 + 37.95) / 2) < 1e-9);
  const sp = M.spSeries(curve);
  assert.equal(sp.pts.length, 240);
  assert.equal(sp.healthy, 13.465);
  assert.equal(sp.max, 18.291);
  assert.equal(sp.kmh, 12);
  assert.equal(sp.vehicle, 'tractor-1');
  // stand-in health replay (same minute mapping as proxsim/story.py): t 25.5 warning, 61 danger
  const rows = M.standinHealthRows(curve, FALL, 141);
  assert.equal(M.rowAt(rows, 25)[1], 'caution');
  assert.equal(M.rowAt(rows, 25.5)[1], 'warning');
  assert.equal(M.rowAt(rows, 60.5)[1], 'warning');
  assert.equal(M.rowAt(rows, 61)[1], 'danger');
  assert.equal(M.rowAt(rows, 51)[1], 'warning');      // minute 102: band-off minutes held at 100
  assert.equal(M.rowAt(rows, 70.5)[7], 1);
  assert.equal(M.rowAt(rows, 70)[7], 0);
  const rr = M.standinHealthRows(curve, REST, 141);
  assert.equal(M.rowAt(rr, 90)[5], 'resting');
  assert.equal(M.rowAt(rr, 90)[1], 'danger');
  assert.equal(M.rowAt(rr, 90)[3], M.rowAt(rr, 61)[3]);
  assert.equal(M.bandPage(FALL, rows, 25.5).rows[6], 'HR --- C38.0 SIM');   // float32(37.95) = 37.9500008 -> %4.1f 38.0
});

await test('mapCount / crewBars on data/construction_site.js (R1: 550 m² at 60 s; 246 / 419 / 550)', () => {
  const sm = D.construction_site.meta.sitemap;
  assert.deepEqual(M.mapCount(sm, 60), { t: 60, m2: 550, located: 5, on_map: 15 });
  assert.equal(M.mapCount(sm, 6).m2, 52);
  assert.equal(M.mapCount(sm, 6.9).m2, 52);
  assert.equal(M.mapCount(sm, 0).m2, 0);
  assert.equal(M.mapCount(sm.series, 60).m2, 550);
  assert.deepEqual(M.crewBars(sm.by_crew, 60).map((b) => [b.n, b.m2]), [[4, 246], [8, 419], [16, 550]]);
  const R1 = D.construction_site;
  const st = { vehicles: [{ x: 46.4, y: 21, cmd: 2, Sp: 13.47, rUsed: 13.42 }] };
  const E1 = R1.metrics.construction.encounters.E1;
  assert.equal(M.machineTag({ meta: { vehicles: [R1.meta.vehicles[1]] }, events: R1.events }, st, 0, E1.t + 0.05, 'e1').text,
    `${R1.meta.vehicles[1].id} · STOP · heard at ${E1.r.toFixed(1)} m < ${E1.S_p.toFixed(1)} m`);
  const E3 = R1.metrics.construction.encounters.E3;
  const st3 = { vehicles: [{ x: 90, y: 21, cmd: 1, Sp: 11.6, rUsed: 17.6 }] };
  assert.equal(M.machineTag({ meta: { vehicles: [R1.meta.vehicles[0]] }, events: R1.events }, st3, 0, E3.t + 0.1, 'slow').text,
    `${R1.meta.vehicles[0].id} · SLOW · worker at ${E3.r.toFixed(1)} m`);
});

// ------------------------------------------------------------------- 3 + 4. data/story when present

const SD = path.join(ROOT, 'data/story');
const storyFile = (k) => path.join(SD, k + '.js');

await test('k = 5: story_shifts.js cells pass kSuppress unchanged; aggregates render', () => {
  if (!existsSync(storyFile('story_shifts'))) return 'skip';
  const agg = loadData([storyFile('story_shifts')]).PX_DATA.story_shifts;
  assert.equal(agg.kind, 'story_shifts');
  const k = agg.k_min;
  assert.equal(k, 5);
  const iw = agg.cols.indexOf('n_workers');
  assert.equal(iw, 0);
  let shown = 0, hidden = 0;
  for (const z of agg.zones) {
    const cells = agg.cells[z.id];
    assert.equal(cells.length, agg.hours.length, z.id);
    assert.deepEqual(M.kSuppress(cells, k), cells, `zone ${z.id}: a cell below k is shown`);
    for (const c of cells) if (c == null) hidden++; else { shown++; assert.ok(c[iw] >= k); }
  }
  assert.ok(shown > 0);
  const g = M.heatGrid(agg);
  assert.equal(g.rows.length, agg.zones.length);
  assert.ok(M.planBreaks(agg), 'top_zone hours');
  // the grid shows the quantity the plan-break hours are chosen by: the top zone's two hours hold
  // its largest adjacent pair of heat minutes, so the card and the grid never disagree
  const top = g.rows.find((r) => r.id === agg.top_zone.id);
  const hm = top.cells.map((c) => (c.suppressed ? 0 : c.v));
  const i0 = agg.hours.indexOf(agg.top_zone.hours[0]);
  const pair = (i) => hm[i] + (hm[i + 1] ?? 0);
  for (let i = 0; i + 1 < hm.length; i++) assert.ok(pair(i0) >= pair(i), `plan-break hours ${agg.top_zone.hours} vs grid hour ${agg.hours[i]}`);
  assert.ok(g.max > 0);
  const hp = M.heatPolys(agg);
  assert.ok(hp.callout && /^.+: nearest shade \d+ m → add shade \+ water here$/.test(hp.callout.text), hp.callout && hp.callout.text);
  // privacy: no worker positions in the export; the shade callout starts in the top zone (the tent's zone)
  assert.ok(!('close_call_pts' in agg) || agg.v < 2, 'per-worker close-call points exported');
  if (agg.v >= 2) {
    const r = agg.zones.find((z) => z.id === agg.top_zone.id).rect, f = agg.top_zone.from_xy;
    assert.ok(f[0] >= r[0] - 1 && f[0] <= r[2] + 1 && f[1] >= r[1] - 1 && f[1] <= r[3] + 1, `shade callout ${f} outside the top zone ${r}`);
    assert.ok(hidden > 0, 'k = 5 never suppresses a cell in the real data');
    const C = M.closeCalls(agg);
    assert.equal(C.total, agg.totals.close_calls, 'bars vs totals');
  }
  if (VERBOSE) console.log(`        cells shown ${shown}, hidden ${hidden}; ${M.planBreaks(agg).text}; ${hp.callout.text}`);
});

await test('data/story runs: band pages, hub texts, helpers, rest on the real exports', () => {
  const keys = ['story_noband', 'story_rest', 'story_fall'];
  if (!keys.every((k) => existsSync(storyFile(k)))) return 'skip';
  const W = loadData(keys.map(storyFile)).PX_DATA;
  const kinds = new Set(['heat_warning', 'heat_danger', 'ok_press', 'rest_go', 'rest_start', 'fall_detect', 'ok_prompt', 'help_sent', 'help_buzz', 'helper_arrive']);
  for (const k of keys) {
    const d = W[k], s = d.meta.story;
    assert.ok(s && s.hero && s.hero.name, `${k}: meta.story.hero`);
    const j = M.heroIndex(s, d.meta);
    assert.equal(d.meta.workers[j].id, s.hero.id, `${k}: hero j`);
    for (const e of d.band_events || []) assert.ok(kinds.has(e[2]), `${k}: band event kind ${e[2]}`);
    assert.deepEqual(d.meta.band_event_cols, ['t', 'j', 'kind', 'a', 'b']);
  }
  // R3n: no band, nobody is told
  const n = W.story_noband, ns = n.meta.story;
  assert.equal(n.meta.safety, false);
  assert.deepEqual(n.band_events, []);
  assert.equal(M.bandPage(ns, n.health.workers[M.heroIndex(ns, n.meta)], ns.fall_at + 5).kind, 'off');
  assert.equal(M.timeAlone(ns, ns.fall_at + 51.2).text, 'Time alone 0:51');
  // R4: the fall flow from the export
  const f = W.story_fall, fs = f.meta.story, fj = M.heroIndex(fs, f.meta), fr = f.health.workers[fj];
  const ev = (kind) => f.band_events.filter((e) => e[2] === kind);
  assert.equal(M.bandPage(fs, fr, fs.t_warning).rows[0], M.cfmt(M.FW.head, fs.hero.id, 'WARNING'), 'risk at t_warning');
  assert.equal(M.bandPage(fs, fr, fs.t_warning).rows[1], 'Button: OK');
  assert.equal(M.bandPage(fs, fr, fs.t_danger).rows[0], M.cfmt(M.FW.head, fs.hero.id, 'DANGER'), 'risk at t_danger');
  assert.deepEqual(ev('ok_press').map((e) => e[0]), fs.ok_press);
  assert.equal(M.bandPage(fs, fr, fs.fall_event_t).rows[0], 'FALL? 15');
  assert.equal(ev('fall_detect')[0][0], fs.fall_event_t);
  assert.equal(M.bandPage(fs, fr, fs.ok_prompt_t).rows[0], 'OK?   30');
  assert.equal(ev('ok_prompt')[0][0], fs.ok_prompt_t);
  assert.equal(M.bandPage(fs, fr, fs.help_t).rows[0], 'HELP!');
  assert.equal(ev('help_sent')[0][0], fs.help_t);
  assert.equal(M.phonePage(fs, fs.help_t).text, 'HELP: worker may be down');
  assert.equal(fs.helpers.length, 2);
  assert.equal(ev('help_buzz').length, 2);
  const sorted = fs.helpers.slice().sort((a, b) => a.t_arrive - b.t_arrive);
  const L = M.helperLines(fs, null, fs.help_t);
  assert.deepEqual(L.map((l) => l.id), sorted.map((h) => h.id));
  for (const l of L) assert.match(l.label, /^arm-\d+ · HELP buzz · \d+\.\d m$/);
  assert.equal(M.helpAnswer(fs).s, sorted[0].t_arrive - fs.help_t);
  assert.equal(M.rippleAt(fs, fs.help_t).on, true);
  assert.ok(fs.machine && fs.machine.t_stop >= fs.fall_event_t);
  // the backhoe holds STOP from t_stop: the tag says so on the export's own events
  const vi = f.meta.vehicles.findIndex((v) => v.id === fs.machine.id);
  const stopState = { vehicles: f.meta.vehicles.map(() => ({ x: 0, y: 0, cmd: 0 })) };
  stopState.vehicles[vi] = { x: 0, y: 0, cmd: 2, Sp: 8, rUsed: null };
  assert.match(M.machineTag(f, stopState, vi, fs.machine.t_stop + 3).text, /· STOP · holding \d+\.\d s$/);
  // R3: rest in the shade, no fall
  const r = W.story_rest, rs = r.meta.story;
  assert.ok(rs.rest && rs.fall_at == null);
  assert.equal(M.restChip(rs, rs.rest.t_arrive).text, 'resting in shade (pose not modelled)');
  assert.equal(M.bandPage(rs, r.health.workers[M.heroIndex(rs, r.meta)], rs.rest.t_go).rows[6], null);
  if (VERBOSE) console.log(`        first helper there ${M.helpAnswer(fs).text}`);
});

await test('data/story map16 + noshield when present', () => {
  const have = ['story_map16', 'construction_site_noshield'].filter((k) => existsSync(storyFile(k)));
  if (!have.length) return 'skip';
  const W = loadData(have.map(storyFile)).PX_DATA;
  if (W.story_map16) {
    const sm = W.story_map16.meta.sitemap;
    let last = -1;
    for (const row of sm.series) { const m = M.mapCount(sm, row[0]).m2; assert.ok(m >= last); last = m; }
    assert.deepEqual(M.crewBars(sm.by_crew, 1e9).map((b) => b.n), [4, 8, 16]);
    assert.ok(W.story_map16.meta.story_map && /seeded/.test(W.story_map16.meta.story_map.note));
  }
  if (W.construction_site_noshield) {
    const c = W.construction_site_noshield.metrics.contact;
    assert.ok(c && typeof c.t === 'number' && c.vehicle && c.worker);
  }
});

// --------------------------------------------------------------------- 6. files and DOM module

await test('overlay files: no hero-name literal, CSS root z-index 46, DOM module loads without a document', async () => {
  for (const f of ['overlay_model.js', 'overlays.js', 'overlays_css.js', 'actors_story.js']) {
    const src = readFileSync(path.join(ROOT, 'src/story', f), 'utf8');
    assert.doesNotMatch(src, /\bMin\b/, `${f}: hero name literal (read meta.story.hero.name)`);
    assert.doesNotMatch(src, /Date\.now|performance\.now|Math\.random/, `${f}: not pure in ctx`);
  }
  const css = await import(pathToFileURL(path.join(ROOT, 'src/story/overlays_css.js')).href);
  assert.match(css.STORY_OV_CSS, /#px-story-ov \{ position: fixed; inset: 0; z-index: 46;/);
  assert.equal(css.STORY_OV_CSS_ID, 'px-story-ov-css');
  const O = await import(pathToFileURL(path.join(ROOT, 'src/story/overlays.js')).href);
  const ov = new O.StoryOverlays(null);
  ov.setShot({ bandScreen: { side: 'R' } });
  ov.update({ t: 1, views: [] });
  ov.clear();
  assert.equal(O.OVERLAY_IDS.length, 16);
  for (const id of O.OVERLAY_IDS) assert.equal(typeof O.StoryOverlays.prototype['_' + id], 'function', id);
  assert.equal(O.heatColor(0), 'rgba(63,74,42,1)');
  assert.equal(O.heatColor(1), 'rgba(220,38,38,1)');
  const A = await import(pathToFileURL(path.join(ROOT, 'src/story/actors_story.js')).href);
  const mk = () => ({ visible: true });
  const humans = [{ model: { userData: { roles: { armband: [mk()], armband_led: [mk(), mk()] } } } }, { model: { userData: {} } }];
  assert.equal(A.hideBands({ actors: { humans } }), 3);
  assert.equal(humans[0].model.userData.roles.armband_led[1].visible, false);
  assert.equal(A.showBands({ actors: { humans } }), 3);
  assert.equal(humans[0].model.userData.roles.armband[0].visible, true);
  assert.equal(A.setSit({ actors: { humans } }, 0, true), false);
  assert.equal(humans[0].storySit, true);
  assert.equal(A.setSit({ actors: { humans } }, 5, true), false);
});

console.log(`[test_story] ${fail ? 'FAIL' : 'PASS'}: ${pass} passed, ${fail} failed, ${skip} skipped${fails.length ? ' (' + fails.join('; ') + ')' : ''}`);
process.exit(fail ? 1 : 0);
