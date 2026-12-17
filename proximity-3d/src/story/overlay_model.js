// story/overlay_model.js - pure model of the story film's 2D insets (?present=story, BUILD-SPEC
// section 5). No DOM, no three.js: tools/test_story.mjs imports it in node. Every function is a
// pure function of its arguments (same input -> same output); overlays.js draws the results.
//
// Sources of the on-screen text (byte-exact, re-checked by tools/test_story.mjs):
//   FW   armband-system/firmware/lib/core/armband_app.cpp  riskUpper 1010-1013, composePage 1029-1126
//        (head "%-8.8s %7s" 1035, fall pages 1047-1060, "Button: OK" 1084, "Act %-8s" 1093,
//        "HR %s C%s%s" 1116, "1=OK 2=SOS" 1125; button banner "ALARM OK" / "Alarm stopped" 834,
//        DISPLAY_FLASH_MS 3 s); rows are 16 characters (vsnprintf(dst, 17, ...)).
//        Timers: armband-system/firmware/lib/core/fall_flow.h:87-91 (15 s still check, 30 s
//        countdown); "whole seconds left" = FallFlow::leftS (fall_flow.cpp:231-236, rounds up).
//        "Button: OK" window = pattern length + ACK_CLICK_WINDOW_MS (alarm_ack.cpp:48-50,
//        config.h VIB_* and ACK_CLICK_WINDOW_MS).
//   HUB  armband-system/hub/web/app.js:20-22 (FALL_TEXT banner of the hub dashboard).
//   SIM  proxsim exports (meta.story, band_events, health rows, story_shifts, sitemap series).
//   MODEL data/jos3_curve.js (JOS-3 thermoregulation model, one value per shift minute).
//
// Story meta (BUILD-SPEC 2.1) = `story`: {run 'noband'|'rest'|'fall', hero {id, j, name, role,
// origin}, clock {shift_start_min, min_per_s}, t_warning, t_danger, fall_at, fall_event_t,
// lying_xy, fall_xy, ok_press [], ok_prompt_t, help_t, rest {t_go, t_arrive, walk_m, xy, zone},
// helpers [{id, j, t_start, t_arrive, walk_m, stop_xy}], machine {...}, timers {...}}.
// The hero's name is never written here: it is read from story.hero (one constant in proxsim).

// ------------------------------------------------------------------------------------- tags

export const TAGS = ['SIM', 'MODEL', 'FW', 'HUB', 'CITED', 'CONCEPT', 'ILLUS'];
export const TAG_TITLES = {
  SIM: 'from the proxsim simulation',
  MODEL: 'JOS-3 thermoregulation model',
  FW: 'armband firmware text / timer',
  HUB: 'hub dashboard text',
  CITED: 'external source (storyboard section 4)',
  CONCEPT: 'designed, not built',
  ILLUS: 'illustration only',
};

/** HTML escape for data strings put into innerHTML */
export function esc(s) {
  return String(s ?? '').replace(/[&<>"']/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;' }[c]));
}

/** tag chip markup: <span class="sov-tag" data-tag="SIM">SIM</span> (unknown tags throw) */
export function tagChip(tag) {
  const t = String(tag || '').toUpperCase();
  if (!TAGS.includes(t)) throw new Error(`tagChip: unknown tag ${tag}`);
  return `<span class="sov-tag" data-tag="${t}" title="${esc(TAG_TITLES[t])}">${t}</span>`;
}

/** several chips: tagChips('MODEL', 'SIM') */
export const tagChips = (...tags) => tags.map(tagChip).join('');

// --------------------------------------------------------------------------- C printf subset

/** %.<p>f like C (correctly rounded; exact ties go to even, as glibc / newlib printf do) */
function fixedC(x, p) {
  if (Number.isNaN(x)) return 'nan';
  if (!Number.isFinite(x)) return x < 0 ? '-inf' : 'inf';
  const neg = x < 0 || Object.is(x, -0);
  const ax = Math.abs(x);
  const y = ax * 10 ** p;   // exact for float32 inputs (24-bit mantissa) and p <= 4
  let s;
  if (Number.isInteger(y * 2) && !Number.isInteger(y)) {
    let n = Math.floor(y);
    if (n % 2) n += 1;
    s = (n / 10 ** p).toFixed(p);
  } else s = ax.toFixed(p);
  return (neg ? '-' : '') + s;
}

/**
 * C printf subset used by the firmware page: %[-][0][width][.prec](s|d|f) and %%.
 * cfmt('%-8.8s %7s', 'arm-10', 'WARNING') === 'arm-10   WARNING'
 */
export function cfmt(fmt, ...args) {
  let i = 0;
  return String(fmt).replace(/%(-?)(0?)(\d*)(?:\.(\d+))?([sdf%])/g, (m, left, zero, w, prec, conv) => {
    if (conv === '%') return '%';
    const a = args[i++];
    let s;
    let sign = '';
    if (conv === 's') {
      s = a == null ? '(null)' : String(a);
      if (prec !== undefined) s = s.slice(0, +prec);
    } else if (conv === 'd') {
      const n = Math.trunc(Number(a)) || 0;
      s = String(Math.abs(n));
      if (prec !== undefined) s = s.padStart(+prec, '0');
      if (n < 0) sign = '-';
    } else {
      s = fixedC(Number(a), prec === undefined ? 6 : +prec);
      if (s[0] === '-') { sign = '-'; s = s.slice(1); }
    }
    const W = w ? +w : 0;
    const len = sign.length + s.length;
    if (len >= W) return sign + s;
    if (left) return (sign + s).padEnd(W);
    if (zero && conv !== 's') return sign + s.padStart(W - sign.length, '0');
    return (sign + s).padStart(W);
  });
}

/** one OLED row: vsnprintf(dst, 17, ...) keeps 16 characters */
export const row16 = (s) => String(s).slice(0, 16);

// ---------------------------------------------------------------------------- firmware texts

export const FW = {
  src: 'armband-system/firmware/lib/core/armband_app.cpp',
  risk: { caution: 'CAUTION', warning: 'WARNING', danger: 'DANGER' },   // 1010-1012
  riskDefault: 'OK',                                                      // riskUpper default
  head: '%-8.8s %7s',                                                     // 1035
  buttonOk: 'Button: OK',                                                 // 1084 (row 1 while an alarm is clickable)
  act: 'Act %-8s',                                                        // 1093 (row 3)
  actNone: '--',                                                          // 1093: activity unknown (actKnown_ false)
  hrCore: 'HR %s C%s%s',                                                  // 1116 (row 6: heart rate + core)
  hrNum: '%3.0f',                                                         // 1110
  hrNone: '---',                                                          // 1110
  coreNum: '%4.1f',                                                       // 1111
  coreNone: '--.-',                                                       // 1111
  scnNone: '1=OK 2=SOS',                                                  // 1125 (row 7, no scenario running)
  fallCheck: ['FALL?%3d', 'Stay still if', 'you need help.', 'Button: cancel'],     // 1047-1050
  fallCountdown: ['OK?%5d', 'Are you OK?', 'Press button', 'to cancel.'],         // 1052-1055
  // 1057-1060: a detected fall (a 2-click SOS shows "SOS: 2 clicks" instead of "Help alert sent")
  fallHelp: ['HELP!', 'Help alert sent', 'Press button', 'to clear.'],
  // 834: banner after a click OKs an alarm (big row 0 + row 3), DISPLAY_FLASH_MS 3000
  flashAck: ['ALARM OK', 'Alarm stopped'],
  flashMs: 3000,
  // 1116: the firmware appends " SIM" to the HR / core row when the values are simulated (DEMO_SIM_HR /
  // DEMO_SIM_CORE); the film's core values are JOS-3 model values, so the band page shows that suffix
  simSuffix: ' SIM',
  rows: 8,
  rowChars: 16,
  // fall_flow.h:87-91 (field timers, ms)
  checkMs: 15000,
  countdownMs: 30000,
  // fall_flow.cpp:9-11: countdown 200 ms beep every 1 s, help 600 ms every 3 s
  helpEveryS: 3,
  // config.h: VIB_GAP_MS 250, VIB_WARNING_N 2 x 300 ms, VIB_DANGER_N 3 x 600 ms, ACK_CLICK_WINDOW_MS 3000
  vib: { gapMs: 250, warning: { n: 2, onMs: 300 }, danger: { n: 3, onMs: 600 } },
  ackWindowMs: 3000,
};

/** hub dashboard banner text (armband-system/hub/web/app.js:20-22), n = whole seconds left */
export const HUB_TEXT = {
  check: (n) => 'Fall? checking movement ' + n + ' s',
  countdown: (n) => 'Fall detected: help in ' + n + ' s - press the band button to cancel',
  help: () => 'HELP: worker may be down',
};

/** firmware risk word for a proxsim risk string ('ok' | 'caution' | 'warning' | 'danger' | 'unknown') */
export const riskWord = (risk) => FW.risk[risk] || FW.riskDefault;

/** "Button: OK" window of an alarm in seconds: n x (on + gap) + ACK_CLICK_WINDOW_MS (alarm_ack.cpp) */
export function ackWindowS(level) {
  const v = FW.vib[level];
  if (!v) return 0;
  return (v.n * (v.onMs + FW.vib.gapMs) + FW.ackWindowMs) / 1000;
}

/** FallFlow::leftS: whole seconds left of a stage of lenMs after elS seconds (rounds up, >= 0) */
export function leftS(lenMs, elS) {
  const el = Math.max(0, Math.floor(elS * 1000 + 1e-6));
  if (el >= lenMs) return 0;
  return Math.floor((lenMs - el + 999) / 1000);
}

// ------------------------------------------------------------------------------ story timing

const num = (v) => typeof v === 'number' && Number.isFinite(v);
const fmt1 = (v) => (num(v) ? (Math.round(v * 10) / 10).toFixed(1) : '–');
export const fmtM = fmt1;

/** "HH:MM" for a minute of the day (480 -> "08:00"); minutes wrap at 24 h */
export function fmtClock(minute) {
  if (!num(minute)) return '--:--';
  const m = Math.floor(minute + 1e-6);
  const h = Math.floor(m / 60) % 24;
  const mm = ((m % 60) + 60) % 60;
  return String((h + 24) % 24).padStart(2, '0') + ':' + String(mm).padStart(2, '0');
}

/** shift minute of sim time t (story.clock: 1 sim s = min_per_s shift minutes) */
export function shiftMinute(story, t) {
  const c = (story && story.clock) || {};
  return (num(c.min_per_s) ? c.min_per_s : 2) * t;
}

/** shift clock "HH:MM" at sim time t (08:00 + 2 min x t) */
export function shiftClock(story, t) {
  const c = (story && story.clock) || {};
  return fmtClock((num(c.shift_start_min) ? c.shift_start_min : 480) + shiftMinute(story, t));
}

/** "m:ss" of whole seconds */
export function fmtMSS(s) {
  const k = Math.max(0, Math.floor(s + 1e-6));
  return Math.floor(k / 60) + ':' + String(k % 60).padStart(2, '0');
}

function timersOf(story) {
  const tm = (story && story.timers) || {};
  return { check: num(tm.fall_check_s) ? tm.fall_check_s : FW.checkMs / 1000,
    countdown: num(tm.fall_countdown_s) ? tm.fall_countdown_s : FW.countdownMs / 1000 };
}

const hasBand = (story) => !!story && story.run !== 'noband';

/**
 * Band fall-flow stage at sim time t: null (none) or {stage 'check'|'countdown'|'help', t0, left}
 * (left = FallFlow::leftS, -1 in help). Only runs with a band and a fall event have one.
 */
export function fallStage(story, t) {
  if (!hasBand(story) || !num(story.fall_event_t) || !(t >= story.fall_event_t)) return null;
  const T = timersOf(story);
  const okT = num(story.ok_prompt_t) ? story.ok_prompt_t : story.fall_event_t + T.check;
  const helpT = num(story.help_t) ? story.help_t : okT + T.countdown;
  if (t < okT) return { stage: 'check', t0: story.fall_event_t, left: leftS(T.check * 1000, t - story.fall_event_t) };
  if (t < helpT) return { stage: 'countdown', t0: okT, left: leftS(T.countdown * 1000, t - okT) };
  return { stage: 'help', t0: helpT, left: -1 };
}

/**
 * Heat alarm "OK" state at t: the last heat alarm (t_warning / t_danger) at or before t, whether
 * "Button: OK" shows (from the alarm until the first ok_press after it, at most the firmware
 * window: pattern + 3 s, in sim seconds) and whether an OK was pressed in the last 2 s.
 */
export function ackState(story, t) {
  const out = { alarm: null, t0: null, clickable: false, pressAt: null, justPressed: false };
  if (!hasBand(story)) return out;
  const alarms = [['warning', story.t_warning], ['danger', story.t_danger]].filter((a) => num(a[1]) && a[1] <= t + 1e-9);
  if (!alarms.length) return out;
  alarms.sort((a, b) => a[1] - b[1]);
  const [lvl, t0] = alarms[alarms.length - 1];
  const win = ackWindowS(lvl);
  const press = (story.ok_press || []).filter(num).sort((a, b) => a - b).find((p) => p >= t0 - 1e-9 && p < t0 + win);
  out.alarm = lvl; out.t0 = t0;
  out.pressAt = press ?? null;
  out.clickable = t < t0 + win && (press == null || t < press);
  out.justPressed = press != null && t >= press && t < press + 2;
  return out;
}

// ---------------------------------------------------------------------------------- health

/** health row at t (rows [t, risk, psi, core, hr, state, alertness, fall], step function) or null */
export function rowAt(rows, t) {
  if (!Array.isArray(rows) || !rows.length) return null;
  let lo = 0, hi = rows.length - 1, r = -1;
  while (lo <= hi) {
    const m = (lo + hi) >> 1;
    if (rows[m][0] <= t + 1e-9) { r = m; lo = m + 1; } else hi = m - 1;
  }
  return r < 0 ? rows[0] : rows[r];
}

/** column of the JOS-3 curve (data/jos3_curve.js) by name */
function curveCol(curve, name) {
  const c = curve && (curve.curve || curve);
  return (c && c[name]) || [];
}

/**
 * Stand-in health rows of the hero when the run has no meta.story export yet: the JOS-3 curve
 * replayed like proxsim/story.py (minute = min_per_s x t in 0.5 s steps, minutes 101-110 = band
 * off in the fixture -> held at minute 100; fall flag from fall_event_t; rest run: 'resting'
 * from rest.t_arrive with the risk held at the danger row). Rows only where something changes.
 */
export function standinHealthRows(curve, story, duration = 140) {
  const risk = curveCol(curve, 'risk'), psi = curveCol(curve, 'psi'), core = curveCol(curve, 'core'), hr = curveCol(curve, 'hr');
  if (!risk.length || !story) return [];
  const n = risk.length;
  const rows = [];
  let last = null, hold = null;
  for (let k = 0; k * 0.5 <= duration + 1e-9; k++) {
    const t = k * 0.5;
    let m = Math.min(n - 1, Math.round(shiftMinute(story, t)));
    if (m >= 101 && m <= 110) m = 100;
    let row = [t, risk[m], psi[m], core[m], hr[m], 'working', null, 0];
    if (story.run === 'fall' && num(story.fall_event_t) && t >= story.fall_event_t) row[7] = 1;
    if (story.run === 'rest' && story.rest && num(story.rest.t_arrive) && t >= story.rest.t_arrive) {
      if (!hold) hold = rowAt(rows, story.t_danger ?? t) || row;
      row = [t, hold[1], hold[2], hold[3], hold[4], 'resting', null, 0];
    }
    const key = JSON.stringify(row.slice(1));
    if (key !== last) { rows.push(row); last = key; }
  }
  return rows;
}

// ------------------------------------------------------------------------------ band screen

/**
 * The hero's band OLED page at sim time t, rows as the firmware composes them (8 x 16 chars).
 * dev = band id (default story.hero.id). Returns {kind, rows[8], big, level, left, ack}:
 *   kind 'off' (no band: run 'noband' or no story), 'risk' (normal page), 'ack' (the "ALARM OK"
 *   banner for FW.flashMs after an OK press), 'fall' (FALL? check), 'ok' (OK? countdown), 'help' (HELP!).
 * rows[r] = '' for an empty OLED row, null for a row the film leaves out: air (row 1), heat index
 * (row 2) and skin (row 5) are not in the film's data, and the HR / core row (6) goes after the
 * hero leaves for the shade in the rest run (no JOS-3 run with rest exists).
 */
export function bandPage(story, healthRows, t, dev) {
  const rows = new Array(FW.rows).fill('');
  if (!hasBand(story)) return { kind: 'off', rows: new Array(FW.rows).fill(null), big: false, level: null, left: -1, ack: null };
  const id = dev || (story.hero && story.hero.id) || 'arm-00';
  const h = rowAt(healthRows, t);
  const level = h ? h[1] : 'unknown';
  const head = row16(cfmt(FW.head, id, riskWord(level)));
  const fl = fallStage(story, t);
  if (fl) {
    const L = fl.stage === 'check' ? FW.fallCheck : fl.stage === 'countdown' ? FW.fallCountdown : FW.fallHelp;
    rows[0] = row16(fl.stage === 'help' ? cfmt(L[0]) : cfmt(L[0], fl.left < 0 ? 0 : fl.left));
    rows[2] = row16(cfmt(L[1]));
    rows[3] = row16(cfmt(L[2]));
    rows[4] = row16(cfmt(L[3]));
    rows[6] = '';           // demo line (demo off)
    rows[7] = head;
    return { kind: fl.stage === 'check' ? 'fall' : fl.stage === 'countdown' ? 'ok' : 'help', rows, big: true, level, left: fl.left, ack: null };
  }
  const ack = ackState(story, t);
  if (ack.pressAt != null && t >= ack.pressAt && t < ack.pressAt + FW.flashMs / 1000) {
    // the click OKs the alarm: banner "ALARM OK" (big row 0) + "Alarm stopped" (row 3) for 3 s
    rows[0] = row16(FW.flashAck[0]);
    rows[3] = row16(FW.flashAck[1]);
    rows[6] = '';           // demo line (demo off)
    rows[7] = head;
    return { kind: 'ack', rows, big: true, level, left: -1, ack };
  }
  rows[0] = head;
  rows[1] = ack.clickable ? FW.buttonOk : null;   // else the air row: no air values in the film
  rows[2] = null;                                 // heat index: not in the film's data
  rows[3] = row16(cfmt(FW.act, FW.actNone));      // activity level unknown in the sim (actKnown_ false)
  rows[5] = null;                                 // skin: not in the film's data
  const hideCore = story.run === 'rest' && story.rest && num(story.rest.t_go) && t >= story.rest.t_go;
  if (hideCore) rows[6] = null;
  else {
    const c = h && num(h[3]) ? Math.fround(h[3]) : NaN;   // the firmware keeps a float
    const hr = h && num(h[4]) ? Math.fround(h[4]) : NaN;
    rows[6] = row16(cfmt(FW.hrCore, num(hr) ? cfmt(FW.hrNum, hr) : FW.hrNone,
      num(c) ? cfmt(FW.coreNum, c) : FW.coreNone, FW.simSuffix));
  }
  rows[7] = FW.scnNone;
  return { kind: 'risk', rows, big: false, level, left: -1, ack };
}

/** hub banner at t: {on, stage, text} (HUB_TEXT, n counted like the band) */
export function phonePage(story, t) {
  const st = fallStage(story, t);
  if (!st) return { on: false, stage: null, text: '' };
  return { on: true, stage: st.stage, text: HUB_TEXT[st.stage](st.left) };
}

/** HELP ripple at the lying point from help_t: {on, x, y, age, phase 0..1 (period = help beep 3 s)} */
export function rippleAt(story, t) {
  if (!hasBand(story) || !num(story.help_t) || !(t >= story.help_t)) return { on: false };
  const p = story.lying_xy || story.fall_xy;
  if (!p) return { on: false };
  const age = t - story.help_t;
  const ph = age / FW.helpEveryS;
  return { on: true, x: p[0], y: p[1], age, phase: ph - Math.floor(ph) };
}

/**
 * HELP lines from the 2 helpers to the hero (from help_t): [{id, j, from [x, y] | null, to,
 * dist_m (straight, now), walk_m, eta_s, label, arrived, first}]. Label before arrival
 * "arm-11 · HELP buzz · 13.6 m" (walking distance), after "there first · 8.5 s" (t_arrive - help_t).
 */
export function helperLines(story, state, t) {
  if (!hasBand(story) || !num(story.help_t) || !(t >= story.help_t)) return [];
  const hs = (story.helpers || []).filter((h) => h && num(h.t_arrive)).slice().sort((a, b) => a.t_arrive - b.t_arrive);
  const to = story.lying_xy || story.fall_xy || null;
  return hs.map((h, k) => {
    const w = state && state.workers && num(h.j) ? state.workers[h.j] : null;
    const from = w && num(w.x) ? [w.x, w.y] : null;
    const arrived = t >= h.t_arrive;
    const eta = h.t_arrive - story.help_t;
    const label = arrived ? `${k === 0 ? 'there first' : 'there'} · ${fmt1(eta)} s` : `${h.id} · HELP buzz · ${fmt1(h.walk_m)} m`;
    return { id: h.id, j: h.j, from, to, dist_m: from && to ? Math.hypot(to[0] - from[0], to[1] - from[1]) : null,
      walk_m: h.walk_m, eta_s: eta, label, arrived, first: k === 0 };
  });
}

/** resting chip: {on, text, x, y, resting} ('to shade · 31.7 m' while walking, 'resting · shade') */
export function restChip(story, t) {
  const r = story && story.rest;
  if (!hasBand(story) || !r || !num(r.t_go) || !(t >= r.t_go)) return { on: false };
  const xy = r.xy || [null, null];
  if (num(r.t_arrive) && t < r.t_arrive) return { on: true, text: `to shade · ${fmt1(r.walk_m)} m`, x: xy[0], y: xy[1], resting: false };
  return { on: true, text: 'resting in shade (pose not modelled)', x: xy[0], y: xy[1], resting: true };
}

/** "Time alone m:ss": sim seconds since fall_at (stops when the first helper arrives, if any) */
export function timeAlone(story, t) {
  if (!story || !num(story.fall_at) || !(t >= story.fall_at)) return { on: false, s: 0, text: '' };
  const hs = hasBand(story) ? (story.helpers || []).filter((h) => h && num(h.t_arrive)).map((h) => h.t_arrive) : [];
  const end = hs.length ? Math.min(...hs) : Infinity;
  const s = Math.min(t, end) - story.fall_at;
  return { on: true, s, stopped: t >= end, text: `Time alone ${fmtMSS(s)}` };
}

// -------------------------------------------------------------------------------- machines

export const CMD_NAMES = ['GO', 'SLOW', 'STOP'];

/** the event that put the vehicle into its current command at t: {t0, reason} | null (events list) */
function cmdOnset(events, id, cmdName, t) {
  let on = null;
  for (const e of events || []) {
    if (e[1] !== id || e[0] > t + 1e-9) continue;
    if (e[2] === cmdName) { if (on == null) on = { t0: e[0], reason: e[3] || '' }; } else on = null;
  }
  return on;
}

/**
 * The first worker clause of a proxsim decision reason: "arm-09: r=13.4 < S_p=13.5 m (...)" ->
 * {worker, r, sp, slow, rText, spText} (texts as proxsim wrote them, e.g. "11.18"); "arm-03: r=17.5
 * < 1.5*S_p=17.6 m" -> slow ring; "arm-10: cannot self-evade and r=15.6 < 1.5*S_p=16.0 m" too.
 * null when absent.
 */
export function parseReason(reason) {
  const m = /(arm-\d+): [^;]*?\br=([\d.]+) < (1\.5\*)?S_p=([\d.]+) m/.exec(String(reason || ''));
  return m ? { worker: m[1], r: +m[2], sp: +m[4], slow: !!m[3], rText: m[2], spText: m[4] } : null;
}

/**
 * Machine tag of vehicle i at t from the sampled state (SIM): {on, id, kind, cmd, cmdName, text,
 * x, y, h, Sp, r, since, why}. mode 'stop' (default): "STOP · holding 3.2 s"; 'slow': "SLOW ·
 * worker at 17.5 m"; 'e1': "STOP · heard at 13.4 m < 13.5 m". The ranges are the decision's own
 * numbers (the reason of the event that started the command, as proxsim wrote it), so the tag
 * quotes what the controller compared; without a reason the sampled range is used.
 */
export function machineTag(data, state, i, t, mode = 'stop') {
  const v = state && state.vehicles && state.vehicles[i];
  const mv = data && data.meta && data.meta.vehicles && data.meta.vehicles[i];
  if (!v || !mv) return { on: false };
  const cmd = v.cmd | 0;
  const name = CMD_NAMES[cmd] || 'GO';
  const on = cmdOnset(data.events, mv.id, name, t);
  const since = on ? t - on.t0 : null;
  const why = on ? parseReason(on.reason) : null;
  const r = why ? why.r : num(v.rUsed) ? v.rUsed : null;
  let text = name;
  if (mode === 'e1') {
    if (cmd === 2 && why && !why.slow) text = `STOP · heard at ${why.rText} m < ${why.spText} m`;
    else if (cmd === 2 && r != null) text = `STOP · heard at ${fmt1(r)} m`;
  } else if (mode === 'slow') {
    if (cmd === 1 && r != null) text = `SLOW · worker at ${why ? why.rText : fmt1(r)} m`;
  } else if (cmd === 2 && since != null) text = `STOP · holding ${fmt1(since)} s`;
  return { on: true, id: mv.id, kind: mv.kind, cmd, cmdName: name, text: `${mv.id} · ${text}`, x: v.x, y: v.y,
    h: /crane/.test(mv.kind || mv.id) ? 9 : 4, Sp: v.Sp, r, since, why };
}

// ---------------------------------------------------------------------------------- curves

/**
 * JOS-3 core temperature up to a shift minute (MODEL): {pts [[minute, core, risk]], now {minute,
 * core, risk}, domain {m0, m1, c0, c1}}. The last point is interpolated at the fractional minute.
 */
export function jos3Series(curve, minute) {
  const core = curveCol(curve, 'core'), risk = curveCol(curve, 'risk');
  const n = core.length;
  if (!n) return { pts: [], now: null, domain: null };
  const m = Math.max(0, Math.min(n - 1, num(minute) ? minute : 0));
  const k = Math.floor(m);
  const pts = [];
  for (let i = 0; i <= k; i++) if (num(core[i])) pts.push([i, core[i], risk[i]]);
  let c = core[k];
  if (m > k && k + 1 < n && num(core[k + 1]) && num(c)) { c = c + (core[k + 1] - c) * (m - k); pts.push([m, c, risk[k]]); }
  let c0 = Infinity, c1 = -Infinity;
  for (const v of core) if (num(v)) { c0 = Math.min(c0, v); c1 = Math.max(c1, v); }
  return { pts, now: { minute: m, core: c, risk: risk[k] }, domain: { m0: 0, m1: n - 1, c0, c1 } };
}

/**
 * Protective distance S_p over the model shift (MODEL + SIM, farm tractor at cruise):
 * {pts [[minute, S_p]], healthy, min, max, kmh, vehicle}.
 */
export function spSeries(curve) {
  const sp = curveCol(curve, 'S_p'), mins = curveCol(curve, 'minute');
  const meta = (curve && curve.meta) || {};
  const pts = [];
  for (let i = 0; i < sp.length; i++) if (num(sp[i])) pts.push([num(mins[i]) ? mins[i] : i, sp[i]]);
  const vals = pts.map((p) => p[1]);
  const v = meta.vehicle || {};
  return { pts, healthy: num(meta.S_p_healthy) ? meta.S_p_healthy : null,
    min: num(meta.S_p_min) ? meta.S_p_min : vals.length ? Math.min(...vals) : null,
    max: num(meta.S_p_max) ? meta.S_p_max : vals.length ? Math.max(...vals) : null,
    kmh: num(v.v_cruise) ? Math.round(v.v_cruise * 3.6 * 10) / 10 : null, vehicle: v.id || null };
}

// --------------------------------------------------------------------- supervisor aggregates

/**
 * k-anonymity (BUILD-SPEC 2.4, k = 5): a cell shows only when >= k distinct workers contributed.
 * Input: counts (numbers) or cell rows [n_workers, ...]; output: the same list with every entry
 * below k (or null) replaced by null. Mirrors proxsim/story_shifts.py (cells < k -> null).
 */
export function kSuppress(cells, k = 5) {
  return (cells || []).map((c) => {
    const n = Array.isArray(c) ? c[0] : c;
    return num(n) && n >= k ? c : null;
  });
}

function aggCol(agg, name) { return ((agg && agg.cols) || []).indexOf(name); }

/** the cell column the supervisor view shows: heat exposure (heat_load, story_shifts v2), else the
 *  older worker-minutes at WARNING or above (heat_min) */
function valueCol(agg) {
  const il = aggCol(agg, 'heat_load');
  return il >= 0 ? { i: il, id: 'heat_load', unit: 'heat exposure' } : { i: aggCol(agg, 'heat_min'), id: 'heat_min', unit: 'worker-min at WARNING+' };
}

/** cells of a zone with the k rule applied here too (never trusts the export alone) */
function zoneCells(agg, zid) {
  return kSuppress((agg.cells && agg.cells[zid]) || [], agg.k_min ?? 5);
}

/**
 * Zone x hour grid (SIM): {hours, rows [{id, name, cells [{v, heat_min, n, close, wmin} | {suppressed}]}],
 * max, k, n_shifts, unit, col}. v = the shown value (heat exposure = worker-minutes x assumed sun/shade
 * and hour factors; the quantity top_zone and planBreaks are chosen by); max its maximum. Cells below
 * k distinct workers are suppressed here as well as in proxsim.
 */
export function heatGrid(agg) {
  if (!agg || !agg.zones) return { hours: [], rows: [], max: 0, maxMin: 0, k: 5, n_shifts: 0, unit: '', col: null };
  const vc = valueCol(agg);
  const im = aggCol(agg, 'heat_min'), inw = aggCol(agg, 'n_workers'), ic = aggCol(agg, 'close_calls'), iwm = aggCol(agg, 'worker_min');
  let max = 0;
  const rows = agg.zones.map((z) => {
    const src = zoneCells(agg, z.id);
    const cells = (agg.hours || []).map((h, k) => {
      const c = src[k];
      if (c == null) return { suppressed: true };
      const v = c[vc.i] ?? 0;
      max = Math.max(max, v);
      return { v, heat_min: im >= 0 ? c[im] ?? 0 : null, n: c[inw] ?? null, close: c[ic] ?? 0, wmin: iwm >= 0 ? c[iwm] ?? 0 : null };
    });
    return { id: z.id, name: z.name, cells };
  });
  return { hours: (agg.hours || []).slice(), rows, max, maxMin: max, k: agg.k_min ?? 5, n_shifts: agg.n_shifts ?? 0, unit: vc.unit, col: vc.id };
}

/** close calls per zone (shown cells only), sorted: {zones [{id, name, n}], total, hidden} */
export function closeCalls(agg) {
  if (!agg || !agg.zones) return { zones: [], total: 0, hidden: 0 };
  const ic = aggCol(agg, 'close_calls');
  const zones = agg.zones.map((z) => {
    let n = 0;
    for (const c of zoneCells(agg, z.id)) if (c != null) n += c[ic] || 0;
    return { id: z.id, name: z.name, n };
  }).filter((z) => z.n > 0).sort((a, b) => b.n - a.n || String(a.name).localeCompare(String(b.name)));
  const total = zones.reduce((s, z) => s + z.n, 0);
  const hidden = agg.hidden && num(agg.hidden.close_calls) ? agg.hidden.close_calls : 0;
  return { zones, total, hidden };
}

const hh = (h) => String(h).padStart(2, '0');

/** "Plan breaks: Laydown 13:00-15:00" from top_zone (its 2 hottest consecutive hours) */
export function planBreaks(agg) {
  const z = agg && agg.top_zone;
  if (!z || !Array.isArray(z.hours) || z.hours.length < 2) return null;
  const from = `${hh(z.hours[0])}:00`, to = `${hh(z.hours[1] + 1)}:00`;
  return { zone: z.id, name: z.name, from, to, text: `Plan breaks: ${z.name} ${from}-${to}`, why: 'most heat exposure, hottest hours by the assumed hour factors' };
}

/** "First helper 6.1 s after the HELP call (52 s after the fall) · 1 simulated call" from the fall
 *  run: first helper t_arrive - help_t, and t_arrive - fall_at (the band waits 15 + 30 s first) */
export function helpAnswer(fallStory) {
  const s = fallStory;
  if (!s || !num(s.help_t) || !Array.isArray(s.helpers) || !s.helpers.length) return null;
  const first = Math.min(...s.helpers.map((h) => h.t_arrive).filter(num));
  if (!num(first)) return null;
  const sec = first - s.help_t;
  const fromFall = num(s.fall_at) ? `, ${Math.round(first - s.fall_at)} s after the fall` : '';
  return { s: sec, text: `First helper ${fmt1(sec)} s after the HELP call${fromFall} · 1 simulated call` };
}

/**
 * Heat layer polygons (SIM): {zones [{id, name, rect, roofed, value, heat_min, heat_warn, close, level 0..1}],
 * diamonds [] (no per-worker points: places, not people), callout {from [x, y], zone, target rect,
 * text} | null, unit}. value = the grid's value (heat exposure) summed over the shown cells.
 */
export function heatPolys(agg) {
  if (!agg || !agg.zones) return { zones: [], diamonds: [], callout: null, unit: '' };
  const vc = valueCol(agg);
  const im = aggCol(agg, 'heat_min'), iw = aggCol(agg, 'heat_warn'), ic = aggCol(agg, 'close_calls');
  let max = 0;
  const zones = agg.zones.map((z) => {
    let v = 0, hm = 0, hw = 0, cc = 0, shown = 0;
    for (const c of zoneCells(agg, z.id)) if (c != null) { shown++; v += c[vc.i] || 0; hm += c[im] || 0; hw += c[iw] || 0; cc += c[ic] || 0; }
    max = Math.max(max, v);
    // hidden: no cell of the zone reaches k (the map shows the place greyed, with no number)
    return { id: z.id, name: z.name, rect: z.rect, roofed: !!z.roofed, value: v, heat_min: hm, heat_warn: hw, close: cc, hidden: shown === 0 };
  });
  for (const z of zones) z.level = max > 0 ? z.value / max : 0;
  const tz = agg.top_zone;
  let callout = null;
  if (tz && num(tz.shade_walk_m)) {
    const target = Array.isArray(tz.shade_rect) ? tz.shade_rect : (agg.zones.find((z) => z.id === tz.shade_target) || {}).rect || null;
    callout = { zone: tz.id, from: tz.from_xy || null, target,
      text: `${tz.name}: nearest shade ${Math.round(tz.shade_walk_m)} m → add shade + water here` };
  }
  return { zones, diamonds: [], callout, unit: vc.unit };
}

// ----------------------------------------------------------------------------- site map

const R1_SERIES_COLS = ['t', 'walk_m2', 'drive_m2', 'shared_m2', 'located', 'on_map'];

function lastRowAt(rows, t) {
  if (!Array.isArray(rows) || !rows.length) return null;
  let r = null;
  for (const x of rows) { if (x[0] <= t + 1e-9) r = x; else break; }
  return r || null;
}

/**
 * Mapped ground at t (SIM): {t, m2, located, on_map}. src = meta.sitemap ({series, series_cols})
 * or a plain series array with the R1 columns. m2 = walked area (walk_m2, as the map panel).
 */
export function mapCount(src, t) {
  const rows = Array.isArray(src) ? src : src && src.series;
  const cols = (!Array.isArray(src) && src && src.series_cols) || R1_SERIES_COLS;
  const r = lastRowAt(rows, t);
  if (!r) return { t: 0, m2: 0, located: 0, on_map: 0 };
  const c = (n) => { const i = cols.indexOf(n); return i >= 0 ? r[i] : null; };
  return { t: r[0], m2: c('walk_m2') ?? 0, located: c('located') ?? 0, on_map: c('on_map') ?? 0 };
}

/** mapped area by crew size at t (meta.sitemap.by_crew rows [t, walk_m2, located, on_map]): [{n, m2, located, on_map, t}] */
export function crewBars(byCrew, t) {
  if (!byCrew) return [];
  return Object.keys(byCrew).map(Number).filter(num).sort((a, b) => a - b).map((n) => {
    const r = lastRowAt(byCrew[String(n)], t);
    return r ? { n, t: r[0], m2: r[1], located: r[2], on_map: r[3] } : { n, t: 0, m2: 0, located: 0, on_map: 0 };
  });
}

// --------------------------------------------------------------------------------- people

/** "<name> · <role>" card text of the hero (story.hero): {title, sub} */
export function nameCard(story) {
  const h = story && story.hero;
  if (!h || !h.name) return null;
  return { title: `${h.name} · ${String(h.role || '').toLowerCase()}`.replace(/ · $/, ''),
    sub: [h.id, h.origin].filter(Boolean).join(' · ') };
}

/** worker index of the hero in a run's meta (story.hero.j for its own run, else by id) */
export function heroIndex(story, meta) {
  const h = story && story.hero;
  if (!h || !meta || !meta.workers) return -1;
  if (meta.story && num(h.j) && meta.workers[h.j] && meta.workers[h.j].id === h.id) return h.j;
  return meta.workers.findIndex((w) => w.id === h.id);
}
