// story/director-story.js - the ?present=story film (BUILD-SPEC section 8: 24 shots, 208 s) for the
// Director engine of director.js. Pure function of the presentation time T, like the other
// storyboards: Director._enter / _apply branch here when dir.kind === 'story'.
//
//   storyShots(app)          the shot list (ids S01-S24, dur, scenario = data key on screen)
//   enterStoryShot(dir, i)   runs on screen (single or split), layers, HUD panels, overlays.setShot
//   applyStory(dir, T)       sim time, camera, grade, captions / cards / chips, overlays.update(ctx)
//   stopStory(dir)           removes the story layer, resets the grade
//   storyStartT(dir)         &shot=S06 deep link -> presentation time of that shot
//
// Runs: story/standin.js maps roles (R1, R2, R3n, R3, R4, M16) to data keys and supplies stand-ins
// until the proxsim story bundle is loaded. Sim times: story/timing.js. Numbers on screen come from
// the exported data (meta.story, metrics, events, jos3_curve, story_shifts). Anything that is not
// proxsim output is a 2D overlay with its tag chip (story/cards.js, story/overlays.js); nothing is
// added to the 3D scene here.

import * as THREE from '../../vendor/three.module.min.js';
import { S2T } from '../env.js';
import { SiteMapData } from '../sitemap.js';
import { storyTiming, storyTimes, simAt, invert, rateOf, storyCues, FW_SOUND } from './timing.js';
import { storyInputs, RUN_KEYS } from './standin.js';
import { setPair, setSingle } from './split.js';
import { storyModules } from './bundle.js';
import { injectStoryCss } from './style.js';
import { capKey } from './caption.js';
import { StoryDom, MIT, titleHtml, factsHtml, resultsHtml, limitsHtml, closeHtml, s22Html, f1, f2 } from './cards.js';

const clamp = (x, a, b) => (x < a ? a : x > b ? b : x);
const ease = (x) => { x = clamp(x, 0, 1); return x * x * (3 - 2 * x); };
const easeIO = (x) => { x = clamp(x, 0, 1); return x < 0.5 ? 4 * x * x * x : 1 - Math.pow(-2 * x + 2, 3) / 2; };
const mix = (a, b, f) => a + (b - a) * f;
const mix3 = (a, b, f) => [mix(a[0], b[0], f), mix(a[1], b[1], f), mix(a[2], b[2], f)];
const fin = (v) => v != null && Number.isFinite(+v);
const DEG = Math.PI / 180;
const CAP_IN = 0.35;          // s, caption fade-in (as director.js)
const CUT = 0.11;             // s, dip to black on each side of a plain cut
const DIP = 0.35;             // s, the longer "dip" transitions of the storyboard
const GRADE0 = { sat: 1, splitX: -1, satL: 1 };
const GRADE_SPLIT = { sat: 1, splitX: 0.5, satL: 0 };
/** story layer defaults (BUILD-SPEC 4.7): rings + ripples on, pulses / estimates / paths / labels off */
const STORY_FX = { rings: true, ripples: true, pulses: false, estimates: false, paths: false, labels: false, particles: true, sitemap: true };
/** the storyboard's fall point: poses around the fall move with meta.story.fall_xy */
const FALL0 = [52.7, 2.2];

const RT = new WeakMap();     // app -> { K, dom, ref, warned }
const rt = (app) => { let r = RT.get(app); if (!r) { r = { K: null, dom: null, ref: null, warned: new Set() }; RT.set(app, r); } return r; };
function warnOnce(app, key, e) { const r = rt(app); if (r.warned.has(key)) return; r.warned.add(key); console.warn(`[story] ${key}:`, e && (e.message || e)); }

// ------------------------------------------------------------------ data helpers

/** shift clock of the time-lapse: HH:MM = start + min_per_s x t */
function fmtMin(min) { const m = Math.round(min); const h = Math.floor(m / 60) % 24; return `${String(h).padStart(2, '0')}:${String(m % 60).padStart(2, '0')}`; }
/** "m:ss" of a duration in seconds */
function fmtMS(s) { const v = Math.max(0, Math.floor(s + 1e-6)); return `${Math.floor(v / 60)}:${String(v % 60).padStart(2, '0')}`; }

function vIdx(d, id) { return d && d.meta ? Math.max(0, d.meta.vehicles.findIndex((v) => v.id === id)) : 0; }

/** everything the shots read, resolved once per storyboard() */
function buildK(app) {
  const inp = storyInputs(app);
  const r1 = inp.runs.R1.data;
  if (!r1 || !r1.frames || !r1.frames.length) return null;
  const S = inp.S;
  const sd = r1.meta.sitemap ? new SiteMapData(r1.meta) : null;
  if (sd) S.r1.n_surveyed = sd.landmarks.filter((l) => l.known).length;
  const timing = storyTiming(S);
  const k = storyTimes(S);
  const nb = S.noband, rs = S.rest, fa = S.fall;
  const fallXY = (fa && fa.fall_xy) || (nb && nb.fall_xy) || FALL0;
  const enc = (r1.metrics && r1.metrics.construction && r1.metrics.construction.encounters) || {};
  const m16 = inp.runs.M16.real ? inp.runs.M16.data : null;
  const mapRun = m16 || r1;
  const clock = (nb && nb.clock) || (fa && fa.clock) || { shift_start_min: 480, min_per_s: 2, label: 'time-lapse · model' };
  // cost of the act-2 story runs (R4, before the fall): the backhoe digs ~11 m from his loop
  const r4 = inp.runs.R4 && inp.runs.R4.real ? inp.runs.R4.data : null;
  const storyCost = r4 && fa && fin(fa.fall_at) ? cmdShare(r4, (fa.machine && fa.machine.id) || 'backhoe-1', +fa.fall_at) : null;
  const params = (typeof window !== 'undefined' && window.PX_PARAMS && window.PX_PARAMS.constants) || null;
  return {
    storyCost, params,
    inp, S, timing, k, r1, sd, enc, m16, mapRun, clock,
    nb, rs, fa, fallXY, fOff: [fallXY[0] - FALL0[0], fallXY[1] - FALL0[1]],
    curve: (app.data && app.data.jos3_curve) || null,
    agg: inp.agg, r2contact: S.r2 ? S.r2.contact : null,
    standin: inp.standin,
    bh: vIdx(r1, 'backhoe-1'), cr: vIdx(r1, 'crane-1'),
  };
}

/** sim position near the fall, moved with the exported fall point */
const P = (K, x, y, h) => [x + K.fOff[0], y + K.fOff[1], h];
const clockAt = (K, t) => fmtMin(K.clock.shift_start_min + K.clock.min_per_s * t);
/** clock rule (BUILD-SPEC 4.9): live only up to t_danger + 1, then frozen event labels */
function shiftClock(K, t) {
  const { tD, F } = K.k;
  if (t <= tD + 1 + 1e-9) return { text: clockAt(K, t), live: true };
  if (t >= F - 1e-9 && K.nb && fin(K.nb.fall_at)) return { text: clockAt(K, F), live: false, ev: 'fall' };
  return { text: clockAt(K, tD), live: false, ev: 'danger' };
}

/** armband close-up (sim coordinates): `dist` m from the tag on the armband side, view direction
 *  fixed per shot (facing at a reference time) so the camera does not swing when the worker turns */
function bandCam(s, j, ref, tagSide, dist, fov) {
  const w = s && s.workers[j];
  if (!w) return null;
  const h = w.fallen ? 0.25 : 1.32;
  const sgn = tagSide === 'right' ? -1 : 1;
  const a = ref + sgn * (Math.PI / 2 - 0.6);
  return { pos: [w.tagX + Math.cos(a) * dist, w.tagY + Math.sin(a) * dist, h + 0.1], target: [w.tagX, w.tagY, h - 0.04], fov };
}
function facingAt(app, vi, j, t) {
  const v = app.views[vi];
  if (!v || j == null || j < 0) return 0;
  const st = v.timeline.sample(Math.min(Math.max(0, t), v.tMax));
  return st.workers[j] ? st.workers[j].facing : 0;
}
/** facing of worker j around sim time t, a circular mean over the last FACE_WIN s (pure in t): the
 *  armband close-up follows a worker who turns at the end of his route instead of losing the band
 *  behind his torso. Call it before the frame's own timeline.sample (sample() reuses its state). */
const FACE_WIN = 1.4, FACE_N = 8;
function faceSmooth(app, vi, j, t) {
  const v = app.views[vi];
  if (!v || j == null || j < 0) return 0;
  let sx = 0, sy = 0;
  for (let q = 0; q <= FACE_N; q++) {
    const w = v.timeline.sample(Math.min(Math.max(0, t - (FACE_WIN * q) / FACE_N), v.tMax)).workers[j];
    if (w) { sx += Math.cos(w.facing); sy += Math.sin(w.facing); }
  }
  return Math.atan2(sy, sx);
}
/** stop distance S_p of vehicle i and heat factor of worker j in view vi at sim time t (SIM) */
function spAt(app, vi, i, j, t) {
  const v = app.views[vi];
  if (!v) return null;
  const st = v.timeline.sample(Math.min(Math.max(0, t), v.tMax));
  const q = st.vehicles[i], w = st.workers[j];
  return q ? { Sp: q.Sp, worst: q.worst, k: w ? w.kTotal : null } : null;
}
/** share of [0, t1) a vehicle spent in SLOW / STOP from the run's events ([t, id, cmd, ...], GO at 0) */
function cmdShare(d, vid, t1) {
  if (!d || !Array.isArray(d.events) || !(t1 > 0)) return null;
  let cur = 'GO', t0 = 0;
  const acc = { GO: 0, SLOW: 0, STOP: 0 };
  for (const e of d.events) {
    if (e[1] !== vid) continue;
    if (e[0] >= t1) break;
    acc[cur] = (acc[cur] || 0) + (e[0] - t0);
    cur = e[2]; t0 = e[0];
  }
  acc[cur] = (acc[cur] || 0) + (t1 - t0);
  return { slow: (100 * acc.SLOW) / t1, stop: (100 * acc.STOP) / t1, t1 };
}
function tagSideOf(app, vi, j) { const v = app.views[vi]; const w = v && v.data.meta.workers[j]; return (w && w.tag_side) || 'left'; }

/** chase pose behind a machine (as director.js chasePose) */
function chasePose(s, i, back, h, u, side = 3) {
  const q = s && s.vehicles[i];
  if (!q) return null;
  const c = Math.cos(q.heading), sn = Math.sin(q.heading);
  const sw = mix(-1, 1, ease(u)) * side;
  return { pos: [q.x - c * back - sn * sw, q.y - sn * back + c * sw, h], target: [q.x + c * 6, q.y + sn * 6, 1.2], fov: 46 };
}

/** the site-survey pose of director.js (whole hoarding beside the big map, slow push in) */
function surveyPose(K, u) {
  const m = K.r1.meta;
  const bb = m.bbox || [0, 0, 120, 72], cx = (bb[0] + bb[2]) / 2, cy = (bb[1] + bb[3]) / 2 - 8;
  const asp = (typeof window !== 'undefined' && window.innerHeight ? window.innerWidth / window.innerHeight : 1.78), fov = 34, tn = Math.tan((fov / 2) * DEG);
  const dist = Math.max((bb[2] - bb[0] + 20) / (tn * asp), (bb[3] - bb[1] + 20) / (2 * tn * 0.9)) * mix(1.06, 1, easeIO(u));
  return { pos: [cx, cy - dist * 0.5, dist * 0.866], target: [cx, cy, 0], fov };
}
const orbit = (cx, cy, r, h, a, fov) => ({ pos: [cx + Math.cos(a) * r, cy + Math.sin(a) * r, h], target: [cx, cy, 0], fov });

/** by_crew rows of the map run for 4 / 8 / 16 armbands [t, walk_m2, located, on_map]: the last row
 *  at or before sim time t (the row the crewBars overlay shows), the last row without t */
function crewNumbers(K, t) {
  const bc = K.mapRun.meta.sitemap && K.mapRun.meta.sitemap.by_crew;
  if (!bc || !bc['4'] || !bc['8'] || !bc['16']) return null;
  const row = (n) => {
    const rows = bc[n];
    let r = rows[rows.length - 1] || [];
    if (fin(t)) { r = rows[0] || []; for (const q of rows) if (q[0] <= t + 1e-9) r = q; }
    return r;
  };
  return { a4: Math.round(row('4')[1] || 0), a8: Math.round(row('8')[1] || 0), a16: Math.round(row('16')[1] || 0), T: Math.round(row('16')[0] || 0) };
}

const C = (main, tags, more = {}) => ({ main, tags, ...more });

// ------------------------------------------------------------------ the 24 shots (BUILD-SPEC section 8)

/** per-shot spec: cam(c), caption(c), halves(c), clock(c), note, mit, card(c), facts(c), beat(c),
 *  grade(c), panes(c), fx, panels, mapBig, focus, ov (overlay ids -> params), fadeIn / fadeOut,
 *  enter(app) -> reference values (pure in the data) */
function shotSpecs(K) {
  const k = K.k, nb = K.nb || {}, rs = K.rs || {}, fa = K.fa || {};
  const jN = nb.hero ? nb.hero.j : -1, jR = rs.hero ? rs.hero.j : -1, jF = fa.hero ? fa.hero.j : -1;
  const timers = fa.timers || nb.timers || { fall_check_s: 15, fall_countdown_s: 30, detect_delay_s: 1 };
  const mps = K.clock.min_per_s;
  const curveMeta = (K.curve && K.curve.meta) || {};
  const E1 = K.enc.E1 || {}, E3 = K.enc.E3 || {};
  const nHelp = Array.isArray(fa.helpers) ? fa.helpers.length : 0;
  const ok0 = Array.isArray(fa.ok_press) && fa.ok_press.length ? +fa.ok_press[0] : k.tW + 1;
  const tStop = k.tStop;
  const since = (t) => (t >= k.F ? { text: `+${fmtMS(t - k.F)} since the fall` } : null);
  const split = (L, R) => ({ L: { label: 'WITHOUT', chips: L }, R: { label: 'WITH SafeFlow', chips: R } });
  const sd = K.sd;
  const surveyedIds = sd ? sd.landmarks.filter((l) => l.known).map((l) => l.id) : [];
  const rmse = K.mapRun.metrics && K.mapRun.metrics.map_rmse_workers_mean;
  const m16note = K.m16 && K.m16.meta.story_map ? K.m16.meta.story_map.note : null;
  const agg = K.agg || {};
  return {
    S01: {
      cam: ({ u }) => ({ pos: mix3([-22, -44, 62], [-14, -36, 56], easeIO(u)), target: [60, 36, 0], fov: 40 }),
      card: ({ x, dur }) => ({ html: titleHtml(), opacity: ease((x - 0.15) / 0.6) * ease((dur - x) / 0.45) }),
      warm: () => 1,
      fx: { rings: false, ripples: false, pulses: false }, fadeIn: 0.6,
    },
    S02: {
      cam: ({ u }) => orbit(60, 36, 75, 48, mix(-130, -115, u) * DEG, 42),
      facts: ({ x, dur }) => [0, 1].map((i) => ({ html: factsHtml(i), opacity: ease((x - 0.35 - i) / 0.5) * ease((dur - x) / 0.4), dx: -2 * (1 - ease((x - 0.35 - i) / 0.5)) })),
      fx: { rings: false, ripples: false },
    },
    S03: {
      cam: ({ u }) => ({ pos: mix3([40, 12, 5], [42, 10, 4], easeIO(u)), target: [50, 2.5, 1.0], fov: 40 }),
      caption: () => C('No armband. No early warning.'),
      clock: ({ t }) => ({ text: `SHIFT ${clockAt(K, 0)} → ${shiftClock(K, t).text}`, small: `· ${K.clock.label}` }),
      grade: ({ u }) => ({ ...GRADE0, sat: mix(1, 0.8, u) }),
      note: { text: 'heartbeat sound: illustration', tags: ['ILLUS'] },
      ov: { jos3Inset: {}, nameCard: {} }, fadeOut: 0,
    },
    S04: {
      cam: ({ x }) => {
        const a = { pos: P(K, 46.5, 1.2, 1.6), target: P(K, 52.7, 2.2, 0.6), fov: 40 };
        if (x < 3) return a;
        const e = easeIO((x - 3) / 8);
        // crane-up ends low and close, so he stays readable (and the yaw swing stays small)
        return { pos: mix3(a.pos, P(K, 56, 18, 17), e), target: mix3(a.target, P(K, 51.5, 4, 0), e), fov: mix(40, 44, e) };
      },
      caption: ({ x }) => (x < 3.5 ? C('He collapses by the fence.', ['SIM'])
        : C('No alert. Nobody is told.', ['SIM'], { small: 'Thai DDC: do not work outdoors alone, so help can reach you in time.', smallTags: ['CITED'],
          small2: 'Sim co-workers walk their routes: they do not react to what they see.' })),
      clock: ({ t }) => (t >= k.F ? { text: `SHIFT ${clockAt(K, k.F)}`, small: '· collapse' } : { text: `SHIFT ${shiftClock(K, t).text}`, small: `· ${K.clock.label}` }),
      note: 'collapse scripted · heat from JOS-3 model',
      grade: ({ x, dur }) => ({ ...GRADE0, sat: 0.8 * (1 - ease((x - (dur - 3)) / 3)) }),
      ov: { timeAlone: { side: 'C', pin: true } }, fadeIn: 0, fadeOut: 0,
    },
    S05: {
      // above the hoarding, not behind the palms outside it
      cam: ({ u }) => ({ pos: mix3([56, -2, 26], [55, 0, 22], u), target: [50, 6, 0], fov: 52 }),
      caption: () => C('Same shift, replayed. Right: he wears SafeFlow.'),
      halves: ({ t }) => { const c = t <= k.tD + 1 ? [{ text: clockAt(K, t) }] : []; return split(c, c); },
      panes: ({ x }) => ({ wipeR: x < 1.5 ? 1 - ease((x - 0.25) / 1.25) : 0 }),
      fadeIn: 0,
    },
    S06: {
      enter: (app) => ({ side: tagSideOf(app, 1, jR) }),
      pre: (app, t) => faceSmooth(app, 1, jR, t),
      cam: ({ u, sR, pre }, ref) => bandCam(sR, jR, pre, ref.side, mix(1.35, 1.2, easeIO(u)), 30),
      caption: ({ t }) => (t >= k.tW ? C(`${clockAt(K, k.tW)} · WARNING · ${FW_SOUND.buzz_warning.n} buzzes`, ['MODEL', 'FW'],
        { sub: `${Math.round((k.tD - k.tW) * mps)} min before DANGER in this model shift. No reading needed.` }) : null),
      halves: ({ t }) => (t >= k.tW
        ? split([{ text: `${clockAt(K, k.tW)} · nothing` }], [{ text: `${clockAt(K, k.tW)} · WARNING`, cls: 'alert' }])
        : split([{ text: clockAt(K, t) }], [{ text: clockAt(K, t) }])),
      ov: { bandScreen: { side: 'R' } },
    },
    S07: {
      // target lifted toward the fall point: the left collapse sits above the caption, the shed stays in frame
      cam: ({ u }) => ({ pos: mix3([64, -6, 30], [62, -4, 28], u), target: [46, 8, 0], fov: 52 }),
      capHalf: 'R',   // the caption stays in the WITH half: the left half shows the collapse
      caption: ({ t }) => (t >= k.tD ? C(`${clockAt(K, k.tD)} · DANGER · ${FW_SOUND.buzz_danger.n} long buzzes · he rests in the shade`, ['FW', 'SIM'], {
        sub: 'Alerts go to the worker first.',
        small: 'Heat cuts output 2-3% per °C above 20 °C (WHO/WMO 2025). Aim: a planned rest, not a lost shift. To measure in pilot.', smallTags: ['CITED'],
      }) : null),
      halves: ({ t }) => {
        const L = t >= k.F ? { text: `${clockAt(K, k.F)} · down, alone`, cls: 'danger' }
          : { text: t <= k.tD + 1 ? `${clockAt(K, t)} · still working` : 'still working' };
        const R = t >= k.tD ? { text: `${clockAt(K, k.tD)} · DANGER`, cls: 'danger' } : { text: clockAt(K, t) };
        const goT = rs.rest && fin(rs.rest.t_go) ? +rs.rest.t_go : k.tD + 1;
        return split([L], [R, t >= goT ? { text: 'rest scripted at DANGER + 1 s', cls: 'note' } : null]);
      },
      mit: MIT.wellbeing, mitTop: 'bl',   // bottom left: the caption holds the right half
      // the band page shows the DANGER moment, then clears the shed (his rest spot) at the top right
      ov: { bandScreen: { side: 'R', until: k.tD + 5 }, restChip: { side: 'R' } },
    },
    S08: {
      // straight down over the pit; 1 m south of the target so north stays up on screen
      cam: ({ u }) => ({ pos: [55, 7, 55], target: [55, 8, 0], fov: mix(40, 36, u) }),
      // the ring on screen is this backhoe's own stop distance for him (R4 frames at the shot's ends)
      enter: (app) => {
        const tm = K.timing.find((q) => q.id === 'S08');
        const t0 = tm ? simAt(tm, 0) : k.tW + 4.5, t1 = tm ? simAt(tm, tm.dur) : k.tD + 4;
        const iB = fa.machine && fin(fa.machine.i) ? fa.machine.i : 0;
        return { a: spAt(app, 0, iB, jF, t0), b: spAt(app, 0, iB, jF, t1) };
      },
      caption: (c, ref) => {
        const a = ref && ref.a, b = ref && ref.b;
        const ok = a && b && fin(a.Sp) && fin(b.Sp);
        const kk = ok && fin(a.k) && fin(b.k) ? ` (his heat factor ×${f2(a.k)} → ×${f2(b.k)})` : '';
        return C('Heat slows reactions. So the machine gives him more room.', null, {
          sub: ok ? `Backhoe stop ring: ${f1(a.Sp)}\u00a0→\u00a0${f1(b.Sp)}\u00a0m${kk}` : 'Backhoe stop ring grows with his heat factor', subTags: ['SIM'],
          small: `Chart: the same JOS-3 + proxsim model over a whole shift for a farm tractor at ${curveMeta.vehicle && fin(curveMeta.vehicle.v_cruise) ? Math.round(curveMeta.vehicle.v_cruise * 3.6) : '–'} km/h.`,
          smallTags: ['MODEL'],
        });
      },
      clock: ({ t }) => ({ text: `SHIFT ${shiftClock(K, t).text}`, small: `· ${K.clock.label}` }),
      ov: { spChart: { anchor: 'tr' } },
    },
    S09: {
      enter: (app) => ({ side: tagSideOf(app, 1, jF) }),
      pre: (app, t) => faceSmooth(app, 1, jF, t),
      cam: ({ sR, pre }, ref) => bandCam(sR, jF, pre, ref.side, 1.3, 30),
      caption: ({ t }) => (t >= ok0 ? C('Another day. He pressed OK and stayed.', null, { sub: 'The band advises. It never forces.' }) : C('Another day.')),
      // both halves stop the clock at the OK press (the right chip names that time)
      halves: ({ t }) => split([{ text: clockAt(K, Math.min(t, ok0, k.tD + 1)) }],
        [t >= ok0 ? { text: `${clockAt(K, ok0)} · OK pressed`, cls: 'alert' } : t >= k.tW ? { text: `${clockAt(K, k.tW)} · WARNING`, cls: 'alert' } : { text: clockAt(K, t) }]),
      mit: MIT.agency,
      ov: { bandScreen: { side: 'R' } },
    },
    S10: {
      cam: ({ u }) => ({ pos: mix3(P(K, 46.5, 1.2, 1.6), P(K, 47, 1.0, 1.5), u), target: P(K, 52.7, 2.2, 0.6), fov: 46 }),
      caption: ({ t }) => (t >= tStop - 1e-6 ? C(`Fall detected. The backhoe stops ${f1(tStop - k.F)} s after the fall and holds.`, ['SIM'],
        { small: `Detection delay ${f1(timers.detect_delay_s)} s is an estimate. The fall is scripted.` }) : null),
      halves: ({ t }) => split([], [since(t), t >= tStop - 1e-6 ? { text: 'brake sound: illustration', tags: ['ILLUS'], cls: 'note' } : null]),
      ov: { bandScreen: { side: 'R' }, machineTag: { side: 'R', i: fa.machine && fin(fa.machine.i) ? fa.machine.i : 0, mode: 'stop' } },
    },
    S11: {
      cam: ({ u }) => { const e = easeIO(u); return { pos: mix3(P(K, 48, 3, 2.2), P(K, 46, 6, 11), e), target: P(K, 52.7, 2.2, 0.3), fov: 46 }; },
      caption: ({ t }) => C(`Still for ${timers.fall_check_s} s, no answer for ${timers.fall_countdown_s} s → HELP!`, ['FW'],
        t >= k.H ? { sub: 'First-aider: HELP: worker may be down', subTags: ['HUB'] } : {}),
      halves: ({ t }) => split([{ text: 'No band. No alert.' }], [since(t)]),
      ov: { bandScreen: { side: 'R' }, phone: { side: 'R' }, helpRipple: { side: 'R' } },
    },
    S12: {
      cam: ({ u }) => ({ pos: mix3(P(K, 40, 14, 16), P(K, 42, 13, 13), u), target: P(K, 48, 3, 0.5), fov: 50 }),
      caption: () => C(`The ${nHelp} nearest armbands buzz HELP. First one there in ${f1(k.A1 - k.H)} s on foot.`, ['SIM'], {
        sub: 'Cool first. Call 1669.', subTags: ['CITED'],
        small: 'Cooled within 30 min of collapse, mortality approaches zero (AAFP 2019).', smallTags: ['CITED'],
        small2: 'Simulated: nearest by walking distance, no reaction time modelled. Not built in the hub yet.',
      }),
      halves: ({ t }) => split([], [since(t)]),
      panes: ({ x, dur }) => ({ dimL: ease((x - (dur - 1.5)) / 1.5) }),
      mit: MIT.safety,
      ov: { helpLines: { side: 'R' }, helpRipple: { side: 'R' }, phone: { side: 'R' }, timeAlone: { side: 'L', pin: true } },
      fadeOut: DIP,
    },
    S13: {
      cam: ({ u }) => surveyPose(K, u),
      caption: ({ x }) => (x < 4 ? C(`No GPS. ${surveyedIds.length} anchors on the fence, surveyed once.`, ['SIM'])
        : C(`${sd ? sd.nUnknown : '–'} more clipped on with no survey: the armbands find them.`, ['SIM'],
          { small: 'GPS satellite signals cannot penetrate solid walls (Alarifi 2016)', smallTags: ['CITED'] })),
      mit: MIT.sensing, mitTop: 'left',
      fx: { pulses: true }, panels: ['minimap'], mapBig: true, mapNum: true, focus: { anchors: surveyedIds, border: true },
      fadeIn: DIP,
    },
    S14: {
      cam: ({ u }) => orbit(60, 36, 70, 50, mix(-2.25, -1.25, easeIO(u)), 44),
      caption: ({ x }) => (x < 8 ? C('The crew walks. The map fills in.', ['SIM'])
        : C('The map keeps the ground, not the people. The camp is never mapped.')),
      note: m16note || 'routes as scripted in proxsim (R1)',
      panels: ['minimap'], mapBig: true, mapNum: true,
      // top left under the time-lapse and note chips (the big map holds the right half)
      ov: { mapCounter: { anchor: 'tl', dy: 8.5 } },
    },
    S15: {
      cam: ({ u }) => ({ pos: [60, mix(28, 30, ease(u)), 118], target: [60, 36, 0], fov: 45 }),
      // the last by_crew row (end of the map run): the same number as the HUD map chart's maximum
      caption: () => {
        const crew = crewNumbers(K, null);
        return crew ? C(`More armbands, faster map: ${crew.a4}\u00a0→ ${crew.a8}\u00a0→ ${crew.a16}\u00a0m² in ${crew.T}\u00a0s`, ['SIM'], {
          small: `Position error ${f2(rmse)}\u00a0m in sim`, smallTags: ['SIM'],
          small2: '0.77 m measured walking on a real jobsite (Umer & Siddiqui 2020)', small2Tags: ['CITED'],
        }) : C('More armbands, faster map.', ['SIM']);
      },
      panels: ['minimap'], mapBig: true, mapNum: true,
      ov: { crewBars: { anchor: 'tl', dy: 1.2, t: Infinity } }, fadeOut: DIP,
    },
    S16: {
      enter: (app) => ({ face: facingAt(app, 0, jR, k.Ra + 12), side: tagSideOf(app, 0, jR) }),
      cam: ({ u, s }, ref) => { const e = easeIO(u); return bandCam(s, jR, ref.face, ref.side, mix(0.9, 3, e), mix(30, 40, e)); },
      caption: () => C('The band sends events, not tracks.', ['CONCEPT'], {
        sub: 'Raw sensor streams stay on the armband. No productivity score.', subTags: ['HUB'],
        small: 'Positions are computed live for the map and HELP routing, never stored per person. A person is shown only during HELP.', smallTags: ['CONCEPT'],
      }),
      mit: MIT.privacy, noRate: true,
      ov: { rawStream: {}, restChip: { side: 'C' } }, fadeIn: DIP,
    },
    S17: {
      cam: () => ({ pos: [60, -10, 70], target: [60, 36, 0], fov: 44 }),
      caption: () => C('Supervisors see the site, not the person.', null, {
        sub: `Zone × hour totals from ${agg.n_shifts ?? '–'} simulated shifts. A cell shows only with ${agg.k_min ?? '–'}+ workers in that hour of a shift. No names. No ranking.`, subTags: ['SIM'],
        small: 'Only a HELP call names the band, so help can find the person.',
      }),
      mit: MIT.oversight, mitTop: true,
      // dashboard starts below the top-right MIT chip
      ov: { dashboard: { dy: 7.5 }, privacy: {} },
    },
    S18: {
      cam: ({ u }) => { const e = easeIO(u); return { pos: mix3([60, 35, 120], [60, -30, 95], e), target: [60, 36, 0], fov: 42 }; },
      caption: () => C('Fix the place, not blame the person.', null, { sub: 'Heat exposure and close calls per zone. Totals only.', subTags: ['SIM'] }),
      capTop: true,   // laydown, pit and the shade callout sit at the bottom of this frame
      ov: { heatLayer: {} }, fadeOut: DIP,
    },
    S19: {
      // pulled back to the south-east: the crane and the worker it stops for (arm-09) both in the upper frame
      cam: ({ u }) => ({ pos: mix3([57, 1, 7], [55, 3, 6], ease(u)), target: [40, 18, 1.5], fov: 50 }),
      caption: ({ x }) => {
        const tail = { small: '~165 US construction struck-by deaths a year; vehicles cause about half (CPWR 2023)', smallTags: ['CITED'] };
        if (x < 3.25 - 1e-9) return null;
        if (x < 8) return C(`${f2(E1.t ?? k.E1)} s · armband heard at ${f1(E1.r)}\u00a0m · inside the ${f1(E1.S_p)}\u00a0m stop distance → STOP`, ['SIM'], tail);
        return C('Light on the machine for everyone. A buzz on the arm for him.', ['CONCEPT'], { ...tail, small2: 'Beacon, machine beeper and proximity buzz are concept hardware.' });
      },
      halves: ({ x, tRaw, viewsTMax }) => split(tRaw >= viewsTMax[0] - 1e-6 ? [{ text: `Contact at ${f2(k.Tc)} s`, tags: ['SIM'], cls: 'danger' }] : [],
        x >= 3.25 - 1e-9 ? [{ text: 'machine beeper: sound illustration · no siren hardware yet', tags: ['ILLUS'], cls: 'note' }] : []),
      panes: ({ x, dur, tRaw, viewsTMax }) => ({ freezeL: ease((tRaw - viewsTMax[0]) / 0.25), dimL: ease((x - (dur - 0.6)) / 0.6) }),
      mit: MIT.hrc,
      fx: { pulses: true },
      ov: { machineTag: { side: 'R', i: K.cr, mode: 'e1' } }, fadeIn: DIP,
    },
    S20: {
      // high three-quarter view from the south-east: the backhoe and the worker who slows it (arm-03)
      cam: ({ u }) => ({ pos: mix3([106, 6, 13], [104, 7, 12], ease(u)), target: [90, 25, 1.5], fov: 50 }),
      caption: ({ t }) => C('Slow first. Stop only inside the ring. Work goes on.', null, t >= k.E3 - 1e-6
        ? { sub: E3.cmd === 'STOP' ? `Backhoe stops at ${f1(E3.r)} m.` : `Backhoe slows at ${f1(E3.r)} m. No stop needed.`, subTags: ['SIM'] } : {}),
      ov: { machineTag: { side: 'C', i: K.bh, mode: 'slow' } },
    },
    S21: {
      cam: () => ({ pos: [60, 30, 118], target: [60, 36, 0], fov: 45 }),
      card: ({ x }) => ({ html: resultsHtml(K.r1, K.r2contact, { params: K.params, storyCost: K.storyCost }), opacity: ease((x - 0.2) / 0.7), dim: true }),
      mit: MIT.hmc, fx: { rings: false, ripples: false }, fadeOut: DIP,
    },
    S22: {
      // closer and higher than the storyboard's r 60 / h 22: the palms outside the fence leave the frame
      cam: ({ u }) => orbit(46, 20, 42, 28, mix(-100, -60, easeIO(u)) * DEG, 40),
      warm: ({ x }) => ease(x / 1.5),
      beat: ({ x }) => {
        if (x >= 6.6) return null;
        const b = x < 3.3 ? 0 : 1, x0 = b * 3.3;
        return { html: s22Html(b), opacity: ease((x - x0 - 0.1) / 0.4) * ease((x0 + 3.3 - x) / 0.3) };
      },
      caption: ({ x }) => (x < 6.6 ? null : C('Machines that yield to people.', null, {
        sub: 'Today: SLOW/STOP to the machine and its operator. Next: autonomous machines take the same command.', subTags: ['CONCEPT'],
        small: 'Follows the ISO 21815-1 idea of speed reduction or motion inhibit. No compliance claimed.',
      })),
      grade: () => ({ ...GRADE0, sat: 1.08 }),
      fadeIn: DIP,
    },
    S23: {
      cam: () => ({ pos: [60, 30, 118], target: [60, 36, 0], fov: 45 }),
      // the MIT phrase sits inside the card (a corner chip overlaps the card at 1280 x 720)
      card: ({ x }) => ({ html: limitsHtml(MIT.distinguish), opacity: ease((x - 0.2) / 0.7), dim: true }),
      fx: { rings: false, ripples: false }, fadeOut: DIP,
    },
    S24: {
      cam: ({ u }) => { const e = easeIO(u); return { pos: mix3(P(K, 46, 6, 11), [30, -40, 55], e), target: mix3(P(K, 52.7, 2.2, 0), [60, 36, 0], e), fov: mix(46, 40, e) }; },
      card: ({ x }) => {
        const b = x < 2.3 ? 0 : x < 4.6 ? 1 : 2, x0 = b * 2.3, x1 = b < 2 ? x0 + 2.3 : 99;
        // beats 0-1 in the top third: the trio at the fall point stays visible below
        return { html: closeHtml(b), opacity: ease((x - x0 - 0.05) / 0.35) * ease((x1 - x) / 0.3), dim: b === 2, top: b < 2 };
      },
      fadeIn: DIP, fadeOut: 1.0,
    },
  };
}

// ------------------------------------------------------------------ shots

/** the 24 story shots (empty when the construction site run is not loaded) */
export function storyShots(app) {
  const K = buildK(app);
  if (!K) return [];
  const R = rt(app);
  R.K = K;
  const specs = shotSpecs(K);
  const shots = K.timing.map((tm) => {
    const keys = {};
    for (const [side, role] of Object.entries(tm.runs)) keys[side] = K.inp.runs[role] ? K.inp.runs[role].key : RUN_KEYS.R1;
    const sp = specs[tm.id] || {};
    const split = !!(keys.L && keys.R);
    return {
      fadeIn: CUT, fadeOut: CUT, ...sp,
      id: tm.id, label: '', dur: tm.dur, T0: tm.T0, tm, roles: { ...tm.runs }, keys, split, compare: split,
      scenario: split ? keys.R : keys.C,
    };
  });
  exposeStory(app, K, shots);
  return shots;
}

function shotInfo(s) {
  return { id: s.id, T0: s.T0, dur: s.dur, roles: s.roles, keys: s.keys, split: s.split, segs: s.tm.segs, ov: s.ov || {}, mit: s.mit ? s.mit.text : null };
}

function exposeStory(app, K, shots) {
  if (typeof window === 'undefined' || !window.__px) return;
  window.__px.story = {
    timing: () => K.timing,
    cues: () => storyCues(K.timing, K.S),
    shots: () => shots.map(shotInfo),
    inputs: () => ({ noband: K.nb, rest: K.rs, fall: K.fa, r1: K.S.r1, r2: K.S.r2, map16: K.S.map16 }),
    standin: K.standin,
    missing: K.inp.missing.slice(),
    runKeys: { ...RUN_KEYS },
  };
}

/** &shot=S06: presentation time of that shot's start (live start) */
export function storyStartT(dir) {
  let id = null;
  try { id = new URLSearchParams(location.search).get('shot'); } catch (e) { /* node */ }
  if (!id) return 0;
  const s = dir.shots.find((q) => q.id.toLowerCase() === String(id).toLowerCase());
  return s ? s.T0 + 1e-3 : 0;
}

// ------------------------------------------------------------------ enter / apply / stop

function overlaysOf(app) {
  const mods = storyModules();
  if (!app.story) app.story = {};
  if (!app.story.overlays && mods.overlays && mods.overlays.StoryOverlays) {
    try { app.story.overlays = new mods.overlays.StoryOverlays(app); } catch (e) { warnOnce(app, 'overlays constructor', e); app.story.overlays = null; }
  }
  return app.story.overlays || null;
}

function ensureDom(app) {
  const R = rt(app);
  injectStoryCss();
  if (!R.dom) R.dom = new StoryDom();
  document.body.classList.add('px-story');
  // a film capture (render_story.mjs adds &render=1) hides the presenter-only bits (progress bar)
  try { document.body.classList.toggle('px-story-render', new URLSearchParams(location.search).get('render') === '1'); } catch (e) { /* no location */ }
  return R.dom;
}

export function enterStoryShot(dir, i) {
  const app = dir.app, s = dir.shots[i], R = rt(app);
  dir.i = i;
  ensureDom(app);
  if (s.split) setPair(app, s.keys.L, s.keys.R);
  else setSingle(app, s.keys.C);
  const fx = { ...STORY_FX, ...(s.fx || {}) };
  for (const k of Object.keys(app.layers)) app.setLayer(k, k in fx ? !!fx[k] : true);
  app.hud.setMapBig(!!s.mapBig);
  // S14 / S15: the overlay quotes the map number, so the HUD's own totals are hidden (style.js)
  document.body.classList.toggle('px-story-mapnum', !!s.mapNum);
  // S13-S15: the HUD map draws places only (no live worker dots, no close-call markers): the map
  // keeps the ground, not the people (sitemap.js reads this flag; owner Q1)
  for (const v of app.views) if (v.siteMap) v.siteMap.storyPlacesOnly = !!s.mapBig;
  app.hud.setTruth(false);
  for (const v of app.views) v.fx.focus = s.focus || null;
  app.hud.setPresent({ panels: s.panels || [], step: i + 1, total: dir.shots.length, label: '', compare: s.split });
  app.hud.setOverlay(null);
  app.hud.setCaption(null);
  app.hud.setFade(0);
  app.playback.playing = false;
  app.playback.speed = 1;
  // runs without the armband system (safety off): no armbands on the arms
  const mods = storyModules();
  if (mods.actors && mods.actors.hideBands) {
    for (const v of app.views) if (v.data.meta.safety === false) { try { mods.actors.hideBands(v); } catch (e) { warnOnce(app, 'hideBands', e); } }
  }
  // G8: the resting hero of the rest run sits while still (no-op without the human.js gate)
  if (mods.actors && mods.actors.setSit) {
    for (const v of app.views) {
      const ms = v.data.meta.story;
      if (ms && ms.rest && ms.hero && ms.hero.j >= 0) { try { mods.actors.setSit(v, ms.hero.j, true); } catch (e) { warnOnce(app, 'setSit', e); } }
    }
  }
  R.ref = s.enter ? s.enter(app) : {};
  const ov = overlaysOf(app);
  if (ov) { try { ov.setShot(s.ov || {}); } catch (e) { warnOnce(app, 'overlays.setShot', e); } }
}

/** projection sim -> CSS px inside a view's rect, for the camera pose of THIS frame (the rig applies
 *  the same pose later in frame(); computing it here keeps the overlays on the picture's frame) */
const _pc = new THREE.PerspectiveCamera(40, 1, 0.15, 7000);
const _v = new THREE.Vector3();
function makeProject(app, cam, rects) {
  const W = window.innerWidth, H = window.innerHeight, n = rects.length;
  const pc = _pc;
  if (cam) {
    S2T(cam.pos[0], cam.pos[1], cam.pos[2], pc.position);
    if (pc.position.y < 0.35) pc.position.y = 0.35;
    pc.lookAt(S2T(cam.target[0], cam.target[1], cam.target[2], _v));
    pc.fov = cam.fov || 40;
  }
  pc.aspect = (W / n) / H;
  const hudOn = !app.hud.root.classList.contains('hidden');
  if (n === 1 && hudOn && W > 900 && app.hud.mapBigOn) pc.setViewOffset(W, H, Math.round(W * 0.25), 0, W, H);
  else pc.clearViewOffset();
  pc.updateProjectionMatrix();
  pc.updateMatrixWorld();
  const p = new THREE.Vector3();
  return (vi, x, y, h = 0) => {
    const r = rects[vi] || rects[0];
    p.set(x, h, -y).project(pc);
    const on = p.z > -1 && p.z < 1 && Math.abs(p.x) <= 1.02 && Math.abs(p.y) <= 1.02;
    return { x: r.x + ((p.x + 1) / 2) * r.w, y: r.y + ((1 - p.y) / 2) * r.h, on };
  };
}

export function applyStory(dir, T) {
  const app = dir.app, R = rt(app), K = R.K;
  const { i, lt, start } = dir._locate(T);
  if (i !== dir.i) dir._enter(i);
  const s = dir.shots[i];
  const x = clamp(lt, 0, s.dur);
  const tRaw = simAt(s.tm, x);
  app.playback.seek(tRaw);
  const tt = app.playback.t;
  const views = app.views;
  const viewsTMax = views.map((v) => v.tMax);
  // per-shot values that sample other times (timeline.sample reuses its state: before the frame's own)
  const pre = s.pre ? s.pre(app, tt) : null;
  const states = views.map((v) => v.timeline.sample(Math.min(tt, v.tMax)));
  const last = states.length - 1;
  const c = { x, lt: x, u: x / s.dur, dur: s.dur, t: tt, tRaw, T, s: states[last], sL: states[0], sR: states[last], viewsTMax, pre };
  const ref = R.ref || {};
  // camera (cut every frame: the pose is a pure function of T)
  const cam = s.cam ? s.cam(c, ref) : null;
  if (cam) app.setShot(cam, { cut: true });
  // grade: post-processing (G2) + the CSS fallback / left-half grey of split shots
  const g = s.grade ? s.grade(c) : s.split ? GRADE_SPLIT : GRADE0;
  if (app.post && app.post.grade) Object.assign(app.post.grade, s.split ? { ...GRADE_SPLIT, sat: g.sat } : g);
  const postOn = !!(app.post && app.post.enabled);
  // captions: fade in at the shot start and whenever the text changes (look back in shot time)
  let cap = null, capA = 0;
  if (s.caption) {
    cap = s.caption(c, ref);
    const key = capKey(cap);
    if (key) {
      const capAt = (xx) => capKey(s.caption({ ...c, x: xx, lt: xx, u: xx / s.dur, t: Math.min(simAt(s.tm, xx), Math.min(...viewsTMax)), tRaw: simAt(s.tm, xx), s: null, sL: null, sR: null }, ref));
      let age = CAP_IN;
      const N = 12;
      for (let q = 1; q <= N; q++) {
        const xx = x - (q * CAP_IN) / N;
        if (xx < 0) { age = x; break; }
        if (capAt(xx) !== key) { age = ((q - 0.5) * CAP_IN) / N; break; }
      }
      capA = ease(age / CAP_IN) * ease((s.dur - x) / 0.25);
    }
  }
  // dip to black at cuts (story fade layer covers everything but the footer)
  const fin_ = s.fadeIn || 0, fout = s.fadeOut || 0;
  let fade = 0;
  if (fin_ > 0 && x < fin_) fade = 1 - ease(x / fin_);
  if (fout > 0 && s.dur - x < fout) fade = Math.max(fade, 1 - ease((s.dur - x) / fout));
  if (i === dir.shots.length - 1 && x >= s.dur - 1e-9) fade = 1;
  const panes = s.panes ? s.panes(c) : {};
  const halves = s.halves ? s.halves(c) : null;
  if (halves && halves.L) halves.L.opacity = 1 - (panes.dimL || 0);
  const rate = rateOf(s.tm, x);
  // clock rule (BUILD-SPEC 4.9): while the shift clock of a story run is live, its chip says
  // "time-lapse · model" and no second factor is shown; any other speed-up is a plain fast-forward
  const storyRun = Object.values(s.roles || {}).some((r) => r === 'R3n' || r === 'R3' || r === 'R4');
  const liveClock = storyRun && rate > 0 && tRaw <= K.k.tD + 1 + 1e-9;
  const rateText = s.card || s.noRate ? null : rate < -0.5 ? '◀◀ rewind' : liveClock ? null
    : rate >= 1.5 ? `fast-forward ×${Math.round(rate)}` : rate > 0 && rate <= 0.75 ? `slow motion ×${rate.toFixed(1)}` : null;
  // split shots: the shared time-lapse badge sits in the WITHOUT column (the top left holds the halves)
  if (rateText && halves && halves.L) halves.L.chips = [...(halves.L.chips || []), { text: rateText, cls: 'rate' }];
  const dom = R.dom;
  if (dom) {
    dom.update({
      standin: K.standin, split: s.split, grayL: s.split,
      satCss: postOn ? null : (s.split ? null : g.sat),
      paneL: panes.dimL || 0, wipeR: panes.wipeR || 0, freezeL: panes.freezeL || 0,
      card: s.card ? s.card(c) : null, facts: s.facts ? s.facts(c) : null, beat: s.beat ? s.beat(c) : null,
      caption: { c: cap, opacity: capA },
      clock: s.clock ? s.clock(c) : null, rate: halves ? null : rateText, note: s.note || null, mit: s.mit || null, mitTop: s.mitTop || false,
      halves, fade, capNarrow: !!s.mapBig, capTop: !!s.capTop, capHalf: s.capHalf || null,
      warm: s.warm ? s.warm(c) : 0,
    });
  }
  // story overlays (2D insets, OVERLAYS lane)
  const ov = app.story && app.story.overlays;
  if (ov) {
    const W = window.innerWidth, H = window.innerHeight, n = views.length, cw = W / n;
    const rects = views.map((_, q) => ({ x: q * cw, y: 0, w: cw, h: H }));
    const sides = n === 2 ? ['L', 'R'] : ['C'];
    const ctx = {
      T, lt: x, u: c.u, dur: s.dur, t: tt, shot: s.id, standin: K.standin,
      views: views.map((v, q) => ({ side: sides[q], key: v.key, data: v.data, state: states[q], rect: rects[q], safety: v.data.meta.safety !== false })),
      project: makeProject(app, cam, rects),
      story: { noband: K.nb, rest: K.rs, fall: K.fa },
      agg: K.agg || null, curve: K.curve, r1: K.r1, map16: K.m16,
      dimL: panes.dimL || 0, fade,
    };
    try { ov.update(ctx); } catch (e) { warnOnce(app, 'overlays.update', e); }
  }
  app.hud.setPresentClock(T, dir.duration(), start);
  return { shot: i, id: s.id, t: tt, lt: x, T };
}

export function stopStory(dir) {
  const app = dir.app, R = rt(app);
  if (app.post && app.post.grade) Object.assign(app.post.grade, GRADE0);
  if (app.story && app.story.overlays) { try { app.story.overlays.clear(); } catch (e) { warnOnce(app, 'overlays.clear', e); } }
  if (R.dom) { R.dom.remove(); R.dom = null; }
  document.body.classList.remove('px-story', 'px-standin', 'px-story-mapnum', 'px-story-render');
  for (const v of app.views || []) if (v.siteMap) v.siteMap.storyPlacesOnly = false;
}

/** cue sheet of the story on screen (tools) */
export function storyCueSheet(app) { const K = rt(app).K; return K ? storyCues(K.timing, K.S) : null; }
export { invert };
