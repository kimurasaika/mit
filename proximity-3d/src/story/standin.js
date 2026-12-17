// story/standin.js - which data key plays each story run role, and the stand-ins used until the
// proxsim story bundle (data/story/*.js, BUILD-SPEC section 2) is loaded.
//
//   RUN_KEYS                     role -> data key (the ONE mapping table; integration only flips data)
//   resolveRun(app, role)        -> { role, key, real, standin, data, story (meta.story or stand-in) }
//   storyInputs(app)             -> S for story/timing.js + { runs, agg, standin, missing }
//   STANDIN_STORY / STANDIN_SHIFTS / STANDIN_HERO   planned numbers of BUILD-SPEC 2.1 / 2.4
//
// A role whose run is not loaded plays construction_site (R1) with stand-in meta and sets
// `standin`, which shows the pink STAND-IN DATA chip on every frame (tools/render_story.mjs refuses
// such a render without --allow-standin). story_map16 missing is not a stand-in: S14 / S15 then
// show R1's own walked map (BUILD-SPEC 8, S14 fallback).
// This file holds the only literal of the hero's name in src/ besides the data
// (proxsim/story.py HERO, exported as meta.story.hero).

// Story data keys are composed at run time: the offline dist (tools/build.mjs) must not carry a
// literal story data key (tools/test_story_director.mjs greps the dist for one, to prove the story
// bundle is never inlined there; it loads from data/story at run time).
const SK = (name) => ['story', name].join('_');

export const RUN_KEYS = {
  R1: 'construction_site',
  R2: 'construction_site_noshield',
  R3n: SK('noband'),
  R3: SK('rest'),
  R4: SK('fall'),
  M16: SK('map16'),
};
export const AGG_KEY = SK('shifts');
export const MANIFEST_KEY = SK('manifest');
/** story run per meta.story.run name */
export const STORY_RUN_ROLE = { noband: 'R3n', rest: 'R3', fall: 'R4' };

export const STANDIN_HERO = { id: 'arm-10', name: 'Min', role: 'Labourer', origin: 'Myanmar migrant worker' };

const TIMERS = {
  fall_check_s: 15, fall_countdown_s: 30, src: 'ARM/firmware/lib/core/fall_flow.h:84-89',
  detect_delay_s: 1.0, detect_src: 'PXS/proxsim/params.py:308 [est]',
};
const CLOCK = { shift_start_min: 480, min_per_s: 2.0, label: 'time-lapse · model' };
const COMMON = {
  v: 1, seed: 0, standin: true, clock: CLOCK,
  health_src: 'stand-in: planned numbers (JOS-3 fixture arm-02, minute = 2 t)',
  t_warning: 25.5, t_danger: 61.0, t_peak: 69.5,
  fall_xy: [52.70, 2.23], lying_xy: [53.55, 2.15], fall_dir: -0.088,
  drop_x: 61, duration: 141, timers: TIMERS,
  notes: ['STAND-IN: planned numbers until proxsim exports the story runs', 'fall scripted at fall_at'],
};

/** BUILD-SPEC 4.2: the planned numbers of section 2.1 */
export const STANDIN_STORY = {
  noband: {
    ...COMMON, run: 'noband', fall_at: 69.5, fall_event_t: 70.5, ok_press: [], ok_prompt_t: 85.5, help_t: 115.5,
    rest: null, helpers: [], machine: null,
  },
  rest: {
    ...COMMON, run: 'rest', fall_at: null, fall_event_t: null, fall_xy: null, lying_xy: null, fall_dir: null,
    ok_press: [], ok_prompt_t: null, help_t: null,
    rest: { t_go: 62.0, t_arrive: 86.4, walk_m: 31.7, xy: [42, 32], zone: 'rebar_yard' },
    helpers: [], machine: null,
  },
  fall: {
    ...COMMON, run: 'fall', fall_at: 69.5, fall_event_t: 70.5, ok_press: [26.5, 62.0], ok_prompt_t: 85.5, help_t: 115.5,
    rest: null,
    helpers: [
      { id: 'arm-11', t_start: 115.5, t_arrive: 124, walk_m: 13.6, straight_m: 11.9, stop_xy: [53.4, 3.05] },
      { id: 'arm-16', t_start: 115.5, t_arrive: 133, walk_m: 28, straight_m: 24.5, stop_xy: [53.7, 1.25] },
    ],
    machine: { id: 'backhoe-1', i: 0, t_stop: 70.5, r_at_stop: null, S_p_at_stop: null, latched: true },
  },
};

const ZONES = [
  { id: 'laydown', name: 'Laydown', rect: [30, 2, 47, 16], roofed: false },
  { id: 'earthworks', name: 'Pit', rect: [47, 2, 86, 16], roofed: false },
  { id: 'crossing', name: 'Crossing', rect: [40, 18, 46, 24], roofed: false },
  { id: 'rebar_yard', name: 'Rebar shed', rect: [34, 30, 44, 38], roofed: true },
  { id: 'south_road', name: 'South road', rect: [20, 18, 118, 24], roofed: false },
  { id: 'building', name: 'Building', rect: [72, 26, 112, 56], roofed: false },
];

/** BUILD-SPEC 2.4 shape with synthetic numbers (only ever shown with the STAND-IN chip) */
export const STANDIN_SHIFTS = (() => {
  const hours = [8, 9, 10, 11, 12, 13, 14, 15];
  const hf = [0.6, 0.8, 1.0, 1.2, 1.3, 1.3, 1.2, 1.0];
  const base = { laydown: [9, 1.0, 2], earthworks: [7, 0.8, 3], crossing: [4, 0.4, 2], rebar_yard: [6, 0.15, 0], south_road: [8, 0.6, 4], building: [11, 0.5, 1] };
  const cells = {};
  for (const z of ZONES) {
    const [n, h, cc] = base[z.id];
    cells[z.id] = hours.map((_, k) => (n < 5 ? null : [n, Math.round(h * hf[k] * 6), Math.round(h * hf[k] * 40), Math.round(cc * (k % 3 === 1 ? 1 : 0.5))]));
  }
  const tot = (c) => Object.values(cells).flat().filter(Boolean).reduce((a, r) => a + r[c], 0);
  return {
    kind: SK('shifts'), v: 1, standin: true, k_min: 5, seed0: 100, n_shifts: 5, hours, zones: ZONES,
    cols: ['n_workers', 'heat_warn', 'heat_min', 'close_calls'], cells,
    close_call_pts: [[43, 20.5, 2], [54, 15.5, 1], [66, 19.8, 1], [88, 21.2, 1], [71, 27.4, 1]],
    totals: { heat_warn: tot(1), heat_min: tot(2), close_calls: tot(3) },
    top_zone: { id: 'laydown', name: 'Laydown', hours: [12, 14], shade_walk_m: 27, shade_target: 'rebar_yard', from_xy: [44, 3] },
    assumptions: ['STAND-IN numbers: shape of BUILD-SPEC 2.4 only'],
    note: 'Simulated shifts. Places, not people. Zone x hour totals only.',
  };
})();

const D_ = (app, key) => (app && app.data && app.data[key]) || null;
const jOf = (data, id) => (data && data.meta && Array.isArray(data.meta.workers) ? data.meta.workers.findIndex((w) => w.id === id) : -1);

/** JOS-3 curve row (core, psi) at sim t of the story clock (minute = 2 t), for stand-in band events */
function curveAt(curve, t) {
  const c = curve && curve.curve;
  if (!c || !Array.isArray(c.minute)) return { core: null, psi: null };
  const m = Math.max(0, Math.min(c.minute.length - 1, Math.round(2 * t)));
  return { core: c.core ? c.core[m] : null, psi: c.psi ? c.psi[m] : null };
}

/** stand-in band_events rows [t, j, kind, a, b] (BUILD-SPEC 2.2) for a stand-in story */
export function standinBandEvents(story, curve) {
  const j = story.hero.j;
  if (j == null || j < 0) return [];
  const ev = [];
  const hw = curveAt(curve, story.t_warning), hd = curveAt(curve, story.t_danger);
  if (story.run !== 'noband') {
    ev.push([story.t_warning, j, 'heat_warning', hw.core, hw.psi]);
    ev.push([story.t_danger, j, 'heat_danger', hd.core, hd.psi]);
  }
  if (story.run === 'rest' && story.rest) {
    ev.push([story.rest.t_go, j, 'rest_go', null, null]);
    ev.push([story.rest.t_arrive, j, 'rest_start', story.rest.xy[0], story.rest.xy[1]]);
  }
  if (story.run === 'fall') {
    story.ok_press.forEach((t, q) => ev.push([t, j, 'ok_press', null, q === 0 ? 'warning' : 'danger']));
    ev.push([story.fall_event_t, j, 'fall_detect', story.timers.fall_check_s, null]);
    ev.push([story.ok_prompt_t, j, 'ok_prompt', story.timers.fall_countdown_s, null]);
    ev.push([story.help_t, j, 'help_sent', null, null]);
    for (const h of story.helpers) if (h.j >= 0) ev.push([story.help_t, h.j, 'help_buzz', j, h.walk_m]);
    for (const h of story.helpers) if (h.j >= 0) ev.push([h.t_arrive, h.j, 'helper_arrive', j, h.walk_m]);
  }
  return ev.sort((a, b) => a[0] - b[0]);
}

/**
 * Data key, data and story meta for a run role. Story roles (R3n / R3 / R4) get a copy of
 * meta.story with `band_events` attached (top-level data.band_events, or the stand-in rows).
 */
export function resolveRun(app, role) {
  const want = RUN_KEYS[role] || role;
  const real = !!(D_(app, want) && D_(app, want).frames);
  const map16Fallback = role === 'M16' && !real;
  const key = real ? want : RUN_KEYS.R1;
  const data = D_(app, key);
  const runName = { R3n: 'noband', R3: 'rest', R4: 'fall' }[role] || null;
  let story = null;
  if (runName) {
    const ms = real && data && data.meta && data.meta.story;
    if (ms) story = { ...ms, band_events: Array.isArray(data.band_events) ? data.band_events : [] };
    else {
      const sd = STANDIN_STORY[runName];
      const hero = { ...STANDIN_HERO, j: jOf(data, STANDIN_HERO.id) };
      story = { ...sd, hero, helpers: sd.helpers.map((h) => ({ ...h, j: jOf(data, h.id) })) };
      if (story.machine) story.machine = { ...story.machine, i: Math.max(0, data ? data.meta.vehicles.findIndex((v) => v.id === story.machine.id) : 0) };
      story.band_events = standinBandEvents(story, D_(app, 'jos3_curve'));
    }
  }
  const standin = !real && !map16Fallback && role !== 'R1';
  return { role, key, real, standin, data, story, fallback: map16Fallback };
}

/** first event time of vehicle `vid` with command `cmd` after t0 */
function firstEvent(d, cmd, vid) {
  const t0 = (d && d.meta && d.meta.t0) || 0.05;
  const e = d && Array.isArray(d.events) ? d.events.find((x) => x[2] === cmd && x[0] > t0 + 1e-6 && (!vid || x[1] === vid)) : null;
  return e ? e[0] : null;
}

/** every input the story needs, resolved once per storyboard() */
export function storyInputs(app) {
  const runs = {};
  for (const role of Object.keys(RUN_KEYS)) runs[role] = resolveRun(app, role);
  const r1 = runs.R1.data;
  const enc = (r1 && r1.metrics && r1.metrics.construction && r1.metrics.construction.encounters) || {};
  const tEnd = r1 && r1.frames && r1.frames.length ? r1.frames[r1.frames.length - 1].t : 60;
  const r2d = runs.R2.real ? runs.R2.data : null;
  const r2c = r2d && r2d.metrics ? (r2d.metrics.contact || null) : null;
  const baseline = (r1 && r1.metrics && r1.metrics.baseline) || {};
  // surveyed anchors = meta.anchors minus the crowd-located ones (meta.anchors_unknown)
  const unk = new Set((r1 && r1.meta && r1.meta.anchors_unknown) || []);
  const anchorIds = ((r1 && r1.meta && r1.meta.anchors) || []).map((a) => a[0]);
  const nSurveyed = anchorIds.length ? anchorIds.filter((id) => !unk.has(id)).length : null;
  const m16 = runs.M16.real ? runs.M16.data : null;
  const aggReal = D_(app, AGG_KEY);
  const agg = aggReal || { ...STANDIN_SHIFTS };
  const S = {
    noband: runs.R3n.story, rest: runs.R3.story, fall: runs.R4.story,
    r1: {
      e1: enc.E1 ? enc.E1.t : firstEvent(r1, 'STOP', 'crane-1'),
      e3: enc.E3 ? enc.E3.t : null,
      t_end: tEnd,
      contact: baseline.t_contact ?? null,
      n_surveyed: nSurveyed,
    },
    r2: r2c && Number.isFinite(+r2c.t) ? { contact: +r2c.t } : (r2d && r2d.metrics && r2d.metrics.t_contact != null ? { contact: r2d.metrics.t_contact } : null),
    map16: m16 && m16.frames && m16.frames.length ? { t_end: m16.frames[m16.frames.length - 1].t } : null,
  };
  const missing = ['R2', 'R3n', 'R3', 'R4'].filter((r) => runs[r].standin).map((r) => RUN_KEYS[r]);
  if (!aggReal) missing.push(AGG_KEY);
  return { S, runs, agg, aggStandin: !aggReal, standin: missing.length > 0, missing };
}
