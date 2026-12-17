// director.js - presentation mode: the ~90 s storyboard of SPEC-3D.md ("Presentation video") as a
// pure function of one presentation time T. Every shot picks a scenario (or the crossing |
// crossing_heat split), a sim-time window, a camera move, the HUD panels and the captions.
//
//   const dir = new Director(app);
//   dir.start(kind)              live: plays the storyboard in wall-clock time (Presentation button / P);
//                                kind 'farm' | 'construction' | undefined (= by the scene on screen:
//                                the construction storyboard on the construction site, SPEC 10.6)
//   dir.stop(); dir.active
//   dir.update(dtWall)           called by main.js every frame while live
//   dir.at(T)                    deterministic: the app state of presentation time T (seconds)
//                                (tools/capture.mjs: --js "__px.setPresentationTime(t)")
//   dir.duration()               total length (s);  dir.shots (the active list)
//
// Same T -> same picture: the camera of a shot is a function of the shot-local time and the
// interpolated proxsim state; captions, fades and overlays are functions of T. Numbers on screen
// come from the exported data (meta, metrics, events, frames) or window.PX_SUMMARY, never typed.

import { eventRule, fmtPair, parseReasonList, EVENT_PIN, kmh } from './decision.js';
import { SiteMapData, encounters } from './sitemap.js';
import { storyShots, enterStoryShot, applyStory, stopStory, storyStartT } from './story/director-story.js';

const clamp = (x, a, b) => (x < a ? a : x > b ? b : x);
const ease = (x) => { x = clamp(x, 0, 1); return x * x * (3 - 2 * x); };
const easeIO = (x) => { x = clamp(x, 0, 1); return x < 0.5 ? 4 * x * x * x : 1 - Math.pow(-2 * x + 2, 3) / 2; };
const mix = (a, b, f) => a + (b - a) * f;
const mix3 = (a, b, f) => [mix(a[0], b[0], f), mix(a[1], b[1], f), mix(a[2], b[2], f)];
const f1 = (v) => (v == null || !Number.isFinite(+v) ? '–' : (+v).toFixed(1));
const f2 = (v) => (v == null || !Number.isFinite(+v) ? '–' : (+v).toFixed(2));
const esc = (s) => String(s).replace(/[&<>"]/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;' }[c]));
const FADE = 0.22;      // s, dip to black at every cut (half on each side)
const CAP_IN = 0.35;    // s, caption fade-in

// ------------------------------------------------------------------ data helpers (no typed numbers)

function D(app, key) { return (app.data && app.data[key]) || null; }
function firstEvent(d, cmd) { const e = d && d.events.find((x) => x[2] === cmd && x[0] > (d.meta.t0 || 0.05) + 1e-6); return e ? e[0] : null; }
function frameAt(d, t) { const k = clamp(Math.round((t - (d.meta.t0 ?? 0.05)) / (d.meta.frame_dt || 0.05)), 0, d.frames.length - 1); return d.frames[k]; }
function health0(d, j = 0) { const r = d && d.health && d.health.workers[j] && d.health.workers[j][0]; return r ? { core: r[3], psi: r[2], hr: r[4], risk: r[1] } : {}; }
function spCruise(d, i = 0) { return d && d.meta.vehicles[i] && d.meta.vehicles[i].sp_cruise; }
function evAt(d, cmd, vid) { const e = d && d.events.find((x) => x[2] === cmd && x[0] > (d.meta.t0 || 0.05) + 1e-6 && (!vid || x[1] === vid)); return e || null; }
/** the rule (decision.js) behind the first `cmd` event: {kind, r, sp, limit, factor, v, ...} */
function ruleOf(d, cmd) { return eventRule(evAt(d, cmd)); }
/** the parsed reasons of vehicle i at sim time t (frame k) */
function reasonsAt(d, t, i = 0) { const f = frameAt(d, t); return parseReasonList(d.reasons[f.v[i][8]]); }
const pct = (a, b) => (a && b ? Math.round((b / a - 1) * 100) : 0);
function summaryRow(label) { const S = window.PX_SUMMARY; return S && S.rows ? S.rows.find((r) => r.scenario === label) : null; }
/** closest gap as the results card writes it (m4): the summary string of a single-run row (half-up
 *  rounding done by proxsim), else this run's metric with "in this run" (the card shows 10-run stats) */
function gapText(d) {
  const r = d && d.metrics && summaryRow(d.metrics.summary_label);
  if (r && r.num && !r.num.mc && r.min_clearance) return String(r.min_clearance);
  return `${f2h(d && d.metrics && d.metrics.min_clearance)} m in this run`;
}
/** 2 decimals, half-up like the summary table (3.815 -> 3.82, toFixed gives 3.81) */
function f2h(v) { return v == null || !Number.isFinite(+v) ? '–' : (Math.round(+v * 100 + 1e-6) / 100).toFixed(2); }
/** first event of vehicle `vid` after time t (any command) */
function nextEvent(d, t, vid) { return d && d.events.find((x) => x[0] > t + 1e-6 && (!vid || x[1] === vid)) || null; }

/** pose helpers in SIM coordinates ([x east, y north, h up]) */
function W(s, j = 0) { const w = s.workers[j]; return w ? [w.x, w.y] : [0, 0]; }
function V(s, i = 0) { const v = s.vehicles[i]; return v ? [v.x, v.y, v.heading] : [0, 0, 0]; }

// ------------------------------------------------------------------ the storyboard

/**
 * Shot fields: id, label (step chip), dur (s), scenario | compare, t0, speed (sim s per s),
 * t1 (sim time to stop at; the rest of the shot holds the frame), cam(c) -> {pos, target, fov} in
 * sim coordinates (c = {u: 0..1, lt: s, t: sim s, s: state, d: data}), caption(c) -> [text, sub],
 * panels: HUD panels ('machine', 'health', 'minimap', 'mapbig', 'fleet'), fx: layer overrides,
 * overlay: 'title' | 'results' | 'siteTitle' | 'limits', freeze: red freeze tint while holding.
 * Construction shots also set site: true, mapBig, truth (the HUD's big site map and its truth
 * overlay); a caption may return a third element, a stable key for the fade (numbers that count up).
 */
export function storyboard(app, kind) {
  const k = kind || storyKind(app);
  if (k === 'story') return storyShots(app);          // ?present=story (story/director-story.js)
  return k === 'construction' ? siteStoryboard(app) : farmStoryboard(app);
}

/** which storyboard fits the scene on screen: construction on the construction site, else farm */
export function storyKind(app) {
  if (typeof location !== 'undefined' && new URLSearchParams(location.search).get('present') === 'story') return 'story';
  const v = app.views && app.views[0];
  const theme = v ? ((v.data.meta.scenario_meta || {}).theme || 'farm') : null;
  if (theme === 'construction') return 'construction';
  if (!v && app.key === 'construction_site') return 'construction';
  return 'farm';
}

// ------------------------------------------------------------------ construction storyboard (SPEC 10.6, texts SPEC 13)

const SITE_KEY = 'construction_site';
/** state of vehicle id at sim time t from the frames (for camera poses before sampling) */
function vIdx(d, id) { return Math.max(0, d.meta.vehicles.findIndex((v) => v.id === id)); }
/** chase pose behind a machine (sim coordinates): back / height as the chase camera of camera.js */
function chasePose(s, i, back, h, u, side = 3) {
  const [vx, vy, hd] = V(s, i);
  const c = Math.cos(hd), sn = Math.sin(hd);
  const sw = mix(-1, 1, ease(u)) * side;        // slow sideways drift
  return { pos: [vx - c * back - sn * sw, vy - sn * back + c * sw, h], target: [vx + c * 6, vy + sn * 6, 1.2], fov: 46 };
}
/** side pose (sim coordinates, as the site chase camera of camera.js): `out` m to the machine's left
 *  (negative = right), `along` m along its heading (slow drift), target `tAlong` m along at height tH */
function sidePose(s, i, along, out, h, tAlong, tH, u, drift = 2) {
  const [vx, vy, hd] = V(s, i);
  const c = Math.cos(hd), sn = Math.sin(hd);
  const a = along + mix(-1, 1, ease(u)) * drift;
  return { pos: [vx + c * a - sn * out, vy + sn * a + c * out, h], target: [vx + c * tAlong, vy + sn * tAlong, tH], fov: 46 };
}

function siteStoryboard(app) {
  const d = D(app, SITE_KEY);
  if (!d) return [];
  const m = d.meta;
  const E = encounters(d) || {};
  const sd = m.sitemap ? new SiteMapData(m) : null;
  const tEnd = d.frames[d.frames.length - 1].t;
  const bh = vIdx(d, 'backhoe-1'), cr = vIdx(d, 'crane-1');
  const evOf = (t, vid) => d.events.find((e) => Math.abs(e[0] - t) < 1e-6 && e[1] === vid) || null;
  const nSurveyed = sd ? sd.landmarks.filter((l) => l.known).length : (m.anchors || []).length;
  const crowd = sd && sd.nUnknown > 0;
  const shots = [];
  const base = { scenario: SITE_KEY, site: true };

  // 1 ---- title over an aerial of the site from the south-west
  shots.push({
    ...base, id: 'site-title', label: 'SafeFlow on a construction site', dur: 4, t0: 0, speed: 0, overlay: 'siteTitle', panels: [],
    fx: { labels: false, paths: false, estimates: false, pulses: false, rings: false, sitemap: true },
    cam: ({ u }) => ({ pos: mix3([-22, -44, 62], [-14, -36, 56], easeIO(u)), target: [60, 36, 0], fov: 40 }),
  });

  // 2 ---- the surveyed anchors on the hoarding: corners + posts fix the site border (high view of
  // the whole site, the 4 corner masts in frame; the big map draws the border through the corners)
  const bIds = (((m.scenario_meta || {}).site || {}).border_anchors || []);
  const nBorder = bIds.length;
  shots.push({
    ...base, id: 'site-survey', label: 'Surveyed anchors', dur: 6, t0: 0, speed: 1, panels: ['minimap'], mapBig: true,
    fx: { labels: true, pulses: true, rings: false, sitemap: true },
    // 3D: the border line between the corner masts brightens, ripples under the corner anchors
    focus: { anchors: bIds, border: true },
    // the whole hoarding rectangle (bbox + 20 m) fits the left half beside the big map (view offset
    // W/4): distance from the camera aspect, looking down 60 deg from the south, slow push in; the
    // target sits 8 m south of the site centre so the south hoarding stays above the caption
    cam: ({ u }) => {
      const bb = m.bbox || [0, 0, 120, 72], cx = (bb[0] + bb[2]) / 2, cy = (bb[1] + bb[3]) / 2 - 8;
      const asp = (app.camera && app.camera.aspect) || 1.78, fov = 34, tn = Math.tan((fov / 2) * Math.PI / 180);
      const dist = Math.max((bb[2] - bb[0] + 20) / (tn * asp), (bb[3] - bb[1] + 20) / (2 * tn * 0.9)) * mix(1.06, 1, easeIO(u));
      return { pos: [cx, cy - dist * 0.5, dist * 0.866], target: [cx, cy, 0], fov };
    },
    caption: () => (crowd && nBorder
      ? [`${nSurveyed} surveyed anchors fix the site border.`, 'Corner masts and hoarding posts. Everything inside is mapped from the armbands and machine tags.']
      : [`${nSurveyed} surveyed anchors. The map starts here.`, 'The site map grows from where the crew walks.']),
  });

  // 3 ---- backhoe digging, a labourer behind it: the arm stops (E2)
  if (E.e2 != null) {
    const rule = eventRule(evOf(E.e2, 'backhoe-1'));
    shots.push({
      ...base, id: 'site-dig', label: 'Backhoe digging', dur: 7, t0: Math.max(0, E.e2 - 3), speed: 1, panels: [],
      fx: { labels: true, pulses: true, rings: true, sitemap: true },
      // side view of the hoe at the back of the machine (over the pit)
      cam: ({ u, s }) => sidePose(s, bh, -0.5, 18, 8, -0.5, 0.4, u),
      caption: ({ t }) => ['Backhoe digging. A labourer walks behind it.',
        t >= E.e2 ? `The arm stops at ${f2(E.e2)} s · ${f1(rule && rule.r)} m · S_p ${f1(rule && rule.sp)} m` : ''],
    });
  }

  // 4 ---- the crane brakes for a worker on the zebra crossing (E1); the ball swings forward
  if (E.e1 != null) {
    let sw = 0;
    for (const f of d.frames) if (f.t >= E.e1 && f.t <= E.e1 + 4) sw = Math.max(sw, f.v[cr][9] || 0);
    shots.push({
      ...base, id: 'site-crane', label: 'Crane at the crossing', dur: 7, t0: Math.max(0, E.e1 - 3), speed: 1, panels: [],
      fx: { labels: true, pulses: false, rings: true, sitemap: true },
      // 3/4 view from the right: the ball swings along the machine's axis, the crossing ahead
      cam: ({ u, s }) => sidePose(s, cr, -6, -21, 8.5, 5, 2.5, u),
      caption: ({ t }) => ['Crane brakes for a worker at the crossing',
        t >= E.e1 ? `The ball swings forward ${f1((sw * 180) / Math.PI)}°. The stop distance includes the swing.` : ''],
    });
  }

  // 5 ---- the map grows while the crew walks (x4)
  shots.push({
    ...base, id: 'site-grows', label: 'The map grows', dur: 12, t0: 6, t1: Math.min(54, tEnd), speed: 4, panels: ['minimap'], mapBig: true,
    fx: { labels: false, pulses: false, rings: true, sitemap: true },
    cam: ({ u }) => { const a = mix(-2.25, -1.25, easeIO(u)); return { pos: [60 + Math.cos(a) * 70, 36 + Math.sin(a) * 70, 50], target: [60, 36, 0], fov: 44 }; },
    caption: ({ t }) => [`The crew walks. The map grows: ${sd ? Math.round(sd.mappedArea(t)) : '–'} m² after ${Math.round(t)} s`,
      'Cyan = walked, amber = machine routes. Built only from simulated UWB ranges.', 'p5'],
  });

  // 6 ---- a crowd anchor located while the crew walks (Truth on: the error vs the simulated mount).
  // The anchor shown is the first one located after the survey shot (t >= 6 s), preferring one whose
  // search is visible (first estimate -> located >= 1 s); else the first one located
  // (E.firstLocated). The work-area anchors near the standing crew (pit, laydown, yards) are
  // located in the first second; the building-centre anchor waits for walkers in the building.
  const cands = crowd ? sd.landmarks.map((l, i) => ({ l, i })).filter(({ l }) => !l.known && Number.isFinite(l.tLocated)) : [];
  const byT = (a, b) => a.l.tLocated - b.l.tLocated;
  const pick = cands.filter(({ l }) => l.tLocated >= 6 && l.tLocated - l.tSeen >= 1).sort(byT)[0]
    || cands.filter(({ l }) => l.tLocated >= 6).sort(byT)[0]
    || cands.sort(byT)[0];
  if (pick) {
    const li = pick.i, L = pick.l, tLoc = L.tLocated;
    const rowAt = (t) => { const r = sd.rowsOf(frameAt(d, t)).l.get(li); return r || null; };
    const r0 = rowAt(tLoc);
    const s2 = r0 ? r0[3] : L.s2Final, err = r0 && L.x != null ? Math.hypot(r0[1] - L.x, r0[2] - L.y) : L.err;
    // window: 1.5 s of search before the locating moment, 2.7 s after (x 0.6 = the 7 s shot); the
    // result line appears at the locating moment and names where the ranges came from
    const t0 = Math.max(0, tLoc - 1.5), t1 = tLoc + 2.7;
    const nArm = L.nWalk != null || L.nStand != null ? (L.nWalk || 0) + (L.nStand || 0) : null;
    const from = nArm != null && L.nMachine != null ? ` from ${nArm} armband and ${L.nMachine} machine-tag ranges` : '';
    // camera: on a column face (the building-centre anchor) from inside the ground storey, in front
    // of the face the module is on, below the level-2 beams; any other host: from the south-west
    const site = (m.scenario_meta || {}).site || {}, host = ((site.anchor_hosts || {})[L.id] || {}).host;
    const rc = (site.features || []).find((f) => f.kind === 'rc_frame');
    let face = null;
    if (host === 'column' && rc && L.x != null) {
      let cd = Infinity;
      for (const x of rc.cols_x || []) for (const y of rc.cols_y || []) {
        const dd = Math.hypot(L.x - x, L.y - y);
        if (dd < cd && dd > 0.05) { cd = dd; face = [(L.x - x) / dd, (L.y - y) / dd]; }
      }
      if (cd > (rc.col_size || 0.6)) face = null;
    }
    const camAt = face
      ? (e) => { const dd = mix(7, 5.5, e), side = -3.5; return { pos: [L.x + face[0] * dd - face[1] * side, L.y + face[1] * dd + face[0] * side, mix(2.9, 2.6, e)], target: [L.x, L.y, 2.2], fov: 50 }; }
      : (e) => ({ pos: [L.x - mix(8, 6.5, e), L.y - mix(9, 7.5, e), mix(6.5, 5.5, e)], target: [L.x, L.y, 1.2], fov: 46 });
    shots.push({
      ...base, id: 'site-anchor', label: 'Anchor located by the crew', dur: 7, t0, t1, speed: 0.6, panels: ['minimap'], mapBig: true, truth: true,
      fx: { labels: true, pulses: true, rings: false, sitemap: true },
      focus: { anchors: [L.id] },
      cam: ({ u }) => camAt(easeIO(u)),
      caption: ({ t }) => [`${L.id} was clipped on with no survey`,
        t + 1e-9 >= tLoc ? `Located at ${f1(tLoc)} s to ±${f1(s2)} m${from} · error vs simulated truth ${f2(err)} m`
          : 'Armbands and machine tags range to it while the crew works.'],
    });
  }

  // 7 ---- a fixer walks to the building's south bay, near the backhoe route: the backhoe slows /
  // stops (E3)
  if (E.e3 != null) {
    const ev = evOf(E.e3, 'backhoe-1'), rule = eventRule(ev);
    const verb = ev && ev[2] === 'STOP' ? 'stops' : 'slows';
    shots.push({
      ...base, id: 'site-scaffold', label: 'Fixer near the backhoe', dur: 6, t0: Math.max(0, E.e3 - 3), t1: E.e3 + 3, speed: 1, panels: [],
      fx: { labels: true, pulses: true, rings: true, sitemap: true },
      cam: ({ u, s }) => chasePose(s, bh, 13, 6.5, u),
      caption: ({ t }) => ["A fixer walks to the building's south bay",
        t >= E.e3 ? `The backhoe ${verb} at ${f2(E.e3)} s · ${f1(rule && rule.r)} m away` : ''],
    });
  }

  // 8 ---- more armbands, faster map (by_crew, same site and seed)
  const bc = sd && sd.byCrew;
  if (bc && bc['4'] && bc['8'] && bc['16']) {
    const last = (k) => bc[k][bc[k].length - 1] || [];
    const A = (k) => Math.round(last(k)[1] || 0), K = (k) => last(k)[2] ?? 0;
    const n = sd.nUnknown;
    const dur = Math.round(last('16')[0] || tEnd);
    shots.push({
      ...base, id: 'site-crew', label: 'Crew size', dur: 7, t0: tEnd, speed: 0, panels: ['minimap'], mapBig: true,
      fx: { labels: false, pulses: false, rings: false, sitemap: true },
      cam: ({ u }) => ({ pos: [60, mix(28, 30, ease(u)), 118], target: [60, 36, 0], fov: 45 }),
      caption: () => ['More armbands, faster map',
        `${A('4')} m² vs ${A('8')} m² vs ${A('16')} m² mapped in ${dur} s${n > 0 ? ` · anchors ${K('4')}/${n} vs ${K('16')}/${n} located` : ''}`],
    });
  }

  // 9 ---- limits card
  shots.push({
    ...base, id: 'site-limits', label: 'Limits', dur: 6, t0: tEnd, speed: 0, overlay: 'limits', panels: [],
    fx: { labels: false, pulses: false, rings: false, sitemap: true },
    cam: () => ({ pos: [60, 30, 118], target: [60, 36, 0], fov: 45 }),
  });
  return shots.filter((s) => app.hasScenario(s.scenario));
}

/** the farm storyboard (SPEC-3D.md "Presentation video"; ?present=farm) */
function farmStoryboard(app) {
  const cr = D(app, 'crossing'), ch = D(app, 'crossing_heat'), cn = D(app, 'crossing_nosafety');
  const fp = D(app, 'fall_in_path'), pl = D(app, 'pendulum_load'), co = D(app, 'cooling_robot_approach');
  const rd = D(app, 'radio_dropout');
  const mapKey = D(app, 'three_tractors_map_anchored') ? 'three_tractors_map_anchored' : 'three_tractors_map_relative';
  const mapRel = D(app, 'three_tractors_map_relative') ? 'three_tractors_map_relative' : mapKey;
  const mp = D(app, mapKey), mr = D(app, mapRel);
  // the field at work: three tractors on their own rows, one worker walks toward tractor-1 (M1).
  // tools/export_working.py, a proxsim run; falls back to the map scenario when not exported
  const wk = D(app, 'three_tractors_working');
  const estKey = wk ? 'three_tractors_working' : mapKey, es = wk || mp;
  const shots = [];

  // 1 ---- title card over an aerial of the working field
  if (es) shots.push({
    id: 'title', label: 'SafeDor Proximity Shield', dur: 4, scenario: estKey, t0: wk ? 2 : 12, speed: 1, overlay: 'title', panels: [],
    fx: { labels: false, paths: false, estimates: false },
    cam: ({ u }) => (wk
      ? { pos: mix3([14, -42, 50], [18, -35, 43], easeIO(u)), target: [52, 30, 0], fov: 38 }
      : { pos: mix3([16, -40, 48], [20, -33, 41], easeIO(u)), target: [50, 29, 0], fov: 38 }),
  });

  // 2 ---- establishing: three tractors at work, four workers, armbands ranging; one worker walks
  // toward tractor-1, which slows down while the other two keep going
  if (es) {
    const tSlow = wk ? firstEvent(wk, 'SLOW') : null;
    const slowV = wk ? (evAt(wk, 'SLOW') || [])[1] : null;
    shots.push({
      id: 'establish', label: `${es.meta.vehicles.length} tractors, ${es.meta.workers.length} workers`, dur: 8, scenario: estKey, t0: wk ? 4.5 : 14, speed: wk ? 0.9 : 1, panels: ['fleet'],
      fx: { labels: true, estimates: false, paths: false },
      cam: ({ u }) => {
        const e = easeIO(u);
        if (wk) {
          // stays north of the tree line (y ~ -10) and above it, so no trunk crosses the frame
          // ends framing tractor-1 (y 6) above the caption, with tractor-2 (y 56) still in view
          // tractor-1 (row y 6) stays above the caption from the first frame (m6)
          const a = mix(-2.0, -1.55, e), R = mix(44, 44, e), h = mix(38, 37, e);
          const c = [54, 24];
          return { pos: [c[0] + Math.cos(a) * R, c[1] + Math.sin(a) * R, h], target: [mix(50, 55, e), mix(18, 17.5, e), 0.5], fov: 57 };
        }
        const a = mix(-2.05, -1.2, e), R = mix(46, 31, e), h = mix(30, 13, e);
        const c = [50, 28];
        return { pos: [c[0] + Math.cos(a) * R, c[1] + Math.sin(a) * R, h], target: [mix(50, 49, e), mix(30, 28, e), 0.5], fov: 40 };
      },
      caption: ({ t }) => (tSlow != null && t >= tSlow
        ? [`A worker walks toward ${slowV}: only that tractor slows down`, `SLOW at ${f2(tSlow)} s. The other ${es.meta.vehicles.length - 1} keep working: nobody is near them`]
        : [`${es.meta.vehicles.length} tractors, ${es.meta.workers.length} workers, every armband ranging`,
          `Each armband is a UWB tag. Every machine carries ${es.meta.vehicles[0].receivers.length} receivers and listens.`]),
    });
  }

  // 3a ---- armband close-up: pulses from the upper arm to the 3 receivers on the tractor
  if (cr) {
    const ta = cr.meta.scenario_meta.t_appear ?? 7;
    shots.push({
      id: 'armband', label: 'The armband is the tag', dur: 6, scenario: 'crossing', t0: ta + 2.2, speed: 0.55, panels: [],
      fx: { labels: false, paths: false, estimates: false, rings: true },
      cam: ({ u, s }) => {
        const [wx, wy] = W(s);
        const e = ease(u);
        // behind the worker's left shoulder, wide lens: armband in the lower right, tractor upper
        // left. Starts once the worker is past the shed corner, so no shed wall fills the frame (M4)
        return { pos: [wx + mix(0.55, 0.3, e), wy - mix(2.1, 1.8, e), mix(2.05, 1.95, e)], target: [wx - mix(2.9, 3.2, e), wy + 2.9, 1.0], fov: 62 };
      },
      caption: () => {
        const nrx = cr.meta.vehicles[0].receivers.length, hz = cr.meta.params && cr.meta.params.range_rate_hz;
        return ['The armband on the upper arm is the tag', `It ranges to the ${nrx} receivers on the tractor${hz ? ` ${hz} times a second` : ''} (UWB two-way ranging)`];
      },
    });
  }

  // 3b ---- the machines also range each other: live map without GPS
  if (mr) shots.push({
    id: 'map', label: 'Map without GPS', dur: 4, scenario: mapRel, t0: 16, speed: 1, panels: ['minimap', 'mapbig'],
    fx: { labels: false, estimates: true, paths: false, rings: false },
    // centred between tractor-1 (row y 15) and tractor-2 (row y 40), so tractor-1 stays above the
    // caption and no machine sits under the big map panel
    cam: ({ u }) => ({ pos: mix3([50, -2.5, 62], [50, 1.5, 56], ease(u)), target: [50, 26.5, 0], fov: 37 }),
    caption: () => {
      const r = mr.metrics.map_rmse_workers_mean;
      return ['No GPS: the machines build the map from ranges', `Workers placed to ${f2(r)} m RMSE from radio ranges only (${mr.meta.map_mode === 'relative' ? 'no anchor poles' : 'with anchor poles'})`];
    },
  });

  // 4 ---- crossing, healthy worker: steps out from behind the shed, SLOW then STOP
  if (cr) {
    const tSlow = firstEvent(cr, 'SLOW'), tStop = firstEvent(cr, 'STOP');
    const sm = cr.meta.scenario_meta;
    shots.push({
      id: 'crossing', label: 'Crossing: healthy worker', dur: 14, scenario: 'crossing', t0: 3, speed: 1, panels: ['machine'],
      fx: { labels: true, estimates: false },
      cam: ({ u }) => {
        const e = easeIO(u);
        return { pos: mix3([63, 3, 21], [54.5, 13.5, 8.2], e), target: mix3([37, 25, 0], [40.5, 28.5, 1.0], e), fov: 40 };
      },
      caption: ({ t }) => {
        if (tSlow == null || t < tSlow) return ['A worker walks out from behind the shed', 'The shed blocks the radio: the tractor cannot hear the armband yet'];
        // the numbers the decision compared, from the event's own reason (C1)
        const rS = ruleOf(cr, 'SLOW');
        if (tStop == null || t < tStop) {
          if (!rS || rS.limit == null || t - tSlow > EVENT_PIN) return [`Armband heard: SLOW at ${f2(tSlow)} s`, 'Inside the slow-down zone (checked at full speed): the tractor drives at SLOW speed'];
          const [a, b] = fmtPair(rS.r, rS.limit);
          return [`Armband heard: SLOW at ${f2(tSlow)} s`, `Range ${a} m < ${rS.factor} × S_p = ${b} m: inside the slow-down zone`];
        }
        const rT = ruleOf(cr, 'STOP');
        if (!rT || rT.limit == null || t - tStop > EVENT_PIN) return [`STOP at ${f2(tStop)} s, before the protective ring`, `Closest gap ${gapText(cr)}`];
        const [a, b] = fmtPair(rT.r, rT.limit);
        return [`STOP at ${f2(tStop)} s, before the protective ring`, `Range ${a} m < S_p ${b} m · closest gap ${gapText(cr)}`];
      },
      note: sm,
    });
  }

  // 5 ---- same moment, heat strain: split screen (C2). Every caption is tied to the state on
  // screen: the rings are equal until the armband is heard (the machine does not know the worker's
  // health before that); at the first event the same range gives SLOW (healthy) vs STOP (heat
  // strain); the shot ends while the heat-strain tractor still holds that STOP (proxsim lets it
  // creep on at SLOW after a 2 s clear window, which a second shot picks up once both have stopped).
  if (cr && ch) {
    const h = health0(ch), a = spCruise(cr), b = spCruise(ch);
    const mA = cr.metrics.mc, mB = ch.metrics.mc;
    const sA = firstEvent(cr, 'STOP'), sB = firstEvent(ch, 'STOP');
    const tHeard = Math.min(firstEvent(cr, 'SLOW') ?? 99, sB ?? 99);
    // heat side: first event after its first STOP (SLOW again) = end of the hold window
    const eB2 = ch.events.find((x) => x[0] > (sB ?? 99) + 1e-6 && x[1] === ch.meta.vehicles[0].id);
    const tEnd = Math.min(eB2 ? eB2[0] - 0.12 : (sB ?? 7) + 2.7, (sA ?? 99) - 0.1);
    const earlierRun = sA != null && sB != null ? sA - sB : null;
    const earlierMc = mA && mB ? mA.first_stop_mean - mB.first_stop_mean : null;
    const rA = ruleOf(cr, 'SLOW'), rB = ruleOf(ch, 'STOP');
    // approach (L1), then a real freeze-frame at the moment both tractors hear the armband (HOLD:
    // both panels show that event, the caption quotes the same numbers), then slow motion (M2)
    const T0 = Math.max(3, tHeard - 2.3), L1 = 2.5, HOLD = 2.4, slow = 0.6;
    const dur1 = L1 + HOLD + (tEnd - tHeard) / slow;
    const simT = (lt) => (lt < L1 ? T0 + (lt / L1) * (tHeard - T0) : lt < L1 + HOLD ? tHeard : Math.min(tEnd, tHeard + (lt - L1 - HOLD) * slow));
    shots.push({
      id: 'heat', label: 'Same crossing, heat strain', dur: dur1, compare: true, scenario: 'crossing_heat', t0: T0, simT, speed: 1, panels: [],
      fx: { labels: true, estimates: false },
      cam: ({ u }) => {
        const e = easeIO(u);
        return { pos: mix3([58, 1, 26], [54, 7.5, 19], e), target: mix3([38, 26, 0], [39, 28.2, 0], e), fov: 46 };
      },
      caption: ({ t, lt }) => {
        if (t < tHeard - 1e-6) return [`Same crossing. Right: worker in heat strain (core ${f1(h.core)} °C, PSI ${f1(h.psi)})`,
          'Behind the shed neither tractor hears the armband yet: both use the same healthy-worker ring'];
        if (rA && rB && rA.r != null && rB.r != null && lt < L1 + HOLD) {
          // the panels show the same event: 1 decimal like the panels, no percentage here (the card
          // and the next caption give the one ring growth, at full speed)
          return [`Frozen at ${f2(tHeard)} s: both armbands heard at the same range ${f1(rB.r)} m`,
            `Healthy: S_p ${f1(rA.sp)} m → SLOW · Heat strain: S_p ${f1(rB.sp)} m → STOP`];
        }
        return [`Heat strain: STOP ${f2(earlierRun)} s earlier in this run`,
          `${earlierMc != null ? `Mean of ${mB.n} runs: ${f1(earlierMc)} s earlier. ` : ''}At full speed (${kmh(b && b.v)}) the ring grows ${f1(a && a.S_p)} → ${f1(b && b.S_p)} m (+${pct(a && a.S_p, b && b.S_p)} %)`];
      },
    });
    // 5b ---- both stopped: the heat-strain worker keeps the bigger gap
    if (sA != null) {
      const t0b = Math.max(sA, sB ?? 0) + 0.6;
      shots.push({
        id: 'heatgap', label: 'Same crossing, heat strain', dur: 4.5, compare: true, scenario: 'crossing_heat', t0: t0b, speed: 0.5, panels: [],
        fx: { labels: true, estimates: false },
        cam: ({ u }) => {
          const e = easeIO(u);
          return { pos: mix3([52.5, 10.5, 15.5], [51.5, 12.5, 13.5], e), target: mix3([40, 28.6, 0.4], [40.5, 28.8, 0.6], e), fov: 46 };
        },
        caption: () => ['Both tractors stop. The worker in heat strain keeps the bigger margin',
          `Closest gap in this run: ${f2h(cr.metrics.min_clearance)} m (healthy) vs ${f2h(ch.metrics.min_clearance)} m (heat strain)`],
      });
    }
  }

  // 6 ---- without the shield: freeze before contact
  if (cn) {
    const tc = cn.metrics.t_contact;
    const t1 = tc != null ? Math.max(0.1, tc - 0.3) : 11;
    shots.push({
      // opens 2.6 s before the freeze, camera to the right of the old spot: the shed wall covers at
      // most the left 14 % of the first frame and leaves the picture after 1.5 s (m5; was 33 %)
      id: 'noshield', label: 'Without the shield', dur: 5, scenario: 'crossing_nosafety', t0: t1 - 2.6, t1, speed: 1, panels: ['machine'], freeze: true,
      fx: { labels: false, estimates: false },
      cam: ({ u, s }) => {
        const [vx] = V(s);
        const e = ease(u);
        return { pos: [mix(51.3, 50.0, e), mix(23.8, 25.0, e), mix(1.9, 1.7, e)], target: [mix(vx + 1.5, 43.5, 0.5), 30.2, 1.25], fov: 42 };
      },
      caption: ({ t }) => (t >= t1 - 1e-3
        ? [`Without the shield: contact at ${f2(tc)} s`, 'The tractor keeps going (replay frozen before contact)']
        : ['Same crossing, no proximity shield', 'The machine does not know the worker is there']),
    });
  }

  // 7 ---- fall next to the lane: STOP and hold
  if (fp) {
    const sm = fp.meta.scenario_meta, tStop = firstEvent(fp, 'STOP');
    const fr0 = ((fp.health && fp.health.workers[0]) || []).find((r) => r[7]);
    const tFallRep = fr0 ? fr0[0] : null;          // first health row with the fall flag (as the card)
    shots.push({
      id: 'fall', label: 'Worker collapses', dur: 9, scenario: 'fall_in_path', t0: 6, speed: 1, panels: ['machine', 'health'],
      fx: { labels: true, estimates: false },
      cam: ({ u }) => {
        const e = easeIO(u);
        return { pos: mix3([69, 21.5, 4.2], [66.5, 23.2, 3.1], e), target: mix3([53, 28.5, 0.6], [54.5, 28.6, 0.5], e), fov: 40 };
      },
      caption: ({ t }) => {
        // follows the armband data on screen (M3): healthy until the collapse, then the fall report
        const h0 = health0(fp);
        if (t < sm.fall_at) return ['A worker walks to the edge of the tractor lane', `Armband: core ${f1(h0.core)} °C, risk ${String(h0.risk || '').toUpperCase()}. The tractor keeps going`];
        if (tStop == null || t < tStop) return [`Collapse at ${f1(sm.fall_at)} s`, `The armband confirms the fall at ${f2(tFallRep ?? sm.fall_event_t)} s`];
        const rF = ruleOf(fp, 'STOP');
        // the event's numbers only while the panel quotes the same event; then the panel and the
        // white dashed ring on the ground show the live 1.5 x S_p
        if (t - tStop > EVENT_PIN || !rF || rF.kind !== 'fallen') return [`STOP at ${f2(tStop)} s and hold`, `A fallen worker cannot get out of the way: STOP inside ${rF && rF.factor ? rF.factor : 1.5} × S_p, held · closest gap ${gapText(fp)}`];
        const [x, y] = fmtPair(rF.r, rF.limit);
        return [`STOP at ${f2(tStop)} s and hold`, `A fallen worker cannot get out of the way: STOP inside ${rF.factor} × S_p (${x} m < ${y} m) · closest gap ${gapText(fp)}`];
      },
    });
  }

  // 8 ---- hanging load: swing inside the stopping distance
  if (pl) {
    const tStop = firstEvent(pl, 'STOP'), v0 = pl.meta.vehicles[0];
    shots.push({
      id: 'pendulum', label: 'Hanging load', dur: 8, scenario: 'pendulum_load', t0: 5.2, speed: 1, panels: ['machine'],
      fx: { labels: true, estimates: false },
      cam: ({ u, s }) => {
        const [vx, vy] = V(s);
        const e = ease(u);
        return { pos: [vx + mix(-3.5, 1.0, e), vy + mix(11.5, 10.2, e), mix(3.4, 3.0, e)], target: [vx + mix(3.6, 4.8, e), vy - 1.5, 1.6], fov: 40 };
      },
      caption: ({ t }) => (tStop == null || t < tStop
        ? ['Front loader with a hanging bale', `Load on a ${f1(v0.pendulum && v0.pendulum.L)} m cable: its swing (${f2(v0.swing_bound)} m) is part of the protective distance`]
        : (() => {
          const rP = ruleOf(pl, 'STOP');
          if (!rP || rP.kind !== 'stop') return [`STOP at ${f2(tStop)} s: the swinging load stays clear`, `Closest gap ${gapText(pl)}`];
          if (t - tStop > EVENT_PIN) return [`STOP at ${f2(tStop)} s: the swinging load stays clear`, `The margin C ${f2(rP.parts.C)} m inside S_p holds the ${f2(v0.swing_bound)} m swing · closest gap ${gapText(pl)}`];
          const [x, y] = fmtPair(rP.r, rP.sp);
          return [`STOP at ${f2(tStop)} s: the swinging load stays clear`, `Range ${x} m < S_p ${y} m; its margin C ${f2(rP.parts.C)} m holds the ${f2(v0.swing_bound)} m swing · gap ${gapText(pl)}`];
        })()),
    });
  }

  // 9 ---- SafeDor cooling robot
  if (co) {
    const tStop = firstEvent(co, 'STOP'), h = health0(co);
    shots.push({
      id: 'robot', label: 'SafeDor cooling robot', dur: 9, scenario: 'cooling_robot_approach', t0: 16, speed: 2, panels: ['machine', 'health'],
      fx: { labels: true, estimates: false },
      cam: ({ u }) => {
        const e = easeIO(u);
        return { pos: mix3([49.2, 22.6, 2.5], [52.2, 23.2, 2.1], e), target: mix3([53.5, 30.4, 0.75], [54.6, 30.2, 0.7], e), fov: 42 };
      },
      caption: ({ t }) => (tStop == null || t < tStop
        ? ['SafeDor cooling robot drives to the hot worker', `Armband: core ${f1(h.core)} °C, PSI ${f1(h.psi)}. The robot uses the same proximity rules`]
        : [`Stops at a safe distance (${gapText(co)}), fan and mist on`, `STOP at ${f2(tStop)} s, the robot holds while the worker cools down`]),
    });
  }

  // 10 ---- radio dropout: fail-safe STOP
  if (rd) {
    const tStop = firstEvent(rd, 'STOP'), dr = (rd.meta.scenario_meta || {}).dropout || [];
    // stop the replay just before the machine resumes (next event), so the caption never says
    // "fail-safe STOP" over a yellow / green beacon (m3)
    const nx = tStop != null ? nextEvent(rd, tStop, rd.meta.vehicles[0].id) : null;
    const t1r = nx ? nx[0] - 0.1 : undefined;
    shots.push({
      id: 'radio', label: 'Radio lost', dur: 5, scenario: 'radio_dropout', t0: 8.7, t1: t1r, speed: t1r != null ? (t1r - 8.7) / 5 : 1, panels: ['machine'],
      fx: { labels: true, estimates: false },
      cam: ({ u, s }) => {
        const [vx, vy] = V(s);
        const e = ease(u);
        return { pos: [vx - mix(9.5, 8, e), vy - mix(7.5, 6.5, e), mix(5.2, 4.6, e)], target: [vx + 6, vy + 4, 1.0], fov: 44 };
      },
      caption: ({ t }) => (tStop == null || t < tStop
        // the shot opens ~0.9 s before the dropout starts: name the scenario, not a loss already on screen
        ? ['Radio dropout', dr.length ? `From ${f1(dr[0])} s no ranges reach the machine: it cannot see the worker` : 'No ranges: the machine cannot see the worker']
        : [`Fail-safe STOP at ${f2(tStop)} s`, 'No fresh range data means STOP, never "assume clear"']),
    });
  }

  // 11 ---- results card
  shots.push({
    id: 'results', label: 'Results', dur: 6.5, scenario: es ? estKey : (cr ? 'crossing' : null), t0: wk ? 26 : 20, speed: 0.5, overlay: 'results', panels: [],
    fx: { labels: false, estimates: false, paths: false },
    cam: ({ u }) => ({ pos: mix3([86, 2, 40], [82, 6, 36], ease(u)), target: [50, 30, 0], fov: 40 }),
  });
  return shots.filter((s) => s.scenario && app.hasScenario(s.scenario));
}

// ------------------------------------------------------------------ overlays

function siteTitleHtml() {
  return `<div class="pt-title">
    <div class="pt-kicker">3D simulation · every motion and decision from the proxsim simulator</div>
    <h1>SafeFlow on a construction site</h1>
    <p>Armbands range the machines and the site with UWB. No GPS. Simulation.</p>
  </div>`;
}

function limitsHtml(app) {
  // radio load of the site run (meta.sitemap.radio_load: two-way ranging exchanges per second)
  const d = app ? D(app, SITE_KEY) : null;
  const rl = d && d.meta.sitemap ? d.meta.sitemap.radio_load : null;
  const load = rl != null && Number.isFinite(+rl) && +rl > 0
    ? `<li>Radio load: ${Math.round(+rl)} ranging exchanges per second, ${(+rl * 1e-3).toFixed(1)}-${(+rl * 1.6e-3).toFixed(1)} s of airtime per second at 1-1.6 ms each. One UWB channel has 1 s: a real site needs TDoA or several channels.</li>` : '';
  return `<div class="pr-card pr-limits">
    <ul>
      <li>What this map is: positions estimated from simulated UWB ranges by the proxsim map builder.</li>
      <li>What it is not: walls and buildings are not detected. A gap means nobody walked there.</li>
      <li>Walking routes are scripted. Steel and concrete blocking and radio airtime are not modelled.</li>${load}
      <li>Crowd mapping of unknown anchors has been shown indoors (DLR, 2018). Here it is simulated for a site.</li>
    </ul>
    <div class="pr-disc">Simulation only. Not safety-certified.</div>
  </div>`;
}

function titleHtml() {
  return `<div class="pt-title">
    <div class="pt-kicker">3D simulation · every motion and decision from the proxsim simulator</div>
    <h1>SafeDor Proximity Shield</h1>
    <p>The armband is the tag. Machines listen. No GPS.</p>
  </div>`;
}

function resultsHtml(app) {
  const S = window.PX_SUMMARY;
  if (!S || !S.rows) return '<div class="pr-card"><h2>Results</h2><p>Summary not loaded.</p><div class="pr-disc">Simulation only. Not safety-certified.</div></div>';
  const main = S.rows.filter((r) => r.tech === 'uwb_twr' && !/^tech_compare/.test(r.scenario));
  const runs = main.reduce((a, r) => a + ((r.num && r.num.runs) || 1), 0);
  const coll = main.reduce((a, r) => a + ((r.num && r.num.collisions) || 0), 0);
  const base = main.filter((r) => r.num && r.num.baseline_collision).length;
  const pick = [
    ['crossing', 'Crossing, healthy worker'],
    ['crossing_heat [crossing (danger)]', 'Crossing, heat strain'],
    ['fall_in_path', 'Worker collapses'],
    ['pendulum_load [pendulum, brake best]', 'Hanging load'],
    ['cooling_robot_approach', 'Cooling robot'],
    ['radio_dropout', 'Radio dropout'],
  ];
  const rows = pick.map(([lab, name]) => {
    const r = summaryRow(lab);
    if (!r) return '';
    const bad = r.num && r.num.baseline_collision;
    const mc = r.num && r.num.mc ? ` <small>${r.num.runs} runs</small>` : ' <small>seed 0</small>';
    return `<tr><td>${esc(name)}${mc}</td><td class="ok">${esc(r.collisions)}</td><td>${esc(r.min_clearance)}</td><td>${esc(r.first_stop)}</td><td class="${bad ? 'bad' : ''}">${esc(r.baseline)}</td></tr>`;
  }).join('');
  // ranging tech (m10): how much of the run each tech stops the machine and how much of that was
  // not needed, plus the NLOS finding for BLE (only the roster rule prevented contact), all from
  // the summary rows
  const tech = ['uwb_twr', 'wifi_ftm', 'ble_rssi'].map((t) => S.rows.find((r) => r.scenario === `tech_compare [${t} LOS]`)).filter(Boolean);
  const techName = { uwb_twr: 'UWB', wifi_ftm: 'Wi-Fi FTM', ble_rssi: 'BLE RSSI' };
  const bleN = S.rows.find((r) => r.scenario === 'tech_compare [ble_rssi NLOS]');
  const bleLoss = bleN ? ((bleN.notes || '').match(/BLE body loss[^;]*/) || [''])[0].replace(/->/g, '→').replace(/\s*prevents contac.*$/, ' prevents contact') : '';
  const unneeded = (r) => { const m = String(r.notes || '').match(/not needed (\d+(?:\.\d+)?) %/); return m ? m[1] : null; };
  const techLine = tech.length ? `<div class="pr-tech"><b>Ranging tech</b>, same crossing, ${tech[0].num && tech[0].num.runs} runs each, 0 collisions for all three. Machine stopped ${tech.map((r) => `<span>${techName[r.tech]} ${r.num ? r.num.pct_stopped : '–'} %${unneeded(r) != null ? ` (${unneeded(r)} % not needed)` : ''}</span>`).join(' · ')} of the run.${bleLoss ? `<br><em>BLE RSSI alone is not enough: ${esc(bleLoss)}.</em>` : ''}</div>` : '';
  return `<div class="pr-card">
    <h2>Results <span>proxsim, seed 0 + Monte Carlo · ${esc(S.source || 'out/summary.md')}</span></h2>
    <div class="pr-big">
      <div class="good"><b>${coll}</b><span>collisions with the shield<br>${runs} runs · ${main.length} scenario variants · UWB</span></div>
      <div class="bad"><b>${base} / ${main.length}</b><span>variants collide<br>without the shield (same runs)</span></div>
    </div>
    <table><thead><tr><th>Scenario</th><th>Collisions</th><th>Min clearance</th><th>First STOP</th><th>No-shield baseline</th></tr></thead><tbody>${rows}</tbody></table>
    ${techLine}
    <div class="pr-disc">Simulation only. Not safety-certified.</div>
  </div>`;
}

// ------------------------------------------------------------------ director

export class Director {
  constructor(app) {
    this.app = app;
    this.active = false;
    this.live = false;
    this.shots = [];
    this.i = -1;
    this.T = 0;
  }

  duration(shots = this.shots.length ? this.shots : storyboard(this.app, this.kind)) { return shots.reduce((a, s) => a + s.dur, 0); }

  _begin(live, kind) {
    const app = this.app;
    this.kind = kind || storyKind(app);
    this.shots = storyboard(app, this.kind);
    if (!this.shots.length) return false;
    this._saved = { fx: { ...app.layers }, cam: app.camMode, key: app.key, compare: app.compare, hidden: app.hud.root.classList.contains('hidden'), speed: app.playback.speed, mapBig: !!app.hud.mapBig, truth: !!app.hud.truth };
    this.active = true;
    this.live = live;
    this.paused = false;
    this.i = -1;
    this.T = 0;
    this._html = { title: titleHtml(), results: resultsHtml(app), siteTitle: siteTitleHtml(), limits: limitsHtml(app) };
    app.hud.setHidden(false);
    app.onDirector(true);
    return true;
  }

  start(kind) {
    if (!this._begin(true, kind)) return;
    this.app.deterministic = false;
    if (this.kind === 'story') this.T = storyStartT(this);   // &shot=S06 deep link
    this._apply(this.T);
  }

  stop() {
    if (!this.active) return;
    const app = this.app;
    this.active = false;
    this.live = false;
    if (this.kind === 'story') stopStory(this);
    app.hud.setCaption(null);
    app.hud.setOverlay(null);
    app.hud.setFade(0);
    app.hud.setPresent(null);
    for (const v of app.views) v.fx.focus = null;
    const sv = this._saved || { fx: {} };
    for (const k of Object.keys(app.layers)) app.setLayer(k, sv.fx[k] !== false);
    app.playback.speed = sv.speed || 1;
    if (sv.compare && !app.compare) app.setCompare(true, { silent: true });
    else if (!sv.compare && sv.key && sv.key !== app.key && app.hasScenario(sv.key)) app.setScenario(sv.key, { keepCam: true });
    else if (!sv.compare && app.compare) app.setCompare(false, { silent: true });
    app.setCam(sv.cam && sv.cam !== 'shot' ? sv.cam : 'orbit', { cut: true });
    if (sv.hidden) app.hud.setHidden(true);
    app.hud.setMapBig(sv.mapBig);
    app.hud.setTruth(sv.truth);
    app.onDirector(false);
  }

  /** live playback: advance the presentation clock; hold the results card at the end */
  update(dtWall) {
    if (!this.active) return;
    if (!this.paused) this.T = Math.min(this.duration(), this.T + dtWall);
    this._apply(this.T);
  }

  /** live: jump to the start of the next (+1) / previous (-1) shot, or restart the current one (0) */
  jump(d) {
    if (!this.active) return;
    const { i, lt } = this._locate(this.T);
    let k = i + d;
    if (d < 0 && lt > 1.5) k = i;          // first press restarts the current shot
    k = clamp(k, 0, this.shots.length - 1);
    this.T = this.shots.slice(0, k).reduce((a, s) => a + s.dur, 0) + 1e-3;
    this._apply(this.T);
  }

  /** deterministic presentation time T -> app state (scenario, sim time, camera, HUD) */
  at(T) {
    if (!this.active || this.live) { if (!this.active && !this._begin(false)) return null; this.live = false; }
    this.T = clamp(+T || 0, 0, this.duration());
    return this._apply(this.T);
  }

  _locate(T) {
    let start = 0;
    for (let i = 0; i < this.shots.length; i++) {
      const L = this.shots[i].dur;
      if (T < start + L || i === this.shots.length - 1) return { i, lt: clamp(T - start, 0, L), start };
      start += L;
    }
    return { i: 0, lt: 0, start: 0 };
  }

  _enter(i) {
    if (this.kind === 'story') return enterStoryShot(this, i);
    const app = this.app, s = this.shots[i];
    this.i = i;
    if (s.compare) { if (!app.compare) app.setCompare(true, { silent: true }); }
    else {
      if (app.compare) app.compare = false;
      if (app.key !== s.scenario || app.views.length !== 1) app.setScenario(s.scenario, { keepCam: true });
    }
    // default: every layer on but the estimates (and the paths on the construction site)
    const off = s.site ? ['estimates', 'paths'] : ['estimates'];
    for (const k of Object.keys(app.layers)) app.setLayer(k, s.fx && k in s.fx ? !!s.fx[k] : !off.includes(k));
    app.hud.setMapBig(!!s.mapBig);
    app.hud.setTruth(!!s.truth);
    for (const v of app.views) v.fx.focus = s.focus || null;
    app.hud.setPresent({ panels: s.panels || [], step: i + 1, total: this.shots.length, label: s.overlay === 'title' ? '' : s.label, compare: !!s.compare });
    app.hud.setOverlay(s.overlay ? this._html[s.overlay] : null, s.overlay || null);
    app.playback.playing = false;
    app.playback.speed = 1;
  }

  _apply(T) {
    if (this.kind === 'story') return applyStory(this, T);
    const app = this.app;
    const { i, lt } = this._locate(T);
    if (i !== this.i) this._enter(i);
    const s = this.shots[i];
    const view = app.views[0];
    const run = s.t1 != null ? Math.max(0, (s.t1 - s.t0) / (s.speed || 1)) : s.dur;
    // sim time of shot time x: linear (t0 + speed * x), or the shot's own simT(x) (slow motion parts)
    const simAt = (x) => (s.simT ? s.simT(clamp(x, 0, s.dur)) : s.t0 + Math.min(Math.max(0, x), run) * (s.speed || 1));
    const t = simAt(lt);
    const tt = Math.min(t, view ? view.tMax : t);
    app.playback.seek(tt);
    const st = view ? view.timeline.sample(tt) : null;
    const c = { u: lt / s.dur, lt, t: tt, s: st, d: view && view.data };
    // camera
    if (s.cam && st) app.setShot(s.cam(c), { cut: true });
    // captions: fade in at the start of the shot and whenever the text changes. The age of the
    // current text is found by looking back in shot time (pure function of T, no history).
    if (s.caption) {
      const capAt = (x) => {
        const tx = Math.min(simAt(x), view ? view.tMax : 1e9);
        const r = s.caption({ u: x / s.dur, lt: x, t: tx, s: x === lt ? st : null, d: c.d });
        return r ? (r[2] != null ? String(r[2]) : r[0] + '|' + (r[1] || '')) : '';
      };
      const [text, sub, ck] = s.caption(c);
      const key = ck != null ? String(ck) : text + '|' + (sub || '');
      let age = CAP_IN;
      const N = 12;
      for (let k = 1; k <= N; k++) {
        const x = lt - (k * CAP_IN) / N;
        if (x < 0) { age = lt; break; }
        if (capAt(x) !== key) { age = ((k - 0.5) * CAP_IN) / N; break; }
      }
      const a = ease(age / CAP_IN) * ease((s.dur - lt) / 0.25);
      app.hud.setCaption(text, sub, a);
    } else app.hud.setCaption(null);
    // overlay fade (title / results)
    if (s.overlay) app.hud.setOverlayOpacity(s.overlay === 'title' ? ease((lt - 0.15) / 0.6) * ease((s.dur - lt) / 0.45) : ease((lt - 0.2) / 0.7));
    // dip to black around cuts, fade in at the very start
    const total = this.duration();
    let fade = 0;
    const { start } = this._locate(T);
    if (i > 0 && lt < FADE / 2) fade = 1 - lt / (FADE / 2);
    if (i < this.shots.length - 1 && s.dur - lt < FADE / 2) fade = Math.max(fade, 1 - (s.dur - lt) / (FADE / 2));
    if (i === 0) fade = Math.max(fade, 1 - ease(lt / 0.6));
    app.hud.setFade(clamp(fade, 0, 1), s.freeze && s.t1 != null && lt >= run ? ease((lt - run) / 0.3) : 0);
    app.hud.setPresentClock(T, total, start);
    return { shot: i, id: s.id, t: tt, lt, T };
  }
}

/** the storyboard as plain data (for docs / tools): [{id, label, dur, scenario, t0, speed}] */
export function storyboardInfo(app) {
  return storyboard(app).map(({ id, label, dur, scenario, compare, t0, speed, t1, simT }) => ({ id, label, dur, scenario, compare: !!compare, t0, speed, t1, t_end: simT ? simT(dur) : undefined }));
}
