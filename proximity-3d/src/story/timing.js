// story/timing.js - the ?present=story film (24 shots, 208 s) as pure timing: which runs each shot
// shows, how presentation time maps to sim time, and the sound cues. No DOM, no three.js: the
// Director builds its shots from it and tools/story_cues.mjs imports it in node.
//
//   SHOTS                        fixed list [{id:'S01', dur:6, act, runs:{C} | {L, R}}], total 208 s
//   storyTiming(S)               -> [{id, T0, dur, act, runs, segs:[{x0, x1, t0, t1, ease?}]}]
//       S = { noband, rest, fall  (meta.story of story_noband / story_rest / story_fall, or stand-ins),
//             r1: {e1, e3, t_end, contact}, r2: {contact} | null, map16: {t_end} | null }
//   simAt(shot, x) -> t          sim time at shot-local time x (piecewise linear, smoothstep on ease segs)
//   invert(shot, t) -> x | null  first x with simAt(x) = t on a non-hold segment
//   storyCues(timing, S)         -> { v:1, duration, cues:[{T, id, side, gain_db, shot, src}],
//                                     beds:[{id, T0, T1, side, gain_db, shot, src}] }
//
// Run roles (resolved to data keys by story/standin.js): R1 construction_site, R2 the same run
// without the shield, R3n story_noband (no armband), R3 story_rest (armband, rests at DANGER),
// R4 story_fall (armband, OK presses, scripted fall), M16 story_map16 (16 wandering armbands).
// Every sim time below is computed from the exported events (BUILD-SPEC section 8); nothing here is
// a number shown on screen.

/** the 24 shots in order (durations fixed by the storyboard, total 208 s) */
export const SHOTS = [
  { id: 'S01', dur: 6, act: 1, runs: { C: 'R1' } },
  { id: 'S02', dur: 6, act: 1, runs: { C: 'R1' } },
  { id: 'S03', dur: 10, act: 1, runs: { C: 'R3n' } },
  { id: 'S04', dur: 11, act: 1, runs: { C: 'R3n' } },
  { id: 'S05', dur: 6, act: 2, runs: { L: 'R3n', R: 'R3' } },
  { id: 'S06', dur: 10, act: 2, runs: { L: 'R3n', R: 'R3' } },
  { id: 'S07', dur: 11, act: 2, runs: { L: 'R3n', R: 'R3' } },
  { id: 'S08', dur: 7, act: 2, runs: { C: 'R4' } },
  { id: 'S09', dur: 5, act: 2, runs: { L: 'R3n', R: 'R4' } },
  { id: 'S10', dur: 8, act: 2, runs: { L: 'R3n', R: 'R4' } },
  { id: 'S11', dur: 10, act: 2, runs: { L: 'R3n', R: 'R4' } },
  { id: 'S12', dur: 13, act: 2, runs: { L: 'R3n', R: 'R4' } },
  { id: 'S13', dur: 8, act: 3, runs: { C: 'R1' } },
  { id: 'S14', dur: 14, act: 3, runs: { C: 'M16' } },
  { id: 'S15', dur: 7, act: 3, runs: { C: 'M16' } },
  { id: 'S16', dur: 8, act: 4, runs: { C: 'R3' } },
  { id: 'S17', dur: 9, act: 4, runs: { C: 'R1' } },
  { id: 'S18', dur: 9, act: 4, runs: { C: 'R1' } },
  { id: 'S19', dur: 12, act: 5, runs: { L: 'R2', R: 'R1' } },
  { id: 'S20', dur: 6, act: 5, runs: { C: 'R1' } },
  { id: 'S21', dur: 8, act: 5, runs: { C: 'R1' } },
  { id: 'S22', dur: 10, act: 5, runs: { C: 'R1' } },
  { id: 'S23', dur: 7, act: 6, runs: { C: 'R1' } },
  { id: 'S24', dur: 7, act: 6, runs: { C: 'R4' } },
];

export const TOTAL = SHOTS.reduce((a, s) => a + s.dur, 0);

const fin = (v) => v != null && Number.isFinite(+v);
const num = (v, d) => (fin(v) ? +v : d);
const smooth = (u) => u * u * (3 - 2 * u);
const lin = (x0, x1, t0, t1, ease) => (ease ? { x0, x1, t0, t1, ease: true } : { x0, x1, t0, t1 });
const hold = (x0, x1, t) => ({ x0, x1, t0: t, t1: t });

/** the story times the shots need, with safe fallbacks (stand-ins carry every field) */
export function storyTimes(S) {
  const nb = (S && S.noband) || {}, rs = (S && S.rest) || {}, fa = (S && S.fall) || {};
  const tW = num(fa.t_warning, num(nb.t_warning, 25.5));
  const tD = num(fa.t_danger, num(nb.t_danger, 61));
  const F = num(nb.fall_at, num(fa.fall_at, tD + 8.5));
  const Fe = num(fa.fall_event_t, F + 1);
  const Fo = num(fa.ok_prompt_t, Fe + 15);   // countdown stage starts (firmware beeps only from here)
  const H = num(fa.help_t, Fe + 45);
  const hs = Array.isArray(fa.helpers) ? fa.helpers.filter((h) => h && fin(h.t_arrive)) : [];
  const A1 = hs.length ? Math.min(...hs.map((h) => +h.t_arrive)) : H + 10;
  const A2 = hs.length ? Math.max(...hs.map((h) => +h.t_arrive)) : A1;
  const Ra = num(rs.rest && rs.rest.t_arrive, tD + 25);
  const Dn = num(nb.duration, Math.max(140, A2 + 8));
  const Df = num(fa.duration, Dn);
  const tStop = num(fa.machine && fa.machine.t_stop, Fe);
  const r1 = (S && S.r1) || {};
  const E1 = num(r1.e1, 8.25), E3 = num(r1.e3, 41.25), tEnd = num(r1.t_end, 60);
  const Tc = num(S && S.r2 && S.r2.contact, num(r1.contact, E1 + 6.2));
  const m16 = S && S.map16 && fin(S.map16.t_end) ? +S.map16.t_end : null;
  return { tW, tD, F, Fe, Fo, H, A1, A2, Ra, Dn, Df, tStop, E1, E3, tEnd, Tc, m16 };
}

/** sim-time segments of every shot (BUILD-SPEC section 8, "sim t mapping") */
function segsOf(id, k) {
  const { tW, tD, F, Fe, H, A2, Ra, Dn, Df, E1, E3, tEnd, Tc, m16 } = k;
  const s04end = Math.min(Dn, F + 50.5);
  switch (id) {
    case 'S01': return [hold(0, 6, 0)];
    case 'S02': return [lin(0, 6, 0, 6)];
    case 'S03': return [lin(0, 10, 0, Math.max(0, F - 3.5))];
    case 'S04': return [lin(0, 3, F - 1, F + 2), lin(3, 11, F + 2, s04end)];
    // rewind of the shift (eased), then the replay from the start
    case 'S05': return [lin(0, 2.5, s04end, 0, true), lin(2.5, 6, 0, Math.max(0, tW - 4.5))];
    case 'S06': return [lin(0, 8, tW - 3.5, tW + 4.5), hold(8, 10, tW + 4.5)];
    case 'S07': return [lin(0, 11, tD - 3, Math.max(tD - 2, Ra + 2))];
    case 'S08': return [lin(0, 7, tW + 4.5, tD + 4)];
    case 'S09': return [lin(0, 3, tW - 0.5, tW + 2.5), hold(3, 5, tW + 2.5)];
    case 'S10': return [lin(0, 8, F - 1, F + 7)];
    case 'S11': return [lin(0, 8.5, Fe + 6, H), hold(8.5, 10, H)];
    case 'S12': return [lin(0, 12, H, Math.min(Df, Math.max(H + 19.5, A2 + 2))), hold(12, 13, Math.min(Df, Math.max(H + 19.5, A2 + 2)))];
    case 'S13': return [lin(0, 6, 0, 6), hold(6, 8, 6)];
    case 'S14': return m16 != null ? [lin(0, 14, 0, m16)] : [lin(0, 12, 6, Math.min(54, tEnd)), hold(12, 14, Math.min(54, tEnd))];
    case 'S15': return [hold(0, 7, m16 != null ? m16 : tEnd)];
    case 'S16': return [lin(0, 8, Ra + 10, Ra + 14)];
    case 'S17': return [hold(0, 9, Math.min(30, tEnd))];
    case 'S18': return [hold(0, 9, tEnd)];
    // the WITHOUT side freezes 0.3 s before the contact (main.js: tMax = Tc - 0.3 for safety=false) and
    // holds ~2 s with the 'Contact at' chip before the left half dims
    case 'S19': return [lin(0, 3.25, E1 - 3.25, E1), hold(3.25, 4.85, E1), lin(4.85, 9.4, E1, Tc - 0.3), hold(9.4, 12, Tc - 0.3)];
    case 'S20': return [lin(0, 6, E3 - 3, E3 + 3)];
    case 'S21': return [hold(0, 8, tEnd)];
    case 'S22': return [lin(0, 10, 6, 16)];
    case 'S23': return [hold(0, 7, tEnd)];
    case 'S24': { const a = A2 + 1, b = Math.min(Df, A2 + 7); return [lin(0, 6, a, Math.max(a, b)), hold(6, 7, Math.max(a, b))]; }
    default: return [hold(0, 1, 0)];
  }
}

/** [{id, T0, dur, act, runs, segs}] for the story inputs S */
export function storyTiming(S) {
  const k = storyTimes(S);
  let T0 = 0;
  return SHOTS.map((s) => {
    const sh = { id: s.id, T0, dur: s.dur, act: s.act, runs: { ...s.runs }, segs: segsOf(s.id, k) };
    if (s.id === 'S14' && k.m16 == null) sh.runs = { C: 'R1' };   // no story_map16: R1 at x4
    if (s.id === 'S15' && k.m16 == null) sh.runs = { C: 'R1' };
    T0 += s.dur;
    return sh;
  });
}

/** sim time at shot-local time x */
export function simAt(shot, x) {
  const segs = shot.segs;
  const xx = Math.min(Math.max(+x || 0, 0), shot.dur);
  for (const g of segs) {
    if (xx <= g.x1 + 1e-9 || g === segs[segs.length - 1]) {
      const span = g.x1 - g.x0;
      let u = span > 0 ? Math.min(1, Math.max(0, (xx - g.x0) / span)) : 1;
      if (g.ease) u = smooth(u);
      return g.t0 + (g.t1 - g.t0) * u;
    }
  }
  return segs.length ? segs[segs.length - 1].t1 : 0;
}

/** first shot-local x with simAt(x) = t on a moving (non-hold) segment, else null */
export function invert(shot, t) {
  for (const g of shot.segs) {
    if (g.t1 === g.t0) continue;
    const lo = Math.min(g.t0, g.t1), hi = Math.max(g.t0, g.t1);
    if (t < lo - 1e-9 || t > hi + 1e-9) continue;
    let u = (t - g.t0) / (g.t1 - g.t0);
    u = Math.min(1, Math.max(0, u));
    if (g.ease) {        // smoothstep is monotonic on [0, 1]: bisection
      let a = 0, b = 1;
      for (let i = 0; i < 60; i++) { const m = (a + b) / 2; if (smooth(m) < u) a = m; else b = m; }
      u = (a + b) / 2;
    }
    return g.x0 + (g.x1 - g.x0) * u;
  }
  return null;
}

/** mean sim seconds per presentation second over a shot's moving segments (badge "x7 time-lapse") */
export function rateOf(shot, x) {
  const g = shot.segs.find((q) => x >= q.x0 - 1e-9 && x <= q.x1 + 1e-9) || shot.segs[0];
  return g && g.x1 > g.x0 ? (g.t1 - g.t0) / (g.x1 - g.x0) : 0;
}

// ------------------------------------------------------------------ sound cues (contract with tools/story_audio.py)

/** firmware vibration / beep facts the cues quote (ARM, read only) */
export const FW_SOUND = {
  buzz_warning: { n: 2, on_ms: 300, gap_ms: 250, src: 'ARM/firmware/include/config.h VIB_WARNING_*' },
  buzz_danger: { n: 3, on_ms: 600, gap_ms: 250, src: 'ARM/firmware/include/config.h VIB_DANGER_*' },
  beep_countdown: { ms: 200, hz: 2200, every_s: 1, src: 'ARM/firmware/lib/core/fall_flow.h:57' },
  beep_help: { ms: 600, hz: 3000, every_s: 3, src: 'ARM/firmware/lib/core/fall_flow.h:58' },
};

/**
 * Cue sheet in presentation time. side: 'L' | 'R' | 'C' (the split halves pan to L / R, MEDIA
 * low-passes the L stem in act 2). Event cues sit at the presentation time where the shot shows
 * that sim time (invert), so sound and picture meet on the same frame.
 */
export function storyCues(timing, S) {
  const k = storyTimes(S);
  const fa = (S && S.fall) || {};
  const byId = Object.fromEntries(timing.map((s) => [s.id, s]));
  const total = timing.reduce((a, s) => a + s.dur, 0);
  const cues = [], beds = [];
  const r3 = (v) => Math.round(v * 1000) / 1000;
  const at = (id, t) => { const s = byId[id]; if (!s) return null; const x = invert(s, t); return x == null ? null : s.T0 + x; };
  const atX = (id, x) => { const s = byId[id]; return s ? s.T0 + Math.min(Math.max(x, 0), s.dur) : null; };
  const cue = (T, id, side, gain_db, shot, src) => { if (T != null && Number.isFinite(T)) cues.push({ T: r3(T), id, side, gain_db, shot, src }); };
  const bed = (id, T0, T1, side, gain_db, shot, src) => { if (T0 != null && T1 != null && T1 > T0) beds.push({ id, T0: r3(T0), T1: r3(T1), side, gain_db, shot, src }); };
  const end = (id) => byId[id] ? byId[id].T0 + byId[id].dur : null;
  const start = (id) => byId[id] ? byId[id].T0 : null;

  // site ambience under the whole film (fades in at S01, out at S24)
  bed('amb_site', 0, total, 'C', -24, 'S01', 'synth bed');
  // act 1
  cue(atX('S01', 0.4), 'pulse_synth', 'C', -18, 'S01', 'synth');
  cue(atX('S02', 0.35), 'whoosh', 'C', -16, 'S02', 'facts card 1');
  cue(atX('S02', 1.35), 'whoosh', 'C', -16, 'S02', 'facts card 2');
  const tF4 = at('S04', k.F);
  bed('heartbeat', start('S03'), tF4 != null ? tF4 : end('S04'), 'C', -14, 'S03', 'ILLUS: 62 -> 104 bpm, stops at fall_at');
  cue(tF4, 'thud_fall', 'C', -8, 'S04', 'meta.story.fall_at (ILLUS sound)');
  cue(end('S04') - 3, 'lp_sweep', 'C', -14, 'S04', 'ambience to low-pass over 3 s');
  bed('engine_backhoe', start('S03'), end('S04'), 'C', -22, 'S03', 'backhoe digs (R3n)');
  // act 2 (split): L = no armband (low-passed by MEDIA), R = SafeFlow
  cue(atX('S05', 0), 'rewind', 'C', -12, 'S05', 'replay of the same shift');
  // S08 is a full-screen shot of R4: the engine sits in the centre there, not on a split side
  bed('engine_backhoe', start('S05'), end('S07'), 'L', -22, 'S05', 'backhoe keeps digging (R3n)');
  bed('engine_backhoe', start('S09'), end('S12'), 'L', -22, 'S09', 'backhoe keeps digging (R3n)');
  for (const id of ['S06', 'S09']) cue(at(id, k.tW), 'buzz_warning', 'R', -10, id, FW_SOUND.buzz_warning.src + ' at meta.story.t_warning');
  cue(at('S07', k.tD), 'buzz_danger', 'R', -10, 'S07', FW_SOUND.buzz_danger.src + ' at meta.story.t_danger');
  cue(at('S07', k.F), 'thud_fall', 'L', -12, 'S07', 'meta.story.fall_at (ILLUS sound)');
  cue(atX('S08', 0), 'music_rise', 'C', -20, 'S08', 'rising tone with the stop distance');
  const ok0 = Array.isArray(fa.ok_press) && fa.ok_press.length ? +fa.ok_press[0] : null;
  if (ok0 != null) cue(at('S09', ok0), 'click_ok', 'R', -12, 'S09', 'meta.story.ok_press[0]');
  const tStop10 = at('S10', k.tStop);
  bed('engine_backhoe', start('S08'), end('S08'), 'C', -22, 'S08', 'backhoe digs (R4, full screen)');
  bed('engine_backhoe', start('S09'), tStop10 != null ? tStop10 : end('S10'), 'R', -22, 'S09', 'backhoe digs until the latched STOP (R4)');
  cue(tStop10, 'engine_rpm_down', 'R', -16, 'S10', 'meta.story.machine.t_stop');
  cue(tStop10, 'hyd_brake', 'R', -14, 'S10', 'ILLUS: hydraulic brake at meta.story.machine.t_stop');
  // fall flow: the band is silent during the FALL? still check; countdown beeps only in the countdown
  // stage (ok_prompt_t -> help_t, fall_flow.h buzzerOn), compressed to one per presentation second
  const s11 = byId.S11;
  if (s11) {
    const xFo = invert(s11, k.Fo) ?? invert(s11, k.Fe) ?? 0, xH = invert(s11, k.H) ?? s11.dur;
    for (let x = Math.ceil(xFo - 1e-6); x < xH - 0.05; x += 1) cue(s11.T0 + x, 'beep_countdown', 'R', -18, 'S11', FW_SOUND.beep_countdown.src + ' countdown stage from meta.story.ok_prompt_t (compressed: 1 per presentation s)');
  }
  // HELP stage: beep + motor in step every 3 s from help_t, one rhythm across the S11 hold and S12
  const tH11 = at('S11', k.H);
  const tH12 = at('S12', k.H);
  const s12 = byId.S12;
  const helpT0 = tH11 != null ? tH11 : tH12;
  if (s12 && helpT0 != null) {
    const helpT1 = s12.T0 + s12.dur - 0.5;
    bed('beep_help', helpT0, helpT1, 'R', -14, 'S11', FW_SOUND.beep_help.src + ' every 3 s from meta.story.help_t');
    bed('buzz_help', helpT0, helpT1, 'R', -16, 'S11', 'FW fall_flow.h vibeOn: motor in step with the help beeps');
  }
  cue(tH12, 'buzz_help', 'R', -12, 'S12', 'help_buzz rows (2 nearest by walking distance)');
  for (const h of (Array.isArray(fa.helpers) ? fa.helpers : [])) {
    const a = at('S12', +h.t_start), b = at('S12', Math.min(+h.t_arrive, s12 ? simAt(s12, s12.dur) : +h.t_arrive));
    bed('footsteps_run', a, b, 'R', -16, 'S12', `helper ${h.id} [t_start, t_arrive]`);
  }
  cue(end('S12') - 2.5, 'music_resolve', 'C', -16, 'S12', 'resolve as help arrives');
  // act 3
  const nAnch = Math.max(1, Math.round(num(S && S.r1 && S.r1.n_surveyed, 14)));
  for (let q = 0; q < nAnch; q++) cue(atX('S13', (3 * q) / nAnch), 'ping_anchor', 'C', -20, 'S13', `surveyed anchor ${q + 1}/${nAnch}`);
  cue(atX('S14', 0), 'whoosh', 'C', -16, 'S14', 'fast forward');
  bed('tick_map', start('S14'), end('S14'), 'C', -24, 'S14', 'map cells appear');
  // act 4
  bed('pad_warm', start('S16'), end('S18'), 'C', -22, 'S16', 'privacy act');
  // act 5
  bed('engine_crane', start('S19'), at('S19', k.Tc - 0.3) ?? end('S19'), 'L', -18, 'S19', 'crane does not slow (R2), until the frozen contact frame');
  bed('engine_crane', start('S19'), at('S19', k.E1) ?? end('S19'), 'R', -18, 'S19', 'crane until its STOP (R1 E1)');
  const tE1 = at('S19', k.E1);
  cue(tE1, 'beeper_machine', 'R', -12, 'S19', 'ILLUS: no machine siren hardware yet');
  cue(tE1 != null ? tE1 + 0.7 : null, 'beeper_machine', 'R', -12, 'S19', 'ILLUS: no machine siren hardware yet');
  cue(tE1, 'buzz_proximity', 'R', -12, 'S19', 'ILLUS: armband buzz at the STOP');
  cue(at('S19', k.Tc - 0.3) ?? end('S19') - 0.6, 'impact', 'L', -10, 'S19', 'R2 metrics.contact.t (picture frozen 0.3 s before)');
  cue(at('S20', k.E3), 'engine_rpm_down', 'C', -16, 'S20', 'R1 E3 SLOW');
  cue(atX('S21', 0.5), 'chime', 'C', -16, 'S21', 'results card');
  cue(atX('S22', 0), 'music_rise', 'C', -16, 'S22', 'future of work');
  cue(atX('S24', 0), 'music_resolve', 'C', -14, 'S24', 'close');
  cues.sort((a, b) => a.T - b.T || (a.id < b.id ? -1 : a.id > b.id ? 1 : 0));
  beds.sort((a, b) => a.T0 - b.T0 || (a.id < b.id ? -1 : 1));
  return { v: 1, duration: total, cues, beds };
}
