// preview.js - instant "preview" of the protective distance S_p while sliders move: a small JS port
// of proxsim's health envelope (proxsim/health.py envelope + severities) and of
// SafetyController.protective_distance (proxsim/safety.py) for a machine on a straight lane.
// Pure functions, no DOM, no three.js (unit tested in node: tools/test_sandbox.mjs).
//
// Every number comes from the constants object proxsim exports (window.PX_PARAMS from
// data/params.js, or GET /api/constants from tools/server.py). Nothing is retyped here: the
// tests reproduce proxsim's own vectors (PX_PARAMS.sp_vectors / envelope_vectors and the
// `python tools/server.py --sp-vectors` cases) to 1e-6 relative.
//
//   const K = makeConstants(window.PX_PARAMS);           // or the /api/constants payload
//   const env = envelope(state, K, { height: 1.7 });     // HealthState fields (snake_case)
//   const f = machineFacts({ kind: 'tractor', a_brake: 2.5, length: 3.5, width: 2,
//                            receivers: [[1.65, 0.9], [1.65, -0.9], [-1.65, 0]] }, K, { tech });
//   const { S_p, parts } = protectiveDistance(v, env, f, K, { tech });
//
// Limits (the real simulation stays in Python): S_rot (turning paths) is taken as 0, so a
// machine on a multi-point path (turns, e.g. three_tractors_map) is flagged approx (pass
// `turning: true`; POST /api/facts gives proxsim's own S_p with S_rot); a hanging load needs the
// swing from proxsim (pass `facts` from POST /api/facts or the last run's meta, else the result
// is flagged approx). Labelled "preview" on screen. Not safety-certified.

export const TECH_SUFFIX = { uwb_twr: 'UWB', wifi_ftm: 'FTM', ble_rssi: 'BLE' };
export const TECHS = Object.keys(TECH_SUFFIX);
const UNKNOWN_STATES = ['removed', 'worn'];

/** Normalise PX_PARAMS / the /api/constants payload into {C, H, VC, techT, techZ}. */
export function makeConstants(params) {
  if (!params || !params.constants) throw new Error('preview: no proxsim constants (data/params.js or /api/constants)');
  const C = params.constants;
  const H = params.health || C;
  const VC = params.vehicle_classes || (params.derived && params.derived.VEHICLE_CLASSES);
  if (!VC) throw new Error('preview: vehicle_classes missing in the constants');
  const d = params.derived || {};
  const techT = {}, techZ = {};
  for (const t of TECHS) {
    const s = TECH_SUFFIX[t];
    techT[t] = d.T_R_SENSE_BY_TECH ? d.T_R_SENSE_BY_TECH[t] : C['T_R_SENSE_' + s];
    techZ[t] = d.Z_NLOS_MARGIN_BY_TECH ? d.Z_NLOS_MARGIN_BY_TECH[t] : C['Z_NLOS_' + s];
    if (!Number.isFinite(techT[t]) || !Number.isFinite(techZ[t])) throw new Error('preview: missing per-tech constant for ' + t);
  }
  return { C, H, VC, techT, techZ, presets: presetStates(params) };
}

/** Health states proxsim exports for the preview (envelope_vectors / /api/constants presets). */
export function presetStates(params) {
  const out = {};
  if (params && params.presets) for (const [k, v] of Object.entries(params.presets)) out[k] = v;
  for (const ev of (params && params.envelope_vectors) || []) {
    const name = String(ev.name).split(' ')[0];
    if (!(name in out)) out[name] = ev.state;
  }
  return out;
}

const hv = (K, key) => { const v = K.H[key] !== undefined ? K.H[key] : K.C[key]; if (v === undefined) throw new Error('preview: missing constant ' + key); return v; };
const clip01 = (x) => (x < 0 ? 0 : x > 1 ? 1 : x);

/** numpy.interp(x, xs, ys): linear, clamped at both ends. */
export function interp(x, anchors) {
  const [xs, ys] = anchors;
  if (x <= xs[0]) return ys[0];
  if (x >= xs[xs.length - 1]) return ys[ys.length - 1];
  for (let i = 0; i < xs.length - 1; i++) {
    if (x <= xs[i + 1]) { const f = (x - xs[i]) / (xs[i + 1] - xs[i]); return ys[i] + f * (ys[i + 1] - ys[i]); }
  }
  return ys[ys.length - 1];
}

/** health.core_upper */
export function coreUpper(h, K) {
  if (h.core == null) return null;
  const sig = h.core_var != null && h.core_var > 0 ? Math.sqrt(h.core_var) : 0;
  return h.core + Math.max(sig, hv(K, 'CORE_SIGMA_FLOOR'));
}

/** health.is_unknown */
export function isUnknown(h, K) {
  return h.risk === 'unknown' || UNKNOWN_STATES.includes(h.state || 'working') || (h.stale_s || 0) > hv(K, 'STALE_MAX_S');
}

/** health.severities (numbers and flags only, no text) */
export function severities(h, K) {
  const riskMap = Object.fromEntries(hv(K, 'RISK_SEVERITY'));
  const s_risk = riskMap[h.risk] !== undefined ? riskMap[h.risk] : 0;
  const s_psi = h.psi != null ? interp(h.psi, hv(K, 'PSI_ANCHORS')) : 0;
  const cu = coreUpper(h, K);
  const s_core = cu != null ? interp(cu, hv(K, 'CORE_ANCHORS')) : 0;
  const s_hr = h.hr_ok && h.hr != null ? interp(h.hr, hv(K, 'HR_ANCHORS')) : 0;
  const unknown = isUnknown(h, K);
  const s_unknown = unknown ? hv(K, 'S_UNKNOWN') : 0;
  const s_heat = Math.max(s_risk, s_psi, s_core, s_hr, s_unknown);
  const aOk = hv(K, 'ALERT_OK'), aLow = hv(K, 'ALERT_LOW');
  const s_alert = h.alertness == null ? 0 : clip01((aOk - h.alertness) / (aOk - aLow));
  const heavy = h.act_lvl === 'heavy';
  const alert_unresponsive = h.alertness != null && h.alertness <= hv(K, 'ALERT_UNRESPONSIVE');
  const heat_stroke = s_core >= 1;
  const unresponsive = !!(h.fall || alert_unresponsive || heat_stroke);
  return { s_risk, s_psi, s_core, s_hr, s_unknown, s_heat, s_alert, core_upper: cu, unknown, heavy, fall: !!h.fall, alert_unresponsive, heat_stroke, unresponsive };
}

/** health.sp_reference (reference vehicle, for the k_total badge) */
export function spReference(env, K) {
  const v = hv(K, 'REF_V'), a = hv(K, 'REF_A'), Tr = hv(K, 'REF_TR'), C = hv(K, 'REF_C'), Z = hv(K, 'REF_Z');
  return v * Tr + (v * v) / (2 * a) + env.v_h * (Tr + v / a) + C + Z + env.extra_margin;
}

/** health.healthy_envelope */
export function healthyEnvelope(K) {
  return { v_h: hv(K, 'V_H_BASE'), a_h: hv(K, 'A_H_BASE'), t_react_h: hv(K, 'T_REACT_BASE'), q_scale: 1, extra_margin: 0, can_self_evade: true, k_total: 1, tag_on_body: true };
}

/** safety.healthy_envelope: the controller's default when no health is given */
export function defaultEnvelope(K) {
  return { v_h: K.C.V_H_WALK, a_h: K.C.A_H_DEFAULT, t_react_h: K.C.T_REACT_H_DEFAULT, q_scale: 1, extra_margin: 0, can_self_evade: true, k_total: 1, tag_on_body: true };
}

/** health.envelope(h, height=...) -> {v_h, a_h, t_react_h, q_scale, extra_margin, can_self_evade, k_total, tag_on_body} */
export function envelope(h, K, { height = null } = {}) {
  const s = severities(h, K);
  const reach = height == null ? hv(K, 'FALL_REACH') : height;
  const v0 = hv(K, 'V_H_BASE'), vmax = hv(K, 'V_H_IMPAIRED_MAX');
  const v_h = v0 + (vmax - v0) * s.s_heat;
  const a0 = hv(K, 'A_H_BASE'), amax = hv(K, 'A_H_DART_MAX');
  const a_h = Math.min(amax, a0 + (amax - a0) * s.s_heat + (s.heavy ? hv(K, 'A_H_HEAVY_ADD') : 0));
  let t_react = hv(K, 'T_REACT_BASE') + hv(K, 'DT_REACT_HEAT_MAX') * s.s_heat + hv(K, 'DT_REACT_ALERT_MAX') * s.s_alert;
  if (s.unresponsive) t_react = Math.max(t_react, hv(K, 'T_REACT_UNRESPONSIVE'));
  let q = (1 + (hv(K, 'Q_SCALE_HEAT_MAX') - 1) * s.s_heat) * (1 + (hv(K, 'Q_SCALE_ALERT_MAX') - 1) * s.s_alert);
  if (s.heavy) q *= hv(K, 'Q_SCALE_HEAVY');
  if (s.fall) q = Math.max(q, hv(K, 'Q_SCALE_FALL'));
  const stagger = hv(K, 'STAGGER_MARGIN_MAX') * s.s_heat + hv(K, 'DROWSY_MARGIN_MAX') * s.s_alert;
  const sOn = hv(K, 'COLLAPSE_S_ON');
  let collapse = sOn < 1 ? reach * clip01((s.s_heat - sOn) / (1 - sOn)) : 0;
  if (s.fall) collapse = reach;
  const env = { v_h, a_h, t_react_h: t_react, q_scale: q, extra_margin: Math.max(stagger, collapse), can_self_evade: !s.unresponsive, k_total: 1, tag_on_body: (h.state || 'working') !== 'removed' };
  env.k_total = spReference(env, K) / spReference(healthyEnvelope(K), K);
  return env;
}

/** predict.rect_footprint: CCW rectangle centred on the origin */
export function rectFootprint(length, width) {
  const hl = length / 2, hw = width / 2;
  return [[hl, hw], [-hl, hw], [-hl, -hw], [hl, -hw]];
}

/** predict.cover_radius: max over hazard points (vertices + 49 points per edge) of the distance to the nearest receiver */
export function coverRadius(receivers, poly, nEdge = 50) {
  const R = receivers.length ? receivers : [[0, 0]];
  const pts = poly.map((p) => p.slice());
  for (let k = 1; k < nEdge; k++) {
    const s = k / nEdge;
    for (let i = 0; i < poly.length; i++) {
      const a = poly[i], b = poly[(i + 1) % poly.length];
      pts.push([a[0] + (b[0] - a[0]) * s, a[1] + (b[1] - a[1]) * s]);
    }
  }
  let best = 0;
  for (const h of pts) {
    let m = Infinity;
    for (const r of R) m = Math.min(m, Math.hypot(h[0] - r[0], h[1] - r[1]));
    best = Math.max(best, m);
  }
  return best;
}

/**
 * Controller facts of a machine (SafetyController.__init__): {a, a_eff, T_r, body_reach, swing,
 * C_static, approx}. machine = {kind: 'tractor'|'cooling_robot', a_brake, length, width,
 * receivers [[x, y]], pendulum_L}. A hanging load (pendulum_L > 0) needs `facts` from proxsim
 * (POST /api/facts or the run's meta.vehicles[i]: {a, swing_bound|swing, body_reach}); without
 * them the swing is 0 and the result is flagged approx.
 */
export function machineFacts(machine, K, { tech = 'uwb_twr', facts = null } = {}) {
  const cls = K.VC[machine.kind === 'robot' ? 'cooling_robot' : machine.kind || 'tractor'];
  if (!cls) throw new Error('preview: unknown vehicle class ' + machine.kind);
  const T_r = K.techT[tech] + K.C.GO_TIMEOUT + cls.actuator_delay;
  const a_eff = Math.min(machine.a_brake, cls.mu * K.C.G);
  const length = machine.length ?? cls.length, width = machine.width ?? cls.width;
  const L = machine.pendulum_L || 0;
  let a = a_eff, swing = 0, approx = false;
  let body_reach = coverRadius(machine.receivers && machine.receivers.length ? machine.receivers : [[0, 0]], rectFootprint(length, width));
  if (L > 0) {
    if (facts) {
      a = facts.a ?? a_eff;
      swing = facts.swing ?? facts.swing_bound ?? 0;
      if (facts.body_reach != null) body_reach = facts.body_reach;
    } else approx = true;
  }
  const C_static = body_reach + swing + cls.c_margin + K.C.C_HUMAN_BODY;
  return { a, a_eff, T_r, body_reach, swing, C_static, approx, kind: machine.kind };
}

/** SafetyController.protective_distance on a straight lane (S_rot = 0) -> {S_p, parts} */
export function protectiveDistance(v, env, facts, K, { tech = 'uwb_twr', var_r = null } = {}) {
  env = env || defaultEnvelope(K);
  v = Math.max(+v || 0, 0);
  const a = facts.a, T_r = facts.T_r;
  const S_lin = v === 0 ? 0 : a <= 0 ? Infinity : v * T_r + (v * v) / (2 * a);
  const S_rot = 0;
  const S_m = S_lin + S_rot;
  const T_s = v === 0 ? 0 : a <= 0 ? Infinity : v / a;
  const S_h = env.v_h * (T_r + T_s);
  const C = facts.C_static + env.extra_margin;
  const sig = Math.max(var_r != null && var_r > 0 ? Math.sqrt(var_r) : 0, K.C.SIGMA_R_FLOOR);
  const Z = K.C.Z_SIGMA_K * sig + K.techZ[tech];
  const S_p = S_m + S_h + C + Z;
  return { S_p, parts: { S_m, S_rot, S_h, C, Z, T_s, T_r, a, body_reach: facts.body_reach, swing: facts.swing, v, v_h: env.v_h } };
}

/** health state for the sandbox health setting (preset name or custom fields), proxsim field names */
export function stateFor(health, K) {
  const P = K.presets || {};
  if (!health || health === 'scenario') return null;
  const name = typeof health === 'string' ? health : health.preset;
  if (name && name !== 'custom') return P[name] ? { ...P[name] } : null;
  const ref = P.healthy || {};
  return { t: 0, risk: health.risk || 'ok', psi: health.psi ?? null, core: health.core, core_var: ref.core_var ?? null, hr: health.hr ?? null, hr_ok: health.hr != null, act_lvl: ref.act_lvl ?? null, state: 'working', fall: false, alertness: health.alertness ?? null, stale_s: 0 };
}

/**
 * One-call preview for the panel: S_p at cruise for the edited machine + worker health, and the
 * healthy reference. machine as for machineFacts plus v_cruise (m/s); state = HealthState fields.
 */
export function previewSp({ machine, state, height = null, tech = 'uwb_twr', facts = null, v = null, turning = false }, K) {
  const f = machineFacts(machine, K, { tech, facts });
  const env = state ? envelope(state, K, { height }) : healthyEnvelope(K);
  const envH = envelope(K.presets && K.presets.healthy ? K.presets.healthy : { risk: 'ok' }, K, { height });
  const speed = v == null ? machine.v_cruise : v;
  const r = protectiveDistance(speed, env, f, K, { tech });
  const rh = protectiveDistance(speed, envH, f, K, { tech });
  return { S_p: r.S_p, S_p_healthy: rh.S_p, k: r.S_p / rh.S_p, slow: r.S_p * K.C.SLOW_FACTOR, parts: r.parts, env, facts: f, approx: f.approx || !!turning, label: 'preview' };
}

/**
 * Outline of the union of discs of radius r around the receivers (world sim coords), as seen
 * from `center` (the machine centre, inside every disc union for r > body size): for each of n
 * rays the farthest exit point over all discs. Returns [[x, y], ...] (closed by the caller).
 */
export function ringOutline(receiversWorld, r, center, n = 96) {
  const out = [];
  const rx = receiversWorld.length ? receiversWorld : [center];
  for (let i = 0; i < n; i++) {
    const th = (i / n) * Math.PI * 2;
    const dx = Math.cos(th), dy = Math.sin(th);
    let best = 0;
    for (const p of rx) {
      const ox = center[0] - p[0], oy = center[1] - p[1];
      const b = ox * dx + oy * dy;
      const c = ox * ox + oy * oy - r * r;
      const disc = b * b - c;
      if (disc >= 0) best = Math.max(best, -b + Math.sqrt(disc));
    }
    out.push([center[0] + dx * best, center[1] + dy * best]);
  }
  return out;
}

/**
 * Receiver mounts (vehicle frame) for a machine with n receivers: the rule of tools/server.py
 * (3 = scenarios.tractor_receivers: front-left, front-right, rear centre with TRACTOR_RX_INSET;
 * 2 = the front pair (tractor) or front + rear (robot); 1 = front centre).
 */
export function receiverMounts(kind, n, length, width, inset) {
  const full = [[length / 2 - inset, width / 2 - inset], [length / 2 - inset, -(width / 2 - inset)], [-length / 2 + inset, 0]];
  if (n >= 3) return full;
  if (n === 2) return kind === 'tractor' ? full.slice(0, 2) : [[length / 2, 0], [-length / 2, 0]];
  return kind === 'tractor' ? [[full[0][0], 0]] : [[length / 2, 0]];
}

/** vehicle-frame mounts -> world (sim) for a pose {x, y, heading} */
export function receiversToWorld(receivers, pose) {
  const c = Math.cos(pose.heading), s = Math.sin(pose.heading);
  return receivers.map(([mx, my]) => [pose.x + c * mx - s * my, pose.y + s * mx + c * my]);
}

/** relative difference helper for tests and self-checks */
export function relErr(a, b) { const d = Math.abs(a - b); const m = Math.max(Math.abs(a), Math.abs(b)); return m < 1e-12 ? d : d / m; }
