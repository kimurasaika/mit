// decision.js - read proxsim's decision reasons (data.reasons[i], English strings) into structured
// facts, so the machine panel, the captions and the 3D range labels all quote the SAME numbers: the
// range and protective distance that the decision itself compared (DATA-SCHEMA.md "reasons").
//
//   parseReason(str)              -> { kind, r, sp, limit, factor, v, atSlow, ... } (see below)
//   parseReasonList(list)         -> [parsed, ...]
//   explain(vehicleState, tl)     -> what the panel shows for this vehicle now:
//       { cmd, range, sp, spLabel, spNote, limit, limitLabel, cmp, text, hold, failsafe, origin, rule }
//   fmtPair(a, b)                 -> ['7.79', '7.82'] (1 decimal unless the rounded values would tie)
//   kmh(v)                        -> '12.0 km/h'
//   humanReason(str)              -> the raw proxsim reason with speeds in km/h ('at v=3.33' -> 'at 12.0 km/h')
//
// Nothing here decides anything: it only reformats what proxsim wrote. The "(decision)" S_p is the
// S_p of the rule that produced the current command; the ring on the ground stays S_p at the
// current speed (frame column S_p). When the rule was checked at another speed (proxsim checks
// SLOW at cruise speed) or with a wider limit (a fallen worker: 1.5 x S_p), `ghost` says which
// extra ring the decision used, so fx.js can draw it on the ground (M5).
//
// Event pin (m1): while the event that set the command is recent (tl.eventPin seconds, the toast
// time), the numbers are the event's own (the toast / caption quote them), labelled with its time.

const N = '(-?\\d+(?:\\.\\d+)?)';
const W = '(arm-[\\w-]+|[\\w-]+)';
const RX = {
  stop: new RegExp(`${W}: r=${N} < S_p=${N} m \\(S_m ${N} \\+ S_h ${N} \\+ C ${N} \\+ Z ${N}\\) at v=${N}`),
  slowzone: new RegExp(`${W}: r=${N} < ${N}\\*S_p=${N} m at v=${N}`),
  fallen: new RegExp(`${W}: cannot self-evade and r=${N} < ${N}\\*S_p=${N} m`),
  ttc: new RegExp(`${W}: TTC=${N} s < (?:TTC_SLOW=)?${N} s`),
  reach: new RegExp(`${W}: 2D reach disc overlaps swept footprint at tau=${N} s`),
  health: new RegExp(`${W}: health envelope k_total=${N} \\(v_h=${N}, extra_margin=${N}, self_evade=(True|False)\\)`),
  holdHyst: new RegExp(`hold STOP \\(hysteresis\\): ${W} r=${N} <= S_p\\+${N}=${N} m`),
  holdClear: new RegExp(`hold STOP \\(hysteresis\\): clear for ${N} s of ${N} s`),
  holdLoad: new RegExp(`hold STOP: hanging load still swinging, settle ${N} s more`),
  holdSlow: new RegExp(`hold SLOW \\(hysteresis\\): GO conditions for ${N} s of ${N} s`),
  failsafe: new RegExp(`${W}: no fresh range for ${N} s > source_timeout ${N} s, last seen r=${N} m`),
  golink: new RegExp(`actuator: no GO for > GO_TIMEOUT ${N} s`),
  resume: new RegExp(`resume: clear \\(r > S_p\\+${N} m\\) for ${N} s`),
  goClosest: new RegExp(`GO: closest ${W} r=${N} >= ${N}\\*S_p\\(v=${N}\\)`),
  goNone: /GO: no worker tracked/,
  goUnheard: new RegExp(`GO: no fresh worker track; ${W} not heard yet \\(beyond ${N} m\\)`),
  baseline: /^baseline:/,
};

const num = (s) => (s == null ? null : +s);

/** one proxsim reason string -> structured facts (kind 'other' when not recognised) */
export function parseReason(str) {
  const raw = String(str || '');
  const atSlow = /^\(at SLOW speed\)/.test(raw);
  let m;
  if ((m = raw.match(RX.stop))) return { kind: 'stop', raw, atSlow, worker: m[1], r: num(m[2]), sp: num(m[3]), parts: { S_m: num(m[4]), S_h: num(m[5]), C: num(m[6]), Z: num(m[7]) }, v: num(m[8]), limit: num(m[3]), factor: 1 };
  if ((m = raw.match(RX.fallen))) return { kind: 'fallen', raw, atSlow, worker: m[1], r: num(m[2]), factor: num(m[3]), limit: num(m[4]), sp: num(m[4]) / num(m[3]) };
  if ((m = raw.match(RX.slowzone))) return { kind: 'slowzone', raw, atSlow, worker: m[1], r: num(m[2]), factor: num(m[3]), limit: num(m[4]), sp: num(m[4]) / num(m[3]), v: num(m[5]) };
  if ((m = raw.match(RX.ttc))) return { kind: 'ttc', raw, atSlow, worker: m[1], ttc: num(m[2]), ttcLim: num(m[3]), slowRule: /TTC_SLOW/.test(raw) };
  if ((m = raw.match(RX.reach))) return { kind: 'reach', raw, atSlow, worker: m[1], tau: num(m[2]) };
  if ((m = raw.match(RX.health))) return { kind: 'health', raw, worker: m[1], kTotal: num(m[2]), vh: num(m[3]), extra: num(m[4]), selfEvade: m[5] === 'True' };
  if ((m = raw.match(RX.holdHyst))) return { kind: 'holdHyst', raw, worker: m[1], r: num(m[2]), margin: num(m[3]), limit: num(m[4]), sp: num(m[4]) - num(m[3]) };
  if ((m = raw.match(RX.holdClear))) return { kind: 'holdClear', raw, clear: num(m[1]), need: num(m[2]) };
  if ((m = raw.match(RX.holdLoad))) return { kind: 'holdLoad', raw, settle: num(m[1]) };
  if ((m = raw.match(RX.holdSlow))) return { kind: 'holdSlow', raw, clear: num(m[1]), need: num(m[2]) };
  if ((m = raw.match(RX.failsafe))) return { kind: 'failsafe', raw, worker: m[1], age: num(m[2]), timeout: num(m[3]), lastR: num(m[4]) };
  if ((m = raw.match(RX.golink))) return { kind: 'golink', raw, timeout: num(m[1]) };
  if ((m = raw.match(RX.resume))) return { kind: 'resume', raw, margin: num(m[1]), clear: num(m[2]) };
  if ((m = raw.match(RX.goClosest))) return { kind: 'go', raw, worker: m[1], r: num(m[2]), factor: num(m[3]), v: num(m[4]) };
  if ((m = raw.match(RX.goUnheard))) return { kind: 'goUnheard', raw, worker: m[1], beyond: num(m[2]) };
  if (RX.goNone.test(raw)) return { kind: 'goNone', raw };
  if (RX.baseline.test(raw)) return { kind: 'baseline', raw };
  return { kind: 'other', raw };
}

export function parseReasonList(list) { return (Array.isArray(list) ? list : list ? [list] : []).map(parseReason); }

/** speed text: '12.0 km/h' */
export const kmh = (v, d = 1) => (v == null || !Number.isFinite(+v) ? '–' : `${(+v * 3.6).toFixed(d)} km/h`);

/** the proxsim reason text with speeds in km/h (the panel shows km/h) */
export function humanReason(str) {
  return String(str || '')
    .replace(/at v=(-?\d+(?:\.\d+)?)/g, (_, v) => `at ${kmh(+v)}`)
    .replace(/S_p\(v=(-?\d+(?:\.\d+)?)\)/g, (_, v) => `S_p(${kmh(+v)})`);
}

/** two numbers for a comparison: 1 decimal, or 2 when the rounded values would read as a tie / wrong way */
export function fmtPair(a, b) {
  if (a == null || b == null || !Number.isFinite(a) || !Number.isFinite(b)) return [a == null ? '–' : (+a).toFixed(1), b == null ? '–' : (+b).toFixed(1)];
  let d = 1;
  const A = +a.toFixed(1), B = +b.toFixed(1);
  if (A === B || (a < b) !== (A < B)) d = 2;
  return [a.toFixed(d), b.toFixed(d)];
}

const PRIMARY = { 2: ['stop', 'fallen', 'ttc', 'reach'], 1: ['slowzone', 'stop', 'ttc', 'reach'], 0: ['go', 'goNone', 'goUnheard', 'resume'] };
const CMD = ['GO', 'SLOW', 'STOP'];
export const EVENT_PIN = 3.2;      // s, = the toast time in hud.js
const GHOST_MIN = 0.8;             // m, extra ring only when it differs this much from the drawn ring

/**
 * What the machine panel shows for vehicle state `v` (Timeline.sample) of timeline `tl`.
 * Every number is taken from the reason that produced the current command (or, while a command is
 * held, from the hold reason and the event that set it).
 */
export function explain(v, tl) {
  const rsFrame = tl.parsedReasons(v.reasonIdx);
  let rs = rsFrame;
  const cmd = v.cmd | 0;
  const out = { cmd, cmdText: CMD[cmd] || 'GO', range: v.rUsed, sp: v.Sp, spLabel: 'S_p (now)', rangeLabel: 'Range', spNote: '', limit: null, limitLabel: '', cmp: '', text: '', hold: false, failsafe: v.failsafe | 0, origin: null, rule: null, spNow: v.Sp, ghost: null, at: null };
  if (tl.meta.safety === false) { out.text = 'No proximity shield: the machine does not react to people'; out.sp = null; return out; }
  const now = v.t ?? tl.state.t;
  // the event that set the command in force now
  const ev = tl.lastEvent(now, v.id);
  if (ev && ev[2] === out.cmdText) out.origin = { t: ev[0], parsed: parseReasonList(String(ev[3] || '').split('; ')), raw: ev[3] };
  const fsOrigin = !!(out.origin && out.origin.parsed.some((p) => p.kind === 'failsafe'));
  out.failsafeHold = cmd === 2 && fsOrigin && !out.failsafe;
  // fail-safe: no fresh range
  const fs = rs.find((p) => p.kind === 'failsafe');
  if (out.failsafe & 1 || (cmd === 2 && fs)) {
    out.rule = 'failsafe';
    out.range = null;
    out.sp = v.Sp; out.spNote = 'no range to compare';
    out.text = fs ? `No fresh range for ${fs.age.toFixed(2)} s (> ${fs.timeout} s timeout). Last range ${fs.lastR.toFixed(1)} m. No data means STOP, never "assume clear".` : 'No fresh range data: fail-safe STOP';
    out.cmp = 'no fresh range → STOP';
    return out;
  }
  const gl = rs.find((p) => p.kind === 'golink');
  if (out.failsafe & 2 && gl) {
    out.rule = 'golink';
    out.text = `GO link to the drive lost for > ${gl.timeout} s: the actuator stops by itself`;
    out.cmp = 'GO link lost → actuator STOP';
  }
  const pick = (list, kinds) => { for (const k of kinds) { const p = list.find((q) => q.kind === k); if (p) return p; } return null; };
  // event pin: the event's own numbers while its toast / caption is on screen (m1)
  const pinT = tl.eventPin ?? EVENT_PIN;
  // (not the start-of-run state proxsim logs at the first frame: that is no change to point at)
  const t0 = tl.t0 != null ? tl.t0 : (tl.meta && tl.meta.t0) || 0;
  if (out.origin && pinT > 0 && out.origin.t > t0 + 0.06 && now - out.origin.t <= pinT + 1e-6 && pick(out.origin.parsed, PRIMARY[cmd] || [])) {
    rs = out.origin.parsed;
    if (now - out.origin.t > 0.026) out.at = out.origin.t;     // label only once the frame moved on
  }
  let main = pick(rs, PRIMARY[cmd] || []);
  const hold = out.at == null ? rs.find((p) => p.kind === 'holdHyst' || p.kind === 'holdClear' || p.kind === 'holdLoad' || p.kind === 'holdSlow') : null;
  const health = rsFrame.find((p) => p.kind === 'health') || rs.find((p) => p.kind === 'health');
  const noEvade = (health && !health.selfEvade) || rs.some((p) => p.kind === 'fallen');
  const fallen = rs.find((p) => p.kind === 'fallen');
  // a worker who cannot self-evade: the fallen rule (r < 1.5 x S_p) is itself a STOP rule, so it
  // explains the STOP, not the hysteresis latch (M1)
  if (cmd === 2 && fallen && (!main || main.kind !== 'stop' || main.atSlow)) main = fallen;
  // a STOP that is held (hysteresis, hanging load, after a fail-safe) is explained by its hold, even
  // when an at-cruise rule is listed too: the hold is why the machine is still stopped
  if (!(cmd === 2 && main && main.kind === 'fallen') && (cmd === 2 && hold && hold.kind !== 'holdSlow' || (cmd === 2 && !main && rs[0] && rs[0].kind === 'slowzone'))) {
    // STOP is held although the instantaneous rule alone would not stop (hysteresis, hanging load,
    // after a fail-safe): say so, with the hold's own numbers
    out.hold = true;
    out.rule = hold ? hold.kind : 'hold';
    // numbers: the range now and S_p at the current speed (what the resume test compares)
    const nowR = rs.find((p) => p.kind === 'stop' && p.atSlow) || rs.find((p) => p.kind === 'slowzone' || p.kind === 'stop');
    out.range = v.rUsed != null ? v.rUsed : nowR ? nowR.r : null; out.sp = v.Sp; out.spLabel = 'S_p (now)';
    if (hold && hold.kind === 'holdHyst') {
      const vSlow = (v.spec && v.spec.v_slow) || 0;
      if (noEvade) {
        // proxsim writes "S_p+1" but for a worker who cannot self-evade the threshold is the watch
        // radius (safety.py: max(watch_radius - HYST_DIST, S_p) + HYST_DIST): name it so
        out.range = hold.r; out.sp = v.Sp; out.limit = hold.limit; out.limitLabel = 'watch radius';
        const [a, b] = fmtPair(hold.r, hold.limit);
        out.cmp = `${a} m < watch radius ${b} m → hold STOP`;
        out.text = 'Holding STOP: a worker who cannot get out of the way latches the STOP inside the watch radius';
        out.ghost = { r: hold.limit, label: `watch radius ${hold.limit.toFixed(1)} m` };
      } else {
        // the resume test uses S_p at the resume (SLOW) speed + margin, not the ring at 0 km/h
        const vRes = Math.max(v.v || 0, vSlow);
        out.range = hold.r; out.sp = hold.sp; out.limit = hold.limit; out.spLabel = `S_p at ${kmh(vRes)}`; out.limitLabel = `S_p + ${hold.margin} m`;
        const [a, b] = fmtPair(hold.r, hold.limit);
        out.cmp = `${a} m ≤ S_p + ${hold.margin} m = ${b} m → hold STOP`;
        out.text = `Holding STOP (hysteresis): it moves again at ${kmh(vRes)} only when the range exceeds S_p at that speed + ${hold.margin} m`;
        if (Math.abs(hold.limit - (v.Sp + hold.margin)) > GHOST_MIN) out.ghost = { r: hold.limit, label: `S_p at ${kmh(vRes)} + ${hold.margin} m = ${hold.limit.toFixed(1)} m` };
      }
    } else if (hold && hold.kind === 'holdClear') {
      out.cmp = `clear for ${hold.clear.toFixed(1)} of ${hold.need} s → hold STOP`;
      out.text = `Holding STOP${fsOrigin ? ` since the fail-safe at ${out.origin.t.toFixed(2)} s` : ''}: it moves again only after ${hold.need} s clear (range above S_p + margin)`;
    } else if (hold && hold.kind === 'holdLoad') {
      out.cmp = `holding STOP: load settles in ${hold.settle.toFixed(1)} s`;
      out.text = `Holding STOP: the hanging load is still swinging, it settles in ${hold.settle.toFixed(1)} s`;
    } else {
      out.cmp = 'holding STOP';
      out.text = `Holding STOP${fsOrigin ? ` since the fail-safe at ${out.origin.t.toFixed(2)} s` : ''}` + (nowR ? `; now: range ${nowR.r.toFixed(1)} m` : '');
    }
    return out;
  }
  if (!main) {
    if (hold && hold.kind === 'holdSlow') { out.hold = true; out.rule = 'holdSlow'; out.cmp = `holding SLOW: GO conditions ${hold.clear.toFixed(1)} of ${hold.need} s`; out.text = `Holding SLOW until the GO conditions hold for ${hold.need} s`; }
    else if (!out.text) out.text = rs.length ? humanReason(rs[0].raw) : '';
    return out;
  }
  out.rule = main.kind;
  out.spLabel = 'S_p (decision)';
  const vs = v.spec && v.spec.v_slow;
  const slowF = tl.meta.params?.SLOW_FACTOR ?? 1.5;
  const otherSpeed = (vr) => vr != null && Math.abs(vr - (v.v || 0)) > 0.3;
  switch (main.kind) {
    case 'stop': {
      out.range = main.r; out.sp = main.sp; out.limit = main.sp; out.limitLabel = 'S_p';
      out.spNote = `at ${kmh(main.v)}`;
      const [a, b] = fmtPair(main.r, main.sp);
      if (cmd === 2) {
        out.cmp = `${a} m < S_p ${b} m → STOP`;
        out.text = `The armband is inside the protective distance S_p (S_m ${main.parts.S_m} + S_h ${main.parts.S_h} + C ${main.parts.C} + Z ${main.parts.Z} m)`;
      } else {
        out.cmp = `at ${kmh(main.v)}: ${a} m < S_p ${b} m → SLOW`;
        out.text = `At full speed the machine would need S_p ${main.sp.toFixed(1)} m: it drives at SLOW speed${vs ? ` (${kmh(vs)})` : ''} instead`;
      }
      if (otherSpeed(main.v) && Math.abs(main.sp - v.Sp) > GHOST_MIN) out.ghost = { r: main.sp, label: `S_p at ${kmh(main.v)}: ${main.sp.toFixed(1)} m` };
      break;
    }
    case 'fallen': {
      out.range = main.r; out.sp = main.sp; out.limit = main.limit; out.limitLabel = `${main.factor} × S_p`;
      out.spNote = `fallen: STOP inside ${main.factor} × S_p = ${main.limit.toFixed(1)} m`;
      const [a, b] = fmtPair(main.r, main.limit);
      out.cmp = `${a} m < ${main.factor} × S_p = ${b} m → STOP`;
      out.text = 'A fallen worker cannot get out of the way: the machine stops inside the wider zone and holds';
      if (Math.abs(main.limit - v.Sp * slowF) > GHOST_MIN) out.ghost = { r: main.limit, label: `fallen worker: ${main.factor} × S_p = ${main.limit.toFixed(1)} m` };
      break;
    }
    case 'slowzone': {
      out.range = main.r; out.sp = main.sp; out.limit = main.limit; out.limitLabel = `${main.factor} × S_p`;
      out.spNote = `slow zone ${main.factor} × S_p = ${main.limit.toFixed(1)} m`;
      const [a, b] = fmtPair(main.r, main.limit);
      out.cmp = `${a} m < ${main.factor} × S_p = ${b} m → ${out.cmdText}`;
      out.text = cmd === 1 ? 'The armband is inside the slow-down zone' : 'Inside the wider zone';
      if (otherSpeed(main.v) && Math.abs(main.limit - v.Sp * slowF) > GHOST_MIN) {
        out.ghost = { r: main.limit, label: `${main.factor} × S_p at ${kmh(main.v)}: ${main.limit.toFixed(1)} m` };
        if (cmd === 1) out.text = `The slow-down zone is checked at full speed (${kmh(main.v)}): the armband is inside it`;
      }
      break;
    }
    case 'ttc': {
      // the rule compares time, not distance: the S_p slot shows the time limit instead
      out.alt = { label: 'TTC limit', value: main.ttcLim.toFixed(1), unit: 's' };
      out.cmp = `TTC ${main.ttc.toFixed(2)} s < ${main.ttcLim} s → ${out.cmdText}`;
      out.text = cmd === 2 ? 'Time to contact is shorter than the time the machine needs to stop' : 'Time to contact is short: slow down early';
      break;
    }
    case 'reach': {
      out.alt = { label: 'Reach time', value: main.tau.toFixed(1), unit: 's' };
      out.cmp = `worker could reach the stopping path in ${main.tau.toFixed(1)} s → ${out.cmdText}`;
      out.text = 'The worker\'s reachable area overlaps the path the machine needs to stop';
      break;
    }
    case 'go': {
      out.range = main.r; out.sp = v.Sp; out.limit = v.Sp * main.factor; out.limitLabel = `${main.factor} × S_p`; out.spLabel = 'S_p (now)';
      out.spNote = `at ${kmh(main.v)}`;
      out.cmp = `${main.r.toFixed(1)} m ≥ ${main.factor} × S_p → GO`;
      out.text = 'Closest armband is outside the slow-down zone';
      break;
    }
    case 'goNone': out.range = null; out.spLabel = 'S_p (no worker)'; out.text = 'No armband near this machine'; out.cmp = 'nobody near → GO'; break;
    case 'goUnheard': out.range = null; out.spLabel = 'S_p (no worker)'; out.text = `${main.worker} not heard yet (beyond ${main.beyond} m)`; out.cmp = 'nobody heard → GO'; break;
    case 'resume': out.spLabel = 'S_p (now)'; out.text = `Clear for ${main.clear.toFixed(2)} s (range > S_p + ${main.margin} m): resume`; out.cmp = 'clear → GO'; break;
    default: out.text = humanReason(main.raw);
  }
  // the health envelope widens S_p; the card shows how much (ring vs healthy), so no second
  // factor here (M3: k_total is a different ratio than the ring growth)
  if (noEvade && main.kind !== 'fallen') out.text += ' · worker cannot self-evade';
  else if (health && cmd >= 1 && main.kind !== 'fallen' && main.kind === 'stop') out.text += ' · S_p includes the worker\'s health margin';
  if (out.at != null) {
    const ts = `${out.at.toFixed(2)} s`;
    out.rangeLabel = `Range at ${ts}`;
    if (out.spLabel === 'S_p (decision)') out.spLabel = `S_p at ${ts}`;
  }
  if (gl) out.text = `GO link to the drive lost: the actuator stops by itself. ${out.text}`;
  // construction crews: name the worker's job (meta.workers[j].role)
  const role = workerRole(tl.meta, main.worker);
  if (role) { out.worker = main.worker; out.role = role; out.text += ` · ${main.worker}, ${role}`; }
  return out;
}

/** role text of worker id (construction crews: meta.workers[j].role), or '' */
export function workerRole(meta, id) {
  if (!meta || !id) return '';
  const w = (meta.workers || []).find((q) => q.id === id);
  return (w && w.role) || '';
}

/** the first parsed rule of an event row [t, vehicle, cmd, reason, idx] (for captions) */
export function eventRule(ev) {
  if (!ev) return null;
  const ps = parseReasonList(String(ev[3] || '').split('; '));
  return ps.find((p) => p.kind === 'stop' || p.kind === 'fallen' || p.kind === 'slowzone') || ps[0] || null;
}
