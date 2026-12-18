/* safeflow-live.js - SafeFlow live data adapter for any dashboard (no dependencies, one file).
 *
 * Reads the SafeFlow hub (armband-system/hub/hub.py): GET /api/state once, then the SSE stream
 * GET /api/stream, and turns it into one "site snapshot" a UI can draw (contract: judge-view/README.md):
 * counts, workers with a simple status, needs-you list, alerts, site heat and a heat-map grid.
 *
 * The real bands are mixed into a simulated crew (default 50 on site), so a site view always looks full;
 * every real band takes a fixed worker slot (default arm-fab0 = Worker 26 in the crane yard).
 *
 *   <script src="safeflow-live.js"></script>
 *   <script>
 *     const live = SafeFlowLive.start({ hub: "http://127.0.0.1:8081" });  // "" = same origin (served by the hub)
 *     live.onSnapshot(snap => render(snap));          // ~2 times a second, and at once on any change
 *     live.onEvent(ev => toast(ev.text));             // fall, help, needs a break, vibrate, ...
 *     live.cmd("arm-fab0", { cmd: "fall", action: "test" });
 *   </script>
 *
 * Query overrides on the page URL: ?hub=http://ip:8081  ?crew=50  ?sim=0 (real bands only)  ?live=0 (sim only)
 */
(function (root) {
  "use strict";

  // Site zones in site coordinates (0..1, x to the right, y down), named as on the site-lead design.
  const ZONES = [
    { id: "excavation", name: "Excavation", x: 0.16, y: 0.30, r: 0.10 },
    { id: "tower", name: "Tower B slab", x: 0.45, y: 0.30, r: 0.12 },
    { id: "crane", name: "Crane yard", x: 0.68, y: 0.58, r: 0.11 },
    { id: "pump", name: "Pump area", x: 0.30, y: 0.66, r: 0.09 },
    { id: "shed", name: "Rest shed", x: 0.52, y: 0.86, r: 0.07 },
  ];
  const MACHINES = [
    { id: "EX-03", name: "Excavator", kind: "excavator", zone: "excavation" },
    { id: "TC-01", name: "Tower crane", kind: "crane", zone: "crane" },
    { id: "CP-02", name: "Concrete pump", kind: "pump", zone: "pump" },
  ];
  const STATUS = ["ok", "close_call", "break", "fell"];  // display rank, worst last
  const STATUS_TEXT = { ok: "OK", break: "Needs a break", fell: "Fell down", close_call: "Close call" };
  const HI_LIMIT_C = 32;  // heat index "extreme caution" (NWS 32-41 C): the site heat badge turns "Above the limit"

  // ---- small helpers -------------------------------------------------------------------------
  const clamp = (v, a, b) => Math.max(a, Math.min(b, v));
  const num = (v) => (typeof v === "number" && isFinite(v) ? v : null);
  function rng(seed) {  // mulberry32: the simulated crew is the same on every screen
    return function () {
      seed |= 0; seed = (seed + 0x6d2b79f5) | 0;
      let t = Math.imul(seed ^ (seed >>> 15), 1 | seed);
      t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
      return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
    };
  }
  function heatIndexC(t, rh) {  // NWS Rothfusz, Celsius in / out; below 27 C the plain air temperature
    if (t == null || rh == null || t < 27) return t;
    const f = t * 9 / 5 + 32;
    const hi = -42.379 + 2.04901523 * f + 10.14333127 * rh - 0.22475541 * f * rh - 6.83783e-3 * f * f
      - 5.481717e-2 * rh * rh + 1.22874e-3 * f * f * rh + 8.5282e-4 * f * rh * rh - 1.99e-6 * f * f * rh * rh;
    return (hi - 32) * 5 / 9;
  }
  function params() {
    const p = new URLSearchParams(root.location ? root.location.search : "");
    const o = {};
    if (p.has("hub")) o.hub = p.get("hub");
    if (p.has("crew")) o.crew = parseInt(p.get("crew"), 10);
    if (p.get("sim") === "0") o.sim = false;
    if (p.get("live") === "0") o.live = false;
    return o;
  }

  // ---- band message -> worker status -------------------------------------------------------
  /** Status for one real band from its last telemetry (+ fall/help events seen since). */
  function bandStatus(tel, fallHelp) {
    if (!tel) return { status: "ok", reason: "no data yet" };
    const fs = tel.fall_st;
    if (fallHelp || fs === "help") return { status: "fell", reason: "Fall: no answer, help sent" };
    if (fs === "countdown") return { status: "fell", reason: "Fall detected, " + (tel.fall_left_s ?? "") + " s to cancel" };
    if (fs === "check") return { status: "close_call", reason: "Hard knock, checking for a fall" };
    const r = tel.risk || "ok";
    // as the team's site lead: caution stays OK (the band warns the worker); warning / danger = needs a break
    if (r === "warning" || r === "danger") {
      const why = (tel.why || []).map(whyText).join(", ") || "heat strain";
      return { status: "break", reason: (r === "danger" ? "Stop work now: " : "") + why, urgent: r === "danger" };
    }
    if (r === "caution") return { status: "ok", reason: "caution: " + ((tel.why || []).map(whyText).join(", ") || "heat strain rising") };
    return { status: "ok", reason: "no heat-strain signs" };
  }
  function whyText(w) {
    return ({ psi: "heat strain is high", core: "core temp is high", hr: "heart rate is high", skin: "skin is hot",
      wbgt: "WBGT over the limit", hi: "heat index over the limit", sun: "too long in the sun" })[w] || w;
  }
  const EVENT_TEXT = {
    fall: "Fall detected", help: "Fell down: no answer, help needed", help_clear: "Help cleared",
    fall_cancel: "Fall cancelled (I'm OK)", alarm_ack: "Alert acknowledged on the band",
    vibrate: "Band buzzed", sun_break: "Sun break started", sun_reset: "Back in the shade",
    removed: "Band taken off", worn: "Band back on", demo: "Demo mode",
  };

  // ---- simulated crew ------------------------------------------------------------------------
  function makeCrew(n, liveNums, seed) {
    const r = rng(seed);
    const crew = [];
    const weights = [0.24, 0.30, 0.22, 0.18, 0.06];  // share of the crew per zone
    let num = 0;
    for (let i = 0; crew.length < n; i++) {
      num++;
      if (liveNums.has(num)) continue;
      let u = r(), z = 0;
      while (z < weights.length - 1 && u > weights[z]) { u -= weights[z]; z++; }
      const zone = ZONES[z];
      const a = r() * Math.PI * 2, d = Math.sqrt(r()) * zone.r;
      crew.push({ num, zone: zone.id, hx: zone.x + Math.cos(a) * d, hy: zone.y + Math.sin(a) * d * 0.8,
        ph: r() * 100, sp: 0.15 + r() * 0.35, base: 0.15 + r() * 0.25, breakAt: -1 });
    }
    return crew;
  }

  // ---- heat map ----------------------------------------------------------------------------------
  /** Heat-map grid (cols x rows over the site, 0..1): site heat everywhere + a hot spot per strained worker. */
  function heatGrid(workers, site, cols, rows) {
    cols = cols || 48; rows = rows || 32;
    const cells = new Float32Array(cols * rows);
    const hi = num(site.hi_c) ?? num(site.air_c) ?? 30;
    const base = clamp((hi - 26) / 18, 0, 1) * 0.35;   // 26 C = nothing, 44 C = a warm site everywhere
    cells.fill(base);
    for (const w of workers) {
      const amp = w.status === "fell" ? 1 : w.status === "break" ? (w.urgent ? 0.95 : 0.75)
        : w.status === "close_call" ? 0.45 : 0.05 + 0.15 * clamp(((num(w.skin) ?? 34) - 33) / 4, 0, 1);
      const rad = w.status === "ok" ? 0.03 : 0.07;
      const cx = w.x * cols, cy = w.y * rows, rr = rad * cols;
      const x0 = Math.max(0, Math.floor(cx - 3 * rr)), x1 = Math.min(cols - 1, Math.ceil(cx + 3 * rr));
      const y0 = Math.max(0, Math.floor(cy - 3 * rr)), y1 = Math.min(rows - 1, Math.ceil(cy + 3 * rr));
      for (let y = y0; y <= y1; y++) for (let x = x0; x <= x1; x++) {
        const d2 = ((x + 0.5 - cx) ** 2 + (y + 0.5 - cy) ** 2) / (rr * rr);
        const i = y * cols + x;
        cells[i] = Math.min(1, cells[i] + amp * Math.exp(-d2 / 2));
      }
    }
    let max = 0;
    for (const v of cells) if (v > max) max = v;
    return { cols, rows, cells, max, base };
  }
  /** Paint a heat grid on a 2D canvas: into the box (x, y, w, h), or with opt.matrix = [a, b, c, d, e, f]
   *  (canvas pixels per grid cell, as ctx.setTransform) for a tilted / isometric site. */
  function drawHeat(ctx, heat, w, h, opt) {
    opt = opt || {};
    const off = document.createElement("canvas");
    off.width = heat.cols; off.height = heat.rows;
    const o = off.getContext("2d"), img = o.createImageData(heat.cols, heat.rows);
    for (let i = 0; i < heat.cells.length; i++) {
      const v = heat.cells[i];
      // transparent -> amber -> red
      const r = 255, g = Math.round(200 - 160 * v), b = Math.round(60 - 50 * v);
      img.data[i * 4] = r; img.data[i * 4 + 1] = g; img.data[i * 4 + 2] = b;
      img.data[i * 4 + 3] = Math.round(clamp((v - 0.08) / 0.92, 0, 1) * (opt.alpha ?? 200));
    }
    o.putImageData(img, 0, 0);
    ctx.save();
    ctx.imageSmoothingEnabled = true;
    ctx.globalCompositeOperation = opt.blend || "screen";
    if (opt.matrix) { ctx.setTransform.apply(ctx, opt.matrix); ctx.drawImage(off, 0, 0); }
    else ctx.drawImage(off, opt.x || 0, opt.y || 0, w, h);
    ctx.restore();
  }

  // ---- the live feed -------------------------------------------------------------------------
  function start(options) {
    const o = Object.assign({
      hub: "",                       // "" = same origin; else http://127.0.0.1:8081 (the hub needs --cors then)
      crew: 50,                      // people on site, real bands included
      sim: true,                     // fill the site with simulated workers
      live: true,                    // read the hub
      seed: 7,
      liveSlots: { "arm-fab0": { num: 26, zone: "crane" } },  // real band -> worker number + zone
      heat: { cols: 48, rows: 32 },
      tickMs: 500,
      liveMotion: false,  // optional, display-only channel for the Live band page
    }, options || {}, params());
    const hub = (o.hub || "").replace(/\/+$/, "");
    const snapCbs = [], evCbs = [];
    const bands = {};               // dev -> {tel, status, lastRx, fallHelp, slot}
    const alerts = [];              // newest first
    let connected = false, es = null, stopped = false, lastSnap = null;
    const t0 = Date.now();

    const usedNums = new Set(Object.values(o.liveSlots).map((s) => s.num));
    const crew = o.sim ? makeCrew(Math.max(0, o.crew - (o.live ? Object.keys(o.liveSlots).length : 0)), o.live ? usedNums : new Set(), o.seed) : [];

    function slotFor(dev) {
      if (!o.liveSlots[dev]) {
        // an unknown real band takes over the last simulated worker (number, zone, place), so the
        // head count stays o.crew; with no simulated worker left: the next free number in the tower zone
        const c = crew.pop();
        if (c) o.liveSlots[dev] = { num: c.num, zone: c.zone, x: c.hx, y: c.hy };
        else {
          const taken = new Set(Object.values(o.liveSlots).map((v) => v.num));
          let n = 1;
          while (taken.has(n)) n++;
          o.liveSlots[dev] = { num: n, zone: "tower", x: 0.38 + (n % 6) * 0.03, y: 0.27 + (Math.floor(n / 6) % 3) * 0.04 };
        }
      }
      return o.liveSlots[dev];
    }
    function band(dev) { return bands[dev] || (bands[dev] = { tel: null, status: null, lastRx: 0, fallHelp: false }); }
    function pushAlert(worker, text, status, ts) {
      alerts.unshift({ t: ts || Date.now(), worker, text, status });
      if (alerts.length > 60) alerts.length = 60;
    }

    function onMsg(m) {
      if (!m || !m.dev || m.role === "robot") return;
      if (m.type === "motion") {
        const b = bands[m.dev];
        if (!o.liveMotion || !b?.tel || !Number.isInteger(m.base_seq) || m.base_seq !== b.tel.seq ||
            !Number.isInteger(m.seq) || (b.motion && m.seq <= b.motion.seq)) return;
        // Measure delivery cadence at the browser. Keep the window across full
        // reports, but start over after a gap. Never advance the health clock.
        const now = Date.now();
        if (!b.arrivals || now - b.motionRx >= 850 || now < b.motionRx) b.arrivals = [];
        b.arrivals.push(now);
        if (b.arrivals.length > 9) b.arrivals.shift();
        b.motion = m;
        b.motionRx = now;
        if (m.vitals && !b.tel.demo && typeof m.vitals.hr_ok === "boolean") {
          b.vitals = { hr: num(m.vitals.hr), hr_ok: m.vitals.hr_ok,
            hr_q: num(m.vitals.hr_q), skin: num(m.vitals.skin) };
          b.vitalsRx = now;
        }
        tick();
      } else if (m.type === "telemetry" && m.role !== "robot") {
        const b = band(m.dev);
        const prev = b.tel ? bandStatus(b.tel, b.fallHelp).status : "ok";
        b.tel = m; b.lastRx = Date.now(); b.motion = b.vitals = null;
        if (!b.route) routes();
        if (m.fall_st && m.fall_st !== "help" && m.fall_st !== "countdown") b.fallHelp = false;
        const now = bandStatus(m, b.fallHelp);
        if (now.status !== prev) {
          const s = slotFor(m.dev);
          pushAlert("Worker " + s.num, STATUS_TEXT[now.status] + (now.status === "ok" ? " again" : ""), now.status, m.ts);
          emit({ kind: "status", dev: m.dev, worker: "Worker " + s.num, status: now.status, text: now.reason });
        }
        tick();
      } else if (m.type === "status") {
        const b = band(m.dev);
        b.status = m;
        // the last full status (fw, io, uptime): kept when the MQTT Last Will {online:false} replaces b.status
        if (m.fw != null || m.io || m.sensors) { b.info = m; b.infoRx = Date.now(); }
      } else if (m.type === "event") {
        if (m.dev === "hub") return;   // the hub's own decisions (dispatch, fall_help alert ...): not a band, takes no worker slot
        const b = band(m.dev), s = slotFor(m.dev);
        if (m.ev === "help") b.fallHelp = true;
        if (m.ev === "help_clear" || m.ev === "fall_cancel") b.fallHelp = false;
        // every band event as it came (also the ones with no alert text: boot, calib, rest_start, scn ...)
        emit({ kind: "band_event", ev: m.ev, dev: m.dev, worker: "Worker " + s.num, detail: m.detail ?? null, raw: m, t: Date.now() });
        let text = EVENT_TEXT[m.ev];
        if (m.ev === "risk_change") text = "Risk " + (m.prev || "?") + " to " + m.risk;
        if (m.ev === "vibrate") text = "Band buzzed: " + (m.detail || "");
        if (!text) return;
        const st = m.ev === "help" || m.ev === "fall" ? "fell" : m.ev === "risk_change" && m.risk !== "ok" ? "break" : "ok";
        pushAlert("Worker " + s.num, text, st, m.ts);
        emit({ kind: "event", ev: m.ev, dev: m.dev, worker: "Worker " + s.num, text, detail: m.detail, raw: m });
        tick();
      } else if (m.type === "cmd") {
        emit({ kind: "cmd", dev: m.dev, cmd: m.cmd, sent: m.sent, raw: m });
      }
    }
    function emit(ev) { for (const f of evCbs) try { f(ev); } catch (e) { console.error(e); } }

    // ---- simulated crew motion and the odd break, so the site never looks frozen
    function simWorker(c, tSec) {
      const zone = ZONES.find((z) => z.id === c.zone);
      const x = clamp(c.hx + Math.sin(tSec * c.sp * 0.3 + c.ph) * 0.02, 0.02, 0.98);
      const y = clamp(c.hy + Math.cos(tSec * c.sp * 0.23 + c.ph * 1.7) * 0.015, 0.02, 0.98);
      // one simulated worker at a time takes a 40 s "needs a break" spell every ~3 minutes
      const spell = Math.floor(tSec / 180), inSpell = tSec % 180 < 40;
      const pick = crew.length ? crew[(spell * 7 + 3) % crew.length].num : -1;
      const brk = inSpell && c.num === pick && c.zone !== "shed";
      return { id: "sim-" + c.num, num: c.num, label: "Worker " + c.num, live: false, dev: null,
        status: brk ? "break" : "ok", reason: brk ? "heat strain is high" : "no heat-strain signs", urgent: false,
        risk: brk ? "warning" : "ok", why: brk ? ["psi"] : [], zone: c.zone, zoneName: zone.name, x, y,
        hr: Math.round(88 + 30 * c.base + (brk ? 38 : 0) + 6 * Math.sin(tSec / 9 + c.ph)),
        core: +(37.2 + c.base + (brk ? 0.9 : 0)).toFixed(1), skin: +(34.2 + c.base * 2 + (brk ? 1.2 : 0)).toFixed(1),
        psi: brk ? 6.8 : +(2 + c.base * 6).toFixed(1), act_lvl: "moderate", task: "walking",
        fall_st: "none", fall_left_s: null, online: true, seen_s: 0 };
    }
    function liveWorker(dev, b) {
      const s = slotFor(dev), zone = ZONES.find((z) => z.id === s.zone) || ZONES[1];
      // Only display fields may come from the transient stream. It cannot change
      // persisted telemetry, create an alert, or keep a disconnected band live.
      const m = b.motion && Date.now() - b.motionRx < 850 ? b.motion : null;
      const arrivals = b.arrivals || [];
      const motionGap = Date.now() - b.motionRx < 850 && arrivals.length >= 5
        ? (b.motionRx - arrivals[0]) / (arrivals.length - 1) : null;
      const vitals = b.vitals && Date.now() - b.vitalsRx < 1250 ? b.vitals : null;
      const tel = m ? { ...b.tel, acc: m.acc, tilt: m.tilt, pose: m.pose, state: m.state,
        pos_moving: "pos_moving" in m ? m.pos_moving : b.tel.pos_moving,
        task: m.task, arm_motion: m.arm_motion, work_task: m.work_task,
        fall_src: m.fall_src, fall_st: m.fall_st, fall_left_s: m.fall_left_s } : b.tel || {};
      const body = o.liveMotion && tel.state === "removed" && !tel.demo ? {hr:null, hr_ok:false, hr_q:null, skin:null} : vitals || tel;
      const st = bandStatus(tel, b.fallHelp);
      const seen = b.lastRx ? (Date.now() - b.lastRx) / 1000 : null;
      return { telemetry_seq: b.tel?.seq, motion_seq: m?.seq,
        motion_seen_s: m ? (Date.now() - b.motionRx) / 1000 : null,
        motion_gap_ms: motionGap, motion_rx: b.motionRx,
        vitals_seen_s: vitals ? (Date.now() - b.vitalsRx) / 1000 : null,
        id: dev, num: s.num, label: "Worker " + s.num, live: true, dev,
        status: st.status, reason: st.reason, urgent: !!st.urgent, risk: tel.risk || "ok", why: tel.why || [],
        zone: zone.id, zoneName: zone.name, x: s.x ?? zone.x, y: s.y ?? zone.y,
        hr: num(body.hr), core: num(tel.core), skin: num(body.skin), psi: num(tel.psi), amb: num(tel.amb), rh: num(tel.rh),
        hi: num(tel.hi), light: num(tel.light), sun: tel.sun ?? null, sun_min: num(tel.sun_min),
        act_lvl: tel.act_lvl || null, task: tel.task || null, acc: tel.acc || null, state: tel.state || null,
        arm_motion: tel.arm_motion, fall_src: tel.fall_src,
        fall_st: tel.fall_st || "none", fall_left_s: num(tel.fall_left_s), demo: tel.demo || null,
        sensors: tel.sensors || (b.status && b.status.sensors) || {}, online: seen != null && seen < 10, seen_s: seen,
        // WBGT as the band reports it (an estimate; null with wbgt_src "none" = not measured, e.g. no globe sensor),
        // and simulated = a hub --sim device (its status says sim:true), not a real band
        wbgt: num(tel.wbgt), wbgt_src: tel.wbgt_src || null, wbgt_lim: num(tel.wbgt_lim), globe: num(tel.globe),
        simulated: !!(b.status && b.status.sim),
        // the band's parts (live band view): PPG quality, sensor check flags, activity in g, sun limit, posture
        // (pose / tilt, null until the firmware sends them), Wi-Fi rssi (null = none, e.g. USB only), and from
        // its last status: fw, io (vib / buzzer / button / oled fitted), uptime, calib; link = the hub's route
        // ("serial:COMx" = USB, "mqtt:..." = Wi-Fi, "sim:..."). The band's ip is never copied here.
        hr_q: num(body.hr_q), hr_ok: typeof body.hr_ok === "boolean" ? body.hr_ok : null,
        check: Array.isArray(tel.check) ? tel.check : null, act: num(tel.act), sun_lim: num(tel.sun_lim),
        pose: typeof tel.pose === "string" ? tel.pose : null, tilt: num(tel.tilt), bat_v: num(tel.bat_v),
        // site task from the band's rules (hammer / carry; null = neither or not sent; ALGORITHMS.md section 18)
        pos_moving: typeof tel.pos_moving === "boolean" ? tel.pos_moving : null,
        work_task: typeof tel.work_task === "string" ? tel.work_task : null,
        rssi: "rssi" in tel ? num(tel.rssi) : b.info ? num(b.info.rssi) : null,
        io: (b.info && b.info.io) || null, fw: (b.info && b.info.fw) || null,
        uptime_s: b.info && num(b.info.uptime_s) != null
          ? b.info.uptime_s + (seen != null && seen < 10 && b.infoRx ? (Date.now() - b.infoRx) / 1000 : 0) : null,
        calib: b.info && b.info.calib != null ? b.info.calib : null, link: b.route || null,
        status_seen_s: b.infoRx ? (Date.now() - b.infoRx) / 1000 : null };
    }

    function snapshot() {
      const tSec = (Date.now() - t0) / 1000;
      const workers = [];
      for (const dev of Object.keys(bands)) if (bands[dev].tel) workers.push(liveWorker(dev, bands[dev]));
      for (const c of crew) workers.push(simWorker(c, tSec));
      workers.sort((a, b) => a.num - b.num);
      const counts = { on_site: workers.length, ok: 0, break: 0, fell: 0, close_call: 0 };
      for (const w of workers) counts[w.status]++;
      // site heat: the real bands' air sensor when there is one, else a hot-afternoon simulation
      const real = workers.filter((w) => w.live && w.online && w.amb != null);
      let air, rh;
      if (real.length) { air = real.reduce((s, w) => s + w.amb, 0) / real.length; rh = real.reduce((s, w) => s + (w.rh ?? 60), 0) / real.length; }
      else { air = 32.2 + 0.6 * Math.sin(tSec / 300); rh = 58; }
      const hi = real.length && real[0].hi != null ? real[0].hi : heatIndexC(air, rh);
      const site = { air_c: +air.toFixed(1), rh: Math.round(rh), hi_c: +hi.toFixed(1), limit_c: HI_LIMIT_C,
        above_limit: hi >= HI_LIMIT_C, source: real.length ? "band" : "simulated" };
      const rank = (w) => STATUS.indexOf(w.status) * 10 + (w.urgent ? 5 : 0) + (w.live ? 1 : 0);
      const needs = workers.filter((w) => w.status !== "ok").sort((a, b) => rank(b) - rank(a));
      const liveCount = workers.filter((w) => w.live).length;
      const snap = {
        ts: Date.now(),
        source: liveCount && crew.length ? "mixed" : liveCount ? "live" : "sim",
        hub: { url: hub || (root.location ? root.location.origin : ""), connected, bands: liveCount },
        site, counts, workers, needs_you: needs,
        headline: needs.length ? needs[0].label + " " + STATUS_TEXT[needs[0].status].toLowerCase()
          + (needs[0].status === "break" ? " now" : "") + " · " + counts.ok + " others OK" : "All " + counts.ok + " OK",
        machines: MACHINES.map((m) => Object.assign({ status: "running" }, m)),
        alerts: alerts.slice(0, 20), zones: ZONES,
        heat: o.heat === false ? null : heatGrid(workers, site, o.heat.cols, o.heat.rows),
      };
      lastSnap = snap;
      return snap;
    }
    let pending = false;
    function tick() {
      if (pending) return;
      pending = true;
      const publish = () => {
        pending = false;
        if (stopped) return;
        const s = snapshot();
        for (const f of snapCbs) try { f(s); } catch (e) { console.error(e); }
      };
      if (o.liveMotion) queueMicrotask(publish);
      else setTimeout(publish, 30);
    }

    // ---- hub connection
    async function seed() {
      const started = Date.now();
      try {
        const r = await fetch(hub + "/api/state", { cache: "no-store" });
        const st = await r.json();
        for (const [dev, d] of Object.entries(st.devices || {})) {
          if (d.role === "robot") continue;
          const b = band(dev);
          if (d.telemetry && (!b.tel || b.lastRx < started)) {
            b.tel = d.telemetry; b.lastRx = Date.now() - (d.age_ms || 0); b.motion = b.vitals = null;
          }
          if (d.status) b.status = d.status;
          if (d.status && (d.status.fw != null || d.status.io || d.status.sensors) && !b.info) {
            b.info = d.status;
            // when it came: its own epoch time if synced, else about the device's last message
            const ts = d.status.tsync && num(d.status.ts) && d.status.ts <= Date.now() ? d.status.ts : null;
            b.infoRx = ts || Date.now() - (d.age_ms || 0);
          }
          if (d.route) b.route = d.route;
        }
      } catch (e) { /* hub not up yet: the stream retries */ }
    }
    // the hub's route to a band seen after the first /api/state (USB or Wi-Fi): one /api/state at most every 15 s
    let routesT = 0;
    function routes() {
      if (Date.now() - routesT < 15000) return;
      routesT = Date.now();
      fetch(hub + "/api/state", { cache: "no-store" }).then((r) => r.json()).then((st) => {
        for (const [dev, d] of Object.entries(st.devices || {})) if (d.route && bands[dev]) bands[dev].route = d.route;
      }).catch(() => {});
    }
    function connect() {
      if (stopped || !o.live || typeof EventSource === "undefined") return;
      es = new EventSource(hub + "/api/stream" + (o.liveMotion ? "?motion=1" : ""));
      es.onopen = () => { connected = true; seed().then(tick); };
      es.onmessage = (e) => { let m; try { m = JSON.parse(e.data); } catch (x) { return; } onMsg(m); };
      es.onerror = () => {
        connected = false;
        for (const b of Object.values(bands)) {
          b.arrivals = []; b.motion = b.vitals = null; b.motionRx = 0;
        }
        tick();
        if (es.readyState === EventSource.CLOSED) setTimeout(connect, 2000);
      };
    }
    connect();
    const timer = setInterval(tick, o.tickMs);
    tick();

    return {
      onSnapshot(f) { snapCbs.push(f); if (lastSnap) f(lastSnap); return this; },
      onEvent(f) { evCbs.push(f); return this; },
      snapshot: () => lastSnap || snapshot(),
      /** POST /api/cmd: {cmd:"vibrate",pattern:"test"} | {cmd:"fall",action:"test"|"cancel"} |
       *  {cmd:"demo",on:true,ttl_s:900} | {cmd:"scn",name:"fever"|"dehydrated"|"heatstroke"|"clear"} */
      async cmd(dev, body) {
        const r = await fetch(hub + "/api/cmd", { method: "POST", headers: { "Content-Type": "application/json" },
          body: JSON.stringify(Object.assign({ dev }, body)) });
        return r.json();
      },
      stop() { stopped = true; clearInterval(timer); if (es) es.close(); },
      get connected() { return connected; },
    };
  }

  root.SafeFlowLive = { start, heatGrid, drawHeat, bandStatus, heatIndexC, ZONES, MACHINES, STATUS_TEXT, HI_LIMIT_C };
})(typeof window !== "undefined" ? window : globalThis);
