// SafeDor dashboard: vanilla JS, no libraries, no CDN. Data: /api/state, /api/history, /api/events,
// live updates from /api/stream (Server-Sent Events). Charts are drawn by hand on <canvas>.
"use strict";
(function () {
  const RISK_LABEL = { ok: "OK", caution: "CAUTION", warning: "WARNING", danger: "DANGER" };
  const WHY_LABEL = { psi: "PSI", core: "core temp", hr: "heart rate", wbgt: "WBGT", hi: "heat index", skin: "skin temp",
                      sun: "time in hot sun" };
  // Hub alerts (docs/HUB.md section 5) and other hub decisions that change /api/state at once.
  const ALERT_LABEL = { target_offline: "Worker armband offline", robot_offline: "Robot offline", env_stale: "Site env stale",
                       cmd_refused: "Robot refuses command", robot_not_arrived: "Robot did not arrive",
                       data_missing: "Worker data missing", fall_help: "Worker may be down (fall)" };
  const STATE_EVENTS = new Set(["target_offline", "robot_offline", "env_stale", "cmd_refused", "robot_not_arrived",
                                "data_missing", "alert_clear", "preempt", "release_held",
                                "dispatch", "release", "manual_dispatch", "manual_stop", "dispatch_adopt",
                                "heat_advisory", "advisory_clear", "fall_help"]);
  const OFFLINE_MS = 10000;   // offline after 10 s of device time without a message
  const MAX_POINTS = 9000;    // per worker in the browser (4 h at 2 s = 7200)
  const GAP_MS = 30000;       // break chart lines across gaps longer than this
  // Fall flow (fall_st) banner text; n = seconds left (counted down locally between messages).
  const FALL_TEXT = { check: (n) => "Fall? checking movement " + n + " s",
                      countdown: (n) => "Fall detected: help in " + n + " s - press the band button to cancel",
                      help: () => "HELP: worker may be down" };
  // Hardware chips: [label, "s" = telemetry/status sensors.* | "io" = status io.*, key, demo.sim field, what it is]
  const HW = [["PPG/HR", "s", "ppg", "hr", "PPG pulse sensor (heart rate)"],
              ["Skin", "s", "skin", "skin", "skin temperature sensor"],
              ["IMU", "s", "imu", null, "accelerometer (activity level, fall)"],
              ["Air", "s", "amb", null, "air temperature / humidity sensor"],
              ["Globe", "s", "globe", null, "black-globe temperature (own WBGT)"],
              ["Light", "s", "light", null, "light sensor (sun exposure: minutes in hot sun)"],
              ["Vibrator", "io", "vib", null, "vibration motor (risk alerts)"],
              ["Buzzer", "io", "buzzer", null, "buzzer (fall countdown, help)"],
              ["Button", "io", "button", null, "user button (cancel a fall alert)"],
              ["OLED", "io", "oled", null, "OLED display (I2C 0x3C)"]];
  const C = { blue: "#1c4fd8", truth: "#6b2fb3", band: "rgba(28,79,216,0.16)", grid: "#e3e7ec", text: "#5a6470",
              warn: "#d9480f", danger: "#c1121f", wbgt: "#b45309", untrusted: "#9aa3ad", sim: "#0e7490" };  // sim = CSS --sim

  const S = {
    devices: {},   // dev -> {role, tel, status, lastT, rxAt, pace, onlineFlag}
    series: {},    // dev -> [{t, hr, ok, simHr, simCore, core, sd, wbgt, lim, thr, tcore}]
    cards: {},     // dev -> worker card elements
    robots: {},    // dev -> robot panel elements
    speed: 1, newestT: null, newestAt: 0,
    state: null, connected: false, windowMin: 0,
    dirty: new Set(), chartsDirty: new Set(),
    feed: [], feedKeys: new Set(), feedDirty: false,
    es: null, lostConnection: false,
  };

  // ---------- helpers ----------------------------------------------------------------------
  const $ = (sel, root) => (root || document).querySelector(sel);
  const esc = (s) => String(s).replace(/[&<>"']/g, (ch) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;", "'": "&#39;" }[ch]));
  const num = (v) => typeof v === "number" && isFinite(v);
  const fx = (v, d) => (num(v) ? v.toFixed(d) : "--");
  function fmtT(t) {
    if (!num(t)) return "--:--:--";
    return new Date(t).toLocaleTimeString("en-GB", { hour12: false });
  }
  function fmtHM(t) {
    const d = new Date(t);
    return String(d.getHours()).padStart(2, "0") + ":" + String(d.getMinutes()).padStart(2, "0");
  }
  function mmss(s) {
    return Math.floor(s / 60) + ":" + String(Math.floor(s % 60)).padStart(2, "0");
  }
  function fmtAge(ms) {
    if (!num(ms)) return "never";
    const s = Math.max(0, ms / 1000);
    if (s < 90) return s.toFixed(0) + " s";
    if (s < 5400) return (s / 60).toFixed(0) + " min";
    return (s / 3600).toFixed(1) + " h";
  }
  function estNow() {
    if (S.newestT == null) return null;
    const sp = S.speed > 0 ? S.speed : 1;
    return S.newestT + (Date.now() - S.newestAt) * sp;
  }
  function touch(t) {
    if (num(t) && (S.newestT == null || t >= S.newestT)) {
      S.newestT = t;
      S.newestAt = Date.now();
    }
  }
  function dev(id) {
    if (!S.devices[id]) S.devices[id] = { role: null, tel: null, status: null, lastT: null, rxAt: null, pace: null, onlineFlag: true };
    return S.devices[id];
  }
  // Device-time ms since we last heard this device: browser receive time x its pace (sim speed, else 1).
  // Per device, so a real-clock board and simulated devices never make each other look offline.
  function devAge(d) {
    if (!d || d.rxAt == null) return null;
    const p = d.pace > 0 ? d.pace : (S.speed > 0 ? S.speed : 1);
    return Math.max(0, (Date.now() - d.rxAt) * p);
  }
  async function getJSON(url) {
    const r = await fetch(url, { cache: "no-store" });
    if (!r.ok) throw new Error(url + " -> " + r.status);
    return r.json();
  }
  async function sendCmd(body) {
    const r = await fetch("/api/cmd", { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(body) });
    let j = {};
    try { j = await r.json(); } catch (e) { /* ignore */ }
    if (!r.ok || !j.ok) throw new Error(j.error || ("HTTP " + r.status));
    return j;
  }
  function psiWord(p) {
    if (!num(p)) return "";
    if (p < 3) return "little or none";
    if (p < 5) return "low";
    if (p < 7) return "moderate";
    if (p < 9) return "high";
    return "very high";
  }

  // ---------- series -----------------------------------------------------------------------
  // Fields from the demo virtual worker: live telemetry demo.sim, or the history column demo_sim ("hr,skin,core").
  function simFields(r) {
    if (r.demo && Array.isArray(r.demo.sim)) return r.demo.sim;
    return typeof r.demo_sim === "string" && r.demo_sim ? r.demo_sim.split(",") : [];
  }
  function toPoint(r) {
    const tr = r._truth || {};
    const pick = (a, b) => (num(a) ? a : (num(b) ? b : null));
    const sim = simFields(r);
    return {
      t: num(r._t) ? r._t : r.t,
      // simHr / simCore: not measured, drawn in the SIM colour, never trusted, left out of the SIM TRUTH errors
      hr: num(r.hr) ? r.hr : null, ok: !!r.hr_ok && !sim.includes("hr"), simHr: sim.includes("hr"),
      simCore: sim.includes("core"),
      core: num(r.core) ? r.core : null, sd: num(r.core_var) ? Math.sqrt(Math.max(0, r.core_var)) : null,
      wbgt: num(r.wbgt) ? r.wbgt : null, lim: num(r.wbgt_lim) ? r.wbgt_lim : null,
      thr: pick(r.truth_hr, tr.hr), tcore: pick(r.truth_core, tr.core),
    };
  }
  function pushPoint(id, p) {
    const arr = S.series[id] || (S.series[id] = []);
    if (!num(p.t)) return;
    if (arr.length && p.t <= arr[arr.length - 1].t) return;
    arr.push(p);
    if (arr.length > MAX_POINTS) arr.splice(0, arr.length - MAX_POINTS);
  }
  async function loadHistory(id) {
    try {
      const j = await getJSON("/api/history?dev=" + encodeURIComponent(id) + "&limit=" + MAX_POINTS);
      const pts = j.rows.map(toPoint).filter((p) => num(p.t));
      const lastT = pts.length ? pts[pts.length - 1].t : -Infinity;
      const live = (S.series[id] || []).filter((p) => p.t > lastT);
      S.series[id] = pts.concat(live).slice(-MAX_POINTS);
      S.chartsDirty.add(id);
      S.dirty.add(id);  // the SIM TRUTH strip uses the history too
    } catch (e) { console.warn(e); }
  }

  // ---------- live stream ------------------------------------------------------------------
  function connect() {
    if (S.es) S.es.close();
    const es = new EventSource("/api/stream");
    S.es = es;
    es.onopen = () => {
      setConn(true);
      if (S.lostConnection) {  // fill the gap after a reconnect
        S.lostConnection = false;
        loadState().then(() => Object.keys(S.cards).forEach(loadHistory));
        loadEvents();
      }
    };
    es.onmessage = (ev) => {
      let m;
      try { m = JSON.parse(ev.data); } catch (e) { return; }
      onMsg(m);
    };
    es.onerror = () => {
      setConn(false);
      S.lostConnection = true;
      if (es.readyState === EventSource.CLOSED) setTimeout(connect, 2000);
    };
  }
  function setConn(ok) {
    S.connected = ok;
    const el = $("#conn");
    el.textContent = ok ? "live" : "reconnecting ...";
    el.className = "pill " + (ok ? "ok" : "bad");
  }
  let stateSoon = null;
  function loadStateSoon() {  // a hub decision changed jobs / alerts: refresh now, not at the next 3 s poll
    if (stateSoon) return;
    stateSoon = setTimeout(() => { stateSoon = null; loadState(); }, 150);
  }
  function onMsg(m) {
    if (m.type === "telemetry") onTelemetry(m);
    else if (m.type === "event") {
      addEvent(m);
      if (m.dev === "hub" && STATE_EVENTS.has(m.ev)) loadStateSoon();
    }
    else if (m.type === "status") onStatus(m);
    else if (m.type === "cmd") onCmd(m);
  }
  function onTelemetry(m) {
    const d = dev(m.dev);
    if (m.role) d.role = m.role;
    d.tel = m;
    d.lastT = m._t;
    d.rxAt = Date.now();
    d.telAt = d.rxAt;
    d.onlineFlag = true;
    touch(m._t);
    if (d.role === "armband") {
      ensureCard(m.dev);
      pushPoint(m.dev, toPoint(m));
      S.chartsDirty.add(m.dev);
    } else if (d.role === "robot") {
      ensureRobot(m.dev);
    }
    S.dirty.add(m.dev);
  }
  function onStatus(m) {
    const d = dev(m.dev);
    if (m.role) d.role = m.role;
    d.status = m;
    if (m.online === false) d.onlineFlag = false;
    S.dirty.add(m.dev);
  }
  function describeCmd(c) {
    if (!c) return "";
    if (c.cmd === "cooling") return "cooling " + (c.on ? "ON" : "OFF");
    if (c.cmd === "cool") return c.on ? "go cool " + c.target : "stop cooling, return";
    if (c.cmd === "vibrate") return "vibrate " + (c.pattern || "");
    if (c.cmd === "profile") return "profile" + ["hr_rest", "age", "work"].filter((k) => c[k] != null).map((k) => " " + k + " " + c[k]).join(",");
    if (c.cmd === "demo") return "demo " + (c.on ? "ON" + (c.ttl_s ? " for " + c.ttl_s + " s" : "") : "OFF");
    if (c.cmd === "scn") return "demo scenario " + c.name;
    if (c.cmd === "fall") return c.action === "test" ? "fall test" : "cancel fall alert";
    return c.cmd;
  }
  function onCmd(m) {
    const c = m.cmd || {};
    if (c.cmd === "env") return;
    if (m.origin === "auto" && c.cmd === "cool") return;  // covered by the hub dispatch / release events
    pushFeed({ key: null, t: m._t, dev: "hub", text: "to " + m.dev + ": " + describeCmd(c) + (m.origin === "manual" ? " (by hand)" : "") + (m.sent ? "" : " - NOT SENT"), cls: "e-hub" });
  }
  function describeEvent(e) {
    const det = e.detail ? " (" + e.detail + ")" : "";
    if (e.dev === "hub") {
      if (ALERT_LABEL[e.ev]) return { text: "ALERT " + ALERT_LABEL[e.ev] + ": " + (e.detail || ""), cls: "e-danger" };
      if (e.ev === "alert_clear") return { text: "cleared: " + (e.detail || e.alert || ""), cls: "e-hub" };
      if (e.ev === "preempt") return { text: "PRE-EMPTED: " + (e.detail || ""), cls: "e-warning" };
      if (e.ev === "heat_advisory") return { text: "ADVISORY (no robot): " + (e.detail || ""), cls: "e-warning" };
      if (e.ev === "advisory_clear") return { text: "advisory cleared: " + (e.detail || ""), cls: "e-hub" };
      return { text: e.detail || e.ev, cls: "e-hub" };
    }
    switch (e.ev) {
      case "risk_change":
        return { text: "risk " + (RISK_LABEL[e.prev] || e.prev) + " → " + (RISK_LABEL[e.risk] || e.risk) + det,
                 cls: e.risk === "danger" ? "e-danger" : (e.risk === "warning" ? "e-warning" : "") };
      case "fall": return { text: "possible FALL" + det + ": checking", cls: "e-fall" };
      case "fall_cancel": return { text: "fall cancelled" + det, cls: "" };
      case "help": return { text: "HELP: no response after a fall" + det + ", worker may be down", cls: "e-fall" };
      case "help_clear": return { text: "fall help cleared" + det, cls: "" };
      case "demo": return { text: "demo " + (e.detail || ""), cls: "e-demo" };
      case "scn": return { text: "demo scenario " + (e.detail || ""), cls: "e-demo" };
      case "removed": return { text: "armband taken off", cls: "e-warning" };
      case "worn": return { text: "armband put on", cls: "" };
      case "rest_start": return { text: "rest started", cls: "" };
      case "rest_end": return { text: "rest ended", cls: "" };
      case "vibrate": return { text: "vibrated" + det, cls: "" };
      case "robot_mode": return { text: "robot " + e.mode + (e.target ? " → " + e.target : ""), cls: "e-hub" };
      case "boot": return { text: "boot" + det, cls: "" };
      default: return { text: e.ev + det, cls: "" };
    }
  }
  function addEvent(e) {
    const t = num(e._t) ? e._t : e.t;
    if (e.dev !== "hub") touch(t);
    const key = [e.dev, e.seq, e.ev, t].join("|");
    const d = describeEvent(e);
    pushFeed({ key: key, t: t, dev: e.dev, text: d.text, cls: d.cls });
  }
  function pushFeed(item) {
    if (item.key) {
      if (S.feedKeys.has(item.key)) return;
      S.feedKeys.add(item.key);
    }
    S.feed.push(item);
    if (S.feed.length > 400) {
      const cut = S.feed.splice(0, S.feed.length - 300);
      cut.forEach((x) => x.key && S.feedKeys.delete(x.key));
    }
    S.feedDirty = true;
  }
  function renderFeed() {
    const items = S.feed.slice().sort((a, b) => (b.t || 0) - (a.t || 0)).slice(0, 150);
    $("#feed").innerHTML = items.map((x) =>
      '<li class="' + esc(x.cls || "") + '"><time>' + fmtT(x.t) + '</time><span><span class="d">' + esc(x.dev) + "</span>" + esc(x.text) + "</span></li>").join("");
  }

  // ---------- worker cards -----------------------------------------------------------------
  function ensureCard(id) {
    if (S.cards[id]) return S.cards[id];
    const root = $("#tpl-worker").content.firstElementChild.cloneNode(true);
    const c = { root: root };
    ["dev", "state", "cool", "offline", "envstale", "advisory", "level", "why", "seen", "hr-v", "hr-trust", "core-v", "core-sd", "skin-v", "act",
     "psi-v", "wbgt-v", "wbgt-lim", "sun-sub", "hi-v", "hw", "amb-v", "amb-src", "rh-v", "rh-src", "act-v", "acc-xyz", "truth", "c-hr", "c-core", "c-wbgt", "ctl-msg", "vib", "profile",
     "demob", "fallbar", "avatar", "pose-t", "hwchips", "sim-hr", "sim-core", "sim-skin", "skin-sub", "core-sub", "d-msg", "d-ttl"].forEach((k) => {
      c[k] = root.querySelector("." + k);
    });
    c.fill = root.querySelector(".gauge .fill");
    c.mark = root.querySelector(".gauge .mark");
    c.dev.textContent = id;
    c.vib.addEventListener("click", () => cmdWithMsg(c, { dev: id, cmd: "vibrate", pattern: "test" }));
    c.profile.addEventListener("submit", (ev) => {
      ev.preventDefault();
      const f = c.profile.elements;
      cmdWithMsg(c, { dev: id, cmd: "profile", hr_rest: Number(f.hr_rest.value), age: Number(f.age.value), work: f.work.value })
        .then((ok) => { if (ok) c.demoHeavy = false; });  // work chosen here on purpose: not the demo's any more
    });
    // Demo controls: each button carries its command; Heavy work / Work auto reuse the profile work override.
    c.dbtns = Array.from(root.querySelectorAll(".democtl button[data-c]"));
    // c.demoHeavy: this panel's Heavy work is on. Demo off then also sends Work auto, else the band would keep the heavy
    // override (heavy WBGT limit, heavy-work risk) on real data; after a ttl timeout the card shows a note instead.
    c.dbtns.forEach((b) => b.addEventListener("click", async () => {
      const body = Object.assign({ dev: id }, JSON.parse(b.dataset.c));
      if (body.cmd === "demo" && body.on) body.ttl_s = Number(c["d-ttl"].value) || 900;
      if (body.cmd === "profile") c.profile.elements.work.value = body.work;  // keep the Controls form in step
      const opt = { msg: c["d-msg"], label: b.textContent, btns: c.dbtns };
      if (!(await cmdWithMsg(c, body, opt))) return;
      if (body.cmd === "profile") c.demoHeavy = body.work === "heavy";
      if (body.cmd === "demo" && !body.on && c.demoHeavy) {
        c.profile.elements.work.value = "auto";
        if (await cmdWithMsg(c, { dev: id, cmd: "profile", work: "auto" }, Object.assign(opt, { label: "Demo off + Work auto" }))) {
          c.demoHeavy = false;
        }
      }
      S.dirty.add(id);
    }));
    S.cards[id] = c;
    // keep a stable order by device id (no ranking of workers)
    const list = $("#workers");
    const ids = Object.keys(S.cards).sort();
    const next = ids[ids.indexOf(id) + 1];
    list.insertBefore(root, next ? S.cards[next].root : null);
    $("#empty").classList.add("hidden");
    loadHistory(id);
    refreshRobotTargets();
    return c;
  }
  // POST /api/cmd with the answer shown inline; opt: {msg: element, label, btns: buttons disabled while in flight}.
  // Resolves true when the hub sent it.
  async function cmdWithMsg(c, body, opt) {
    opt = opt || {};
    const msg = opt.msg || c["ctl-msg"], label = opt.label || body.cmd, btns = opt.btns || [];
    btns.forEach((b) => { b.disabled = true; });
    msg.classList.remove("ok", "err");
    msg.textContent = label + ": sending ...";
    try {
      const j = await sendCmd(body);
      msg.textContent = "sent " + label + " at " + fmtT(Date.now()) + " (PC time)" +
        (j.warnings && j.warnings.length ? " | warning: " + j.warnings.join("; ") : "");
      msg.classList.add("ok");
      return true;
    } catch (e) {
      msg.textContent = label + " failed: " + e.message;
      msg.classList.add("err");
      return false;
    } finally {
      btns.forEach((b) => { b.disabled = false; });
    }
  }
  function isOffline(d) {
    const age = devAge(d);
    return d.onlineFlag === false || age == null || age > OFFLINE_MS;
  }
  function renderCard(id) {
    const c = S.cards[id], d = S.devices[id], m = d && d.tel;
    if (!c || !m) return;
    const off = isOffline(d);
    c.root.className = "card worker r-" + (m.risk || "none") + (off ? " offline" : "");
    c.level.textContent = RISK_LABEL[m.risk] || "--";
    const why = Array.isArray(m.why) ? m.why : [];
    c.why.innerHTML = why.length ? "because " + why.map((w) => "<b>" + esc(WHY_LABEL[w] || w) + "</b>").join("")
                                 : (m.risk === "ok" ? "no heat-strain signs" : "");
    c.state.textContent = (m.state || "?").toUpperCase();
    c.cool.classList.toggle("hidden", !m.cooling);
    c.offline.classList.toggle("hidden", !off);
    const demo = m.demo && typeof m.demo === "object" ? m.demo : null;
    const sim = demo && Array.isArray(demo.sim) ? demo.sim : [];
    const sens = (m.sensors && typeof m.sensors === "object") ? m.sensors : ((d.status && d.status.sensors) || {});
    ["hr", "core", "skin"].forEach((k) => c["sim-" + k].classList.toggle("hidden", !sim.includes(k)));
    // heart rate
    c["hr-v"].textContent = num(m.hr) ? m.hr.toFixed(0) : "--";
    if (!num(m.hr)) c["hr-trust"].textContent = sens.ppg === false ? "no PPG sensor on this band" : "no pulse found";
    else if (sim.includes("hr")) c["hr-trust"].textContent = "demo virtual worker, not measured";
    else c["hr-trust"].innerHTML = (m.hr_ok ? '<span class="trust-ok">trusted</span>' : '<span class="trust-bad">untrusted</span>, not used for core') +
      " &middot; quality " + (num(m.hr_q) ? Math.round(m.hr_q * 100) + "%" : "--");
    // core (estimate) +- 1 SD
    c["core-v"].textContent = fx(m.core, 2);
    c["core-sd"].textContent = num(m.core_var) ? "±" + Math.sqrt(Math.max(0, m.core_var)).toFixed(2) : "";
    c["core-sub"].textContent = sim.includes("core") ? "demo virtual worker's core, not this band's estimate" : "from heart rate, not measured";
    c["skin-v"].textContent = fx(m.skin, 1);
    c["skin-sub"].textContent = sim.includes("skin") ? "demo virtual worker, not measured" :
      (sens.skin === false ? "no skin sensor on this band" : "on the arm");
    // activity: level from the accelerometer (or the work level set in Controls)
    c["act-v"].textContent = m.act_lvl || "--";
    // accelerometer X/Y/Z (g), 2 s mean; firmware before 2026-12-16 does not send it
    const acc = Array.isArray(m.acc) && m.acc.length === 3 && m.acc.every(num) ? m.acc : null;
    const sg2 = (v) => (v >= 0 ? "+" : "") + v.toFixed(2);
    // each axis group is kept together (no-break space), the line may wrap between groups
    c["acc-xyz"].textContent = acc ? ["X", "Y", "Z"].map((k, i) => k + "\u00a0" + sg2(acc[i])).join("  ") + "\u00a0g" : "";
    if (num(m.act)) c.act.textContent = "arm motion " + m.act.toFixed(2) + " g";
    else if (m.state === "removed") c.act.textContent = "band off the arm: no activity level";
    else if (m.act_lvl) c.act.textContent = "work level from Controls";
    else c.act.textContent = acc ? "activity level in a few seconds" : "no accelerometer data";
    if (c.demoHeavy && !demo) {  // demo ended by its timer (or elsewhere) with the demo's Heavy work still on
      c.act.innerHTML = esc(c.act.textContent) + ' &middot; <span class="stale">work override heavy from the demo is still on</span>: press Work auto';
    }
    // PSI gauge
    const psi = num(m.psi) ? Math.max(0, Math.min(10, m.psi)) : null;
    c.fill.style.width = psi == null ? "100%" : (100 - psi * 10) + "%";
    c.mark.style.left = psi == null ? "0%" : (psi * 10) + "%";
    c.mark.style.display = psi == null ? "none" : "";
    c["psi-v"].textContent = psi == null ? "--" : psi.toFixed(1) + " · " + psiWord(psi) + " strain";
    // WBGT (estimate) vs Thai limit. Stale site env = UNKNOWN (the WBGT reason may be missing), never calm.
    c["wbgt-v"].textContent = fx(m.wbgt, 1);
    const lvl = m.act_lvl || "?";
    const stale = !!(S.state && S.state.env_stale) && m.wbgt_src !== "local";
    c.envstale.classList.toggle("hidden", !stale);
    const adv = ((S.state && S.state.advisories) || []).some((a) => a.dev === id);
    c.advisory.classList.toggle("hidden", !adv || off);
    if (stale) {
      c["wbgt-lim"].innerHTML = '<span class="stale">UNKNOWN</span>: site env stale (' + esc(S.state.env_stale) +
        "). A missing WBGT reason does not mean calm.";
    } else if (!num(m.wbgt)) {
      c["wbgt-lim"].textContent = "no globe data" + (m.wbgt_src === "none" ? " (waiting for site env)" : "");
    } else {
      const over = num(m.wbgt_lim) && m.wbgt > m.wbgt_lim;
      c["wbgt-lim"].innerHTML = (over ? '<span class="over">over limit</span> ' : "") + "limit " + fx(m.wbgt_lim, 0) +
        " for " + esc(lvl) + " work &middot; source " + esc(m.wbgt_src || "?");
    }
    // Sun exposure (light sensor): the radiant part the band cannot measure without a globe.
    const sunWhy = Array.isArray(m.why) && m.why.includes("sun");
    if (!(m.sensors && m.sensors.light)) {
      c["sun-sub"].textContent = "";
    } else if (!num(m.sun_min)) {
      c["sun-sub"].textContent = "light sensor: no reading (band off?)";
    } else {
      // sun_lim = the "go to the shade" limit for the current work level and heat index (firmware)
      const sm = Math.round(m.sun_min), lim = num(m.sun_lim) ? Math.round(m.sun_lim) : null;
      const left = lim === null ? null : lim - sm;
      let head = "";
      if (left !== null && left <= 0) head = '<span class="over">go to the shade 15 min now</span> ';
      else if (sunWhy) head = '<span class="soon">shade break soon</span> ';
      c["sun-sub"].innerHTML = head + (m.sun === true ? "in sun now" : m.sun === false ? "shade now" : "sun --") +
        " &middot; hot sun " + sm + (lim === null ? "" : "/" + lim) + " min" +
        (left !== null && left > 0 ? " &middot; " + left + " min left" : "") +
        ' <span class="muted-note">(since the last 15-min shade break)</span>';
    }
    c["hi-v"].textContent = fx(m.hi, 1);
    // air temp / humidity: the band's own sensor, else the site values from the robot
    const ownAir = !!(m.sensors && m.sensors.amb);
    const siteSrc = S.state && S.state.env && S.state.env.src;
    const airSrc = ownAir ? "from the band" : "from the site" + (siteSrc ? " (" + siteSrc + ")" : "");
    c["amb-v"].textContent = fx(m.amb, 1);
    c["amb-src"].textContent = num(m.amb) ? airSrc : (ownAir ? "no reading this cycle" : "no air sensor");
    c["rh-v"].textContent = fx(m.rh, 0);
    c["rh-src"].textContent = num(m.rh) ? airSrc : (ownAir ? "no reading this cycle" : "no air sensor");
    c.hw.textContent = "battery " + (num(m.bat_v) ? m.bat_v.toFixed(2) + " V" : "n/a") + " · RSSI " + (num(m.rssi) ? m.rssi + " dBm" : "n/a");
    renderTruth(id, c, m);
    renderAvatar(c, m);
    renderHw(c, d, sens, sim);
    renderSeen(id);
    renderCountdowns(id);
  }
  // Avatar pose: lying down during a fall flow, grey when the band is off, else from the activity level.
  function renderAvatar(c, m) {
    let pose = "rest", label = "standing";
    if (FALL_TEXT[m.fall_st]) { pose = "down"; label = "lying down (possible fall: " + m.fall_st + ")"; }
    else if (m.state === "removed") { pose = "removed"; label = "band taken off"; }
    else if (m.act_lvl === "heavy") { pose = "work"; label = "heavy work"; }
    else if (m.act_lvl === "light" || m.act_lvl === "moderate") { pose = "walk"; label = m.act_lvl + " work"; }
    else if (m.act_lvl === "rest") label = "resting";
    const cls = "avatar pose-" + pose + (m.fall_st === "help" ? " fall-help" : "");
    if (c.avatar.getAttribute("class") !== cls) {  // SVG: className is not a string
      c.avatar.setAttribute("class", cls);
      c.avatar.setAttribute("aria-label", "Worker: " + label);
      c["pose-t"].textContent = "Worker: " + label + " (band on the upper arm)";
    }
  }
  // Hardware row: real (sensors.* / status io.* true), SIM (the field is in demo.sim), not fitted (false), unknown.
  function renderHw(c, d, sens, sim) {
    const io = d.status && d.status.io && typeof d.status.io === "object" ? d.status.io : null;
    const html = HW.map(([label, kind, key, simField, what]) => {
      const v = kind === "s" ? sens[key] : (io ? io[key] : undefined);
      let cls, tip;
      if (simField && sim.includes(simField)) { cls = "sim"; tip = what + ": not fitted, values SIMULATED by the demo virtual worker"; }
      else if (v === true) { cls = "real"; tip = what + ": fitted, real readings"; }
      else if (v === false) { cls = "none"; tip = what + ": not fitted or not found on this band"; }
      else { cls = "unk"; tip = what + ": not reported (older firmware, or no status message yet)"; }
      return '<span class="chip ' + cls + '" title="' + esc(tip) + '">' + esc(label) + (cls === "sim" ? " SIM" : "") + "</span>";
    }).join("");
    if (c.hwHtml !== html) { c.hwHtml = html; c.hwchips.innerHTML = html; }
  }
  // DEMO badge (m:ss left + scenarios) and the fall banner, counted down locally between telemetry messages.
  function renderCountdowns(id) {
    const c = S.cards[id], d = S.devices[id], m = d && d.tel;
    if (!c || !m) return;
    const pace = d.pace > 0 ? d.pace : (S.speed > 0 ? S.speed : 1);
    const gone = d.telAt != null ? Math.max(0, (Date.now() - d.telAt) * pace / 1000) : 0;
    const left = (v) => (num(v) ? Math.max(0, Math.ceil(v - gone)) : null);
    const off = isOffline(d);
    const demo = m.demo && typeof m.demo === "object" ? m.demo : null;
    c.demob.classList.toggle("hidden", !demo);
    if (demo) {
      const n = left(demo.left_s);
      const scn = Array.isArray(demo.scn) ? demo.scn : [];
      c.demob.textContent = "DEMO" + (n == null ? "" : " " + mmss(n)) + (scn.length ? " · " + scn.join(" + ") : "");
    }
    const fb = c.fallbar, f = FALL_TEXT[m.fall_st];
    fb.classList.toggle("hidden", !f);
    if (f) {
      const n = left(m.fall_left_s);
      fb.className = "fallbar fb-" + m.fall_st;
      fb.textContent = f(n == null ? "?" : n) + (off ? " (last report: band offline)" : "");
    }
  }
  function renderSeen(id) {
    const c = S.cards[id], d = S.devices[id];
    if (!c || !d) return;
    const age = devAge(d);
    const off = isOffline(d);
    c.seen.textContent = age == null ? "" : "seen " + fmtAge(age) + " ago";
    c.root.classList.toggle("offline", off);
    c.offline.classList.toggle("hidden", !off);
  }
  function renderTruth(id, c, m) {
    const tr = m._truth;
    if (!tr) { c.truth.classList.add("hidden"); return; }
    c.truth.classList.remove("hidden");
    // mean absolute error of the core estimate over the last 30 min of device time
    const arr = S.series[id] || [];
    let n = 0, sum = 0, nh = 0, sumh = 0;
    const from = (arr.length ? arr[arr.length - 1].t : 0) - 30 * 60000;
    for (let i = arr.length - 1; i >= 0 && arr[i].t >= from; i--) {
      const p = arr[i];  // demo virtual-worker values are not estimates: left out of the error sums
      if (!p.simCore && num(p.core) && num(p.tcore)) { n++; sum += Math.abs(p.core - p.tcore); }
      if (p.ok && num(p.hr) && num(p.thr)) { nh++; sumh += Math.abs(p.hr - p.thr); }
    }
    const sim = simFields(m);
    const e1 = !sim.includes("hr") && num(m.hr) && num(tr.hr) ? (m.hr - tr.hr) : null;
    const e2 = !sim.includes("core") && num(m.core) && num(tr.core) ? (m.core - tr.core) : null;
    const sg = (v, d) => (v >= 0 ? "+" : "") + v.toFixed(d);
    const demoNote = " (shown value is the demo virtual worker's)";
    c.truth.innerHTML = "<b>SIM TRUTH</b> (simulation only) &middot; true HR " + fx(tr.hr, 0) +
      (e1 != null ? " (estimate " + sg(e1, 0) + ")" : (sim.includes("hr") ? demoNote : "")) +
      " &middot; true core " + fx(tr.core, 2) + " &deg;C" +
      (e2 != null ? " (estimate " + sg(e2, 2) + ")" : (sim.includes("core") ? demoNote : "")) +
      " &middot; last 30 min mean error: core " + (n ? (sum / n).toFixed(2) + " &deg;C" : "--") + ", trusted HR " + (nh ? (sumh / nh).toFixed(1) + " bpm" : "--");
  }

  // ---------- robot + site panels ----------------------------------------------------------
  function ensureRobot(id) {
    if (S.robots[id]) return S.robots[id];
    const box = $("#robots");
    if (!Object.keys(S.robots).length) box.innerHTML = "<h2>Cooling robot</h2>";
    const el = document.createElement("div");
    el.className = "robot";
    el.innerHTML =
      '<div class="robot-head"><span class="dev">' + esc(id) + '</span><span class="rmode">--</span></div>' +
      '<dl class="kv">' +
      "<dt>Target</dt><dd class=\"r-target\">--</dd>" +
      '<dt>Fan</dt><dd><span class="r-fan">--</span><div class="fanbar"><div></div></div></dd>' +
      '<dt>Air</dt><dd class="r-air">--</dd>' +
      '<dt>Globe (sun)</dt><dd class="r-globe">--</dd>' +
      '<dt>WBGT <small>(est.)</small></dt><dd class="r-wbgt">--</dd>' +
      '<dt>Battery / RSSI</dt><dd class="r-hw">--</dd>' +
      '<dt>Last seen</dt><dd class="r-seen">--</dd>' +
      "</dl>" +
      '<div class="dispatch">--</div>' +
      '<div class="robot-ctl"><select class="r-sel" aria-label="worker"></select>' +
      '<button type="button" class="btn go r-go">Send robot</button>' +
      '<button type="button" class="btn stop r-stop">Stop / return</button></div>' +
      '<div class="ctl-msg"></div>';
    box.appendChild(el);
    const r = { root: el, msg: el.querySelector(".ctl-msg"), sel: el.querySelector(".r-sel") };
    r.go = el.querySelector(".r-go");
    r.stop = el.querySelector(".r-stop");
    r.go.addEventListener("click", () => {
      if (!r.sel.value) { r.msg.textContent = "no worker to send to"; return; }
      robotCmd(r, { dev: id, cmd: "cool", target: r.sel.value, on: true });
    });
    r.stop.addEventListener("click", () => robotCmd(r, { dev: id, cmd: "cool", on: false }));
    S.robots[id] = r;
    refreshRobotTargets();
    return r;
  }
  async function robotCmd(r, body) {
    r.msg.textContent = "sending ...";
    try {
      const j = await sendCmd(body);
      r.msg.textContent = (body.on ? "sent to " + body.target : "stop sent") + " at " + fmtT(Date.now()) + " (PC time)" +
        (j.warnings && j.warnings.length ? " | warning: " + j.warnings.join("; ") : "");
      loadState();
    } catch (e) {
      r.msg.textContent = "failed: " + e.message;
    }
  }
  function refreshRobotTargets() {
    const arms = Object.keys(S.cards).sort();
    Object.values(S.robots).forEach((r) => {
      const cur = Array.from(r.sel.options).map((o) => o.value).join(",");
      if (cur === arms.join(",")) return;
      const keep = r.sel.value;
      r.sel.innerHTML = arms.map((a) => '<option value="' + esc(a) + '">' + esc(a) + "</option>").join("");
      if (arms.includes(keep)) r.sel.value = keep;
    });
  }
  function renderRobot(id) {
    const r = S.robots[id], d = S.devices[id], m = d && d.tel;
    if (!r || !m) return;
    const q = (s) => r.root.querySelector(s);
    const mode = q(".rmode");
    mode.textContent = (m.mode || "?").toUpperCase();
    mode.className = "rmode m-" + (m.mode || "none");
    q(".r-target").textContent = m.target || "none";
    q(".r-fan").textContent = num(m.fan) ? m.fan + " %" : "--";
    q(".fanbar div").style.width = (num(m.fan) ? m.fan : 0) + "%";
    q(".r-air").textContent = fx(m.amb, 1) + " °C, " + fx(m.rh, 0) + " %RH, heat index " + fx(m.hi, 1) + " °C";
    q(".r-globe").textContent = fx(m.globe, 1) + " °C";
    q(".r-wbgt").textContent = fx(m.wbgt, 1) + " °C";
    q(".r-hw").textContent = (num(m.bat_v) ? m.bat_v.toFixed(2) + " V" : "n/a") + " / " + (num(m.rssi) ? m.rssi + " dBm" : "n/a");
    renderRobotMeta(id);
  }
  function renderRobotMeta(id) {
    const r = S.robots[id], d = S.devices[id];
    if (!r || !d) return;
    const age = devAge(d);
    const off = isOffline(d);
    r.root.querySelector(".r-seen").textContent = age == null ? "--" :
      fmtAge(age) + " ago" + (off ? " - OFFLINE" : "");
    const st = S.state || {};
    const job = (st.dispatch || {})[id];
    const hubDev = (st.devices || {})[id] || {};
    let html = "";
    if (hubDev.unavailable) {
      html = '<span class="robot-off">UNAVAILABLE: robot offline.</span> No dispatch until it reports again.';
    } else if (job) {
      html = "<b>" + (job.manual ? "Manual" : "Auto") + " job:</b> cool " + esc(job.target) + " since " + fmtT(job.since);
      const pol = st.policy || {};
      const minCool = Math.round((pol.min_cool_s || 600) / 60);
      const maxJob = Math.round((((pol.env_only || {}).max_job_s) || 900) / 60);
      const holdMax = Math.round((pol.release_hold_max_s || 900) / 60);
      if (!job.manual && job.env_job && !job.body_seen) html += "<br><b>Environment only</b> (WBGT by the worker's own globe, no body reason): " +
        "the robot leaves after " + minCool + " min of cooling (at the latest " + maxJob + " min after the dispatch) unless a body reason " +
        "appears; a worker with a body reason takes the robot first.";
      if (job.manual) html += "<br>Stays until you press Stop.";
      else if (job.hold) html += '<br><span class="stale">Release held:</span> ' + esc(job.hold) +
        ". Missing data is not calm: the robot stays until the data is back (or Stop), at most " + holdMax +
        " min, then a person is alerted.";
      else if (num(job.calm_since)) {
        const arm = S.devices[job.target];
        const calm = arm && num(arm.lastT) ? Math.max(0, (arm.lastT - job.calm_since) / 1000) : 0;
        const need = pol.calm_hold_s || 120;
        const cooled = arm && num(arm.lastT) && num(job.cool_start) ? Math.max(0, (arm.lastT - job.cool_start) / 60000) : null;
        html += "<br>No body reason " + Math.min(need, calm).toFixed(0) + " / " + need + " s" +
          (cooled == null ? "" : ", cooled " + Math.min(minCool, cooled).toFixed(0) + " / " + minCool + " min") + ", then release.";
      } else html += "<br>Releases after the worker has had no body reason (CAUTION or lower, or WARNING from the environment only) for " +
        (pol.calm_hold_s || 120) + " s and has been cooled for at least " + minCool + " min.";
    } else {
      html = "No job. Auto dispatch when a worker reaches WARNING with a body reason, or with WBGT over the limit by its own globe " +
        "(at most " + Math.round(((st.policy || {}).min_cool_s || 600) / 60) + " min). Site WBGT or heat index alone: heat advisory, no robot.";
    }
    if (!hubDev.unavailable) html += "<br><small>DANGER with a body reason pre-empts a lower-priority auto job; " +
      "WARNING with a body reason pre-empts an environment-only job.</small>";
    const holds = Object.entries(st.hold || {});
    if (holds.length) html += "<br>Auto dispatch paused for " + holds.map(([a, t]) => esc(a) + " until " + fmtT(t)).join(", ") + " (manual stop).";
    const cds = Object.entries(st.cooldown || {});
    const envCd = new Set(st.cooldown_env_only || []);
    if (cds.length) html += "<br>Re-dispatch cooldown for " + cds.map(([a, t]) => esc(a) + " until " + fmtT(t) +
      (envCd.has(a) ? " (environment only: a body reason still dispatches)" : "")).join(", ") + " (DANGER still dispatches).";
    r.root.querySelector(".dispatch").innerHTML = html;
  }
  function renderSite() {
    const st = S.state;
    if (!st) return;
    const env = st.env;
    const box = $("#site");
    if (!env) {
      box.innerHTML = "<h2>Site environment</h2><p class=\"muted\">Not sent yet (needs robot or a device with a globe).</p>";
      return;
    }
    box.innerHTML = "<h2>Site environment</h2>" +
      (st.env_stale ? '<p class="stale">STALE: ' + esc(st.env_stale) + ". WBGT for armbands without a globe is UNKNOWN.</p>" : "") +
      '<dl class="kv"><dt>From</dt><dd>' + esc(env.src) + "</dd>" +
      "<dt>WBGT (est.)</dt><dd>" + fx(env.wbgt, 1) + " °C</dd>" +
      "<dt>Globe</dt><dd>" + fx(env.globe, 1) + " °C</dd>" +
      "<dt>Air</dt><dd>" + fx(env.amb, 1) + " °C, " + fx(env.rh, 0) + " %RH</dd>" +
      "<dt>Heat index</dt><dd>" + fx(env.hi, 1) + " °C</dd>" +
      "<dt>Sent</dt><dd>" + fmtT(env.ts) + "</dd></dl>" +
      '<p class="muted small">Sent to every armband at most every ' + ((st.policy && st.policy.env_period_s) || 10) +
      " s (device time). Armbands use it only for sensors they do not have.</p>";
  }
  function renderAlerts() {
    const box = $("#alerts");
    const list = (S.state && S.state.alerts) || [];
    box.classList.toggle("hidden", !list.length);
    if (!list.length) { box.innerHTML = ""; return; }
    box.innerHTML = "<h2>Hub alerts (" + list.length + ")</h2><ul>" + list.map((a) =>
      "<li><b>" + esc(ALERT_LABEL[a.alert] || a.alert) + "</b>" + esc(a.detail || "") + "<time>since " + fmtT(a.since) + "</time></li>").join("") + "</ul>";
  }
  function renderAdvisories() {
    const box = $("#advisories");
    const list = (S.state && S.state.advisories) || [];
    box.classList.toggle("hidden", !list.length);
    if (!list.length) { box.innerHTML = ""; return; }
    box.innerHTML = "<h2>Heat advisories (" + list.length + "): the robot cannot fix a hot site</h2><ul>" + list.map((a) =>
      "<li>" + esc(a.detail || a.dev) + "<time>since " + fmtT(a.since) + "</time></li>").join("") + "</ul>";
  }
  function renderHeader() {
    const now = estNow();
    $("#clock").textContent = "device time " + fmtT(now) + (S.speed !== 1 ? " · sim x" + S.speed : "");
    const st = S.state;
    if (!st) return;
    const kinds = {};
    (st.sources || []).forEach((s) => { kinds[s.kind] = (kinds[s.kind] || 0) + 1; });
    $("#sources").textContent = Object.entries(kinds).map(([k, n]) => k + (n > 1 ? " x" + n : "")).join(" + ") || "no source";
    const c = st.counts || {};
    let lost = 0;
    Object.values(st.devices || {}).forEach((d) => { lost += d.lost || 0; });
    $("#counts").textContent = "msgs " + (c.ok || 0) + " · bad lines " + (c.bad || 0) + " · lost " + lost;
  }

  // ---------- charts (hand-drawn) ----------------------------------------------------------
  function niceStep(raw) {
    const p = Math.pow(10, Math.floor(Math.log10(raw || 1)));
    const f = raw / p;
    return (f <= 1 ? 1 : f <= 2 ? 2 : f <= 2.5 ? 2.5 : f <= 5 ? 5 : 10) * p;
  }
  function drawChart(cv, o) {
    const dpr = window.devicePixelRatio || 1;
    const W = cv.clientWidth, H = cv.clientHeight;
    if (!W || !H) return;
    if (cv.width !== Math.round(W * dpr) || cv.height !== Math.round(H * dpr)) {
      cv.width = Math.round(W * dpr);
      cv.height = Math.round(H * dpr);
    }
    const g = cv.getContext("2d");
    g.setTransform(dpr, 0, 0, dpr, 0, 0);
    g.clearRect(0, 0, W, H);
    const L = 44, R = 34, T = 8, B = 20;
    const pw = W - L - R, ph = H - T - B;
    const t0 = o.t0, t1 = Math.max(o.t1, o.t0 + 1);
    const lo = o.lo, hi = Math.max(o.hi, o.lo + 0.001);
    const X = (t) => L + ((t - t0) / (t1 - t0)) * pw;
    const Y = (v) => T + (1 - (v - lo) / (hi - lo)) * ph;
    g.font = "12px 'Segoe UI', system-ui, sans-serif";
    g.lineWidth = 1;
    // y grid
    const ys = niceStep((hi - lo) / 4);
    g.fillStyle = C.text;
    g.strokeStyle = C.grid;
    g.textAlign = "right";
    for (let v = Math.ceil(lo / ys) * ys; v <= hi + 1e-9; v += ys) {
      const y = Math.round(Y(v)) + 0.5;
      g.beginPath(); g.moveTo(L, y); g.lineTo(L + pw, y); g.stroke();
      g.fillText(ys < 1 ? v.toFixed(1) : v.toFixed(0), L - 5, y + 4);
    }
    // x grid (clock time)
    const span = t1 - t0;
    const stepMin = [1, 2, 5, 10, 15, 30, 60, 120, 240].find((s) => span / (s * 60000) <= 6) || 480;
    const sm = stepMin * 60000;
    g.textAlign = "center";
    for (let t = Math.ceil(t0 / sm) * sm; t <= t1; t += sm) {
      const x = Math.round(X(t)) + 0.5;
      g.beginPath(); g.moveTo(x, T); g.lineTo(x, T + ph); g.stroke();
      g.fillText(fmtHM(t), x, H - 5);
    }
    g.save();
    g.beginPath(); g.rect(L, T, pw, ph); g.clip();
    // threshold lines
    (o.hlines || []).forEach((h) => {
      if (h.y < lo || h.y > hi) return;
      g.setLineDash([6, 4]); g.strokeStyle = h.color; g.lineWidth = 1.5;
      g.beginPath(); g.moveTo(L, Y(h.y)); g.lineTo(L + pw, Y(h.y)); g.stroke();
      g.setLineDash([]);
    });
    // uncertainty bands
    (o.bands || []).forEach((b) => {
      g.fillStyle = b.color;
      let seg = [];
      const flush = () => {
        if (seg.length > 1) {
          g.beginPath();
          seg.forEach((p, i) => (i ? g.lineTo(X(p[0]), Y(p[2])) : g.moveTo(X(p[0]), Y(p[2]))));
          for (let i = seg.length - 1; i >= 0; i--) g.lineTo(X(seg[i][0]), Y(seg[i][1]));
          g.closePath(); g.fill();
        }
        seg = [];
      };
      let last = null;
      b.pts.forEach((p) => {
        if (p[1] == null || p[2] == null || (last != null && p[0] - last > GAP_MS)) flush();
        if (p[1] != null && p[2] != null) seg.push(p);
        last = p[0];
      });
      flush();
    });
    // lines
    (o.lines || []).forEach((s) => {
      g.strokeStyle = s.color; g.lineWidth = s.width || 2; g.setLineDash(s.dash || []);
      g.globalAlpha = s.alpha || 1;
      g.beginPath();
      if (s.flat) {  // level per sample, no vertical joins (a limit that switches often stays readable)
        for (let i = 0; i + 1 < s.pts.length; i++) {
          const p = s.pts[i], q = s.pts[i + 1];
          if (p[1] == null || q[0] - p[0] > GAP_MS) continue;
          g.moveTo(X(p[0]), Y(p[1]));
          g.lineTo(X(q[0]), Y(p[1]));
        }
        g.stroke();
        g.globalAlpha = 1;
        return;
      }
      let pen = false, last = null, lastV = null;
      s.pts.forEach((p) => {
        const t = p[0], v = p[1];
        if (v == null || (last != null && t - last > GAP_MS)) pen = false;
        if (v != null) {
          if (!pen) { g.moveTo(X(t), Y(v)); pen = true; }
          else {
            if (s.step) g.lineTo(X(t), Y(lastV));
            g.lineTo(X(t), Y(v));
          }
          lastV = v;
        }
        last = t;
      });
      g.stroke();
      g.setLineDash([]);
      g.globalAlpha = 1;
    });
    // dots
    (o.dots || []).forEach((s) => {
      g.fillStyle = s.color;
      s.pts.forEach((p) => { if (p[1] != null) { g.beginPath(); g.arc(X(p[0]), Y(p[1]), 2, 0, 6.283); g.fill(); } });
    });
    g.restore();
    // threshold labels on the right
    g.textAlign = "left";
    (o.hlines || []).forEach((h) => {
      if (h.y < lo || h.y > hi) return;
      g.fillStyle = h.color;
      g.fillText(h.label, L + pw + 3, Y(h.y) + 4);
    });
    g.strokeStyle = "#aab2bc"; g.lineWidth = 1;
    g.strokeRect(L + 0.5, T + 0.5, pw, ph);
  }
  function range(vals, padLo, padHi, minLo, minHi, step) {
    let lo = Infinity, hi = -Infinity;
    vals.forEach((v) => { if (num(v)) { if (v < lo) lo = v; if (v > hi) hi = v; } });
    if (!isFinite(lo)) { lo = minLo; hi = minHi; }
    lo = Math.min(minLo, lo - padLo);
    hi = Math.max(minHi, hi + padHi);
    return [Math.floor(lo / step) * step, Math.ceil(hi / step) * step];
  }
  function drawCharts(id) {
    const c = S.cards[id];
    const all = S.series[id] || [];
    if (!c || !all.length) return;
    let t1 = all[all.length - 1].t, t0;
    if (S.windowMin) t0 = t1 - S.windowMin * 60000;
    else { t0 = all[0].t; t1 = Math.max(t1, t0 + 10 * 60000); }  // whole shift: grow from the left
    let i0 = 0;
    { let a = 0, b = all.length - 1; while (a < b) { const mid = (a + b) >> 1; if (all[mid].t < t0) a = mid + 1; else b = mid; } i0 = a; }
    const n = all.length - i0;
    const stride = Math.max(1, Math.floor(n / 1000));
    const hrOk = [], hrBad = [], hrSim = [], thr = [], core = [], coreSim = [], band = [], tcore = [], wbgt = [], lim = [];
    const hrVals = [], coreVals = [], wVals = [];
    let anyTruth = false;
    for (let i = i0; i < all.length; i += stride) {
      const p = all[i];
      hrOk.push([p.t, p.ok ? p.hr : null]);
      hrSim.push([p.t, p.simHr ? p.hr : null]);  // demo virtual worker: own SIM line, not trusted, not a dot
      if (!p.ok && !p.simHr && p.hr != null) hrBad.push([p.t, p.hr]);
      thr.push([p.t, p.thr]);
      core.push([p.t, p.simCore ? null : p.core]);
      coreSim.push([p.t, p.simCore ? p.core : null]);
      const sd = p.simCore ? null : p.sd;
      band.push([p.t, p.core != null && sd != null ? p.core - sd : null, p.core != null && sd != null ? p.core + sd : null]);
      tcore.push([p.t, p.tcore]);
      wbgt.push([p.t, p.wbgt]);
      lim.push([p.t, p.lim]);
      hrVals.push(p.hr, p.thr);
      coreVals.push(p.core != null && p.sd != null ? p.core + Math.min(p.sd, 1) : p.core, p.core != null && p.sd != null ? p.core - Math.min(p.sd, 1) : p.core, p.tcore);
      wVals.push(p.wbgt, p.lim);
      if (p.thr != null || p.tcore != null) anyTruth = true;
    }
    const [hlo, hhi] = range(hrVals, 5, 5, 60, 140, 10);
    const hrLines = [{ pts: hrOk, color: C.blue, width: 2 }, { pts: hrSim, color: C.sim, width: 2 }];
    if (anyTruth) hrLines.push({ pts: thr, color: C.truth, width: 1.5, dash: [5, 4] });
    drawChart(c["c-hr"], { t0: t0, t1: t1, lo: hlo, hi: hhi, lines: hrLines, dots: [{ pts: hrBad, color: C.untrusted }] });
    const [clo, chi] = range(coreVals, 0.1, 0.1, 36.8, 38.8, 0.5);
    const coreLines = [{ pts: core, color: C.blue, width: 2 }, { pts: coreSim, color: C.sim, width: 2 }];
    if (anyTruth) coreLines.push({ pts: tcore, color: C.truth, width: 1.5, dash: [5, 4] });
    drawChart(c["c-core"], { t0: t0, t1: t1, lo: clo, hi: chi, bands: [{ pts: band, color: C.band }], lines: coreLines,
      hlines: [{ y: 38.0, color: C.warn, label: "38.0" }, { y: 38.5, color: C.danger, label: "38.5" }] });
    const [wlo, whi] = range(wVals, 1, 1, 26, 34, 2);
    drawChart(c["c-wbgt"], { t0: t0, t1: t1, lo: wlo, hi: whi,
      lines: [{ pts: wbgt, color: C.wbgt, width: 2 }, { pts: lim, color: C.danger, width: 3, alpha: 0.75, flat: true }] });
  }

  // ---------- state + events polling -------------------------------------------------------
  async function loadState() {
    try {
      const st = await getJSON("/api/state");
      S.state = st;
      S.speed = st.speed || 1;
      if (S.newestT == null && num(st.now_t)) { S.newestT = st.now_t; S.newestAt = Date.now(); }
      Object.entries(st.devices || {}).forEach(([id, d]) => {
        const x = dev(id);
        if (d.role) x.role = d.role;
        if (d.status) x.status = d.status;
        if (d.telemetry && (!x.tel || (num(d.last_t) && (x.lastT == null || d.last_t > x.lastT)))) {
          x.tel = d.telemetry;
          x.lastT = d.last_t;
          x.telAt = Date.now() - (num(d.age_ms) ? d.age_ms / (num(d.pace) && d.pace > 0 ? d.pace : 1) : 0);
        }
        if (num(d.pace)) x.pace = d.pace;
        if (num(d.age_ms)) {  // the hub's per-device age -> browser receive time (keep the newer one)
          const at = Date.now() - d.age_ms / (x.pace > 0 ? x.pace : 1);
          if (x.rxAt == null || at > x.rxAt) x.rxAt = at;
        }
        // retained "online:false" status (MQTT Last Will) and nothing newer: offline
        if (d.status && d.status.online === false && !d.online) x.onlineFlag = false;
        if (x.role === "armband" && x.tel) ensureCard(id);
        if (x.role === "robot" && x.tel) ensureRobot(id);
        S.dirty.add(id);
      });
      renderSite();
      renderAlerts();
      renderAdvisories();
      renderHeader();
      Object.keys(S.cards).forEach((id) => S.dirty.add(id));  // WBGT UNKNOWN badge follows env_stale
      frame();  // paint at once, do not wait for the next render tick
    } catch (e) {
      console.warn(e);
    }
  }
  async function loadEvents() {
    try {
      const j = await getJSON("/api/events?limit=150");
      j.events.reverse().forEach(addEvent);
    } catch (e) { console.warn(e); }
  }

  // ---------- render loop ------------------------------------------------------------------
  function frame() {
    S.dirty.forEach((id) => {
      const d = S.devices[id];
      if (!d) return;
      if (d.role === "armband") renderCard(id);
      else if (d.role === "robot") renderRobot(id);
    });
    S.dirty.clear();
    S.chartsDirty.forEach(drawCharts);
    S.chartsDirty.clear();
    if (S.feedDirty) { S.feedDirty = false; renderFeed(); }
  }
  function tick() {
    renderHeader();
    Object.keys(S.cards).forEach(renderSeen);
    Object.keys(S.cards).forEach(renderCountdowns);
    Object.keys(S.robots).forEach(renderRobotMeta);
  }

  function init() {
    $("#window").addEventListener("change", (e) => {
      S.windowMin = Number(e.target.value) || 0;
      Object.keys(S.cards).forEach((id) => S.chartsDirty.add(id));
    });
    window.addEventListener("resize", () => Object.keys(S.cards).forEach((id) => S.chartsDirty.add(id)));
    connect();
    loadState();
    loadEvents();
    setInterval(loadState, 3000);
    setInterval(frame, 250);
    setInterval(tick, 1000);
  }
  init();
})();
