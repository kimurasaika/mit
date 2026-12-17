/* team-bridge.js - plugs the team's single-file pages (views/site-lead.html, views/worker-app.html) into the
 * SafeFlow hub, without changing their code. Each page gets ONE extra line, after its own script:
 *
 *   <script src="../team-bridge.js" defer></script>      (in <head>: deferred, it runs after their script;
 *                                                         in <head> the worker app's phone copies get it too)
 *
 * The pages already take band messages (data API v1: telemetry / event / status, the same JSON the hub
 * streams on GET /api/stream), so the bridge only feeds that stream in and sends their commands to POST /api/cmd.
 *
 * site-lead.html  (globals ingest, send, W, S, RS, feed, simT):
 *   - real bands take over a simulated worker (arm-fab0 -> Worker 26) and the 49 others stay simulated;
 *     ?sim=0 = real bands only, ?live=0 = the page's own simulator only;
 *   - "Fell down" from the band's fall flow: countdown or help (not the first knock, which may still be
 *     cancelled); a cancel / help cleared on the band ends it and sends the helpers back;
 *   - its "Send break" / drawer buttons reach the real band (vibrate) through the hub;
 *   - a heat spot on the ground follows the real worker, from the band's heat risk only (never body data);
 *   - window.SFBridge {LIVE, SIM, hubUp, bands} tells the page's Insights where its data comes from
 *     (the real band counts in the site totals like everyone else); ?sim=0 also clears the simulated history.
 *   - kit band (17 Dec): help from the band button (SOS, double click) shows as "SOS", not a fall; every band
 *     event also goes to the page's bandEvent() (alerts answered, fall checks, help calls: site totals); the
 *     hub's route per band (USB / Wi-Fi / hub simulator) feeds SFBridge.band(id) for band health (equipment
 *     only, never the IP); a band in demo mode, a test feed or hub --sim bands are never called "live"; a band first
 *     seen is "unknown" (not live) until the hub has given its route (asked at once, then every 2 s).
 * worker-app.html (window.__sf): the "now" phone (or the single phone on a small screen) shows the real band.
 *
 * Hub: same origin when served by hub.py at /judge/; else ?hub=http://ip:8081 (hub started with --cors).
 */
(function () {
  "use strict";
  // the worker app's phones are srcdoc copies (about:srcdoc): read the page address from the base URL
  const base = new URL(document.baseURI);
  const q = new URLSearchParams(location.search || base.search);
  const HUB = (q.get("hub") || (base.protocol.startsWith("http") ? base.origin : "http://127.0.0.1:8081")).replace(/\/+$/, "");
  const LIVE = q.get("live") !== "0", SIM = q.get("sim") !== "0";
  const ALIAS = { "arm-fab0": "arm-26" };     // real band -> worker on the team's map (their numbering)
  const pick = (dev) => ALIAS[dev] || dev;

  function stream(onMsg, onState) {
    let es = null, up = false;
    const open = () => {
      es = new EventSource(HUB + "/api/stream");
      es.onopen = () => { up = true; onState(true); };
      es.onmessage = (e) => { let m; try { m = JSON.parse(e.data); } catch (x) { return; } if (m && m.dev && m.dev !== "hub") onMsg(m); };
      es.onerror = () => { up = false; onState(false); if (es.readyState === EventSource.CLOSED) setTimeout(open, 2000); };
    };
    open();
    return { get up() { return up; } };
  }
  async function postCmd(dev, cmd) {
    const body = Object.assign({}, cmd, { dev });
    delete body.v; delete body.type;
    try {
      const r = await fetch(HUB + "/api/cmd", { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(body) });
      return await r.json();
    } catch (e) { return { ok: false, error: String(e) }; }
  }
  async function seedState(onMsg) {   // last telemetry / status of each band, so the page does not wait for the next one
    try {
      const st = await (await fetch(HUB + "/api/state", { cache: "no-store" })).json();
      for (const [dev, d] of Object.entries(st.devices || {})) {
        if (d.role === "robot" || !d.online) continue;
        if (d.status) onMsg(d.status);
        if (d.telemetry) onMsg(d.telemetry);
      }
    } catch (e) { /* the stream retries */ }
  }

  // ------------------------------------------------------------------ site-lead.html
  function siteLead() {
    /* global ingest, send, W, S, RS, feed, spot, simT, HOT_LIVE, dirty, $, HIST, EVENTS, CLOSE, insReset */
    const simIngest = ingest, simSend = send;
    const taken = new Map();           // team worker id -> real dev
    const fallSt = {};                 // real dev -> last fall_st
    const heat = {};                   // team worker id -> its HOT entry
    const seen = new Map();            // real dev -> time of its last message (is a band online now?)
    // real dev -> equipment facts for the page's band health (never body data, never the IP):
    // link (usb | wifi | sim, from the hub's route), sim (hub --sim band), test (a test feed's route), demo (band demo mode), fw,
    // known (the hub has given its route: until then the band is "unknown", never counted live), asked (last route request)
    const info = new Map();
    const inf = (dev) => { let o = info.get(dev); if (!o) info.set(dev, o = { link: null, sim: false, test: false, demo: false, fw: null, known: false, asked: 0 }); return o; };
    let hubUp = false;
    // "live" = a real band sending real readings: not the hub's simulator, not a test feed, not a band in demo mode,
    // and only once its route is known (a test feed that starts mid-session is not "live" while its route is checked)
    const kindOf = (o) => o.sim ? "sim" : o.test ? "test" : o.demo ? "demo" : o.known ? "live" : "unknown";
    const count = (k) => { let n = 0; for (const [d, t] of seen) if (Date.now() - t < 30e3 && kindOf(info.get(d) || {}) === k) n++; return n; };
    const liveBands = () => count("live");
    window.SFBridge = { LIVE, SIM, get hubUp() { return hubUp; }, get bands() { return hubUp ? liveBands() : 0; },
      get simBands() { return hubUp ? count("sim") + count("test") : 0; }, get demoBands() { return hubUp ? count("demo") : 0; },
      get unknownBands() { return hubUp ? count("unknown") : 0; },
      band(id) { const d = taken.get(id), o = d && info.get(d); return o ? { dev: d, link: o.link, kind: kindOf(o), sim: o.sim || o.test, demo: o.demo, fw: o.fw } : null; } };
    // the hub's route per band says how it is linked: "serial:COM5" = USB, "mqtt:..." = Wi-Fi, "sim:..." = hub simulator
    // (a test feed names itself in its route, e.g. "mqtt:kitfeed-TEST-FEED:0")
    // one request at a time; a call while one runs asks again once it is done
    let rBusy = false, rAgain = false;
    async function routes() {
      if (rBusy) { rAgain = true; return; }
      rBusy = true;
      try {
        const st = await (await fetch(HUB + "/api/state", { cache: "no-store" })).json();
        for (const [dev, d] of Object.entries(st.devices || {})) {
          if (d.role === "robot") continue;
          const r = String(d.route || ""), o = inf(dev);
          o.link = r.startsWith("serial:") ? "usb" : r.startsWith("mqtt:") ? "wifi" : r.startsWith("sim:") ? "sim" : o.link;
          if (r.startsWith("sim:")) o.sim = true;
          if (/test.?feed/i.test(r)) o.test = true;
          if (r) o.known = true;
        }
      } catch (e) { /* hub down: the chip says so */ }
      rBusy = false;
      if (rAgain) { rAgain = false; routes(); } else setChip(hubUp);
    }

    if (!SIM) {                        // real bands only: stop their crew, and drop the simulated morning
      clearInterval(simT);
      for (const k of Object.keys(W)) delete W[k];
      for (const k of Object.keys(S)) delete S[k];
      RS.length = 0; feed.length = 0; dirty = true;
      if (typeof HIST !== "undefined") { HIST.length = 0; EVENTS.length = 0; CLOSE.length = 0; }
      if (typeof insReset === "function") insReset();
    }
    // their simulator must not overwrite a worker a real band has taken over
    ingest = function (m) { if (m && taken.has(m.dev) && !m.__hub) return; return simIngest(m); };
    send = function (dev, cmd) {
      const real = taken.get(dev);
      if (real && hubUp) { postCmd(real, cmd).then((r) => { if (!r.ok) console.warn("hub cmd refused", r); }); return; }
      return simSend(dev, cmd);
    };

    // sos = help from the band button (double click), not from a fall: the page says "SOS"
    function fell(id, dev, sos) {
      const x = W[id];
      if (x && x.fallUntil > Date.now()) { if (sos && typeof sosOn === "function") sosOn(id); return; }
      ingest({ v: 1, type: "event", dev: id, ev: "fall", sos: !!sos, __hub: true });
    }
    function clearFall(id, text) {
      const x = W[id]; if (!x) return;
      const i = RS.findIndex((r) => r.dev === id);
      if (i >= 0) {
        for (const h of RS[i].helpers) {
          const hx = W[h], hs = S[h];
          if (hs) hs.pin = false;
          if (hx) { hx.route = null; if (hs) [hx.tx, hx.ty] = spot(hs.zone); }
        }
        RS.splice(i, 1);
      }
      if (x.fallUntil > Date.now() || x.helped) {
        x.fallUntil = 0; x.helped = false; x.route = null;
        feed.unshift({ dev: id, s: "ok", txt: text, at: new Date() });
      }
      dirty = true;
    }

    function onMsg(m) {
      if (m.role === "robot" || m.type === "cmd") return;
      if (m.type === "status" && m.online === false) seen.delete(m.dev); else seen.set(m.dev, Date.now());
      const o = inf(m.dev);
      if (m.type === "status" && m.online !== false) { if (m.sim != null) o.sim = !!m.sim; if (m.fw) o.fw = m.fw; }
      if (m.type === "telemetry") o.demo = !!m.demo;
      // a band first seen (or still without a route): ask the hub for its route now, again every 2 s until it is known
      if (!o.known && Date.now() - o.asked > 2000) { o.asked = Date.now(); routes(); }
      const id = pick(m.dev);
      if (!taken.has(id)) {
        taken.set(id, m.dev);
        if (!W[id]) {                  // a band with no simulated worker to take over: put it on the Tower B slab
          ingest({ v: 1, type: "status", dev: id, online: true, __hub: true });
          const x = W[id]; x.tx = x.x = 38 + Math.random() * 26; x.ty = x.y = 13 + Math.random() * 16;
        }
        if (S[id]) S[id].fell = true;  // their scripted falls never hit a real band's worker
      }
      const mm = Object.assign({}, m, { dev: id, __hub: true });
      if (m.type === "event") {
        if (typeof bandEvent === "function") bandEvent(mm);   // the page's site totals: alerts answered, fall checks, help calls
        if (m.ev === "fall") return;   // the first knock: the band is still checking (shown once it counts down)
        if (m.ev === "help") return fell(id, m.dev, m.detail === "button");
        if (m.ev === "fall_cancel") return clearFall(id, "Fall cancelled on the band");
        if (m.ev === "help_clear") return clearFall(id, "Help cleared on the band");
        return simIngest(mm);
      }
      simIngest(mm);
      if (m.type === "telemetry") {
        const prev = fallSt[m.dev], now = m.fall_st || "none";
        fallSt[m.dev] = now;
        // straight from none to help (no check / countdown) = the SOS double click
        if ((now === "countdown" || now === "help") && prev !== "countdown" && prev !== "help") fell(id, m.dev, now === "help" && prev === "none");
        if (now === "none" && (prev === "countdown" || prev === "help")) clearFall(id, "Back up");
        warm(id, m);
      }
    }

    // the heat map from our data: a spot on the ground at the real worker, from the band's heat RISK only
    // (ok / caution / warning / danger = safety status). Never from body data (skin, core, heart rate): those
    // stay on the worker's own phone. The spot goes in the page's HOT_LIVE (drawn on the Heat layer only),
    // not in HOT, so it does not change the page's simulated ground heat / WBGT or the rest targets.
    function warm(id, m) {
      const x = W[id]; if (!x || typeof HOT_LIVE === "undefined") return;
      let h = heat[id];
      if (!h) { h = [x.x, x.y, 9, 0]; heat[id] = h; HOT_LIVE.push(h); }
      h[3] = { ok: 0.25, caution: 0.5, warning: 0.8, danger: 0.95 }[m.risk] ?? 0.25;
    }
    setInterval(() => {
      for (const id of taken.keys()) {
        const x = W[id], s = S[id];
        if (x && heat[id]) { heat[id][0] = x.x; heat[id][1] = x.y; }
        // keep their simulator from walking the real worker to the shade tent (the band decides breaks)
        if (s && !(x && x.fallUntil > Date.now())) { s.state = "working"; s.core = 37.2; s.flagged = false; s.reminded = false; }
      }
    }, 500);

    function setChip(up) {
      hubUp = up;
      const t = $("srcTxt"), b = $("src");
      if (!t || !b) return;
      const n = up ? liveBands() : 0;  // "live" only while a real band is sending, not just because the hub is up
      // a band in demo mode, a test feed or the hub's simulator sends made-up readings: never called live
      const dm = n ? 0 : up ? count("demo") : 0, tf = n || dm ? 0 : up ? count("test") : 0, hs = n || dm || tf ? 0 : up ? count("sim") : 0, crew = SIM ? " + simulated crew" : "";
      const un = n || dm || tf || hs ? 0 : up ? count("unknown") : 0;   // a band whose route the hub has not given yet
      t.textContent = n ? (SIM ? "Live band + simulated crew" : "Live bands only") : dm ? "Band in demo mode" + crew : tf ? "Test feed" + crew : hs ? "Hub simulator" + crew : un ? "Checking a band" + crew : (SIM ? "Simulated crew" : up ? "No band online" : "Hub offline");
      b.style.setProperty("--c", n ? "var(--mint)" : "var(--amber)");
      b.title = (up ? (n ? n + " band(s) live" : dm ? dm + " band(s) in demo mode: readings made up" : tf ? tf + " band(s) from a test feed: not a real band" : hs ? hs + " band(s) from the hub simulator" : un ? un + " band(s) found: checking with the hub how they are linked" : "Hub connected, no band online") : "Hub not reachable") + " · SafeFlow hub " + HUB;
      window.SFBridge.chip = { t: t.textContent, live: !!n };
    }
    const src = $("src");
    if (src) src.onclick = null;       // their MQTT connect box: the hub stream replaces it
    if (LIVE) { setChip(false); stream(onMsg, (up) => { setChip(up); if (up) { seedState(onMsg); routes(); } }); setInterval(() => setChip(hubUp), 2000); setInterval(() => { if (hubUp) routes(); }, 10e3); }
    else { const t = $("srcTxt"); if (t) t.textContent = "Simulated crew"; }
  }

  // ------------------------------------------------------------------ worker-app.html
  function workerApp() {
    const sf = window.__sf;
    const phone = window.SF_MODE === "now" || (!window.SF_MODE && innerWidth < 1100);
    if (!sf || !phone || !LIVE) return;
    const want = q.get("dev") || "arm-fab0";
    let dev = null, live = false, ready = false;
    const early = [];                  // stream messages that came before the first route check
    // the phone's "Hold: I'm OK" on a fall / help screen reaches ITS band only (fall cancel), through the hub
    sf.cmd = (cmd) => postCmd(dev || want, cmd);
    // a test feed names itself in the hub's route (e.g. "mqtt:kitfeed-TEST-FEED:0"): it copies a band, so the phone never
    // calls it live (sf.H.test, labelled like a simulated band). Checked before the phone turns live, then every 10 s.
    async function route() {
      try {
        const st = await (await fetch(HUB + "/api/state", { cache: "no-store" })).json();
        const d = (st.devices || {})[dev || want];
        if (d) sf.H.test = /test.?feed/i.test(String(d.route || ""));
      } catch (e) { /* hub down: the stream retries */ }
    }
    const take = (m) => {
      if (m.role === "robot" || m.type === "cmd") return;
      if (!dev) { dev = m.dev === want ? want : (m.type === "telemetry" ? m.dev : null); if (dev && dev !== want) route(); }
      if (m.dev !== dev && m.dev !== want) return;
      if (m.dev === want) dev = want;
      if (!live) { live = true; sf.goLive(); }
      sf.onBandMessage(m);
    };
    const onMsg = (m) => { if (ready) take(m); else if (early.length < 100) early.push(m); };
    const s = stream(onMsg, async (up) => {
      if (!up) return;
      await route(); await seedState(take);
      if (!ready) { ready = true; early.splice(0).forEach(take); }
    });
    setInterval(() => { if (s.up) route(); }, 10e3);
  }

  if (typeof window.ingest === "function" && typeof window.send === "function") siteLead();
  else if (window.__sf) workerApp();
})();
