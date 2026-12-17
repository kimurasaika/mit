"""Replays and summary plots.

write_html(logs, path, title=..., note=...)   ONE self-contained HTML file (inline JS + inline
    JSON, no CDN, no external URL). One canvas per log, side by side, one shared time slider,
    play / pause and speed. Draws: field grid, shed (if any), vehicle path, swept footprint until
    stop, S_p ring (union of discs around the receivers; GO green / SLOW amber / STOP red, with
    the command written in the HUD too), vehicle footprint + heading + receivers, pendulum load,
    true worker (body, arm tag, facing), estimated worker (vehicle-frame fix shown with the
    vehicle's true pose) with its 2-sigma ellipse, reachable disc, range ring when only a range
    is known, map nodes (relative maps rigidly aligned to truth for display only), anchors, and
    a health badge per worker (risk, k_total). Frames come from sim.Log.frames (VIZ_HZ).
write_png(logs, path, baselines=None, extra=None)   matplotlib summary: range vs S_p, command
    timeline, true clearance (no-safety baseline dashed), plus an optional extra panel.
write_jos3_png(...)   S_p and k_total over the JOS-3 shift with the armband risk band.

Not safety-certified. A design study.
"""
from __future__ import annotations

import json
import math
from typing import Callable, Optional, Sequence

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

from .jos3_bridge import RISKS  # noqa: E402

CMD_COLORS = {"GO": "#0aac23", "SLOW": "#fbb315", "STOP": "#dc3c3d"}   # status palette
SERIES = ["#257de0", "#f47230", "#00b894", "#f2a600"]                  # categorical, fixed order
RISK_COLORS = {"ok": "#0aac23", "caution": "#f2a600", "warning": "#f18a59",
               "danger": "#dc3c3d", "unknown": "#9c9c9c"}
TEXT = "#191919"
TEXT2 = "#666666"


# ====================================================================== HTML
def _panel(log) -> dict:
    used = sorted({fv[9] for fr in log.frames for fv in fr["v"]})
    remap = {u: i for i, u in enumerate(used)}
    frames = []
    for fr in log.frames:
        f = dict(fr)
        f["v"] = [fv[:9] + [remap[fv[9]]] + fv[10:] for fv in fr["v"]]
        frames.append(f)
    xs, ys = [], []                 # view box: where things actually were (+ path starts)
    for v in log.vspecs:
        xs.append(v.path[0][0])
        ys.append(v.path[0][1])
    for fr in log.frames:
        for w in fr["w"]:
            xs.append(w[0])
            ys.append(w[1])
        for v in fr["v"]:
            xs.append(v[0])
            ys.append(v[1])
    for a in log.scenario.anchors:
        xs.append(a.x)
        ys.append(a.y)
    for ob in log.scenario.meta.get("obstacles", []):
        xs += [ob[0], ob[2]]
        ys += [ob[1], ob[3]]
    m = log.metrics()
    mdict = dict(collision=m.collision, moving_contact=m.moving_contact,
                 min_clearance=round(m.min_clearance, 2),
                 first_stop=None if math.isnan(m.first_stop_t) else round(m.first_stop_t, 2),
                 stops=m.stop_count, nuisance=m.nuisance_stops,
                 pct_stopped=round(m.pct_stopped, 1), failsafe_frames=m.failsafe_frames)
    events = [[round(t, 2), vid, cmd, "; ".join(rs[:2])] for t, vid, cmd, rs in log.events()]
    return dict(
        label=log.label, tech=log.tech, note=log.scenario.note, seed=log.seed,
        safety=log.safety, brake_policy=log.brake_policy,
        workers=log.worker_ids,
        wbody=log.wbody, wheight=log.wheight,
        vehicles=[dict(id=v.id, length=v.length, width=v.width, path=v.path,
                       a=round(log.ctrl[v.id]["a"], 2), T_r=round(log.ctrl[v.id]["T_r"], 2),
                       swing=round(log.ctrl[v.id]["swing"], 2)) for v in log.vspecs],
        anchors=[[a.id, a.x, a.y] for a in log.scenario.anchors],
        obstacles=log.scenario.meta.get("obstacles", []),
        map_mode=log.scenario.map_mode,
        bbox=[min(xs), min(ys), max(xs), max(ys)] if xs else [0, 0, 100, 60],
        reasons=[" | ".join(log.reason_table[u][:3]) for u in used],
        frames=frames, metrics=mdict, events=events[:200],
    )


def _need_ticks(logs) -> None:
    """A Log stopped before its first tick (sim.run stop_event set at once) is metrics-only."""
    for lg in logs:
        if len(lg.t) == 0:
            raise ValueError("Log %r has 0 ticks (stopped before the first tick): metrics only, nothing to draw"
                             % getattr(lg, "name", "?"))


def write_html(logs: Sequence, path: str, title: str = "", note: str = "") -> str:
    """One self-contained HTML file for one log or a list of logs (shown side by side)."""
    logs = list(logs) if isinstance(logs, (list, tuple)) else [logs]
    _need_ticks(logs)
    data = dict(title=title or logs[0].name, note=note, risks=list(RISKS),
                cmd_colors=CMD_COLORS, risk_colors=RISK_COLORS,
                panels=[_panel(lg) for lg in logs])
    js = json.dumps(data, separators=(",", ":"), allow_nan=False).replace("</", "<\\/")
    html = _HTML.replace("__TITLE__", _esc(data["title"])).replace("__DATA__", js)
    with open(path, "w", encoding="utf-8", newline="\n") as f:
        f.write(html)
    return path


def _esc(s: str) -> str:
    return s.replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;")


_HTML = r"""<!DOCTYPE html>
<html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>__TITLE__</title>
<style>
.viz-root{color-scheme:light;--surface:#ffffff;--surface2:#f6f6f6;--text:#191919;--text2:#666666;
 --grid:#e6e6e6;--border:#d9d9d9;font:14px/1.4 system-ui,-apple-system,"Segoe UI",sans-serif;
 color:var(--text);background:var(--surface);margin:0;padding:12px 16px}
body{margin:0}
h1{font-size:18px;margin:0 0 2px}
.sub{color:var(--text2);font-size:12px;margin-bottom:8px}
.ctrl{display:flex;gap:10px;align-items:center;flex-wrap:wrap;margin:6px 0 10px;
 position:sticky;top:0;background:var(--surface);padding:6px 0;z-index:2;border-bottom:1px solid var(--border)}
.ctrl input[type=range]{flex:1;min-width:240px}
button,select{font:inherit;padding:3px 10px;border:1px solid var(--border);border-radius:6px;background:var(--surface2);color:var(--text)}
#tlabel{font-variant-numeric:tabular-nums;min-width:72px}
.panels{display:flex;flex-wrap:wrap;gap:14px}
.panel{flex:1 1 520px;max-width:900px;border:1px solid var(--border);border-radius:8px;padding:8px}
.panel h2{font-size:15px;margin:0 0 2px}
.panel .pn{color:var(--text2);font-size:12px;margin-bottom:4px}
canvas{width:100%;height:auto;background:var(--surface);border-radius:4px;display:block}
.hud{font-size:12px;font-variant-numeric:tabular-nums;margin-top:4px;min-height:34px}
.chip{display:inline-block;padding:0 6px;border-radius:4px;color:#fff;font-weight:600;margin-right:4px}
.chip.SLOW{color:#191919}
.why{color:var(--text2)}
.met{font-size:12px;margin-top:4px}
.met b{font-variant-numeric:tabular-nums}
details{font-size:12px;margin-top:4px}
table{border-collapse:collapse;font-size:12px}
td,th{border-bottom:1px solid var(--grid);padding:2px 6px;text-align:left;vertical-align:top}
.legend{font-size:12px;color:var(--text2);margin-top:10px;display:flex;flex-wrap:wrap;gap:4px 16px}
.sw{display:inline-block;width:12px;height:12px;border-radius:2px;vertical-align:-2px;margin-right:4px}
.disc{font-size:11px;color:var(--text2);margin-top:12px}
</style></head>
<body><div class="viz-root">
<h1 id="title"></h1><div class="sub" id="note"></div>
<div class="ctrl">
 <button id="play" aria-label="play or pause">Play</button>
 <input id="slider" type="range" min="0" max="0" value="0" step="1" aria-label="time">
 <span id="tlabel">t = 0.0 s</span>
 <label>speed <select id="speed"><option>0.25</option><option>0.5</option><option selected>1</option><option>2</option><option>4</option></select></label>
</div>
<div class="panels" id="panels"></div>
<div class="legend" id="legend"></div>
<div class="disc">proxsim design study, simulated data. Not safety-certified. The design follows the idea of ISO/TS 15066 speed and separation monitoring; it does not claim compliance with any standard.</div>
</div>
<script type="application/json" id="data">__DATA__</script>
<script>
(function(){
const D = JSON.parse(document.getElementById('data').textContent);
const CMD = ['GO','SLOW','STOP'];
const CC = D.cmd_colors, RC = D.risk_colors;
document.getElementById('title').textContent = D.title;
document.getElementById('note').textContent = D.note || '';
const panelsEl = document.getElementById('panels');
const P = D.panels.map((p, idx) => {
  const el = document.createElement('div'); el.className = 'panel';
  const m = p.metrics;
  el.innerHTML = '<h2></h2><div class="pn"></div><canvas width="900" height="560"></canvas>' +
    '<div class="hud"></div><div class="met"></div>' +
    '<details><summary>decision events (table view)</summary><table><thead><tr><th>t (s)</th><th>vehicle</th><th>cmd</th><th>reason</th></tr></thead><tbody></tbody></table></details>';
  el.querySelector('h2').textContent = p.label + '  [' + p.tech + (p.safety ? '' : ', NO SAFETY') + ']';
  el.querySelector('.pn').textContent = p.note || '';
  el.querySelector('.met').innerHTML = 'collision <b>' + (m.collision ? 'YES' : 'no') + '</b> · min clearance <b>' +
    m.min_clearance + ' m</b> · first STOP <b>' + (m.first_stop === null ? '-' : m.first_stop + ' s') +
    '</b> · stops <b>' + m.stops + '</b> · nuisance <b>' + m.nuisance + '</b> · stopped <b>' + m.pct_stopped + '%</b>';
  const tb = el.querySelector('tbody');
  p.events.forEach(e => { const tr = document.createElement('tr');
    e.forEach(c => { const td = document.createElement('td'); td.textContent = c; tr.appendChild(td); }); tb.appendChild(tr); });
  panelsEl.appendChild(el);
  const cv = el.querySelector('canvas');
  // view box: fit content, keep aspect of the canvas
  let [x0, y0, x1, y1] = p.bbox; const pad = 4;
  x0 -= pad; y0 -= pad; x1 += pad; y1 += pad;
  let w = Math.max(x1 - x0, 16), h = Math.max(y1 - y0, 10);
  const asp = cv.width / cv.height;
  if (w / h > asp) { const nh = w / asp; y0 -= (nh - h) / 2; h = nh; } else { const nw = h * asp; x0 -= (nw - w) / 2; w = nw; }
  return {p, el, cv, ctx: cv.getContext('2d'), x0, y0, s: cv.width / w, hud: el.querySelector('.hud')};
});
const nF = Math.max(...P.map(q => q.p.frames.length));
const slider = document.getElementById('slider'); slider.max = nF - 1;
const tlabel = document.getElementById('tlabel');

function draw(q, k) {
  const {p, ctx, cv, x0, y0, s} = q;
  const fr = p.frames[Math.min(k, p.frames.length - 1)];
  const X = x => (x - x0) * s, Y = y => cv.height - (y - y0) * s;
  ctx.clearRect(0, 0, cv.width, cv.height);
  // grid 5 m
  ctx.strokeStyle = '#eeeeee'; ctx.lineWidth = 1; ctx.beginPath();
  const gx0 = Math.floor(x0 / 5) * 5, gy0 = Math.floor(y0 / 5) * 5;
  for (let gx = gx0; gx < x0 + cv.width / s; gx += 5) { ctx.moveTo(X(gx), 0); ctx.lineTo(X(gx), cv.height); }
  for (let gy = gy0; gy < y0 + cv.height / s; gy += 5) { ctx.moveTo(0, Y(gy)); ctx.lineTo(cv.width, Y(gy)); }
  ctx.stroke();
  // scale bar 5 m
  ctx.fillStyle = '#666'; ctx.fillRect(10, cv.height - 14, 5 * s, 3);
  ctx.font = '12px system-ui'; ctx.fillText('5 m', 12, cv.height - 18);
  // obstacles
  p.obstacles.forEach(o => { ctx.fillStyle = '#cfcfcf'; ctx.fillRect(X(o[0]), Y(o[3]), (o[2] - o[0]) * s, (o[3] - o[1]) * s);
    ctx.fillStyle = '#666'; ctx.fillText('shed (blocks radio)', X(o[0]) + 4, Y(o[1]) - 6); });
  // paths
  ctx.setLineDash([6, 6]); ctx.strokeStyle = '#b0b0b0'; ctx.lineWidth = 2;
  p.vehicles.forEach(v => { ctx.beginPath(); v.path.forEach((pt, i) => i ? ctx.lineTo(X(pt[0]), Y(pt[1])) : ctx.moveTo(X(pt[0]), Y(pt[1]))); ctx.stroke(); });
  ctx.setLineDash([]);
  // sweeps
  fr.sweep.forEach(([i, hull]) => { const c = CC[CMD[fr.v[i][6]]];
    ctx.beginPath(); hull.forEach((pt, n) => n ? ctx.lineTo(X(pt[0]), Y(pt[1])) : ctx.moveTo(X(pt[0]), Y(pt[1]))); ctx.closePath();
    ctx.globalAlpha = 0.12; ctx.fillStyle = c; ctx.fill(); ctx.globalAlpha = 0.5; ctx.setLineDash([3, 3]); ctx.strokeStyle = c; ctx.lineWidth = 1; ctx.stroke(); ctx.setLineDash([]); ctx.globalAlpha = 1; });
  // S_p rings (union of discs around receivers)
  fr.v.forEach(v => { const c = CC[CMD[v[4]]], R = v[5] * s;
    ctx.beginPath(); v[7].forEach(r => { ctx.moveTo(X(r[0]) + R, Y(r[1])); ctx.arc(X(r[0]), Y(r[1]), R, 0, 2 * Math.PI); });
    ctx.globalAlpha = 0.07; ctx.fillStyle = c; ctx.fill('nonzero'); ctx.globalAlpha = 0.85; ctx.strokeStyle = c; ctx.lineWidth = 2; ctx.stroke(); ctx.globalAlpha = 1; });
  // anchors
  p.anchors.forEach(a => { ctx.fillStyle = '#191919'; ctx.beginPath(); ctx.moveTo(X(a[1]), Y(a[2]) - 7); ctx.lineTo(X(a[1]) - 6, Y(a[2]) + 5); ctx.lineTo(X(a[1]) + 6, Y(a[2]) + 5); ctx.closePath(); ctx.fill(); ctx.fillText(a[0], X(a[1]) + 8, Y(a[2]) + 4); });
  // vehicles
  fr.v.forEach((v, i) => { const sp = p.vehicles[i], c = CC[CMD[v[6]]];
    ctx.save(); ctx.translate(X(v[0]), Y(v[1])); ctx.rotate(-v[2]);
    ctx.fillStyle = c; ctx.globalAlpha = 0.85; ctx.fillRect(-sp.length / 2 * s, -sp.width / 2 * s, sp.length * s, sp.width * s);
    ctx.globalAlpha = 1; ctx.strokeStyle = '#191919'; ctx.lineWidth = 1.5; ctx.strokeRect(-sp.length / 2 * s, -sp.width / 2 * s, sp.length * s, sp.width * s);
    ctx.beginPath(); ctx.moveTo(sp.length / 2 * s - 2, 0); ctx.lineTo(sp.length / 2 * s + 10, 0); ctx.stroke(); ctx.restore();
    v[7].forEach(r => { ctx.fillStyle = '#191919'; ctx.beginPath(); ctx.arc(X(r[0]), Y(r[1]), 3, 0, 2 * Math.PI); ctx.fill(); });
    if (v[8]) { ctx.strokeStyle = '#5a3d1e'; ctx.lineWidth = 2; ctx.beginPath(); ctx.moveTo(X(v[8][2]), Y(v[8][3])); ctx.lineTo(X(v[8][0]), Y(v[8][1])); ctx.stroke();
      ctx.fillStyle = '#8a5a2b'; ctx.beginPath(); ctx.arc(X(v[8][0]), Y(v[8][1]), Math.max(0.3 * s, 4), 0, 2 * Math.PI); ctx.fill(); }
    ctx.fillStyle = '#191919'; ctx.fillText(sp.id, X(v[0]) + 6, Y(v[1]) - sp.width / 2 * s - 6); });
  // map nodes
  fr.map.forEach(n => { ctx.strokeStyle = '#6a4ce2'; ctx.lineWidth = 1.5; ctx.beginPath(); ctx.ellipse(X(n[1]), Y(n[2]), Math.max(n[3] * s, 2), Math.max(n[4] * s, 2), -n[5], 0, 2 * Math.PI); ctx.stroke();
    ctx.fillStyle = '#6a4ce2'; ctx.fillRect(X(n[1]) - 3, Y(n[2]) - 3, 6, 6); });
  // range rings (range only, no 2D fix)
  fr.rings.forEach(r => { ctx.strokeStyle = '#9c9c9c'; ctx.setLineDash([2, 4]); ctx.lineWidth = 1; ctx.beginPath(); ctx.arc(X(r[2]), Y(r[3]), r[4] * s, 0, 2 * Math.PI); ctx.stroke(); ctx.setLineDash([]); });
  // reach discs + estimates
  fr.reach.forEach(r => { ctx.strokeStyle = '#f47230'; ctx.setLineDash([5, 4]); ctx.lineWidth = 1.5; ctx.beginPath(); ctx.arc(X(r[1]), Y(r[2]), r[3] * s, 0, 2 * Math.PI); ctx.stroke(); ctx.setLineDash([]); });
  fr.est.forEach(e => { ctx.strokeStyle = '#257de0'; ctx.lineWidth = 2; ctx.beginPath(); ctx.ellipse(X(e[2]), Y(e[3]), Math.max(e[4] * s, 2), Math.max(e[5] * s, 2), -e[6], 0, 2 * Math.PI); ctx.stroke();
    ctx.beginPath(); ctx.moveTo(X(e[2]) - 5, Y(e[3])); ctx.lineTo(X(e[2]) + 5, Y(e[3])); ctx.moveTo(X(e[2]), Y(e[3]) - 5); ctx.lineTo(X(e[2]), Y(e[3]) + 5); ctx.stroke(); });
  // true workers + badges
  fr.w.forEach((w, j) => { const r = p.wbody[j] * s;
    ctx.fillStyle = '#191919';
    if (w[3]) { ctx.save(); ctx.translate(X(w[0]), Y(w[1])); ctx.rotate(-w[2]); ctx.beginPath(); ctx.ellipse(0, 0, p.wheight[j] / 2 * s, r, 0, 0, 2 * Math.PI); ctx.fill(); ctx.restore(); }
    else { ctx.beginPath(); ctx.arc(X(w[0]), Y(w[1]), Math.max(r, 4), 0, 2 * Math.PI); ctx.fill();
      ctx.strokeStyle = '#191919'; ctx.lineWidth = 2; ctx.beginPath(); ctx.moveTo(X(w[0]), Y(w[1])); ctx.lineTo(X(w[0]) + Math.cos(w[2]) * 12, Y(w[1]) - Math.sin(w[2]) * 12); ctx.stroke(); }
    ctx.fillStyle = '#257de0'; ctx.beginPath(); ctx.arc(X(w[4]), Y(w[5]), 3, 0, 2 * Math.PI); ctx.fill();
    const risk = D.risks[w[8]], txt = p.workers[j] + ' · ' + risk + ' · k ' + w[6].toFixed(2) + (w[7] ? '' : ' · CANNOT EVADE');
    const bx = X(w[0]) + 10, by = Y(w[1]) + 14, tw = ctx.measureText(txt).width;
    ctx.fillStyle = 'rgba(255,255,255,0.85)'; ctx.fillRect(bx - 2, by - 12, tw + 18, 16);
    ctx.fillStyle = RC[risk]; ctx.fillRect(bx, by - 9, 10, 10); ctx.fillStyle = '#191919'; ctx.fillText(txt, bx + 14, by); });
  // HUD
  q.hud.innerHTML = '';
  fr.v.forEach((v, i) => { const d = document.createElement('div'); const cmd = CMD[v[4]], act = CMD[v[6]];
    const chip = '<span class="chip ' + cmd + '" style="background:' + CC[cmd] + '">' + cmd + '</span>';
    d.innerHTML = chip + '<b>' + p.vehicles[i].id + '</b> v ' + v[3].toFixed(2) + ' m/s · S_p ' + v[5].toFixed(1) + ' m' +
      (act !== cmd ? ' · actuator ' + act : '') + (p.vehicles[i].swing > 0 ? ' · swing ' + (v[10] * 57.3).toFixed(0) + '°' : '') +
      ' <span class="why"></span>';
    d.querySelector('.why').textContent = '— ' + (p.reasons[v[9]] || '');
    q.hud.appendChild(d); });
}
let k = 0, playing = false, last = null;
function render() { P.forEach(q => draw(q, k)); const fr = P[0].p.frames[Math.min(k, P[0].p.frames.length - 1)]; tlabel.textContent = 't = ' + fr.t.toFixed(1) + ' s'; slider.value = k; }
slider.addEventListener('input', () => { k = +slider.value; render(); });
const playBtn = document.getElementById('play');
playBtn.addEventListener('click', () => { playing = !playing; playBtn.textContent = playing ? 'Pause' : 'Play'; last = null; if (playing) requestAnimationFrame(tick); });
document.addEventListener('keydown', e => { if (e.code === 'Space' && e.target.tagName !== 'SELECT') { e.preventDefault(); playBtn.click(); } });
let acc = 0;
function tick(ts) { if (!playing) return; if (last !== null) { const fr = P[0].p.frames; const dtf = fr.length > 1 ? fr[1].t - fr[0].t : 0.1;
  acc += (ts - last) / 1000 * (+document.getElementById('speed').value); while (acc >= dtf) { acc -= dtf; k++; } if (k >= nF - 1) { k = nF - 1; playing = false; playBtn.textContent = 'Play'; } render(); }
  last = ts; requestAnimationFrame(tick); }
const lg = document.getElementById('legend');
const items = [['#0aac23', 'GO (ring, vehicle)'], ['#fbb315', 'SLOW'], ['#dc3c3d', 'STOP'], ['#257de0', 'estimated worker, 2-sigma ellipse (vehicle-frame fix)'],
  ['#f47230', 'reachable disc until the vehicle stops'], ['#9c9c9c', 'range ring (range only)'], ['#6a4ce2', 'map node + 2-sigma'], ['#8a5a2b', 'hanging load'], ['#191919', 'true worker (arm tag = blue dot)']];
items.forEach(([c, t]) => { const s = document.createElement('span'); s.innerHTML = '<span class="sw" style="background:' + c + '"></span>'; s.appendChild(document.createTextNode(t)); lg.appendChild(s); });
render();
})();
</script></body></html>
"""


# ====================================================================== PNG
def _pick_vehicle(log) -> int:
    if log.clear.size == 0:
        return 0
    return int(np.argmin(np.nanmin(log.clear, axis=(0, 2))))


def write_png(logs: Sequence, path: str, baselines: Optional[Sequence] = None,
              extra: Optional[Callable] = None, title: str = "") -> str:
    """Summary figure: range vs S_p, command timeline, clearance (+ optional extra panel).
    extra(ax) draws a 4th panel. logs / baselines: one Log or a list."""
    logs = list(logs) if isinstance(logs, (list, tuple)) else [logs]
    if baselines is not None and not isinstance(baselines, (list, tuple)):
        baselines = [baselines]
    _need_ticks(logs)
    n = 4 if extra else 3
    fig, axes = plt.subplots(n, 1, figsize=(10, 2.7 * n + 0.6), constrained_layout=True)
    ax1, ax2, ax3 = axes[0], axes[1], axes[2]
    rows = []
    for li, lg in enumerate(logs):
        c = SERIES[li % len(SERIES)]
        i = _pick_vehicle(lg)
        r = np.where(np.isfinite(lg.r_dec[:, i]), lg.r_dec[:, i], np.nan)
        ax1.plot(lg.t, r, color=c, lw=2, label=f"{lg.label}: r estimate")
        ax1.plot(lg.t, lg.S_p[:, i], color=c, lw=1.5, ls="--", label=f"{lg.label}: S_p")
        for vi, vid in enumerate(lg.vehicle_ids):
            rows.append((f"{lg.label}\n{vid}", lg.t, lg.cmd[:, vi]))
        clr = np.nanmin(lg.clear[:, i, :], axis=1) if lg.clear.shape[2] else np.full(len(lg.t), np.nan)
        ax3.plot(lg.t, clr, color=c, lw=2, label=f"{lg.label} ({lg.vehicle_ids[i]})")
    for bi, bl in enumerate(baselines or []):
        i = _pick_vehicle(bl)
        clr = np.nanmin(bl.clear[:, i, :], axis=1)
        ax3.plot(bl.t, clr, color=TEXT2, lw=1.5, ls=":" if bi else "--",
                 label=f"no-safety baseline: {bl.label}")
    ax1.set_ylabel("m")
    ax1.set_title("Range to the reported worker vs protective distance S_p", loc="left", fontsize=11)
    top = np.nanmax([np.nanmax(np.where(np.isfinite(lg.S_p), lg.S_p, np.nan)) for lg in logs])
    ax1.set_ylim(0, max(10.0, 1.6 * float(top)) if np.isfinite(top) else 30.0)
    ax1.legend(fontsize=8, ncol=2, frameon=False)
    # command timeline
    for yi, (lab, t, cm) in enumerate(rows):
        for code, name in enumerate(("GO", "SLOW", "STOP")):
            mask = cm == code
            if not mask.any():
                continue
            edges = np.diff(np.concatenate([[0], mask.astype(int), [0]]))
            starts, ends = np.nonzero(edges == 1)[0], np.nonzero(edges == -1)[0]
            dt = t[1] - t[0] if len(t) > 1 else 0.05
            ax2.broken_barh([(t[s], (e - s) * dt) for s, e in zip(starts, ends)], (yi - 0.35, 0.7),
                            facecolors=CMD_COLORS[name])
    ax2.set_yticks(range(len(rows)))
    ax2.set_yticklabels([r[0] for r in rows], fontsize=7)
    ax2.set_ylim(-0.6, len(rows) - 0.4)
    ax2.invert_yaxis()
    ax2.set_title("Decision timeline (green GO, amber SLOW, red STOP)", loc="left", fontsize=11)
    handles = [plt.Rectangle((0, 0), 1, 1, color=CMD_COLORS[k]) for k in ("GO", "SLOW", "STOP")]
    ax2.legend(handles, ["GO", "SLOW", "STOP"], fontsize=8, ncol=3, frameon=False, loc="lower right")
    lo = min(0.0, min(float(np.nanmin(lg.clear)) for lg in logs))
    hi = max(float(np.nanmax(np.nanmin(lg.clear, axis=2))) for lg in logs)
    ax3.set_ylim(lo - 1.0, min(max(10.0, 1.2 * hi), 30.0))
    ax3.axhline(0.0, color=CMD_COLORS["STOP"], lw=1)
    ax3.text(0.01, 0.02, "contact (clearance 0)", transform=ax3.get_yaxis_transform(), fontsize=8,
             color=TEXT2, va="bottom")
    ax3.set_ylabel("m")
    ax3.set_title("True clearance worker body to vehicle footprint / load", loc="left", fontsize=11)
    ax3.legend(fontsize=8, frameon=False)
    if extra:
        extra(axes[3])
    for ax in axes:
        ax.grid(True, color="#e6e6e6", lw=0.8)
        ax.spines[["top", "right"]].set_visible(False)
    for ax in (ax1, ax2, ax3):
        ax.set_xlabel("time (s)")
    fig.suptitle((title or logs[0].name) + "   (simulation, not safety-certified)", fontsize=12,
                 x=0.01, ha="left")
    fig.savefig(path, dpi=100)
    plt.close(fig)
    return path


def write_jos3_png(minutes: np.ndarray, S_p: np.ndarray, k_total: np.ndarray, risks: list,
                   samples: Sequence[tuple], path: str, title: str = "",
                   falls: Sequence[float] = (), removed: Sequence[float] = ()) -> str:
    """S_p (top) and k = S_p / S_p(healthy) for the same tractor (bottom) over the shift;
    background = armband risk band; samples = [(minute, label)] marked with vertical lines;
    falls = minutes of armband fall events (red markers); removed = minutes with the band off
    (machines hold: hatched)."""
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(10, 6.4), sharex=True, constrained_layout=True)
    for ax in (a1, a2):
        cur, start = risks[0], minutes[0]
        for m, rk in list(zip(minutes, risks))[1:] + [(minutes[-1] + 1, None)]:
            if rk != cur:
                ax.axvspan(start, m, color=RISK_COLORS.get(cur, "#9c9c9c"), alpha=0.16, lw=0)
                cur, start = rk, m
    a1.plot(minutes, S_p, color=SERIES[0], lw=2)
    a1.set_ylabel("S_p at cruise (m)")
    a1.set_title("Protective distance for the crossing tractor over the JOS-3 shift",
                 loc="left", fontsize=11)
    a2.plot(minutes, k_total, color=SERIES[1], lw=2)
    a2.set_ylabel("k = S_p / S_p(healthy)")
    for m in removed:
        for ax in (a1, a2):
            ax.axvspan(m - 0.5, m + 0.5, facecolor="none", edgecolor=TEXT2, hatch="//", lw=0)
    if len(falls):
        fy = [float(np.interp(m, minutes, S_p)) for m in falls]
        a1.scatter(falls, fy, marker="v", s=60, color=RISK_COLORS["danger"], zorder=5,
                   label="armband fall event")
        a1.legend(fontsize=8, frameon=False, loc="upper left")
    a2.set_xlabel("shift minute")
    for m, lab in samples:
        for ax in (a1, a2):
            ax.axvline(m, color=TEXT, lw=1, ls="--")
        a1.annotate(lab, (m, float(np.interp(m, minutes, S_p))), xytext=(4, 8),
                    textcoords="offset points", fontsize=8, color=TEXT)
    handles = [plt.Rectangle((0, 0), 1, 1, color=RISK_COLORS[r], alpha=0.35)
               for r in ("ok", "caution", "warning", "danger", "unknown")]
    a2.legend(handles, ["risk ok", "caution", "warning", "danger",
                        "unknown (band off / settling; hatched = band removed, machines hold)"],
              fontsize=8, ncol=5, frameon=False, loc="upper center",
              bbox_to_anchor=(0.5, -0.16), title="armband risk band (background)",
              title_fontsize=8)
    for ax in (a1, a2):
        ax.grid(True, color="#e6e6e6", lw=0.8)
        ax.spines[["top", "right"]].set_visible(False)
    fig.suptitle((title or "jos3_shift") + "   (simulation, not safety-certified)", fontsize=12,
                 x=0.01, ha="left")
    fig.savefig(path, dpi=100)
    plt.close(fig)
    return path
