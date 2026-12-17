"""Run the proxsim scenarios and write out/<name>.html, out/<name>.png, out/summary.md.

    python run_scenarios.py                         # all 11 scenarios
    python run_scenarios.py --only crossing_heat    # one (or a comma list)
    python run_scenarios.py --tech wifi_ftm         # ranging tech for every scenario but tech_compare
    python run_scenarios.py --mc 30                 # Monte Carlo seeds per row (map rows: 1 seed)
    python run_scenarios.py --only jos3_shift --jos3 path/to/stdout.jsonl
    python run_scenarios.py --only jos3_shift --jos3 run    # runs a temp COPY of the JOS-3 exe
    "$TEMP/program-copy.exe" --role armband --scenario full_shift --speed 0 --duration-min 240 \
        --truth | python run_scenarios.py --only jos3_shift --jos3 -       # stdin pipe (batch)

--jos3 - reads stdin to the end before the simulation starts (batch, not live): run the armband
sim with --speed 0. A partial run (--only) into the default out/ merges its rows into the existing
out/summary.md; give --out <dir> to keep a partial run apart.

Never run armband-system/.../program.exe in place (Windows locks it and the armband session's
relink fails): pipe from a copy, or use --jos3 run (jos3_bridge.run_program copies it).

Not safety-certified. A design study; every [est] constant must be measured before real use.
"""
from __future__ import annotations

import argparse
import io
import math
import os
import sys
import time
from pathlib import Path
from typing import Optional

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

from proxsim import scenarios as SC  # noqa: E402
from proxsim.health import envelope  # noqa: E402
from proxsim.jos3_bridge import Jos3JsonlHealth, shift_series  # noqa: E402
from proxsim.metrics import summarize_mc  # noqa: E402
from proxsim.params import P  # noqa: E402
from proxsim.predict import brake_tradeoff, pendulum_reach  # noqa: E402
from proxsim.safety import SafetyController  # noqa: E402
from proxsim.sim import run  # noqa: E402
from proxsim.viz import SERIES, write_html, write_jos3_png, write_png  # noqa: E402

ORDER = ["crossing", "crossing_heat", "fall_in_path", "panic_run", "body_block_nlos",
         "three_tractors_map", "cooling_robot_approach", "radio_dropout", "pendulum_load",
         "jos3_shift", "tech_compare", "construction_site"]
SLOW_TO_MC = {"three_tractors_map", "construction_site"}   # too slow for Monte Carlo: 1 seed
MC_ALWAYS = {"crossing", "crossing_heat"}    # at least MC_DEFAULT seeds (the headline rows)


# ---------------------------------------------------------------- helpers
def fmt(x, nd=2, unit=""):
    if x is None or (isinstance(x, float) and not math.isfinite(x)):
        return "-"
    return f"{x:.{nd}f}{unit}"


def baseline_cell(bl) -> str:
    m = bl.metrics()
    return (f"COLLISION (min {m.min_clearance:.2f} m)" if m.collision
            else f"no contact (min {m.min_clearance:.2f} m)")


class Row(dict):
    pass


def make_row(scenario, log, ms, bl, notes) -> Row:
    """ms = list of Metrics (1 or Monte Carlo)."""
    if len(ms) == 1:
        m = ms[0]
        coll = "YES" if m.collision else "0"
        return Row(scenario=scenario, tech=log.tech, collisions=coll,
                   min_clearance=fmt(m.min_clearance, 2, " m"),
                   first_stop=fmt(m.first_stop_t, 2, " s"), stops=str(m.stop_count),
                   nuisance=str(m.nuisance_stops), pct_stopped=fmt(m.pct_stopped, 0, " %"),
                   unneeded=fmt(m.unneeded_stop_pct, 0, " %"),
                   baseline=baseline_cell(bl) if bl is not None else "-", notes=notes)
    s = summarize_mc(ms)
    return Row(scenario=scenario, tech=log.tech, collisions=f"{s['collisions']}/{s['n']}",
               min_clearance=f"{s['min_clearance']:.2f} m (mean {s['mean_min_clearance']:.2f})",
               first_stop=fmt(s["first_stop_mean"], 2, " s (mean)"),
               stops=f"{s['stops_mean']:.1f}", nuisance=f"{s['nuisance_mean']:.2f} (mean)",
               pct_stopped=fmt(s["pct_stopped_mean"], 0, " %"),
               unneeded=fmt(s["unneeded_mean"], 0, " %"),
               baseline=baseline_cell(bl) if bl is not None else "-", notes=notes)


def mc_metrics(fn, kw, seeds, tech=None, **run_kw):
    args = {"tech": tech, **run_kw, **kw}          # a variant's own tech wins
    return [run(fn, seed=s, lean=True, **args).metrics() for s in seeds]


def sp_ratio(vspec, tech, env, var_r=None) -> tuple:
    """(S_p with env, S_p healthy, ratio) at cruise for THIS machine (not the health.py
    reference vehicle)."""
    c = SafetyController(vspec, P, tech=tech)
    sp = c.protective_distance(vspec.v_cruise, env, var_r)[0]
    sp_h = c.protective_distance(vspec.v_cruise, envelope(SC.healthy_state()), var_r)[0]
    return sp, sp_h, sp / sp_h


def tech_var_r(tech: str, seed: int = 0) -> Optional[float]:
    """Range variance of `tech` as the tracker reports it: median PairTrack var_r of a healthy
    reference crossing while the worker is within WATCH_RADIUS (None if the tag is never heard)."""
    ref = run("crossing", seed=seed, tech=tech, lean=True)
    sel = np.isfinite(ref.var_r[:, 0, 0]) & (ref.r_true[:, 0, 0] < P.WATCH_RADIUS)
    return float(np.median(ref.var_r[sel, 0, 0])) if sel.any() else None


# ---------------------------------------------------------------- page builders
class Runner:
    def __init__(self, out: Path, seed: int, tech, mc: int, jos3, html: bool = True):
        self.out, self.seed, self.tech, self.mc, self.jos3 = out, seed, tech, mc, jos3
        self.html = html
        self.rows: list[Row] = []
        self.written: list[Path] = []
        self.timings: dict = {}
        self.mc_cache: dict = {}

    def seeds(self, name):
        n = 1 if name in SLOW_TO_MC else self.mc
        if name in MC_ALWAYS:
            n = max(n, P.MC_DEFAULT)
        return list(range(self.seed, self.seed + max(n, 1)))

    def _write(self, name, logs, baselines, extra=None, title="", png_logs=None):
        if self.html:
            notes = []
            for lg in logs:                       # page note covers every variant (no repeats)
                n = lg.scenario.note
                if n and n not in notes:
                    notes.append(n)
            note = " | ".join(f"{lg.label}: {lg.scenario.note}" for lg in logs) \
                if len(notes) > 1 else (notes[0] if notes else "")
            self.written.append(Path(write_html(logs, str(self.out / f"{name}.html"),
                                                title=title or name, note=note)))
        self.written.append(Path(write_png(png_logs or logs, str(self.out / f"{name}.png"),
                                           baselines, extra=extra, title=title or name)))

    def mc_runs(self, name, fn, kw, lg):
        """Metrics of a page row: the page run + Monte Carlo seeds (cached per variant)."""
        key = (fn, tuple(sorted(kw.items())), self.tech)
        if key not in self.mc_cache:
            ms = [lg.metrics()]
            if len(self.seeds(name)) > 1:
                ms += mc_metrics(fn, kw, self.seeds(name)[1:], tech=self.tech)
            self.mc_cache[key] = ms
        return self.mc_cache[key]

    # ------------------------------------------------------------ generic
    def page(self, name):
        variants = SC.VARIANTS[name]
        logs = [run(fn, seed=self.seed, tech=self.tech, **kw) for fn, kw in variants]
        fn0, kw0 = variants[0]
        bl = run(fn0, seed=self.seed, tech=self.tech, safety=False, lean=True, **kw0)
        extra = getattr(self, f"extra_{name}", None)
        self._write(name, logs, [bl], extra=extra(logs) if extra else None)
        for (fn, kw), lg in zip(variants, logs):
            if fn != name and fn in SC.VARIANTS:     # reference run of another page
                continue
            ms = self.mc_runs(name, fn, kw, lg)
            note = getattr(self, f"note_{name}")(lg, logs, ms)
            label = name if len(variants) == 1 else f"{name} [{lg.label}]"
            self.rows.append(make_row(label, lg, ms, bl, note))
        return logs

    # ------------------------------------------------------------ notes per scenario
    def note_crossing(self, lg, logs, ms):
        app = lg.scenario.meta
        ev = [e for e in lg.events() if e[2] != "GO"]
        first = f"seed {lg.seed}: first action {ev[0][2]} at t={ev[0][0]:.2f} s" if ev \
            else f"seed {lg.seed}: no action"
        sp = sp_ratio(lg.vspecs[0], lg.tech, envelope(SC.healthy_state()))[0]
        return (f"healthy S_p at cruise {sp:.1f} m; worker steps out from the shed at "
                f"r={app.get('r_appear', float('nan')):.1f} m; {first}")

    def note_crossing_heat(self, lg, logs, ms):
        if lg.name == "crossing":
            return "healthy reference for the side-by-side page"
        env = envelope(SC.danger_state())
        sp_d, sp_h, k = sp_ratio(lg.vspecs[0], lg.tech, env)
        ms_h = self.mc_runs("crossing", "crossing", {}, logs[0])
        s_h, s_d = summarize_mc(ms_h), summarize_mc(ms)
        dt = s_h["first_stop_mean"] - s_d["first_stop_mean"]
        return (f"S_p at cruise {sp_d:.1f} m vs healthy {sp_h:.1f} m (k = {k:.2f} for this "
                f"tractor; badge k_total {env.k_total:.2f} is for the health.py reference "
                f"vehicle); mean over {s_d['n']} seeds: first STOP {dt:.2f} s earlier, mean min "
                f"clearance {s_d['mean_min_clearance']:.2f} m vs {s_h['mean_min_clearance']:.2f} m")

    def note_fall_in_path(self, lg, logs, ms):
        meta = lg.scenario.meta
        m = lg.metrics()
        why = next((r for r in m.first_stop_reasons() if "self-evade" in r), "")
        return (f"fall t={meta['fall_at']:.1f} s, armband fall event t="
                f"{meta['fall_event_t']:.1f} s; STOP t={m.first_stop_t:.2f} s "
                f"({'cannot self-evade rule' if why else 'range rule'}), latched to the end "
                f"(stopped {m.pct_stopped:.0f} % of the run)")

    def note_panic_run(self, lg, logs, ms):
        t0 = lg.extra["sprint_t0"].get("arm-02")
        ev = [e for e in lg.events() if e[2] != "GO"]
        slow = f"first action {ev[0][2]} t={ev[0][0]:.2f} s" if ev else "no action"
        k_badge = float(np.nanmax(lg.k_total))
        env = envelope(SC.HEALTH_PRESETS["impaired" if "impaired" in lg.label else "healthy"]())
        _, _, k = sp_ratio(lg.vspecs[0], lg.tech, env)
        return (f"sprint {P.SPRINT_SPEED:g} m/s starts t={fmt(t0)} s (trigger "
                f"{lg.scenario.meta['sprint_trigger']:.1f} m), faster than this envelope's v_h "
                f"{env.v_h:.2f} m/s: out-of-envelope, caught by TTC; {slow}; S_p ratio k = {k:.2f} "
                f"(badge {k_badge:.2f})")

    def note_body_block_nlos(self, lg, logs, ms):
        i = 0
        ok = np.isfinite(lg.r_est[:, i, 0]) & (lg.t > 0)
        nlos = lg.n_nlos.sum() / max(lg.n_ok.sum(), 1)
        if not ok.any():
            return f"seed {lg.seed}: tag never heard by the tractor (roster rule holds it)"
        err = lg.r_est[ok, i, 0] - lg.r_true[ok, i, 0]
        return (f"seed {lg.seed}: range error est-true mean {np.mean(err):+.2f} m, p95 "
                f"{np.percentile(err, 95):+.2f} m; NLOS-flagged {100 * nlos:.0f} % of ranges; "
                f"Z_NLOS {P.Z_NLOS_MARGIN_BY_TECH[lg.tech]:g} m")

    def note_three_tractors_map(self, lg, logs, ms):
        sel = lg.t > 5.0
        w, v = lg.map_rmse_w[sel], lg.map_rmse_v[sel]
        align = "after best rigid alignment (rotation/reflection free)" \
            if lg.scenario.map_mode == "relative" else "in the anchor frame"
        if not np.isfinite(w).any():
            rmse = (f"map not formed (no valid frames) with {lg.tech}"
                    + (" (2 Hz ranging is too sparse for the relative MDS map)"
                       if lg.tech == "wifi_ftm" else ""))
        else:
            rmse = (f"map RMSE workers mean {np.nanmean(w):.2f} m (p95 "
                    f"{np.nanpercentile(w, 95):.2f}), vehicles "
                    f"{fmt(float(np.nanmean(v)) if np.isfinite(v).any() else float('nan'))} m, "
                    f"{align}")
        return (f"{rmse}; corners rounded (r {P.TRACTOR_TURN_RADIUS:g} m); workers start 2.5-5 m "
                f"beside the lanes, inside S_p, so range-only SSM stops the tractors at once "
                f"(most stops counted as nuisance)")

    def note_construction_site(self, lg, logs, ms):
        from proxsim.site_construction import analyse
        a = analyse(lg)
        enc = ", ".join(f"{k} {'ok' if d.get('ok') else 'FAIL'}" + (f" {d['cmd']} t={d['t']:.2f} s"
                                                                   if d.get("t") is not None else "")
                        for k, d in a["encounters"].items())
        sm = lg.extra.get("sitemap") or {}
        lms = sm.get("landmarks", [])
        n_unk = sum(1 for r in lms if not r[1])
        n_loc = sum(1 for r in lms if not r[1] and r[3] is not None)
        area = sm["series"][-1][1] if sm.get("series") else None
        sel = lg.t > 5.0
        w = lg.map_rmse_w[sel]
        rm = f"{np.nanmean(w):.2f}" if np.isfinite(w).any() else "-"
        return (f"16 scripted walkers + backhoe (digs, drives) + crane with a 4 m wrecking ball; "
                f"encounters {enc}; unplanned STOP s {a['unplanned_stop_s']}; site map "
                f"{area} m2 walked at the end, anchors located by the crew {n_loc}/{n_unk}, worker "
                f"map RMSE mean {rm} m (anchor frame)")

    def note_cooling_robot_approach(self, lg, logs, ms):
        t0, t1 = lg.scenario.meta["close_t"]
        win = (lg.t >= t0) & (lg.t <= t1)
        vmax = float(np.max(lg.vv[win, 0]))
        moving = np.nonzero((lg.t > t1) & (lg.vv[:, 0] > P.V_STOPPED))[0]
        t_res = lg.t[moving[0]] if len(moving) else float("nan")
        clr = float(np.nanmin(lg.clear[win, 0, :]))
        return (f"worker next to the robot t={t0:g}-{t1:g} s (clearance >= {clr:.2f} m): robot max "
                f"speed {vmax:.2f} m/s; moves again t={fmt(t_res)} s after the worker leaves; "
                f"baseline contact = robot never stops at the worker")

    def note_radio_dropout(self, lg, logs, ms):
        m = lg.metrics()
        meta = lg.scenario.meta
        d0, d1 = meta["dropout"]
        fs = [s for s in m.stops if any("no fresh range" in r or "never heard" in r
                                        for r in s.reasons)]
        if fs:
            s = fs[0]
            part1 = (f"ranges lost {d0:g}-{d1:g} s -> fail-safe STOP t={s.t:.2f} s "
                     f"({'nuisance' if s.nuisance else 'needed'}: no-stop clearance "
                     f"{s.cf_clearance:.1f} m), heartbeat_ok False {m.failsafe_frames} frames")
        else:
            part1 = (f"ranges lost {d0:g}-{d1:g} s: no fail-safe STOP (dropout <= source_timeout "
                     f"{P.SOURCE_TIMEOUT_BY_TECH[lg.tech]:g} s + latency)")
        act_stop = np.nonzero((lg.act[:, 0] == 2) & (lg.cmd[:, 0] != 2))[0]
        if len(act_stop):
            n_act = len(act_stop) * float(lg.t[1] - lg.t[0])
            part2 = (f"GO link lost {meta['go_drop'][0]:g}-{meta['go_drop'][1]:g} s -> actuator "
                     f"STOP t={lg.t[act_stop[0]]:.2f} s for {n_act:.2f} s while the decision was "
                     f"GO/SLOW (actuator-only, not in stops / % stopped)")
        else:
            part2 = "GO link loss: no actuator-only STOP"
        return f"{part1}; {part2}"

    def note_pendulum_load(self, lg, logs, ms):
        c = lg.ctrl["tractor-1"]
        v = lg.vspecs[0]
        sw = float(np.degrees(np.nanmax(lg.vswing)))
        load_reach = float(np.nanmax(np.sin(lg.vswing))) * c["pendulum_L"]
        long_b = pendulum_reach(v.pendulum_L, c["a"])
        same = " (a* = a_eff: for a load at rest the hardest brake gives the shortest reach)" \
            if abs(c["a"] - c["a_eff"]) < 1e-6 else ""
        return (f"brake a={c['a']:.2f} m/s^2 (a_eff {c['a_eff']:.2f}){same}; swing bound in C "
                f"{c['swing']:.2f} m (braking time + resume allowance; old long-brake bound "
                f"{long_b:.2f} m); simulated max swing {sw:.0f} deg ({load_reach:.2f} m); "
                f"resume waits for the load to settle")

    # ------------------------------------------------------------ extra panels
    def extra_three_tractors_map(self, logs):
        def draw(ax):
            for li, lg in enumerate(logs):
                c = SERIES[li]
                ax.plot(lg.t, lg.map_rmse_w, color=c, lw=2, label=f"{lg.label}: workers")
                ax.plot(lg.t, lg.map_rmse_v, color=c, lw=1.5, ls="--", label=f"{lg.label}: vehicles")
            ax.set_ylim(0, 2.0)
            ax.set_ylabel("RMSE (m)")
            ax.set_xlabel("time (s)")
            ax.set_title("Map RMSE without GPS (relative map: after best rigid alignment)",
                         loc="left", fontsize=11)
            ax.legend(fontsize=8, ncol=2, frameon=False)
        return draw

    def extra_pendulum_load(self, logs):
        lg = logs[0]
        v = lg.vspecs[0]
        c = lg.ctrl[v.id]
        tr = brake_tradeoff(v.v_cruise, v.pendulum_L, c["a_eff"], c["T_r"], v.pendulum_x,
                            v.length / 2.0)

        def draw(ax):
            ax.plot(tr["a"], tr["total"], color=SERIES[0], lw=2,
                    label="total forward reach = S_m + pivot + swing (braking time included)")
            ax.plot(tr["a"], tr["S_m"], color=SERIES[1], lw=1.5, ls="--", label="S_m (stop)")
            ax.plot(tr["a"], tr["swing"], color=SERIES[2], lw=1.5, ls=":",
                    label="load swing reach for a stop from cruise (T_s = v/a)")
            ax.plot(tr["a"], tr["swing_long"], color=SERIES[3], lw=1.2, ls="-.",
                    label="long-brake bound L sin(2 atan(a/g)) (over-predicts short stops)")
            ax.axvline(tr["a_star"], color="#191919", lw=1)
            ax.annotate(f"a* = {tr['a_star']:.2f}", (tr["a_star"], tr["total_star"]),
                        xytext=(-70, 12), textcoords="offset points", fontsize=8)
            ax.axvline(c["a_eff"], color="#666666", lw=1, ls="--")
            ax.annotate(f"a_eff = min(a_brake, mu g) = {c['a_eff']:.2f}",
                        (c["a_eff"], float(tr["total"][-1])), xytext=(-190, -24),
                        textcoords="offset points", fontsize=8)
            ax.set_ylim(0, max(15.0, float(np.nanmin(tr["total"])) * 2.0))
            ax.set_xlabel("braking decel a (m/s^2)")
            ax.set_ylabel("m")
            ax.set_title(f"Brake trade-off at {v.v_cruise:.2f} m/s, L = {v.pendulum_L:g} m",
                         loc="left", fontsize=11)
            ax.legend(fontsize=8, frameon=False)
        return draw

    # ------------------------------------------------------------ tech_compare
    def tech_compare(self):
        name = "tech_compare"
        seeds = list(range(self.seed, self.seed + max(self.mc, P.MC_DEFAULT)))
        variants = SC.VARIANTS[name]
        logs = [run(fn, seed=self.seed, **kw) for fn, kw in variants]
        bl = run("tech_compare", seed=self.seed, safety=False, lean=True)
        stats = {}
        for (fn, kw), lg in zip(variants, logs):
            ms = [lg.metrics()] + mc_metrics(fn, kw, seeds[1:])
            stats[lg.label] = summarize_mc(ms)
            s = stats[lg.label]
            side = "tag facing the tractor (LOS)" if kw.get("tag_side") == "left" \
                else "tag on the far side of the body (NLOS)"
            note = (f"{side}; MC {s['n']} seeds: collision rate {100 * s['collision_rate']:.0f} %, "
                    f"stopped {s['pct_stopped_mean']:.0f} % of the run, of which not needed "
                    f"{s['unneeded_mean']:.0f} % (nuisance stops {s['nuisance_mean']:.2f}/run)")
            if lg.tech == "ble_rssi" and kw.get("tag_side") == "right":
                note += ("; BLE body loss 19-30 dB hides a close tag: only the roster rule "
                         "(never heard -> STOP) prevents contact, so BLE RSSI alone is not enough "
                         "for safety")
            self.rows.append(make_row(f"{name} [{lg.label}]", lg, ms, bl, note))

        def draw(ax):
            labs = list(stats)
            x = np.arange(len(labs))
            vals = [(100 * stats[t]["collision_rate"], stats[t]["pct_stopped_mean"],
                     stats[t]["unneeded_mean"]) for t in labs]
            for j, (lab_, col) in enumerate((("collision rate (%)", SERIES[0]),
                                             ("stopped (% of run)", SERIES[1]),
                                             ("stopped, not needed (% of run)", SERIES[2]))):
                ax.bar(x + (j - 1) * 0.27, [v[j] for v in vals], 0.26, color=col, label=lab_)
                for i, v in enumerate(vals):
                    ax.text(i + (j - 1) * 0.27, v[j], f"{v[j]:.0f}", ha="center", va="bottom",
                            fontsize=7)
            ax.set_xticks(x)
            ax.set_xticklabels(labs, fontsize=8)
            ax.set_ylim(0, 110)
            ax.set_title(f"Monte Carlo over {stats[labs[0]]['n']} seeds per tech and tag side",
                         loc="left", fontsize=11)
            ax.legend(fontsize=8, frameon=False, ncol=3)
        los = [lg for (fn, kw), lg in zip(variants, logs) if kw.get("tag_side") == "left"]
        self._write(name, logs, [bl], extra=draw, png_logs=los,
                    title="tech_compare (time panels: LOS tag; bars: LOS and NLOS)")

    # ------------------------------------------------------------ jos3_shift
    @staticmethod
    def jos3_samples(minutes, S_p, states, risks, falls) -> list:
        """[(minute, label)]: start, peak strain, after cooling (only if S_p really dropped), and
        the first armband fall. Only minutes with the band on and a known risk qualify; fall
        minutes are not used for start / peak / cooling (the fall has its own row)."""
        fall_set = set(falls)
        valid = [i for i in range(len(minutes))
                 if states[i] in ("working", "resting") and risks[i] != "unknown"
                 and i not in fall_set]
        if not valid:
            return [], ["no minute with the band on and a known risk: no crossings run"]
        skipped = []
        out = [(valid[0], "start")]
        sp_v = np.array([S_p[i] for i in valid])
        i_peak = valid[int(np.nonzero(sp_v >= sp_v.max() - 0.05)[0][0])]
        if i_peak != valid[0]:
            out.append((i_peak, "peak strain"))
        else:
            skipped.append("peak strain = start (flat shift)")
        after = [i for i in valid if minutes[i] >= minutes[i_peak] + P.JOS3_COOL_GAP_MIN]
        i_cool = min(after, key=lambda i: S_p[i]) if after else None
        if i_cool is not None and S_p[i_peak] - S_p[i_cool] >= P.JOS3_COOL_DROP_M:
            out.append((i_cool, "after cooling"))
        else:
            skipped.append(f"after cooling skipped: S_p never fell {P.JOS3_COOL_DROP_M:g} m below "
                           f"the peak >= {P.JOS3_COOL_GAP_MIN:g} min later")
        if falls:
            out.append((falls[0], "fall"))
        seen, res = set(), []
        for i, lab in out:
            if i not in seen:
                seen.add(i)
                res.append((i, lab))
        return res, skipped

    def jos3_shift(self):
        name = "jos3_shift"
        src = load_jos3(self.jos3)
        tech = self.tech or "uwb_twr"
        minutes = np.arange(0, int(src.duration_s() // 60) + 1, dtype=float)
        dev = src.devs[0] if src.devs else ""
        series = shift_series(src, minutes, dev)
        scen, _ = SC.crossing(tech=tech)
        v = scen.vehicles[0]
        ctrl = SafetyController(v, P, tech=tech)
        var_r = tech_var_r(tech, self.seed)      # range variance of THIS tech
        sp_ref = ctrl.protective_distance(v.v_cruise, envelope(SC.healthy_state()), var_r)[0]
        S_p, risks, states = [], [], []
        for m, h in series:
            S_p.append(ctrl.protective_distance(v.v_cruise, envelope(h), var_r)[0])
            risks.append("unknown" if (h.state in ("removed", "worn") or h.risk not in
                                       ("ok", "caution", "warning", "danger")) else h.risk)
            states.append(h.state)
        S_p = np.array(S_p)
        k = S_p / sp_ref                      # ratio for THIS tractor and tech
        falls = [i for i, (m, h) in enumerate(series) if h.fall]
        fall_events = [t for t, _ in src.events(dev, "fall")]
        removed = [i for i, st in enumerate(states) if st == "removed"]
        picks, skipped = self.jos3_samples(minutes, S_p, states, risks, falls)
        samples = [(minutes[i], lab) for i, lab in picks]
        marks = [(m, f"{lab} (min {m:g})") for m, lab in samples]
        title = (f"jos3_shift: {dev}, {len(minutes)} min, {tech}, S_p {S_p.min():.1f}-"
                 f"{S_p.max():.1f} m" + (f"; band removed {len(removed)} min (machines hold)"
                                          if removed else ""))
        self.written.append(Path(write_jos3_png(
            minutes, S_p, k, risks, marks, str(self.out / f"{name}.png"), title=title,
            falls=[t / 60.0 for t in fall_events], removed=[minutes[i] for i in removed])))
        r_app = P.JOS3_APPEAR_FACTOR * float(S_p.max())
        logs = []
        bl = run("jos3_shift", seed=self.seed, tech=tech, safety=False, lean=True,
                 source=src, t0_min=samples[0][0] if samples else 0.0, r_appear=r_app)
        for m, lab in samples:
            t0 = m
            if lab == "fall":                     # start just before the fall event
                tf = min((t for t in fall_events if t >= (m - 1) * 60.0), default=m * 60.0)
                t0 = (tf - P.JOS3_FALL_LEAD_S) / 60.0
            lg = run("jos3_shift", seed=self.seed, tech=tech, source=src, t0_min=t0,
                     label=f"{lab}: minute {t0:.1f}", r_appear=r_app)
            logs.append(lg)
            h = series[int(m)][1]
            env = envelope(h)
            mm = lg.metrics()
            ev = [e for e in lg.events() if e[2] != "GO"]
            first = f"first {ev[0][2]} t={ev[0][0]:.2f} s" if ev else "no action"
            note = (f"{lab}: risk {h.risk}, psi {fmt(h.psi, 1)}, core {fmt(h.core, 2)} C, state "
                    f"{h.state}{', FALL event' if lab == 'fall' else ''}; S_p {S_p[int(m)]:.1f} m "
                    f"(healthy {sp_ref:.1f} m, k = {k[int(m)]:.2f} for this tractor); worker steps "
                    f"out at {r_app:.1f} m; {first}; shift S_p range {S_p.min():.1f}-"
                    f"{S_p.max():.1f} m")
            if skipped and lab == samples[-1][1]:
                note += "; " + "; ".join(skipped)
            self.rows.append(make_row(f"{name} [min {t0:.4g}]", lg, [mm], bl, note))
        if self.html and logs:
            self.written.append(Path(write_html(
                logs, str(self.out / f"{name}.html"),
                title=f"jos3_shift: crossing at {len(logs)} shift times",
                note=f"health from JOS-3 JSONL ({dev}); worker steps out of the shed at "
                     f"{r_app:.1f} m = {P.JOS3_APPEAR_FACTOR:g} x the largest shift S_p")))
        if logs:
            self.written.append(Path(write_png(logs, str(self.out / f"{name}_crossings.png"), [bl],
                                               title=f"jos3_shift: crossing at {len(logs)} "
                                                     f"shift times")))


def load_jos3(arg) -> Jos3JsonlHealth:
    if arg == "run":                     # temp copy of the armband exe, stdout to the temp dir
        return Jos3JsonlHealth.from_program()
    if arg == "-":
        src = Jos3JsonlHealth()
        stream = io.TextIOWrapper(sys.stdin.buffer, encoding="utf-8", errors="replace")
        for line in stream:
            src.feed(line)
        if src.n_telemetry() == 0:
            raise SystemExit("no armband telemetry on stdin")
        return src
    return Jos3JsonlHealth(arg or SC.DEFAULT_JOS3)


# ---------------------------------------------------------------- summary
COLS = [("scenario", "scenario"), ("tech", "tech"), ("collisions", "collisions"),
        ("min clearance", "min_clearance"), ("first STOP", "first_stop"), ("stops", "stops"),
        ("nuisance stops", "nuisance"), ("% stopped", "pct_stopped"),
        ("% stop not needed", "unneeded"), ("no-safety baseline", "baseline"), ("notes", "notes")]


def table_md(rows) -> str:
    out = ["| " + " | ".join(h for h, _ in COLS) + " |", "|" + "---|" * len(COLS)]
    for r in rows:
        out.append("| " + " | ".join(str(r[k]).replace("|", "/") for _, k in COLS) + " |")
    return "\n".join(out)


def read_summary_rows(path: Path) -> tuple:
    """Rows and per-scenario runtimes of an existing summary.md (for merging partial runs)."""
    if not path.exists():
        return [], {}
    rows, timings = [], {}
    keys = [k for _, k in COLS]
    for line in path.read_text(encoding="utf-8").splitlines():
        if line.startswith("Per-scenario runtime (s): "):
            for part in line.split(": ", 1)[1].split(", "):
                name, _, sec = part.rpartition(" ")
                try:
                    timings[name] = float(sec)
                except ValueError:
                    pass
            continue
        if not line.startswith("| ") or line.startswith("| scenario |"):
            continue
        cells = [c.strip() for c in line.strip().strip("|").split(" | ")]
        if len(cells) == len(keys):
            rows.append(Row(zip(keys, cells)))
    return rows, timings


def merge_rows(old_rows, new_rows, names) -> list:
    """Replace the rows of the scenarios in `names` with the new rows, keep the rest, in ORDER."""
    base = lambda r: r["scenario"].split(" [")[0]   # noqa: E731
    kept = [r for r in old_rows if base(r) not in names]
    allr = kept + list(new_rows)
    return sorted(allr, key=lambda r: ORDER.index(base(r)) if base(r) in ORDER else len(ORDER))


def write_summary(path: Path, rows, args, runtime: float, timings: dict) -> None:
    lines = [
        "# proxsim summary",
        "",
        "Simulation only. **Not safety-certified.** The design follows the idea of ISO/TS 15066 "
        "speed and separation monitoring; it does not claim compliance with any standard.",
        "",
        f"Run: seed {args.seed}, tech {args.tech or 'per scenario (uwb_twr)'}, Monte Carlo "
        f"{args.mc} seed(s) per row (crossing, crossing_heat, tech_compare at least "
        f"{P.MC_DEFAULT}; map rows 1), "
        f"runtime {runtime:.0f} s.",
        "",
        "Columns: collisions = runs with true clearance <= 0 (k/N with Monte Carlo); min clearance "
        "= smallest true gap worker body to footprint or hanging load; first STOP = first STOP "
        "decision; nuisance stop = STOP whose no-intervention counterfactual (vehicle keeps its "
        f"planned speed on its path for {P.NUISANCE_HORIZON:g} s) stays > {P.NUISANCE_CLEAR:g} m "
        "from every worker (approximate, see proxsim/metrics.py); % stop not needed = share of "
        "the run spent in STOP while that counterfactual, started at that frame, stays clear "
        "(lost availability: a machine that never resumes scores high here even with 0 nuisance "
        "stops); no-safety baseline = the same run with every vehicle kept at GO. Notes say "
        "'seed N' when a number comes from one run, else they use the same runs as the columns.",
        "",
        table_md(rows),
        "",
        "Per-scenario runtime (s): " + ", ".join(f"{k} {v:.1f}" for k, v in timings.items()),
        "",
    ]
    path.write_text("\n".join(lines), encoding="utf-8", newline="\n")


README_START, README_END = "<!-- params:start -->", "<!-- params:end -->"


def refresh_readme_constants(readme: Path = HERE / "README.md") -> None:
    """Rewrite the constants table in README.md from proxsim/params.py (between the markers)."""
    if not readme.exists():
        return
    txt = readme.read_text(encoding="utf-8")
    a, b = txt.find(README_START), txt.find(README_END)
    if a < 0 or b < a:
        return
    new = txt[:a + len(README_START)] + "\n" + P.as_markdown() + "\n" + txt[b:]
    if new != txt:
        readme.write_text(new, encoding="utf-8", newline="\n")


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--only", default="", help="scenario name(s), comma separated")
    ap.add_argument("--tech", default=None, choices=["uwb_twr", "wifi_ftm", "ble_rssi"])
    ap.add_argument("--mc", type=int, default=1, help="Monte Carlo seeds per row")
    ap.add_argument("--jos3", default=None,
                    help="JOS-3 JSONL path, - for stdin, or run (temp copy of the armband exe); "
                         "default: the test fixture")
    ap.add_argument("--out", default=str(HERE / "out"))
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--no-html", action="store_true")
    args = ap.parse_args(argv)
    names = [n.strip() for n in args.only.split(",") if n.strip()] or list(ORDER)
    bad = [n for n in names if n not in ORDER]
    if bad:
        ap.error(f"unknown scenario(s) {bad}; known: {ORDER}")
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    R = Runner(out, args.seed, args.tech, args.mc, args.jos3, html=not args.no_html)
    t_all = time.perf_counter()
    for n in ORDER:
        if n not in names:
            continue
        t0 = time.perf_counter()
        if n == "tech_compare":
            R.tech_compare()
        elif n == "jos3_shift":
            R.jos3_shift()
        else:
            R.page(n)
        R.timings[n] = time.perf_counter() - t0
        print(f"[{n}] {R.timings[n]:.1f} s", file=sys.stderr, flush=True)
    runtime = time.perf_counter() - t_all
    summary = out / "summary.md"
    rows, timings = R.rows, R.timings
    if len(names) < len(ORDER):             # partial run: merge into the existing summary
        old_rows, old_t = read_summary_rows(summary)
        rows = merge_rows(old_rows, R.rows, set(names))
        timings = {n: (R.timings[n] if n in R.timings else old_t[n])
                   for n in ORDER if n in R.timings or n in old_t}
        runtime = sum(timings.values())
    write_summary(summary, rows, args, runtime, timings)
    (out / "params.md").write_text("# proxsim constants (generated from proxsim/params.py)\n\n"
                                   + P.as_markdown() + "\n", encoding="utf-8", newline="\n")
    R.written += [summary, out / "params.md"]
    refresh_readme_constants()
    if len(names) == len(ORDER):            # full run: keep only the latest outputs
        keep = {p.resolve() for p in R.written}
        for f in out.iterdir():
            if f.is_file() and f.resolve() not in keep:
                f.unlink()
    print(table_md(R.rows))
    print(f"\nwrote {len(R.written)} files to {out} in {runtime:.0f} s", file=sys.stderr)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
