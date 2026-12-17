#!/usr/bin/env python3
"""Fit the free constants of the heat-balance core filter (CORE_EST_MODE 1).

Uses ONLY the calibration profiles of core_eval.py (set == "calib"); the
held-out profiles (test, test2) are never read. Inputs are what the firmware
itself sends (act_lvl, wbgt, hr, hr_ok, state); the simulator's _truth core is
the regression target only.

    python core_eval.py build --out OUT --variants a
    python core_eval.py run   --out OUT --variants a --set calib --keep-runs
    python tune_core.py --runs OUT/runs/a

Prints the config.h values (CEST_*). Needs numpy (no other packages).

Round 4 note (2026-12-16): the Python filter below is the ROUND-3 filter (g floor
0.8 from the start, full P00 at the floor, no g >= 1 twin for danger, no HR
plausibility bound, age term from 55 y). It still fits D0 / KX / tau and the HR
constants (round 4 did not change them), but it is NOT a twin of the round-4
firmware: the round-4 constants (CEST_G_MIN / G_MIN_EVID / G_EVID_MIN /
G_AGE_LOCK / G_FLOOR_COND / G_DANGER_SD, CEST_HR_PLAUS_*, CEST_SS_AGE_REF /
CEST_SS_KAGE) were chosen with the firmware itself (core_eval.py variants on the
calibration set; docs/ALGORITHMS.md 4.1). Its G_MIN grid reproduces round 3 only.

Method
------
1. Minute features per run: metabolic rate M from act_lvl (ISO 8996 class
   means 65/100/165/230 W/m2; the last worn value while removed), minute-mean
   WBGT (the last value when missing), mean trusted HR, trusted seconds n
   (2 s telemetry -> 2 s per hr_ok row), true core at the minute end.
2. HR model, weighted least squares over worn minutes with n >= 3
   (weight min(1, n/15), as the filter's measurement variance):
       HR / hr_rest = H0 + HM (M-65)/100 + (HC + HCA ax) (Tc - 37),
       ax = max(0, min(age, AGE_MAX) - 55) / 10
   HR_SD = residual SD; OFS_SD0 = SD of the per-profile mean residuals.
3. Process model (anchored to the standards, review SCI-02):
       Tc(k) = Tc(k-1) + a (Tss(k) - Tc(k-1)),  a = 1 - exp(-1/tau)
       Tss   = 36.6 + 0.0036 M + D0 + KX max(0, W - REL(M)) + min(CAP, KA ax)
   36.6 + 0.0036 M is the ISO 7933 compensable equilibrium and REL(M) the
   NIOSH REL; only D0, KX, KA (and tau) are fitted. For a fixed tau the line is
   linear in (D0, KX, KA) after first-order filtering of the regressors, so it
   is fitted by least squares. Minute k's inputs predict the core at the END of
   minute k, as in the firmware step (round 1 used the inputs of minute k-1:
   review SCI-13). D0 is bounded to 0..0.55 C so that Tss(REL(M)) <= 38.0 C in
   every class (heavy: 37.43 + D0 <= 37.98).
   KA (age): by default NOT fitted but fixed at 1.0 C per 10 y, so the term
   ramps from 55 y and reaches the 0.5 C cap [paper] at 60 y. JOS-3 changes its
   thermoregulation in one step at 60 y; a free fit on the calibration bodies
   (57 / 62 / 64 / 68 y) gives KA ~3.8, i.e. the full cap from 56 y, which reads
   a 57-y-old 0.27 C high (false warnings) for a simulator artifact.
   --ka fit fits it instead (with the cap applied).
4. tau from a grid: lowest mean absolute error of the filter twin (process +
   HR update with calm-minute offset learning) on the calibration runs,
   rounded to 0.001 C; a tie goes to the lower process-only error.
5. Round 3 (review SCI-01-R): the excess term saturates at Tss = TSS_MAX
   (CEST_TSS_MAX, 40.0 C); the fit applies the same saturation (alternating:
   the saturated regressor at the current KX, then least squares). The twin is
   the 3-state filter of the firmware (Tc, b, heat-response gain g) with the
   divergence rule and the 5-SD gate with widening. G_SD0 (prior SD of g) and
   TSS_MAX are chosen on a small grid by the calibration runs, and G_MIN (the floor of
   g) on a grid by the core-rule danger misses (minute level) against the round-2
   filter, per run set, for all profiles and for those >= 57 y (safety first: a low
   g makes a body that really heats read low; choice in ALGORITHMS.md 4.1); --robust adds the
   calibration runs of the robustness conditions (core_eval --set calib --cond
   ... --keep-runs: runs/<variant>_<cond>), still calibration profiles only.
"""
import argparse
import gzip
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import core_eval as ce  # noqa: E402

MET = {"rest": 65.0, "light": 100.0, "moderate": 165.0, "heavy": 230.0}
AGE_REF = 55.0
AGE_MAX = 68.0     # config.h CEST_AGE_MAX
AGE_CAP = 0.5      # config.h CEST_SS_AGE_CAP
D0_MAX = 0.55      # Tss(REL(M)) <= 38.0 C for heavy work: 36.6 + 0.0036 x 230 + D0 = 37.98
CALM_MET = 100.0   # config.h CEST_CALM_MET_MAX
CALM_DEV = 0.2     # config.h CEST_CALM_DEV_C
HOLD_MIN = 10      # config.h CEST_WBGT_HOLD_MIN
Q_UNSURE = 4.0     # config.h CEST_Q_UNSURE
Q_COOL = 16.0      # config.h CEST_Q_COOL
SITE_KX_FRAC = 0.25  # config.h CEST_SITE_KX_FRAC
TSS_MAX = 40.0     # config.h CEST_TSS_MAX (round 3: saturation of the excess term)
G_SD0 = 0.5        # config.h CEST_G_SD0
G_Q_SD = 0.005     # config.h CEST_G_Q_SD
G_MIN, G_MAX = 0.8, 2.0  # config.h CEST_G_MIN / CEST_G_MAX
OLD_AGE = 57       # "older workers" in the G_MIN check: the calibration profiles C9-C11 (57-68 y) and C8 (62 y)
DIV_N, DIV_K, DIV_Z, Q_DIV = 5, 3, 2.0, 16.0  # config.h CEST_DIV_*, CEST_Q_DIV
GATE_SD = 5.0      # config.h CEST_GATE_SD
GATE_WIDEN = 2     # config.h CEST_GATE_WIDEN
P0_SD = 0.30       # config.h CEST_P0_SD
OFS_MAX = 0.5      # config.h CEST_OFS_MAX


def presc(m):
    return 36.6 + 0.0036 * m  # ISO 7933 compensable-zone equilibrium core


def rel(m):
    return 56.7 - 11.5 * math.log10(max(50.0, m * 1.8))  # NIOSH REL, 1.8 m2 worker


def age_x(age):
    return max(0.0, min(age, AGE_MAX) - AGE_REF) / 10.0


def minute_features(rows):
    out = []
    cur = None
    acc = None
    last_m = MET["moderate"]

    def close(a):
        if not a:
            return
        out.append(dict(
            M=sum(a["M"]) / len(a["M"]),
            W=(sum(a["W"]) / len(a["W"])) if a["W"] else None,
            site=a["site"] > 0,
            cool=a["cool"] > 0,
            hr=(sum(a["hr"]) / len(a["hr"])) if a["hr"] else None,
            n=2 * len(a["hr"]),
            rem=a["rem"] / a["k"],
            tc=a["tc"],
        ))

    for r in rows:
        m = int(r["t"] // 60)
        if m != cur:
            close(acc)
            cur = m
            acc = dict(M=[], W=[], hr=[], rem=0, k=0, tc=None, site=0, cool=0)
        acc["k"] += 1
        removed = r["state"] == "removed"
        if removed:
            acc["rem"] += 1
        if r["lvl"] and not removed:
            last_m = MET[r["lvl"]]
        acc["M"].append(last_m)
        if r["wbgt"] is not None:
            acc["W"].append(r["wbgt"])
            if r.get("src") == "site":
                acc["site"] += 1
        if r.get("cooling"):
            acc["cool"] += 1
        if r["hr_ok"] and r["hr"] is not None and not removed:
            acc["hr"].append(r["hr"])
        acc["tc"] = r["t_core"]
    close(acc)
    return out


def load(runs_dir):
    prof = {p["id"]: p for p in ce.PROFILES if p["set"] == "calib"}
    # file names: <id>_<scenario>_s<seed>.tsv.gz; ids may be C1..C11
    data = {}
    for fn in sorted(os.listdir(runs_dir)):
        if not fn.endswith(".tsv.gz"):
            continue
        pid = fn.split("_")[0]
        if pid not in prof:  # held-out profiles are never read
            continue
        data[fn] = (prof[pid], minute_features(ce.load_rows(os.path.join(runs_dir, fn))))
    if not data:
        sys.exit(f"no calibration runs in {runs_dir} (run core_eval.py run --keep-runs --set calib)")
    return data


def fit_hr(data):
    X, y, w, who = [], [], [], []
    for p, F in data.values():
        ag = age_x(p["age"])
        for f in F:
            if f["hr"] is None or f["n"] < 3 or f["rem"] > 0:
                continue
            d = f["tc"] - 37.0
            X.append([1.0, (f["M"] - 65.0) / 100.0, d, d * ag])
            y.append(f["hr"] / p["hr_rest"])
            w.append(min(1.0, f["n"] / 15.0))
            who.append(p["id"])
    X, y, w = np.array(X), np.array(y), np.array(w)
    sw = np.sqrt(w)
    th, *_ = np.linalg.lstsq(X * sw[:, None], y * sw, rcond=None)
    r = y - X @ th
    per = [float(np.mean(r[[i for i, k in enumerate(who) if k == pid]])) for pid in sorted(set(who))]
    return th, float(r.std()), float(np.std(per))


def fit_process(data, tau, passes=3, ka_fixed=None, tss_max=TSS_MAX):
    """Least squares for (D0, KX, KA) at a fixed tau (KA fixed when ka_fixed is given).
    With tss_max the excess regressor is saturated at the current (D0, KX, KA), so that
    D0 + KX x over <= tss_max - rest, as in the firmware (alternating passes)."""
    a = 1.0 - math.exp(-1.0 / tau)
    th = np.array([0.3, 0.4, 1.0 if ka_fixed is None else ka_fixed])

    def solve(ka_lim, d0_fixed=None):
        Z, Y = [], []
        for p, F in data.values():
            ag = age_x(p["age"])
            agr = min(ag, ka_lim)  # age regressor with the cap applied (KA ax <= CAP)
            z = np.zeros(3)
            base = F[0]["tc"]
            off = 0.0
            W = None
            for f in F[1:]:
                if f["W"] is not None:
                    W = f["W"]
                over = max(0.0, W - rel(f["M"])) if W is not None else 0.0
                if tss_max is not None and th[1] > 1e-6:  # saturated at the current estimate
                    rest = presc(f["M"]) + th[0] + min(AGE_CAP, max(0.0, th[2] * age_x(p["age"])))
                    over = min(over, max(0.0, tss_max - rest) / th[1])
                x = np.array([1.0, over, agr])
                # the step: inputs of THIS minute, then compare with the end-of-minute core
                z = (1 - a) * z + a * x
                off = (1 - a) * off + a * presc(f["M"])
                base = (1 - a) * base
                Z.append(z.copy())
                Y.append(f["tc"] - base - off)
        Z, Y = np.array(Z), np.array(Y)
        if ka_fixed is not None:  # move the fixed age term to the target; solve (D0, KX)
            Y = Y - ka_fixed * Z[:, 2]
            if d0_fixed is None:
                t, *_ = np.linalg.lstsq(Z[:, :2], Y, rcond=None)
                return np.array([t[0], t[1], ka_fixed])
            t, *_ = np.linalg.lstsq(Z[:, 1:2], Y - d0_fixed * Z[:, 0], rcond=None)
            return np.array([d0_fixed, t[0], ka_fixed])
        if d0_fixed is None:
            return np.linalg.lstsq(Z, Y, rcond=None)[0]
        t, *_ = np.linalg.lstsq(Z[:, 1:], Y - d0_fixed * Z[:, 0], rcond=None)
        return np.array([d0_fixed, t[0], t[1]])

    for _ in range(passes + (3 if tss_max is not None else 0)):
        ka_lim = AGE_CAP / th[2] if th[2] > 1e-6 else 99.0
        th = solve(ka_lim)
        if th[0] < 0.0 or th[0] > D0_MAX:
            th = solve(ka_lim, d0_fixed=min(D0_MAX, max(0.0, th[0])))
    return th


def rest_of(pp, m, age):
    return presc(m) + pp[0] + min(AGE_CAP, max(0.0, pp[2] * age_x(age)))


def excess_of(pp, m, w, age, kx_frac=1.0, tss_max=TSS_MAX):
    """The saturated excess term E (C at g = 1)."""
    e = kx_frac * pp[1] * max(0.0, w - rel(m)) if w is not None else 0.0
    if tss_max is not None:
        e = min(e, max(0.0, tss_max - rest_of(pp, m, age)))
    return e


def tss_of(pp, m, w, age, kx_frac=1.0, tss_max=TSS_MAX, g=1.0):
    return rest_of(pp, m, age) + g * excess_of(pp, m, w, age, kx_frac, tss_max)


def run_filter(F, p, pp, hp, sig, tau, q_t=0.02 ** 2, q_b=0.0032 ** 2, pb0=0.1 ** 2,
               g_sd0=G_SD0, tss_max=TSS_MAX, div=True, stats=None, g_min=G_MIN):
    """Python twin of core::CoreKalman (round 3: Tc, b, g; saturation; divergence rule;
    5-SD gate with widening). No HR-only step, no setProfile reset. g_sd0 = 0 gives the
    round-2 2-state filter (g fixed at 1); div = False switches the divergence rule off."""
    a = 1.0 - math.exp(-1.0 / tau)
    c = max(0.1, hp[2] + hp[3] * age_x(p["age"]))
    t, b, g = 37.1, 0.0, 1.0
    P = np.diag([P0_SD ** 2, pb0, max(g_sd0, 1e-6) ** 2])
    q_g = G_Q_SD ** 2 if g_sd0 > 0 else 0.0
    W, wage = None, 9999
    ring, gated = [], 0
    err = []
    for f in F:
        q = 1.0
        if f["W"] is not None:
            W, wage = f["W"], 0
        else:
            wage += 1
            if W is None or wage > HOLD_MIN:
                q = Q_UNSURE
        if f.get("site"):
            q = Q_UNSURE
        if f.get("cool"):
            q = max(q, Q_COOL)
        last = ring[-DIV_N:]
        if div and (sum(1 for sg, big in last if big and sg > 0) >= DIV_K or
                    sum(1 for sg, big in last if big and sg < 0) >= DIV_K):
            q = max(q, Q_DIV)
            if stats is not None:
                stats["div"] = stats.get("div", 0) + 1
        frac = SITE_KX_FRAC if f.get("site") else 1.0
        e = excess_of(pp, f["M"], W, p["age"], frac, tss_max)
        tss = rest_of(pp, f["M"], p["age"]) + g * e
        t = (1 - a) * t + a * tss
        Fm = np.array([[1 - a, 0.0, a * e], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
        P = Fm @ P @ Fm.T + np.diag([q * q_t, q_b, q_g])
        calm = f["M"] <= CALM_MET and q <= 1.0 and W is not None and W <= rel(f["M"]) and abs(t - tss) <= CALM_DEV
        if f["hr"] is not None and f["n"] >= 3 and f["rem"] == 0:
            y = f["hr"] / p["hr_rest"]
            h = hp[0] + hp[1] * (f["M"] - 65) / 100 + c * (t - 37) + b
            H = np.array([c, 1.0, 0.0])
            r = sig ** 2 * max(1.0, 15.0 / f["n"])
            S = H @ P @ H + r
            inn = y - h
            ring.append((1 if inn > 0 else -1, inn * inn > DIV_Z ** 2 * S))
            del ring[:-8]
            if inn * inn <= GATE_SD ** 2 * S:
                K = P @ H / S
                if not calm:
                    K[1] = 0.0  # Schmidt update: b held
                if g_sd0 <= 0:
                    K[2] = 0.0
                A = np.eye(3) - np.outer(K, H)
                t, b, g = t + K[0] * inn, b + K[1] * inn, g + K[2] * inn
                P = A @ P @ A.T + np.outer(K, K) * r
                gated = 0
            else:
                gated += 1
                if gated >= GATE_WIDEN and P[0, 0] < P0_SD ** 2:
                    P[0, 1] = P[1, 0] = P[0, 2] = P[2, 0] = 0.0
                    P[0, 0] = P0_SD ** 2
        P[0, 0] = max(P[0, 0], 1e-6)
        b = max(-OFS_MAX, min(OFS_MAX, b))
        g = max(g_min, min(G_MAX, g))
        t = max(34.0, min(43.0, t))
        err.append(t - f["tc"])
    return err


def danger_misses(F, err, thr=38.5, min_len=5):
    """Core-rule danger proxy at minute level: episodes of the true core >= thr for >= min_len
    minutes; missed = the estimate never reaches thr during the episode. Returns (events, missed)."""
    ev = miss = 0
    run, hit = 0, False
    for f, e in list(zip(F, err)) + [(None, None)]:
        if f is not None and f["tc"] >= thr:
            run += 1
            hit = hit or f["tc"] + e >= thr
            continue
        if run >= min_len:
            ev += 1
            miss += 0 if hit else 1
        run, hit = 0, False
    return ev, miss


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--runs", required=True, help="dir with <id>_<scenario>_s<seed>.tsv.gz (core_eval --keep-runs)")
    ap.add_argument("--taus", default="25,30,35,40,50", help="tau grid (min) to print")
    ap.add_argument("--ka", default="1.0", help="age slope (C per 10 y above 55 y): a number, or 'fit'")
    ap.add_argument("--tau", default="auto",
                    help="tau for the printed config: a number, or 'auto' = lowest filter MAE on the grid "
                         "(rounded to 0.001 C), ties broken by the lower process-only MAE")
    ap.add_argument("--tss-max", default="40.0", help="CEST_TSS_MAX grid (C), e.g. 39.5,40.0; 'none' = no saturation")
    ap.add_argument("--g-sd", default="0.35,0.5,0.6", help="CEST_G_SD0 grid; 0 = the round-2 filter (g fixed)")
    ap.add_argument("--g-min", default="0.1,0.5,0.7,0.75,0.8",
                    help="CEST_G_MIN grid (at TSS_MAX and G_SD0 of config.h): bias and core-rule danger misses")
    ap.add_argument("--robust", default="",
                    help="comma list of extra run dirs (calibration profiles under a --cond), scored per candidate")
    a = ap.parse_args()
    data = load(a.runs)
    print(f"{len(data)} calibration runs, profiles {sorted({p['id'] for p, _ in data.values()})}")
    hp, sig, ofs_sd = fit_hr(data)
    print(f"HR model: H0 {hp[0]:.3f}  HM {hp[1]:.3f}  HC {hp[2]:.3f}  HCA {hp[3]:.3f}  "
          f"HR_SD {sig:.3f}  per-profile offset SD {ofs_sd:.3f}")
    best = None
    ka = None if a.ka == "fit" else float(a.ka)
    tmax_grid = [None if x.strip() == "none" else float(x) for x in a.tss_max.split(",")]
    tmax0 = TSS_MAX if TSS_MAX in tmax_grid else tmax_grid[0]  # the fit / tau choice uses this one
    for tau in [float(x) for x in a.taus.split(",")]:
        pp = fit_process(data, tau, ka_fixed=ka, tss_max=tmax0)
        e_proc, e_kf = [], []
        for p, F in data.values():
            e_kf += run_filter(F, p, pp, hp, sig, tau, tss_max=tmax0)
            e_proc += run_filter([dict(f, hr=None) for f in F], p, pp, hp, sig, tau, tss_max=tmax0)
        mae_p = float(np.mean(np.abs(e_proc)))
        mae_k = float(np.mean(np.abs(e_kf)))
        print(f"tau {tau:5.1f}: D0 {pp[0]:.3f} KX {pp[1]:.3f} KA {pp[2]:.3f} | "
              f"process-only MAE {mae_p:.4f} | filter MAE {mae_k:.4f} bias {float(np.mean(e_kf)):+.3f}")
        key = (round(mae_k, 3), mae_p)
        if best is None or key < best[0]:
            best = (key, tau, pp)
    if a.tau == "auto":
        _, tau, pp = best
    else:
        tau = float(a.tau)
        pp = fit_process(data, tau, ka_fixed=ka, tss_max=tmax0)

    def ppg_of(tmax):
        return fit_process(data, tau, ka_fixed=ka, tss_max=tmax)

    # round 3: G_SD0 x TSS_MAX grid at the chosen tau (calibration profiles only)
    robust = {}
    for d in [x for x in a.robust.split(",") if x]:
        robust[os.path.basename(os.path.normpath(d))] = load(d)
    print(f"\nround-3 grid at tau {tau:.1f} (MAE / bias C; divergence minutes per run):")
    for tmax in tmax_grid:
        ppg = fit_process(data, tau, ka_fixed=ka, tss_max=tmax)
        for gsd in [float(x) for x in a.g_sd.split(",")]:
            cells = []
            for name, dd in [("calib", data)] + sorted(robust.items()):
                e, st = [], {}
                for p, F in dd.values():
                    e += run_filter(F, p, ppg, hp, sig, tau, g_sd0=gsd, tss_max=tmax, stats=st)
                cells.append(f"{name} {float(np.mean(np.abs(e))):.3f}/{float(np.mean(e)):+.3f}"
                             f" div {st.get('div', 0) / len(dd):.1f}")
            print(f"  TSS_MAX {tmax if tmax is not None else 'none':>5} G_SD0 {gsd:.2f} "
                  f"(D0 {ppg[0]:.2f} KX {ppg[1]:.3f}): " + " | ".join(cells))
    # G_MIN grid: core-rule danger misses against the round-2 filter (g fixed at 1, no
    # saturation, KX refitted without it), per run set, for all profiles and for those >= OLD_AGE
    print(f"\nG_MIN grid (TSS_MAX {tmax0}, G_SD0 {G_SD0}; bias C, core-rule danger misses all / >= {OLD_AGE} y):")
    pp2 = fit_process(data, tau, ka_fixed=ka, tss_max=None)
    pp3 = ppg_of(tmax0)
    for gmin in [None] + [float(x) for x in a.g_min.split(",")]:
        cells = []
        for name, dd in [("calib", data)] + sorted(robust.items()):
            e_all, ev, mi, mo = [], 0, 0, 0
            for p, F in dd.values():
                if gmin is None:  # round 2
                    e = run_filter(F, p, pp2, hp, sig, tau, g_sd0=0.0, tss_max=None, div=False)
                else:
                    e = run_filter(F, p, pp3, hp, sig, tau, tss_max=tmax0, g_min=gmin)
                e_all += e
                n, m = danger_misses(F, e)
                ev, mi = ev + n, mi + m
                mo += m if p["age"] >= OLD_AGE else 0
            cells.append(f"{name} {float(np.mean(e_all)):+.2f} miss {mi}/{ev} old {mo}")
        print(f"  G_MIN {'round 2' if gmin is None else f'{gmin:.2f}':>7}: " + " | ".join(cells))

    sat = sum(1 for p, F in data.values() for f in F
              if f["W"] is not None and tmax0 is not None and
              tss_of(pp, f["M"], f["W"], p["age"], tss_max=None) > tmax0)
    tot = sum(len(F) for _, F in data.values())
    print(f"minutes with the saturation active at TSS_MAX {tmax0}: {sat} of {tot} ({100.0 * sat / tot:.1f} %)")

    print("\nconfig.h:")
    tsr = [tss_of(pp, m, rel(m), 35) for m in (65, 100, 165, 230)]
    print("Tss at WBGT = REL(M), rest/light/moderate/heavy: " + " / ".join(f"{x:.2f}" for x in tsr) + " C")
    print(f"#define CEST_TAU_MIN {tau:.1f}f\n#define CEST_SS_D0 {pp[0]:.2f}f\n#define CEST_SS_KX {pp[1]:.3f}f\n"
          f"#define CEST_SS_KAGE {pp[2]:.2f}f\n"
          f"#define CEST_HR_H0 {hp[0]:.3f}f\n#define CEST_HR_HM {hp[1]:.3f}f\n#define CEST_HR_C {hp[2]:.3f}f\n"
          f"#define CEST_HR_CAGE ({hp[3]:.3f}f)\n#define CEST_HR_SD {sig:.3f}f\n"
          f"#define CEST_TSS_MAX {tmax0 if tmax0 is not None else 99.0:.1f}f  (G_SD0, G_MIN: pick from the grids above)\n"
          f"// per-profile HR offset SD on calibration {ofs_sd:.3f}; config.h CEST_OFS_SD0 = 0.10 (rounded up:\n"
          f"// a wider prior lets the offset of an unusual body be learned faster)")


if __name__ == "__main__":
    main()
