#!/usr/bin/env python3
"""core_eval.py - evaluation harness for the armband core-temperature estimate
and the heat-strain alerts, on the JOS-3 simulator.

What it does
  1. build : compiles one simulator exe per firmware variant (compile-time
             flags, see VARIANTS) into an output folder, never into
             firmware/.pio/build/native (other users may run that exe).
  2. run   : runs every variant over a body-profile population x scenarios x
             seeds with --truth and scores it (metrics below).
  3. table : prints the ablation table from a finished run.

Usage (Python 3.12 stdlib only; paths may contain spaces):
  python core_eval.py build --out <dir> [--variants a,b,c,d,e]
  python core_eval.py run   --out <dir> [--variants a,b,c,d,e] [--set calib|test|test2|test3|random|all]
                            [--scenarios full_shift,artifact,shade_light,rest,removed]
                            [--seeds 1,2] [--duration-min 540] [--jobs 12] [--keep-runs]
                            [--cond NAME | --extra "<simulator options>"] [--tag T]
  python core_eval.py table --out <dir> [--set test] [--tag T]
  python core_eval.py all   --out <dir>          (build + run calib + run test + table)

Profiles are SPLIT into a calibration set, a held-out test set and a FRESH
held-out set "test2" (PROFILES, field "set"). Tune only on "calib". "test" was
used in the first validation round (and the workload rule was switched on after
it, see docs/ALGORITHMS.md section 13), so it no longer counts as untouched;
"test2" (new bodies, seeds 3-6) was run once, after the configuration was frozen.
"test" and "test2" are now regression sets (round 3 must keep their acceptance).
"test3" (round 3, defined before any round-3 code change, run once after the
round-3 freeze): 7 new JOS-3 bodies x 6 scenarios (+ loose_band) x seeds 7-8
(group "jos3", 84 runs) and an out-of-family group "simple" (--body simple
--person random, 3 ages x 2 own seeds x 6 scenarios, 36 runs); the tables are
printed for the whole set and per group. "all" never includes test3.
"random" = one simulator-drawn body per seed (--person random, seeds 1-24).

Robustness conditions (--cond, simulator options added to every run):
  clo_hot   --clo 0.9 --wind 0.2          clo_cool  --clo 0.4 --wind 1.5
  met_lo    --met-scale 0.8               met_hi    --met-scale 1.25
  met_up    --met-shift 1                 met_down  --met-shift -1
  site      --sensors ppg,skin,imu,amb --site-env robot   (an armband without a globe, the
            hub's --arm-no-globe: WBGT from a virtual robot in the sun, env every 10 s)
  cool      --cooling-window 10:30-12:00  (robot fan from 10:30 to 12:00)
  site_cool site + cool
  simple    --body simple                 (a structurally different body model: additive HR)
  round 4 (review FW-FIT-LOW): the band's HR model against a body it does not know
  hrrest70  --profile-hr-rest 70          (the hub sends the default hr_rest 70, not the body's)
  hrofs_m10 --hr-offset -0.10             hrofs_m20 --hr-offset -0.20   (body HR - 0.1 / 0.2 x hr_rest)
  hrofs_p10 --hr-offset 0.10              hrofs_p20 --hr-offset 0.20    (body HR + 0.1 / 0.2 x hr_rest)

Metrics (per variant, over all runs of the chosen set)
  core MAE / bias     : estimated core (telemetry "core") minus the simulator's
                        true core (_truth.core), every telemetry line (2 s).
  events              : the true core >= 38.0 C or >= 38.5 C for >= 5 min
                        (dips below the threshold shorter than 2 min do not end an
                        episode). Onset = first sample at or above the threshold.
  detection delay     : for an episode, the time from onset to the first telemetry
                        line with risk >= warning ("warn") or risk == danger
                        ("dang"). If the risk is already at that level at the
                        onset the delay is 0 (a lead). No such line before the
                        episode ends = missed.
  core rule delay     : the core reason's own delay, from the telemetry, without the
                        30 s hysteresis: core + max(sqrt(core_var), 0.1) >= 38.0 C
                        ("warn") or core >= 38.5 C ("dang") at or after onset.
  false danger min    : minutes per shift at risk == danger while the true core is
                        < 38.5 C and the true HR is below the ACGIH limit 180 - age.
  false core-warning  : minutes per shift at risk >= warning with "core" in why while
                        the true core is < 38.0 C.
  missed danger min   : minutes per shift with the true core >= 38.5 C and risk < danger
                        (round 4, review FW-FIT-LOW: a minute-level danger safety measure).
  warning+ min        : minutes per shift at risk >= warning (all reasons), and the
                        parts of it with the true core < 38.0 C and < 37.8 C.
  clusters            : (profile, scenario) pairs with >= 1 episode; seeds of one pair
                        share the body and the schedule, so they are not independent.
                        The 95 % upper bound of the per-cluster late/missed rate when
                        none is late is 3 / clusters (rule of three).
  ACCEPTANCE          : (1) every >= 38.5 C episode gets risk >= warning within 5 min
                        of onset, none missed; (2) false danger <= 5 min per shift
                        (mean); (3) false core-warning <= 15 min per shift (mean).
                        (2) and (3) were added in round 2 (2026-12-15), from the
                        calibration runs only, before test2 was run.

The simulator is a model, not people. These numbers check the logic, they do
not show accuracy on workers.
"""
import argparse
import concurrent.futures as cf
import gzip
import json
import math
import os
import shutil
import statistics
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
FIRMWARE = os.path.normpath(os.path.join(HERE, "..", ".."))
PIO = os.environ.get("PIO_EXE", "C:/Users/User/.platformio/penv/Scripts/pio.exe")
TZ_S = 7 * 3600  # sim start is 08:00 +07:00

# --------------------------------------------------------------------------- profiles
# id, set, sex, age, height m, weight kg, fat %, hr_rest bpm.
# The split covers low / high hr_rest, small / large, young / older in BOTH sets.
# JOS-3 lowers sweating and skin vasodilation from age 60 (and cardiac index from
# 50), so each set has one worker aged 60 or more. C8 was added for that before
# any tuning (the first draft had no 60+ worker in the calibration set).
PROFILES = [
    # calibration set (8)
    dict(id="C1", set="calib", sex="m", age=32, height=1.70, weight=65, fat=18, hr_rest=68),  # sim default body
    dict(id="C2", set="calib", sex="m", age=24, height=1.75, weight=70, fat=12, hr_rest=52),  # fit, young, very low HR
    dict(id="C3", set="calib", sex="f", age=45, height=1.52, weight=50, fat=30, hr_rest=76),  # small female
    dict(id="C4", set="calib", sex="m", age=25, height=1.85, weight=95, fat=22, hr_rest=64),  # large male
    dict(id="C5", set="calib", sex="f", age=55, height=1.58, weight=70, fat=38, hr_rest=82),  # older, unfit female
    dict(id="C6", set="calib", sex="m", age=28, height=1.60, weight=52, fat=12, hr_rest=70),  # small lean male
    dict(id="C7", set="calib", sex="m", age=20, height=1.78, weight=68, fat=15, hr_rest=88),  # young, unfit, high HR
    dict(id="C8", set="calib", sex="f", age=62, height=1.60, weight=65, fat=35, hr_rest=74),  # older female (JOS-3 >= 60 band)
    # round 2 (SCI-03): more calibration bodies of 56-70 y on both sides of JOS-3's age-60 step
    dict(id="C9", set="calib", sex="m", age=57, height=1.68, weight=70, fat=24, hr_rest=70),  # older male, < 60
    dict(id="C10", set="calib", sex="m", age=64, height=1.70, weight=68, fat=22, hr_rest=66),  # older male, > 60
    dict(id="C11", set="calib", sex="f", age=68, height=1.56, weight=60, fat=36, hr_rest=78),  # oldest, female
    # held-out test set (7)
    dict(id="T1", set="test", sex="m", age=45, height=1.68, weight=82, fat=28, hr_rest=84),   # unfit, high HR
    dict(id="T2", set="test", sex="m", age=58, height=1.65, weight=68, fat=24, hr_rest=72),   # older male
    dict(id="T3", set="test", sex="f", age=22, height=1.62, weight=54, fat=22, hr_rest=58),   # young fit female
    dict(id="T4", set="test", sex="m", age=38, height=1.72, weight=75, fat=20, hr_rest=60),   # fit male
    dict(id="T5", set="test", sex="m", age=40, height=1.70, weight=100, fat=33, hr_rest=78),  # large, obese
    dict(id="T6", set="test", sex="f", age=33, height=1.65, weight=62, fat=27, hr_rest=66),   # average female
    dict(id="T7", set="test", sex="m", age=60, height=1.75, weight=72, fat=18, hr_rest=56),   # older, fit, low HR
    # fresh held-out set (round 2): new bodies, ages 60-70 included, seeds 3-6; run once, after the freeze
    dict(id="U1", set="test2", sex="m", age=63, height=1.66, weight=74, fat=26, hr_rest=68),  # older male
    dict(id="U2", set="test2", sex="f", age=66, height=1.55, weight=58, fat=34, hr_rest=76),  # older female
    dict(id="U3", set="test2", sex="m", age=70, height=1.68, weight=66, fat=24, hr_rest=62),  # 70 y (age clamp)
    dict(id="U4", set="test2", sex="f", age=27, height=1.60, weight=72, fat=35, hr_rest=80),  # young, unfit
    dict(id="U5", set="test2", sex="m", age=50, height=1.80, weight=88, fat=25, hr_rest=58),  # large, fit
    dict(id="U6", set="test2", sex="m", age=19, height=1.65, weight=55, fat=10, hr_rest=64),  # young, lean
    dict(id="U7", set="test2", sex="f", age=42, height=1.70, weight=64, fat=26, hr_rest=70),  # average
    # NEW held-out set "test3" (round 3, review SCI-01-R), DEFINED 2026-12-16 BEFORE any round-3
    # code change and run ONCE after the round-3 configuration was locked. New bodies, new seeds
    # (7-8, and 11-16 for the simple bodies), one scenario no earlier set used (loose_band).
    # group "jos3": 7 JOS-3 bodies x 6 scenarios x seeds 7, 8 = 84 runs
    dict(id="V1", set="test3", group="jos3", sex="f", age=59, height=1.62, weight=68, fat=33, hr_rest=72),  # older female < 60
    dict(id="V2", set="test3", group="jos3", sex="m", age=67, height=1.72, weight=80, fat=27, hr_rest=64),  # older male > 60
    dict(id="V3", set="test3", group="jos3", sex="m", age=35, height=1.76, weight=78, fat=19, hr_rest=50),  # very fit, HR 50
    dict(id="V4", set="test3", group="jos3", sex="f", age=24, height=1.68, weight=60, fat=24, hr_rest=86),  # young, high HR
    dict(id="V5", set="test3", group="jos3", sex="m", age=46, height=1.64, weight=90, fat=34, hr_rest=76),  # short, obese
    dict(id="V6", set="test3", group="jos3", sex="f", age=51, height=1.58, weight=52, fat=28, hr_rest=66),  # small, 51 y
    dict(id="V7", set="test3", group="jos3", sex="m", age=30, height=1.90, weight=85, fat=16, hr_rest=62),  # tall
    # group "simple" (out-of-family): the first-order body (--body simple --person random: one
    # random simple person per seed: hr_rest 55-85, HR-core slope, work HR and heat response),
    # with the given age in the profile. 3 x 6 scenarios x 2 own seeds = 36 runs.
    dict(id="S1", set="test3", group="simple", body="simple", seeds=[11, 12], age=29),
    dict(id="S2", set="test3", group="simple", body="simple", seeds=[13, 14], age=47),
    dict(id="S3", set="test3", group="simple", body="simple", seeds=[15, 16], age=63),
]
TEST3_SCENARIOS = ["full_shift", "artifact", "shade_light", "rest", "removed", "loose_band"]
SEED_BODY_IDS = {p["id"] for p in PROFILES if p.get("body") == "simple"}  # random simple person per seed
# "random": one body drawn by the simulator per seed (--person random); its age is
# read from the "# person" log line.
RANDOM_PROFILE = dict(id="R", set="random", sex="m", age=32, height=1.70, weight=65, fat=18, hr_rest=68)
SET_SEEDS = {"calib": [1, 2], "test": [1, 2], "test2": [3, 4, 5, 6], "test3": [7, 8], "random": list(range(1, 25)),
             "all": [1, 2]}

CONDITIONS = {
    "clo_hot": "--clo 0.9 --wind 0.2",
    "clo_cool": "--clo 0.4 --wind 1.5",
    "met_lo": "--met-scale 0.8",
    "met_hi": "--met-scale 1.25",
    "met_up": "--met-shift 1",
    "met_down": "--met-shift -1",
    "site": "--sensors ppg,skin,imu,amb --site-env robot",
    "cool": "--cooling-window 10:30-12:00",
    "site_cool": "--sensors ppg,skin,imu,amb --site-env robot --cooling-window 10:30-12:00",
    "simple": "--body simple",
    # round 4 (review FW-FIT-LOW): HR model robustness
    "hrrest70": "--profile-hr-rest 70",
    "hrofs_m10": "--hr-offset -0.10",
    "hrofs_m20": "--hr-offset -0.20",
    "hrofs_p10": "--hr-offset 0.10",
    "hrofs_p20": "--hr-offset 0.20",
}

SCENARIOS = ["full_shift", "artifact", "shade_light", "rest", "removed"]
SEEDS = [1, 2]

# --------------------------------------------------------------------------- variants
# Compile-time switches (include/config.h):
#   CORE_EST_MODE     0 = Buller ECTemp only (previous), 1 = heat-balance Kalman (new)
#   RISK_WORKLOAD_RULE 0/1 = the sustained-workload safety rule (ALGORITHMS.md 8)
#   RISK_BODY_REASONS 0 = ablation only: no psi/core/hr/skin reasons (env rules alone)
VARIANTS = {
    "a": ("previous estimator (ECTemp, weighted minutes)", "-DCORE_EST_MODE=0 -DRISK_WORKLOAD_RULE=0"),
    "b": ("new estimator", "-DCORE_EST_MODE=1 -DRISK_WORKLOAD_RULE=0"),
    "c": ("WBGT / heat-index rules only", "-DRISK_BODY_REASONS=0 -DRISK_WORKLOAD_RULE=0"),
    "d": ("new estimator + workload rule (shipped)", "-DCORE_EST_MODE=1 -DRISK_WORKLOAD_RULE=1"),
    "e": ("WBGT / heat-index rules + workload rule, no body reasons", "-DRISK_BODY_REASONS=0 -DRISK_WORKLOAD_RULE=1"),
    # Reference only (not in the default list): the round-2 filter rebuilt from today's code by flags:
    # no saturation, round-2 KX, g fixed at 1, no divergence rule, no gate widening, no HR plausibility
    # bound, round-3 boot (core from the first work-level minute, SD 0.3), round-3 age ramp (55-60 y). Re-wear follows today's code. The "round 2" baseline of the round-4
    # robustness checks (danger misses on calib must not exceed it).
    "r2": ("round-2 filter (reference, rebuilt by flags)",
           "-DCORE_EST_MODE=1 -DRISK_WORKLOAD_RULE=1 -DCEST_TSS_MAX=99.0f -DCEST_SS_KX=0.450f "
           "-DCEST_G_SD0=0.0001f -DCEST_G_Q_SD=0.0f -DCEST_G_MIN=1.0f -DCEST_G_MAX=1.0f -DCEST_Q_DIV=1.0f "
           "-DCEST_GATE_WIDEN=255 -DCEST_HR_PLAUS_HI=99.0f -DCEST_HR_PLAUS_LO=99.0f -DCEST_HRONLY_PLAUS_HI=99.0f "
           "-DCEST_HRONLY_PLAUS_LO=0.0f -DCEST_G_MIN_EVID=1.0f "
           "-DCEST_P0_BOOT_SD=0.30f -DCEST_BOOT_NO_HR_MIN=0 -DCEST_SS_AGE_REF=55.0f -DCEST_SS_KAGE=1.0f"),
    # Reference only: the round-3 filter (g floor 0.8 always, no conditional gain at the floor, no
    # twin danger guard, no HR plausibility bound, round-3 boot and age ramp) rebuilt from today's code by flags.
    "r3": ("round-3 filter (reference, rebuilt by flags)",
           "-DCORE_EST_MODE=1 -DRISK_WORKLOAD_RULE=1 -DCEST_G_MIN=0.8f -DCEST_G_MIN_EVID=0.8f -DCEST_G_EVID_MIN=0 "
           "-DCEST_G_AGE_LOCK=200.0f -DCEST_G_FLOOR_COND=0.0f -DCEST_G_DANGER_SD=99.0f -DCEST_HR_PLAUS_HI=99.0f "
           "-DCEST_HR_PLAUS_LO=99.0f -DCEST_HRONLY_PLAUS_HI=99.0f -DCEST_HRONLY_PLAUS_LO=0.0f "
           "-DCEST_P0_BOOT_SD=0.30f -DCEST_BOOT_NO_HR_MIN=0 -DCEST_SS_AGE_REF=55.0f -DCEST_SS_KAGE=1.0f"),
}
# Tuning only (calibration set): extra variants "x1=-DNAME=value ...;x2=..." in the
# CORE_EVAL_TUNE environment variable (build, run and table); labelled "tune" in the tables.
for _item in os.environ.get("CORE_EVAL_TUNE", "").split(";"):
    if "=" in _item:
        _k, _f = _item.split("=", 1)
        VARIANTS[_k.strip()] = ("tune: " + _f.strip(), _f.strip())

RISK_N = {"ok": 0, "caution": 1, "warning": 2, "danger": 3}


def exe_path(out, v):
    return os.path.join(out, "exe", f"sim_{v}.exe")


def cmd_build(args):
    os.makedirs(os.path.join(args.out, "exe"), exist_ok=True)
    for v in args.variants:
        desc, flags = VARIANTS[v]
        bdir = os.path.join(args.out, "build", v)
        env = dict(os.environ)
        env["PLATFORMIO_BUILD_FLAGS"] = flags
        env["PLATFORMIO_BUILD_DIR"] = bdir
        t0 = time.time()
        r = subprocess.run([PIO, "run", "-e", "native"], cwd=FIRMWARE, env=env, capture_output=True, text=True)
        if r.returncode != 0:
            sys.stderr.write(r.stdout[-4000:] + r.stderr[-4000:])
            raise SystemExit(f"build {v} failed")
        shutil.copyfile(os.path.join(bdir, "native", "program.exe"), exe_path(args.out, v))
        shutil.rmtree(bdir, ignore_errors=True)
        print(f"built {v} ({desc}) [{flags}] in {time.time() - t0:.0f} s")


# --------------------------------------------------------------------------- one run
def run_one(exe, prof, scen, seed, dur_min, extra=()):
    a = [exe, "--role", "armband", "--scenario", scen, "--speed", "0", "--duration-min", str(dur_min),
         "--seed", str(seed), "--truth"]
    if prof["set"] == "random":
        a += ["--person", "random"]
    elif prof.get("body") == "simple":  # test3 out-of-family group: one random simple person per seed
        a += ["--body", "simple", "--person", "random", "--age", str(prof["age"])]
    else:
        a += ["--sex", prof["sex"], "--age", str(prof["age"]), "--height", str(prof["height"]),
              "--weight", str(prof["weight"]), "--fat", str(prof["fat"]), "--hr-rest", str(prof["hr_rest"])]
    a += list(extra)
    r = subprocess.run(a, capture_output=True, text=True, stdin=subprocess.DEVNULL)
    if r.returncode != 0:
        raise RuntimeError(f"sim failed {prof['id']} {scen} {seed}: {r.stderr[:300]}")
    rows, events = [], []
    age = None
    for line in r.stdout.splitlines():
        if line.startswith("# person") and " age=" in line:
            age = float(line.split(" age=")[1].split()[0])
        if line.startswith("# profile") and " age=" in line and age is None:
            age = float(line.split(" age=")[1].split()[0])
        if not line.startswith("{"):
            continue
        m = json.loads(line)
        ts = m.get("ts", 0) / 1000.0
        t = (ts + TZ_S) % 86400.0
        if m["type"] == "event":
            events.append((t, m.get("ev"), m.get("risk"), m.get("detail")))
            continue
        if m["type"] != "telemetry":
            continue
        tr = m.get("_truth") or {}
        rows.append(dict(
            t=t, hr=m.get("hr"), hr_ok=bool(m.get("hr_ok")), act=m.get("act"), lvl=m.get("act_lvl"),
            skin=m.get("skin"), core=m.get("core"), cvar=m.get("core_var"), psi=m.get("psi"),
            amb=m.get("amb"), rh=m.get("rh"), hi=m.get("hi"), globe=m.get("globe"), wbgt=m.get("wbgt"),
            wlim=m.get("wbgt_lim"), risk=RISK_N.get(m.get("risk"), 0), why=",".join(m.get("why") or []),
            state=m.get("state"), cooling=bool(m.get("cooling")), src=m.get("wbgt_src"),
            t_core=tr.get("core"), t_hr=tr.get("hr"), t_skin=tr.get("skin"),
            t_wl=tr.get("water_loss_pct"), t_cap=bool(tr.get("hr_capped"))))
    return rows, events, age


COLS = ["t", "hr", "hr_ok", "act", "lvl", "skin", "core", "cvar", "psi", "amb", "rh", "hi", "globe", "wbgt",
        "wlim", "risk", "why", "state", "cooling", "src", "t_core", "t_hr", "t_skin", "t_wl", "t_cap"]


def save_rows(path, rows):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with gzip.open(path, "wt", encoding="ascii") as f:
        f.write("\t".join(COLS) + "\n")
        for r in rows:
            f.write("\t".join("" if r[c] is None else str(r[c]) for c in COLS) + "\n")


def load_rows(path):
    num = {"t", "hr", "act", "skin", "core", "cvar", "psi", "amb", "rh", "hi", "globe", "wbgt", "wlim",
           "t_core", "t_hr", "t_skin", "t_wl"}
    # older files have no "src" column: zip() below then simply leaves it out
    out = []
    with gzip.open(path, "rt", encoding="ascii") as f:
        head = f.readline().rstrip("\n").split("\t")
        for line in f:
            v = line.rstrip("\n").split("\t")
            r = {}
            for c, x in zip(head, v):
                if c in num:
                    r[c] = float(x) if x != "" else None
                elif c in ("hr_ok", "cooling", "t_cap"):
                    r[c] = x == "True"
                elif c == "risk":
                    r[c] = int(x)
                else:
                    r[c] = x if x != "" else None
            out.append(r)
    return out


# --------------------------------------------------------------------------- scoring
def episodes(rows, thr, min_s=300.0, gap_s=120.0):
    """Runs of true core >= thr lasting >= min_s; dips < gap_s are bridged."""
    runs = []
    start = last = None
    for r in rows:
        c = r["t_core"]
        if c is None:
            continue
        if c >= thr:
            if start is None:
                start = r["t"]
            elif last is not None and r["t"] - last > gap_s:
                runs.append((start, last))
                start = r["t"]
            last = r["t"]
    if start is not None:
        runs.append((start, last))
    return [(a, b) for a, b in runs if b - a >= min_s]


def detect_delay(rows, onset, end, level):
    """Seconds from onset to risk >= level (0 if already there); None = missed."""
    for r in rows:
        if r["t"] < onset:
            continue
        if r["t"] > end:
            return None
        if r["risk"] >= level:
            return max(0.0, r["t"] - onset)
    return None


def core_rule_delay(rows, onset, end, level):
    """The core reason's own raw level (no hysteresis): warn = core + max(SD, 0.1) >= 38.0,
    dang = core >= 38.5 (CORE_EST_MODE 1; mode 0 uses core + SD for danger too)."""
    for r in rows:
        if r["t"] < onset:
            continue
        if r["t"] > end:
            return None
        c = r["core"]
        if c is None:
            continue
        sd = max(math.sqrt(r["cvar"]) if r["cvar"] else 0.0, 0.1)
        if (level == 2 and c + sd >= 38.0) or (level == 3 and c >= 38.5):
            return max(0.0, r["t"] - onset)
    return None


def score_run(rows, prof, age=None):
    dt = 2.0
    errs = [r["core"] - r["t_core"] for r in rows if r["core"] is not None and r["t_core"] is not None]
    hr_lim = 180.0 - (age if age is not None else prof["age"])
    false_d = false_d38 = warn = warn_lo = warn_lo378 = false_cw = miss_d = 0.0
    for r in rows:
        tc = r["t_core"]
        if tc is None:
            continue
        if tc >= 38.5 and r["risk"] < 3:
            miss_d += dt
        if r["risk"] >= 3 and tc < 38.5 and (r["t_hr"] is None or r["t_hr"] < hr_lim):
            false_d += dt
            if tc < 38.0:
                false_d38 += dt
        if r["risk"] >= 2:
            warn += dt
            if tc < 38.0:
                warn_lo += dt
                if "core" in (r["why"] or ""):
                    false_cw += dt
            if tc < 37.8:
                warn_lo378 += dt
    ev = {}
    for thr in (38.0, 38.5):
        lst = []
        for (a, b) in episodes(rows, thr):
            lst.append(dict(onset=a, end=b, warn=detect_delay(rows, a, b, 2), dang=detect_delay(rows, a, b, 3),
                            cwarn=core_rule_delay(rows, a, b, 2), cdang=core_rule_delay(rows, a, b, 3)))
        ev[str(thr)] = lst
    peak = max((r["t_core"] for r in rows if r["t_core"] is not None), default=None)
    return dict(n=len(errs), mae=sum(abs(e) for e in errs) / max(1, len(errs)),
                bias=sum(errs) / max(1, len(errs)), maxerr=max((abs(e) for e in errs), default=0.0),
                false_d_min=false_d / 60.0, false_d38_min=false_d38 / 60.0, warn_min=warn / 60.0,
                warn_lo_min=warn_lo / 60.0, warn_lo378_min=warn_lo378 / 60.0, false_cw_min=false_cw / 60.0,
                miss_d_min=miss_d / 60.0,
                events=ev, peak_core=peak, age=age)


def hhmm(t):
    t = int(round(t))
    return f"{t // 3600:02d}:{(t % 3600) // 60:02d}:{t % 60:02d}"


FALSE_DANGER_MAX = 5.0   # min per shift (acceptance 2)
FALSE_CORE_WARN_MAX = 15.0  # min per shift (acceptance 3)


def aggregate(results):
    """results: list of (key, score), key = (profile, scenario, seed). Returns summary dict."""
    s = dict(runs=len(results))
    s["mae"] = sum(r["mae"] * r["n"] for _, r in results) / max(1, sum(r["n"] for _, r in results))
    s["bias"] = sum(r["bias"] * r["n"] for _, r in results) / max(1, sum(r["n"] for _, r in results))
    s["worst_run_mae"] = max(r["mae"] for _, r in results)
    s["worst_run_bias"] = max((r["bias"] for _, r in results), key=abs)
    s["false_d_min"] = statistics.mean(r["false_d_min"] for _, r in results)
    s["false_d_max"] = max(r["false_d_min"] for _, r in results)
    s["false_d38_min"] = statistics.mean(r["false_d38_min"] for _, r in results)
    s["false_cw_min"] = statistics.mean(r["false_cw_min"] for _, r in results)
    s["false_cw_max"] = max(r["false_cw_min"] for _, r in results)
    s["warn_min"] = statistics.mean(r["warn_min"] for _, r in results)
    s["warn_lo_min"] = statistics.mean(r["warn_lo_min"] for _, r in results)
    s["warn_lo378_min"] = statistics.mean(r["warn_lo378_min"] for _, r in results)
    s["miss_d_min"] = statistics.mean(r.get("miss_d_min", 0.0) for _, r in results)
    s["miss_d_total"] = sum(r.get("miss_d_min", 0.0) for _, r in results)
    for thr in ("38.0", "38.5"):
        for lvl in ("warn", "dang", "cwarn", "cdang"):
            ds = [e[lvl] for _, r in results for e in r["events"][thr]]
            got = [d for d in ds if d is not None]
            s[f"{thr}_{lvl}_n"] = len(ds)
            s[f"{thr}_{lvl}_missed"] = len(ds) - len(got)
            s[f"{thr}_{lvl}_median_min"] = statistics.median(got) / 60.0 if got else None
            s[f"{thr}_{lvl}_worst_min"] = max(got) / 60.0 if got else None
            s[f"{thr}_{lvl}_late5"] = sum(1 for d in got if d > 300.0)
    # clusters: (profile, scenario) with >= 1 episode of >= 38.5 C; per-cluster counts
    cl = {}
    for k, r in results:
        evs = r["events"]["38.5"]
        if evs:
            per_seed = k[0] == RANDOM_PROFILE["id"] or k[0] in SEED_BODY_IDS  # one body per seed
            body = f"{k[0]}s{k[2]}" if per_seed else k[0]
            c = cl.setdefault(f"{body}/{k[1]}", [0, 0])
            c[0] += len(evs)
            c[1] += sum(1 for e in evs if e["warn"] is None or e["warn"] > 300.0)
    s["clusters_38.5"] = len(cl)
    s["clusters_38.5_late"] = sum(1 for v in cl.values() if v[1] > 0)
    s["clusters_detail"] = cl
    s["upper95_late_rate"] = (3.0 / len(cl)) if cl and s["clusters_38.5_late"] == 0 else None
    s["accept_warn"] = s["38.5_warn_missed"] == 0 and s["38.5_warn_late5"] == 0
    s["accept_false_danger"] = s["false_d_min"] <= FALSE_DANGER_MAX
    s["accept_false_core_warn"] = s["false_cw_min"] <= FALSE_CORE_WARN_MAX
    s["accept"] = s["accept_warn"] and s["accept_false_danger"] and s["accept_false_core_warn"]
    return s


def cmd_run(args):
    if args.set == "random":
        profs = [RANDOM_PROFILE]
    else:  # "all" = calib + test + test2 (never the round-3 held-out set test3)
        profs = [p for p in PROFILES if (args.set == "all" and p["set"] != "test3") or p["set"] == args.set]
    jobs = []
    for v in args.variants:
        exe = exe_path(args.out, v)
        if not os.path.exists(exe):
            raise SystemExit(f"missing {exe}: run build first")
        for p in profs:
            for sc in args.scenarios:
                for sd in (p.get("seeds") if p.get("seeds") and not args.seeds_given else args.seeds):
                    jobs.append((v, exe, p, sc, sd))
    t0 = time.time()
    res = {v: [] for v in args.variants}
    per_run = []

    def work(j):
        v, exe, p, sc, sd = j
        rows, events, age = run_one(exe, p, sc, sd, args.duration_min, args.extra)
        if args.keep_runs:  # runs/<variant>/ (no condition) or runs/<variant>_<cond>/
            vdir = f"{v}_{args.cond}" if args.cond else v
            save_rows(os.path.join(args.out, "runs", vdir, f"{p['id']}_{sc}_s{sd}.tsv.gz"), rows)
        return j, score_run(rows, p, age), [e for e in events if e[1] in ("fall", "worn", "removed")]

    with cf.ThreadPoolExecutor(max_workers=args.jobs) as ex:
        for j, sc_, evs in ex.map(work, jobs):
            v, _, p, sc, sd = j
            res[v].append(((p["id"], sc, sd), sc_))
            per_run.append(dict(variant=v, profile=p["id"], scenario=sc, seed=sd, mae=sc_["mae"],
                                bias=sc_["bias"], peak=sc_["peak_core"], false_d=sc_["false_d_min"],
                                false_cw=sc_["false_cw_min"], warn=sc_["warn_min"], age=sc_["age"],
                                miss_d=sc_["miss_d_min"],
                                ev385=[(hhmm(e["onset"]), e["warn"], e["dang"]) for e in sc_["events"]["38.5"]],
                                ev380=[(hhmm(e["onset"]), e["warn"], e["dang"]) for e in sc_["events"]["38.0"]],
                                falls=[hhmm(e[0]) for e in evs if e[1] == "fall"]))
    summ = {v: aggregate(res[v]) for v in args.variants}
    # Sets with groups (test3: JOS-3 bodies / simple bodies): also one summary per group.
    gid = {p["id"]: p.get("group") for p in profs}
    groups = sorted({g for g in gid.values() if g})
    gsumm = {g: {v: aggregate([x for x in res[v] if gid.get(x[0][0]) == g]) for v in args.variants} for g in groups}
    tag = args.tag or args.set
    with open(os.path.join(args.out, f"summary_{tag}.json"), "w") as f:
        json.dump(dict(set=args.set, scenarios=args.scenarios, seeds=args.seeds, duration_min=args.duration_min,
                       extra=args.extra, cond=args.cond, summary=summ, groups=gsumm, runs=per_run), f, indent=1)
    print(f"{len(jobs)} runs in {time.time() - t0:.0f} s -> summary_{tag}.json")
    print_table(summ, args.set, args.cond)
    for g in groups:
        print_table(gsumm[g], f"{args.set} group {g}", args.cond)


def fmt(x, d=2):
    return "-" if x is None else f"{x:.{d}f}"


def print_table(summ, set_name, cond=""):
    print(f"\nAblation on the {set_name} profiles{' / ' + cond if cond else ''} (simulation, not people)\n")
    print("| variant | core MAE / bias C | 38.5 events (clusters) | 38.5 warn+ delay median / worst min "
          "| missed | >5 min | core rule warn median / worst min (missed) | 38.5 danger delay median / worst min "
          "| danger missed | 38.0 events | 38.0 warn+ delay median / worst min | missed | false danger min/shift (max) "
          "| false core-warning min/shift (max) | warning+ min/shift (true core < 38.0 / < 37.8) |")
    print("|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|")
    for v, s in summ.items():
        print(f"| ({v}) {VARIANTS[v][0]} | {fmt(s['mae'])} / {s['bias']:+.2f} | {s['38.5_warn_n']} "
              f"({s['clusters_38.5']}) | "
              f"{fmt(s['38.5_warn_median_min'], 1)} / {fmt(s['38.5_warn_worst_min'], 1)} | {s['38.5_warn_missed']} | "
              f"{s['38.5_warn_late5']} | {fmt(s['38.5_cwarn_median_min'], 1)} / {fmt(s['38.5_cwarn_worst_min'], 1)} "
              f"({s['38.5_cwarn_missed']}) | "
              f"{fmt(s['38.5_dang_median_min'], 1)} / {fmt(s['38.5_dang_worst_min'], 1)} | "
              f"{s['38.5_dang_missed']} | {s['38.0_warn_n']} | "
              f"{fmt(s['38.0_warn_median_min'], 1)} / {fmt(s['38.0_warn_worst_min'], 1)} | {s['38.0_warn_missed']} | "
              f"{fmt(s['false_d_min'], 1)} ({fmt(s['false_d_max'], 0)}) | "
              f"{fmt(s['false_cw_min'], 1)} ({fmt(s['false_cw_max'], 0)}) | "
              f"{fmt(s['warn_min'], 0)} ({fmt(s['warn_lo_min'], 0)} / {fmt(s['warn_lo378_min'], 0)}) |")
    print()
    for v, s in summ.items():
        ub = s.get("upper95_late_rate")
        print(f"({v}) acceptance: warn {'PASS' if s['accept_warn'] else 'FAIL'}, false danger "
              f"{'PASS' if s['accept_false_danger'] else 'FAIL'}, false core-warning "
              f"{'PASS' if s['accept_false_core_warn'] else 'FAIL'} -> {'PASS' if s['accept'] else 'FAIL'}; "
              f"38.5 C clusters {s['clusters_38.5']} (late {s['clusters_38.5_late']}); "
              f"missed danger min (true core >= 38.5 C, risk < danger) {s.get('miss_d_total', 0.0):.0f} total, "
              f"{s.get('miss_d_min', 0.0):.1f} per shift"
              + (f", 95 % upper bound of the late rate {100 * ub:.0f} %" if ub is not None else ""))


def cmd_table(args):
    tag = args.tag or args.set
    with open(os.path.join(args.out, f"summary_{tag}.json")) as f:
        d = json.load(f)
    print_table(d["summary"], d["set"], d.get("cond") or "")
    for g, gs in (d.get("groups") or {}).items():
        print_table(gs, f"{d['set']} group {g}", d.get("cond") or "")
    if args.clusters:
        for v, s in d["summary"].items():
            print(f"({v}) 38.5 C episodes per profile/scenario [episodes, late or missed]: {s['clusters_detail']}")
    if args.runs:
        for r in d["runs"]:
            print(r)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("cmd", choices=["build", "run", "table", "all"])
    ap.add_argument("--out", required=True, help="output folder (scratch; exes, summaries, optional run data)")
    ap.add_argument("--variants", default="a,b,c,d,e")
    ap.add_argument("--set", default="test", choices=["calib", "test", "test2", "test3", "random", "all"])
    ap.add_argument("--scenarios", default="", help="default: " + ",".join(SCENARIOS) + " (test3: + loose_band)")
    ap.add_argument("--seeds", default="", help="default: 1,2 (calib, test), 3-6 (test2), 1-24 (random)")
    ap.add_argument("--cond", default="", choices=[""] + sorted(CONDITIONS),
                    help="robustness condition (simulator options, see the top of this file)")
    ap.add_argument("--duration-min", type=int, default=540)
    ap.add_argument("--jobs", type=int, default=max(1, (os.cpu_count() or 4) - 2))
    ap.add_argument("--keep-runs", action="store_true", help="save every run's telemetry (tsv.gz) under out/runs")
    ap.add_argument("--extra", default="", help="extra simulator options, e.g. \"--wind 0.3\"")
    ap.add_argument("--tag", default="", help="summary file tag (default = the set name)")
    ap.add_argument("--runs", action="store_true", help="table: also print every run")
    ap.add_argument("--clusters", action="store_true", help="table: also print the per profile/scenario counts")
    args = ap.parse_args()
    args.out = os.path.abspath(args.out)
    args.variants = [v for v in args.variants.split(",") if v]
    for v in args.variants:
        if v not in VARIANTS:
            raise SystemExit(f"unknown variant {v}")
    args.scenarios = [s for s in args.scenarios.split(",") if s] or (
        TEST3_SCENARIOS if args.set == "test3" else SCENARIOS)
    args.seeds_given = bool(args.seeds.strip())
    args.seeds = [int(s) for s in args.seeds.split(",") if s] or SET_SEEDS[args.set]
    args.extra = args.extra.split() if args.extra else []
    if args.cond:
        args.extra = CONDITIONS[args.cond].split() + args.extra
        if not args.tag:
            args.tag = f"{args.set}_{args.cond}"
    if args.cmd == "build":
        cmd_build(args)
    elif args.cmd == "run":
        cmd_run(args)
    elif args.cmd == "table":
        cmd_table(args)
    else:
        cmd_build(args)
        for st in ("calib", "test"):
            args.set = st
            args.tag = st
            cmd_run(args)


if __name__ == "__main__":
    main()
