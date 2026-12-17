"""Constants for world.py, radio.py and tracking.py (one table, every value tagged).

Tags: [std] standard / physics, [paper] paper or measured report, [spec] datasheet or
vendor page, [est] our estimate. `source` is a URL or "unverified".
Research notes: research/29-human-machine-proximity/raw-1-ranging-prior-art.md,
raw-2-prediction-safety.md.

Access:
    from proxsim import params_radio as PR
    PR.v("uwb_twr.sigma_los")          # one value
    PR.tech_params("uwb_twr")          # dict of short names for one tech
    PR.group("world")                  # dict of short names for one group
    PR.rows()                          # rows for the README constants table

Overrides: every helper takes an optional `overrides` dict {full_name: value}.
This is a design study, not a safety-certified system.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Mapping, Optional

# params.py star-imports this module: export only the table (its rows merge into P.table()).
__all__ = ["PARAMS"]


@dataclass(frozen=True)
class Param:
    value: Any
    unit: str
    tag: str        # "[std]" | "[paper]" | "[spec]" | "[est]"
    source: str     # URL or "unverified"
    note: str = ""


U = "unverified"
SRC_QORVO = "https://www.qorvo.com/products/p/DW3000"
SRC_TWR_RATE = "https://arxiv.org/pdf/2008.04248"
SRC_POZYX = "https://www.pozyx.io/solutions/industry-4-0/forklift-collision-avoidance"
SRC_BODY_NLOS = "https://arxiv.org/pdf/2104.11042"
SRC_BODY_PATENT = "https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/12073671"
SRC_WNLOS = "https://arxiv.org/abs/2610.41799"
SRC_FORUM_RANGE = ("https://forum.qorvo.com/t/dwm3000-poor-rssi-range-despite-verified-max-tx-power"
                   "-and-correct-antenna-keep-out/25050")
SRC_FORUM_SHIELD = "https://forum.qorvo.com/t/nlos-application-experiences/2820"
SRC_DSTWR_TIME = "https://forum.qorvo.com/t/the-typical-turnaround-time-for-twr-in-dwm3001cdk/24502"
SRC_FTM = "https://arxiv.org/html/2401.16517v1"
SRC_FTM_IDF = "https://github.com/espressif/esp-idf/blob/master/examples/wifi/ftm/README.md"
SRC_HOPFTM = "https://www.tkn.tu-berlin.de/bib/roesler2025improving/roesler2025improving.pdf"
SRC_BLE_BODY30 = "https://arxiv.org/pdf/2005.10187"
SRC_BLE_BODY19 = "https://mediatum.ub.tum.de/doc/1771287/1771287.pdf"
SRC_BLE_CH = "https://arxiv.org/pdf/2006.09099"
SRC_BLE_DETECT = "https://pmc.ncbi.nlm.nih.gov/articles/PMC7085643"
SRC_CV = "https://arxiv.org/abs/1903.07933"
SRC_CHI2 = "https://www.itl.nist.gov/div898/handbook/eda/section3/eda3674.htm"
SRC_G = "https://physics.nist.gov/cgi-bin/cuu/Value?gn"
SRC_MDS = "https://pmc.ncbi.nlm.nih.gov/articles/PMC7926533"
SRC_RELLOC = "https://arxiv.org/pdf/2203.03893"
SRC_RAW2 = "research/29-human-machine-proximity/raw-2-prediction-safety.md (own assumption there)"

PARAMS: dict[str, Param] = {
    # ------------------------------------------------------------------ world: physics
    "world.g": Param(9.80665, "m/s^2", "[std]", SRC_G, "standard gravity"),
    # ------------------------------------------------------------------ world: vehicles
    "world.actuator_delay": Param(0.30, "s", "[est]", U,
        "FALLBACK command -> brake lag, used only when params.py has no class preset; normally the "
        "truth uses params.VEHICLE_CLASSES[kind]['actuator_delay'] so truth = what safety assumes"),
    "world.a_accel": Param(0.8, "m/s^2", "[est]", U, "vehicle speed-up limit (GO after STOP)"),
    "world.end_decel_frac": Param(0.5, "-", "[est]", U,
        "vehicle eases to a stop at the end of its path with this fraction of a_brake"),
    "world.pendulum_damping": Param(0.2, "1/s", "[est]", U,
        "c in theta'' = -(g/L) sin th - (a_x/L) cos th - c th'; ~5% damping ratio at L=2.5 m"),
    "world.pendulum_substeps": Param(4, "-", "[est]", U, "integration substeps per tick (numerics)"),
    # ------------------------------------------------------------------ world: workers
    "world.facing_min_speed": Param(0.10, "m/s", "[est]", U,
        "below this speed the worker keeps the last facing direction"),
    "world.tag_lateral_offset": Param(0.20, "m", "[est]", U,
        "upper-arm tag offset from the body centre, about half the shoulder width"),
    "world.fall_shift_frac": Param(0.5, "x height", "[est]", U,
        "SPEC: body centre moves up to ~height/2 when the worker falls"),
    "world.fall_shift_min_frac": Param(0.5, "-", "[est]", U,
        "actual shift = height*fall_shift_frac*U(min_frac, 1)"),
    "world.fall_duration": Param(0.8, "s", "[est]", U, "time from standing to lying"),
    "world.fall_tag_down_prob": Param(0.5, "-", "[est]", U,
        "after a fall the tag arm is under the body with this probability -> all links NLOS"),
    # ------------------------------------------------------------------ world: odometry (anchored map)
    "world.odom_sigma_v": Param(0.05, "m/s", "[est]", U, "wheel speed white noise"),
    "world.odom_scale_sigma": Param(0.02, "-", "[est]", U, "per-vehicle wheel speed scale error (1 sigma)"),
    "world.odom_sigma_heading": Param(1.0, "deg", "[est]", U, "heading white noise"),
    "world.odom_heading_drift": Param(0.2, "deg/sqrt(s)", "[est]", U, "heading bias random walk"),

    # ------------------------------------------------------------------ radio: geometry shared
    "radio.body_shadow_half_angle": Param(75.0, "deg", "[est]", SRC_FORUM_SHIELD,
        "link is NLOS when the receiver lies within this angle of the direction opposite the tag "
        "arm (torso between tag and receiver). SPEC says 'far side of the torso' (90 deg); a forum "
        "anecdote says the body shields <90 deg of tag view; 75 is our pick"),
    "radio.min_range": Param(0.10, "m", "[est]", U, "distance floor for path-loss maths"),

    # ------------------------------------------------------------------ UWB DS-TWR (DW3000 class)
    "uwb_twr.sigma_los": Param(0.10, "m", "[spec]", SRC_QORVO,
        "Qorvo: '<10 cm' ranging accuracy; real ESP32 SS-TWR reports are worse, DS-TWR advised"),
    "uwb_twr.los_bias": Param(0.0, "m", "[est]", U, "residual LOS bias after antenna-delay calibration"),
    "uwb_twr.nlos_bias_min": Param(0.30, "m", "[paper]", SRC_BODY_PATENT,
        "body-blocked bias, positive; patent: accuracy drops to ~half a metre when a body blocks"),
    "uwb_twr.nlos_bias_max": Param(1.00, "m", "[est]", SRC_BODY_NLOS,
        "body-block bias upper end, our margin. A ~0.55-0.60 m human-body mean error was quoted "
        "from arXiv 2104.11042 but the abstract has no such figure: unverified; DW3000 + upper-arm "
        "numbers unverified"),
    "uwb_twr.nlos_sigma_extra": Param(0.15, "m", "[est]", U, "extra per-sample noise when NLOS"),
    "uwb_twr.nlos_detect_prob": Param(0.70, "-", "[est]", SRC_WNLOS,
        "first-path power test flags a real NLOS link with this probability (classifiers exist; "
        "rate unverified)"),
    "uwb_twr.nlos_false_alarm": Param(0.03, "-", "[est]", U, "LOS link wrongly flagged NLOS"),
    "uwb_twr.nlos_inflate_sigma": Param(0.60, "m", "[est]", U,
        "estimator adds this (in quadrature) to sigma for a flagged NLOS range"),
    "uwb_twr.nlos_inflate_frac": Param(0.0, "x r", "[est]", U, "range-proportional NLOS inflation"),
    "uwb_twr.rate_hz": Param(10.0, "Hz", "[paper]", SRC_TWR_RATE,
        "~10 Hz TWR measured in an open stack; Pozyx forklift tag 10 updates/s: " + SRC_POZYX),
    "uwb_twr.max_range": Param(40.0, "m", "[est]", SRC_FORUM_RANGE,
        "forum anecdote 30-60 m LOS for DWM3000; Makerfabs board ~20 m (unverified)"),
    "uwb_twr.packet_loss": Param(0.03, "-", "[est]", U, "per-exchange loss probability"),
    "uwb_twr.latency": Param(0.02, "s", "[est]", SRC_DSTWR_TIME,
        "one DS-TWR exchange ~1-1.6 ms (forum) + processing and report link"),
    "uwb_twr.latency_jitter": Param(0.01, "s", "[est]", U, "uniform extra delivery delay"),
    "uwb_twr.rr_rate_hz": Param(2.0, "Hz", "[est]", SRC_RELLOC,
        "receiver-receiver ranging rate for the map (all-to-all ToF as in multi-robot UWB papers)"),
    "uwb_twr.anchor_rate_hz": Param(None, "Hz", "[est]", U,
        "worker tag -> fixed anchor ranging rate; None = same as rate_hz (every existing scenario). "
        "construction_site sets 2 Hz (tag -> machine receivers stay at rate_hz for safety); each tag "
        "ranges the anchors on every k-th round, k = rate_hz / anchor_rate_hz, phase = tag index mod k"),

    # ------------------------------------------------------------------ Wi-Fi FTM (802.11mc RTT, ESP32)
    "wifi_ftm.sigma_los": Param(1.2, "m", "[paper]", SRC_FTM,
        "ESP32-S2 outdoor LOS 40 MHz: ~90% of samples < 2 m error -> sigma ~ 2/1.645"),
    "wifi_ftm.los_bias": Param(0.0, "m", "[est]", SRC_HOPFTM,
        "FTM tends to over-estimate (HopFTM); offset assumed calibrated out (ftm -R -o)"),
    "wifi_ftm.nlos_bias_min": Param(1.0, "m", "[est]", U, "body-blocked positive bias, FTM"),
    "wifi_ftm.nlos_bias_max": Param(3.0, "m", "[est]", SRC_FTM,
        "indoor/multipath errors up to ~5 m (75th pct) in the same paper; body case unverified"),
    "wifi_ftm.nlos_sigma_extra": Param(0.8, "m", "[est]", U, "extra per-sample noise when NLOS"),
    "wifi_ftm.nlos_detect_prob": Param(0.30, "-", "[est]", U, "FTM gives little first-path info"),
    "wifi_ftm.nlos_false_alarm": Param(0.05, "-", "[est]", U, ""),
    "wifi_ftm.nlos_inflate_sigma": Param(2.0, "m", "[est]", U, ""),
    "wifi_ftm.nlos_inflate_frac": Param(0.0, "x r", "[est]", U, ""),
    "wifi_ftm.rate_hz": Param(2.0, "Hz", "[est]", SRC_FTM_IDF,
        "SPEC value; ESP-IDF burst period default 2x100 ms; one FTM operation 636 ms in " + SRC_FTM),
    "wifi_ftm.max_range": Param(30.0, "m", "[est]", SRC_FTM_IDF,
        "README asks RSSI >= -70 dBm; paper tested 1-20 m"),
    "wifi_ftm.packet_loss": Param(0.10, "-", "[est]", U, ""),
    "wifi_ftm.latency": Param(0.35, "s", "[est]", SRC_FTM,
        "about half of the 636 ms operation + report link"),
    "wifi_ftm.latency_jitter": Param(0.10, "s", "[est]", U, ""),
    "wifi_ftm.rr_rate_hz": Param(1.0, "Hz", "[est]", U, ""),

    # ------------------------------------------------------------------ BLE RSSI (log-distance)
    "ble_rssi.p0_dbm": Param(-59.0, "dBm", "[est]", U, "RSSI at 1 m (typical calibrated beacon power)"),
    "ble_rssi.path_loss_n": Param(2.0, "-", "[est]", U,
        "free-space exponent is 2 (Friis); outdoor body-worn links often 2-3; estimator assumes same n"),
    "ble_rssi.shadow_sigma_db": Param(4.0, "dB", "[est]", SRC_BLE_CH,
        "channel-dependent RSSI errors of several dB"),
    "ble_rssi.shadow_tau": Param(1.0, "s", "[est]", U, "shadowing correlation time (AR(1))"),
    "ble_rssi.body_loss_min": Param(19.0, "dB", "[paper]", SRC_BLE_BODY19, "chest-to-back attenuation 19.2 dB"),
    "ble_rssi.body_loss_max": Param(30.0, "dB", "[paper]", SRC_BLE_BODY30, "body shadowing up to ~30 dB"),
    "ble_rssi.sensitivity_dbm": Param(-95.0, "dBm", "[est]", U, "below this the packet is not heard"),
    "ble_rssi.nlos_detect_prob": Param(0.50, "-", "[est]", SRC_BLE_DETECT,
        "body-blockage detection across 3 advertising channels; rate unverified"),
    "ble_rssi.nlos_false_alarm": Param(0.10, "-", "[est]", U, ""),
    "ble_rssi.nlos_inflate_sigma": Param(0.0, "m", "[est]", U, ""),
    "ble_rssi.nlos_inflate_frac": Param(1.0, "x r", "[est]", U,
        "a flagged BLE range gets sigma += 1.0*r (body loss turns 3 m into ~50 m)"),
    "ble_rssi.rate_hz": Param(5.0, "Hz", "[est]", U, "200 ms advertising interval"),
    "ble_rssi.max_range": Param(60.0, "m", "[est]", U, ""),
    "ble_rssi.packet_loss": Param(0.10, "-", "[est]", U, ""),
    "ble_rssi.latency": Param(0.10, "s", "[est]", U, ""),
    "ble_rssi.latency_jitter": Param(0.05, "s", "[est]", U, ""),
    "ble_rssi.rr_rate_hz": Param(1.0, "Hz", "[est]", U, ""),

    # ------------------------------------------------------------------ tracking: PairTracker [r, rdot]
    "track.q_rel": Param(2.0, "m^2/s^3", "[est]", SRC_CV,
        "white-noise relative-acceleration PSD of the range CV model (CV beats CA for people); "
        "multiplied by HumanEnvelope.q_scale"),
    "track.v0_sigma": Param(5.0, "m/s", "[est]", U, "initial 1-sigma of rdot"),
    "track.gate_chi2": Param(9.0, "-", "[std]", SRC_CHI2, "1-dof chi-square, 99.73% (3 sigma)"),
    "track.gate_chi2_2d": Param(11.83, "-", "[std]", SRC_CHI2, "2-dof chi-square, 99.73%"),
    "track.soft_reject_n": Param(3, "-", "[est]", U,
        "after this many consecutive long outliers, retry the update as an undetected NLOS range"),
    "track.reset_reject_n": Param(10, "-", "[est]", U, "re-initialise after this many rejects"),
    "track.manoeuvre_tau": Param(1.0, "s", "[est]", U,
        "a range that is too SHORT (manoeuvre) inflates P_rr by y^2 and P_rdot by (y/tau)^2: rdot "
        "may jump by the innovation y within tau"),
    "track.rel_max_age": Param(0.5, "s", "[est]", U, "rel_xy older than this is not reported"),
    "track.rel_tie_m": Param(0.05, "m", "[est]", U,
        "mirror candidates closer than this in path distance are a tie -> keep continuity"),

    # ------------------------------------------------------------------ tracking: MapBuilder
    "map.q_worker": Param(0.5, "m^2/s^3", "[est]", SRC_RAW2,
        "CV process noise for a worker (~0.5-1 m/s^2 random accel); times q_scale"),
    "map.q_vehicle_noodom": Param(4.0, "m^2/s", "[est]", U, "vehicle random walk when odometry is missing"),
    "map.q_vehicle_floor": Param(0.01, "m^2/s", "[est]", U, "added vehicle process noise"),
    "map.init_var_worker": Param(1.0, "m^2", "[est]", U, "added to the multilateration covariance at init"),
    "map.init_var_v_worker": Param(1.0, "m^2/s^2", "[est]", U, "initial worker velocity variance"),
    "map.init_buffer_age": Param(1.0, "s", "[est]", U, "ranges kept for (re)initialisation"),
    "map.wk_check_hz": Param(0.0, "Hz", "[est]", U,
        "worker track integrity check rate (0 = off: every farm scenario); construction_site sets "
        "1 Hz: a track that no longer fits its own last-second ranges restarts at a fresh fix"),
    "map.wk_check_rms": Param(1.5, "m", "[est]", U,
        "integrity check: restart when the track's RMS range residual is above this, a fresh "
        "multilateration fits below half of it, and the two are farther apart than this"),
    "map.rate_hz": Param(2.0, "Hz", "[est]", U, "relative mode: MDS solve rate"),
    "map.max_age": Param(0.6, "s", "[est]", U, "relative mode: ranges older than this are dropped"),
    "map.smacof_iters": Param(60, "-", "[est]", SRC_MDS, "weighted SMACOF iterations after classical MDS"),
    "map.lm_iters": Param(20, "-", "[est]", U, "Levenberg-Marquardt polish steps after SMACOF"),
    "map.rigid_sigma": Param(0.01, "m", "[est]", U, "weight of known intra-vehicle receiver spacings"),
    # anchored mode, anchors with known=False (crowd-located landmarks; DLR 2018 cooperative
    # pedestrian UWB SLAM located unknown anchors indoors: https://elib.dlr.de/118742/1/ION_PLANS_2018.pdf)
    "map.lm_teacher_2sigma": Param(1.0, "m", "[est]", U,
        "a worker / machine receiver teaches a landmark only when its own 2-sigma major axis is below this"),
    "map.lm_init_age": Param(8.0, "s", "[est]", U, "teacher observations kept for a landmark's first fix"),
    "map.lm_init_min_obs": Param(4, "-", "[est]", U, "observations needed for a landmark's first fix"),
    "map.lm_init_spread": Param(2.0, "m", "[est]", U,
        "teacher positions must span this in BOTH principal directions (blocks the straight-line "
        "mirror fix reported by DLR 2018)"),
    "map.lm_located_2sigma": Param(0.5, "m", "[est]", U,
        "landmark state 'located' (used as a reference from then on) when its 2-sigma major axis "
        "first drops below this; 'rough' above"),
    "map.lm_q": Param(1e-4, "m^2/s", "[est]", U, "landmark process noise (mount assumed static)"),
    "map.lm_teacher_settle": Param(2.0, "s", "[est]", U,
        "a worker / machine track teaches landmarks only when it is this old (a track that just "
        "started is over-confident: seen 0.9 m error at 2-sigma 0.2 m one second after start)"),
    "map.lm_link_window": Param(10.0, "s", "[est]", U,
        "one landmark-teacher link (a worker, or all receivers of one machine: one rigid body) "
        "keeps its teacher-position error and NLOS bias for a while, so its ranges inside this "
        "window count once (their persistent error part times their number goes into R); a link "
        "flagged NLOS inside it is treated as NLOS; a node the landmark corrected inside it does "
        "not teach the landmark back (no information loop)"),

    # ------------------------------------------------------------------ site map (proxsim/sitemap.py)
    "sitemap.cell": Param(1.0, "m", "[est]", U, "grid cell size of the site map"),
    "sitemap.sample_hz": Param(4.0, "Hz", "[est]", U, "how often the map samples the estimates"),
    "sitemap.gate_2sigma": Param(1.5, "m", "[est]", U,
        "an estimate marks cells only when its 2-sigma major axis is below this"),
    "sitemap.levels": Param((1, 8, 40), "samples", "[est]", U,
        "a cell's times t1 / t8 / t40 = when its sample count first reached these"),
}


def v(name: str, overrides: Optional[Mapping[str, Any]] = None) -> Any:
    """Value of one parameter, with an optional override dict {full_name: value}."""
    if overrides and name in overrides:
        return overrides[name]
    return PARAMS[name].value


def group(prefix: str, overrides: Optional[Mapping[str, Any]] = None) -> dict[str, Any]:
    """All params `prefix.*` as {short_name: value}."""
    out = {}
    pre = prefix + "."
    for k, p in PARAMS.items():
        if k.startswith(pre):
            out[k[len(pre):]] = v(k, overrides)
    return out


def tech_params(tech: str, overrides: Optional[Mapping[str, Any]] = None) -> dict[str, Any]:
    """Per-tech radio params plus the shared `radio.*` ones."""
    if not any(k.startswith(tech + ".") for k in PARAMS):
        raise ValueError(f"unknown tech {tech!r}")
    d = group("radio", overrides)
    d.update(group(tech, overrides))
    return d


def rows() -> list[tuple[str, Any, str, str, str, str]]:
    """(name, value, unit, tag, source, note) rows for docs."""
    return [(k, p.value, p.unit, p.tag, p.source, p.note) for k, p in PARAMS.items()]


def markdown_table() -> str:
    lines = ["| name | value | unit | tag | source | note |", "|---|---|---|---|---|---|"]
    for k, val, unit, tag, src, note in rows():
        lines.append(f"| `{k}` | {val} | {unit} | {tag} | {src} | {note} |")
    return "\n".join(lines)
