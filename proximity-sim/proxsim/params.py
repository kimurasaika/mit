"""proxsim constants table: vehicles, safety logic, prediction.

NOT safety-certified. Every number below is a design-study value with a tag:
    [std]   from a standard (often via a public summary, standards are paywalled)
    [paper] from a paper / public report
    [spec]  from a datasheet / vendor page
    [est]   our own estimate
and a source URL, or 'unverified'. Measure the [est] values on the real machine.

Access pattern
--------------
    from proxsim.params import P
    P.V_H_WALK               # attribute access -> 1.6
    P["V_H_WALK"]            # dict-like access
    "V_H_WALK" in P          # membership
    P.get("NAME", default)
    P.meta("V_H_WALK")       # Const(name, value, unit, tag, source, note)
    P.table()                # list[Const], every tagged row (radio + health included)
    P.as_markdown()          # the table as markdown (README / out/summary.md)

Module-level names work too: `from proxsim import params; params.V_H_WALK`.
P is a live view on this module, so names added by params_radio.py / params_health.py
(imported at the END of this file) are visible through P as well.

How other params files register rows (optional, keeps the table complete):
    from .params import declare
    UWB_SIGMA_LOS = declare("UWB_SIGMA_LOS", 0.10, "m", "[spec]", "https://...", "note")
or define a module-level dict `TABLE` or `PARAMS` = {name: Const | object with .value/.tag |
{"value", "unit", "tag", "source"} | (value, unit, tag, source[, note])}; it is merged into
P.table(), and P["dotted.name"] reads its value. Names declared here win over same names
in those files.

Units: m, s, m/s, m/s^2, kg, rad.
"""
from __future__ import annotations

import sys
from dataclasses import dataclass
from typing import Any, Optional

from . import params_radio as _PR   # radio model rows (no import back into this module)

TAGS = ("[std]", "[paper]", "[spec]", "[est]")


@dataclass(frozen=True)
class Const:
    name: str
    value: Any
    unit: str
    tag: str
    source: str
    note: str = ""


TABLE: dict[str, Const] = {}


def declare(name: str, value: Any, unit: str, tag: str, source: str, note: str = "") -> Any:
    """Register one tagged constant in the shared TABLE and return its value."""
    if tag not in TAGS:
        raise ValueError(f"{name}: tag {tag!r} not in {TAGS}")
    if not source:
        raise ValueError(f"{name}: source must be a URL or 'unverified'")
    TABLE[name] = Const(name, value, unit, tag, source, note)
    return value


def _c(name: str, value: Any, unit: str, tag: str, source: str, note: str = "") -> Any:
    """Declare a constant of THIS module: registers it and binds the module-level name."""
    declare(name, value, unit, tag, source, note)
    globals()[name] = value
    return value


# ------------------------------------------------------------------ sources (short names)
_SRC_ISO13855 = ("https://www.pilz.com/en-IE/support/law-standards-norms/iso-standards/"
                 "efficiency-guards/en-iso-13855 ; https://arxiv.org/html/2412.10180v2")
_SRC_SSM = ("https://www.nist.gov/publications/implementing-speed-and-separation-monitoring-"
            "collaborative-robot-workcells ; https://arxiv.org/pdf/2103.01818")
_SRC_TTC = ("FHWA-HRT-08-051, SSAM final report (Gettman et al. 2008): default TTC threshold 1.5 s "
            "(report not re-read here: unverified) ; https://arxiv.org/pdf/2010.10262")
_SRC_NAV2 = "https://docs.nav2.org/configuration/packages/collision_monitor/configuring-collision-monitor-node.html"
_SRC_HEARTBEAT = "https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/10278095"
_SRC_R29 = "unverified (own calc, research/29-human-machine-proximity-th.md)"
_SRC_TRACTOR_SPEED = "https://core.ac.uk/download/84309799.pdf"
_SRC_BODY_NLOS = ("https://arxiv.org/pdf/2104.11042 (body NLOS study; its abstract gives no metre "
                  "figure: size unverified) ; https://arxiv.org/abs/2610.41799")
_SRC_CVM = "https://arxiv.org/abs/1903.07933"

# ------------------------------------------------------------------ physics
_c("G", 9.80665, "m/s^2", "[std]", "https://www.bipm.org/en/publications/si-brochure",
   "standard acceleration of gravity (3rd CGPM 1901)")
_c("KMH", 1.0 / 3.6, "(m/s)/(km/h)", "[std]", "https://www.bipm.org/en/publications/si-brochure",
   "unit conversion km/h -> m/s")

# ------------------------------------------------------------------ human motion (healthy default)
_c("V_H_WALK", 1.6, "m/s", "[std]", _SRC_ISO13855,
   "ISO 13855 walking approach speed K = 1600 mm/s (used for S_h when healthy)")
_c("V_H_REACH", 2.0, "m/s", "[std]", _SRC_ISO13855,
   "ISO 13855 upper-limb approach speed K = 2000 mm/s (conservative option)")
_c("A_H_DEFAULT", 2.0, "m/s^2", "[est]", "unverified",
   "healthy worker accel bound for the reach disc (sudden step / dart)")
_c("T_REACT_H_DEFAULT", 1.25, "s", "[paper]", "https://doi.org/10.1207/STHF0203_1",
   "healthy worker reaction to the arm vibration (not used in S_p); = params_health.T_REACT_BASE "
   "(Green 2000 ~1.25 s unexpected signal, drivers; transfer to walkers is our estimate)")
_c("C_HUMAN_BODY", 0.5, "m", "[est]", "unverified",
   "upper-arm tag to farthest body edge (other shoulder / outstretched hand)")
_c("Q_ACC_WORKER", 1.0, "(m/s^2)^2/Hz", "[est]", _SRC_CVM,
   "white-noise accel density for the CV worker model (research: 0.5-1 m/s^2 random accel)")

# ------------------------------------------------------------------ reaction time T_r
# T_r used by safety.py = T_R_SENSE_<tech> + GO_TIMEOUT + ACTUATOR_DELAY_<class>.
# GO_TIMEOUT is in T_r because a STOP message can be lost: the actuator then keeps the last
# command until its GO watchdog runs out (worst case GO_TIMEOUT after the last delivered message).
_c("T_R_SENSE_UWB", 0.3, "s", "[est]", _SRC_R29, "UWB 10 Hz: measure + filter + send command")
_c("T_R_SENSE_FTM", 0.7, "s", "[est]", _SRC_R29, "Wi-Fi FTM ~2 Hz (one FTM op ~636 ms)")
_c("T_R_SENSE_BLE", 1.0, "s", "[est]", "unverified", "BLE RSSI needs averaging over several adverts")
T_R_SENSE_BY_TECH = {"uwb_twr": T_R_SENSE_UWB, "wifi_ftm": T_R_SENSE_FTM, "ble_rssi": T_R_SENSE_BLE}

# ------------------------------------------------------------------ vehicle classes
# tractor (field work, small farm tractor)
_c("TRACTOR_V_CRUISE", 12.0 * KMH, "m/s", "[est]", _SRC_TRACTOR_SPEED,
   "12 km/h field speed (field studies: ~2-11 km/h working, user says 5-12 km/h)")
_c("TRACTOR_V_SLOW", 1.0, "m/s", "[est]", "unverified", "creep speed in SLOW")
_c("TRACTOR_A_BRAKE", 2.5, "m/s^2", "[est]", "unverified",
   "NO source gives a tractor decel in m/s^2 (https://rsa.ie/road-safety/road-users/"
   "agricultural/braking-laws-for-agricultural-tractors gives efficiency only). MEASURE IT")
_c("TRACTOR_MU", 0.5, "-", "[est]", "unverified", "tyre-soil friction cap for braking (a <= mu g)")
_c("TRACTOR_ACTUATOR_DELAY", 0.2, "s", "[est]", _SRC_R29,
   "valve / brake lag; with UWB gives T_r = 0.5 s as in research/29")
_c("TRACTOR_LENGTH", 3.5, "m", "[est]", "unverified", "small tractor footprint length")
_c("TRACTOR_WIDTH", 2.0, "m", "[est]", "unverified", "small tractor footprint width")
_c("TRACTOR_MASS", 3000.0, "kg", "[est]", "unverified", "for energy / momentum reporting")
_c("TRACTOR_C_MARGIN", 1.0, "m", "[est]", _SRC_R29, "implements / mirrors margin added to C")

# SafeDor cooling robot (our own demo robot)
_c("ROBOT_V_CRUISE", 0.5, "m/s", "[est]", _SRC_R29, "own design speed")
_c("ROBOT_V_SLOW", 0.2, "m/s", "[est]", "unverified", "creep speed in SLOW")
_c("ROBOT_A_BRAKE", 1.0, "m/s^2", "[est]", _SRC_R29, "own design decel")
_c("ROBOT_MU", 0.6, "-", "[est]", "unverified", "rubber wheel on concrete / packed soil")
_c("ROBOT_ACTUATOR_DELAY", 0.05, "s", "[est]", "unverified", "relay drop-out + motor driver")
_c("ROBOT_LENGTH", 0.6, "m", "[est]", "unverified", "footprint length")
_c("ROBOT_WIDTH", 0.5, "m", "[est]", "unverified", "footprint width")
_c("ROBOT_MASS", 30.0, "kg", "[est]", "unverified", "for energy / momentum reporting")
_c("ROBOT_C_MARGIN", 0.3, "m", "[est]", _SRC_R29, "fan / hose margin added to C")

# construction machines (scenario construction_site, proxsim/site_construction.py)
_SRC_JCB = "https://cdn.shopify.com/s/files/1/0760/9257/1931/files/JCB_3CX_Spec_Sheet.pdf"
_SRC_HSE_SPEED = ("https://www.hse.gov.uk/workPLACETRANSPORT/factsheets/speed.htm (site limits "
                  "'10, 15 or 20 mph depending on vehicles')")
_SRC_GR250 = ("unverified (close to a 25 t rough-terrain crane, Tadano GR-250N 11.53 m via a search "
              "summary, sheet not opened: https://cranepedia.com/spec/rough-terrain-crane/tadano-gr-250n-5/)")
_SRC_PEND = "https://hyperphysics.gsu.edu/hbase/pend.html"
_SRC_BALL = "https://en.wikipedia.org/wiki/Wrecking_ball"
_c("BACKHOE_V_CRUISE", 2.0, "m/s", "[est]", _SRC_HSE_SPEED,
   "backhoe loader on site roads; JCB 3CX 1st gear 4.9-6.2 km/h, top 37-40 km/h (" + _SRC_JCB + ")")
_c("BACKHOE_V_SLOW", 0.8, "m/s", "[est]", "unverified", "creep speed in SLOW")
_c("BACKHOE_A_BRAKE", 2.5, "m/s^2", "[est]", "unverified",
   "tractor value reused (no backhoe decel found). MEASURE IT")
_c("BACKHOE_MU", 0.5, "-", "[est]", "unverified", "tyre-soil friction cap for braking (a <= mu g)")
_c("BACKHOE_ACTUATOR_DELAY", 0.2, "s", "[est]", "unverified", "valve / brake lag (tractor value)")
_c("BACKHOE_LENGTH", 5.62, "m", "[spec]", _SRC_JCB, "JCB 3CX travel length (footprint length)")
_c("BACKHOE_WIDTH", 2.35, "m", "[spec]", _SRC_JCB, "JCB 3CX rear frame width (footprint width)")
_c("BACKHOE_MASS", 8000.0, "kg", "[spec]", _SRC_JCB, "JCB 3CX 7,370-8,425 kg operating weight")
_c("BACKHOE_C_MARGIN", 1.0, "m", "[est]", "unverified",
   "mirrors / loader bucket margin added to C (the rear arm reach is NOT inside the footprint)")
_c("BACKHOE_TURN_RADIUS", 4.0, "m", "[est]", "unverified",
   "path corners of the backhoe are rounded with this radius")
_c("CRANE_V_CRUISE", 1.0, "m/s", "[est]", _SRC_HSE_SPEED,
   "crane creeps on site with a suspended load (own estimate)")
_c("CRANE_V_SLOW", 0.7, "m/s", "[est]", "unverified",
   "creep speed in SLOW (0.7 of a 1 m/s cruise: the crane is slow already; at 0.5 m/s it cannot cross the busy west yard in 60 s, site_construction --check)")
_c("CRANE_A_BRAKE", 1.5, "m/s^2", "[est]", "unverified", "soft braking with a suspended load")
_c("CRANE_MU", 0.5, "-", "[est]", "unverified", "tyre-soil friction cap for braking (a <= mu g)")
_c("CRANE_ACTUATOR_DELAY", 0.3, "s", "[est]", "unverified", "brake lag of a heavy carrier")
_c("CRANE_LENGTH", 11.5, "m", "[est]", _SRC_GR250, "carrier footprint length")
_c("CRANE_WIDTH", 2.6, "m", "[est]", _SRC_GR250, "carrier footprint width")
_c("CRANE_MASS", 26000.0, "kg", "[est]", _SRC_GR250, "carrier mass for momentum reporting")
_c("CRANE_C_MARGIN", 1.0, "m", "[est]", "unverified", "outriggers / mirrors margin added to C")
_c("CRANE_TURN_RADIUS", 7.0, "m", "[est]", "unverified",
   "path corners of the crane are rounded with this radius")
_c("CRANE_PENDULUM_L", 4.0, "m", "[est]", _SRC_PEND,
   "wrecking ball hanging length: period 2 pi sqrt(L/g) = 4.0 s")
_c("CRANE_PENDULUM_PIVOT_X", 6.5, "m", "[est]", "unverified",
   "boom tip ahead of the carrier centre (boom fixed: no slew, luff or hoist)")
_c("CRANE_BALL_MASS", 900.0, "kg", "[est]", _SRC_BALL,
   "steel ball r 0.30 m (= LOAD_RADIUS), inside the 450-5,400 kg range of wrecking balls; display only")
_c("DIG_CYCLE_S", 8.0, "s", "[est]", "unverified", "one backhoe dig cycle (lower, curl, raise, dump)")
_c("DIG_STABILISER_S", 1.0, "s", "[est]", "unverified",
   "stabilisers go down over the first and up over the last DIG_STABILISER_S of a dig dwell")

VEHICLE_CLASSES: dict[str, dict[str, float]] = {
    "tractor": dict(v_cruise=TRACTOR_V_CRUISE, v_slow=TRACTOR_V_SLOW, a_brake=TRACTOR_A_BRAKE,
                    mu=TRACTOR_MU, actuator_delay=TRACTOR_ACTUATOR_DELAY,
                    length=TRACTOR_LENGTH, width=TRACTOR_WIDTH, mass=TRACTOR_MASS,
                    c_margin=TRACTOR_C_MARGIN),
    "cooling_robot": dict(v_cruise=ROBOT_V_CRUISE, v_slow=ROBOT_V_SLOW, a_brake=ROBOT_A_BRAKE,
                          mu=ROBOT_MU, actuator_delay=ROBOT_ACTUATOR_DELAY,
                          length=ROBOT_LENGTH, width=ROBOT_WIDTH, mass=ROBOT_MASS,
                          c_margin=ROBOT_C_MARGIN),
    "backhoe_loader": dict(v_cruise=BACKHOE_V_CRUISE, v_slow=BACKHOE_V_SLOW,
                           a_brake=BACKHOE_A_BRAKE, mu=BACKHOE_MU,
                           actuator_delay=BACKHOE_ACTUATOR_DELAY, length=BACKHOE_LENGTH,
                           width=BACKHOE_WIDTH, mass=BACKHOE_MASS, c_margin=BACKHOE_C_MARGIN),
    "wrecking_crane": dict(v_cruise=CRANE_V_CRUISE, v_slow=CRANE_V_SLOW, a_brake=CRANE_A_BRAKE,
                           mu=CRANE_MU, actuator_delay=CRANE_ACTUATOR_DELAY,
                           length=CRANE_LENGTH, width=CRANE_WIDTH, mass=CRANE_MASS,
                           c_margin=CRANE_C_MARGIN),
}

# Machine tool pose per task (proxsim owns it; the 3D app only draws it). Values 0..1:
#   tool_a = hoe boom (0 transport / raised, 1 lowered into the pit)
#   tool_b = dipper + bucket curl (0 open, 1 curled)
#   tool_c = stabilisers (0 up, 1 down)
# "drive": constant pose. "dig": piecewise linear per DIG_CYCLE_S cycle, phase u in [0, 1):
# knots (u, value); tool_c ramps 0 -> 1 over the first DIG_STABILISER_S of the dwell and back over
# the last DIG_STABILISER_S. The dwell clock (and so the pose) is frozen while a safety STOP acts.
TASK_NAMES = ("drive", "dig")
TASK_TOOL: dict = {
    "drive": dict(a=0.0, b=0.15, c=0.0),
    "dig": dict(cycle_s=DIG_CYCLE_S, ramp_c_s=DIG_STABILISER_S,
                a=((0.0, 0.0), (0.30, 1.0), (0.55, 1.0), (0.80, 0.2), (1.0, 0.0)),
                b=((0.0, 0.0), (0.30, 0.0), (0.55, 1.0), (0.80, 1.0), (1.0, 0.0))),
}

# hanging / swinging load
_c("LOAD_RADIUS", 0.3, "m", "[est]", "unverified", "half-size of a hanging load (bale, bucket)")

# ------------------------------------------------------------------ separation monitoring (SSM)
# S_p = S_m + S_h + C + Z  (design follows the idea of ISO/TS 15066 SSM, adapted to vehicles)
_c("Z_SIGMA_K", 3.0, "-", "[est]", _SRC_R29, "Z = Z_SIGMA_K * sigma_r + NLOS margin")
_c("SIGMA_R_FLOOR", 0.05, "m", "[est]", "unverified", "floor on the filter sigma used in Z")
# The radio model holds a positive body-block bias U(nlos_bias_min, nlos_bias_max) while a link is
# NLOS; the tracker sees it as noise and its sigma shrinks, so the margin must cover the worst bias.
_c("Z_NLOS_UWB", _PR.PARAMS["uwb_twr.nlos_bias_max"].value, "m", "[est]", _SRC_BODY_NLOS,
   "= uwb_twr.nlos_bias_max: worst body-block positive bias of the radio model (DW3000 unverified)")
_c("Z_NLOS_FTM", _PR.PARAMS["wifi_ftm.nlos_bias_max"].value, "m", "[est]", "unverified",
   "= wifi_ftm.nlos_bias_max: worst body-block / multipath over-read of the radio model")
_c("Z_NLOS_BLE", 1.0, "m", "[est]", "unverified",
   "RSSI body loss (19-30 dB) multiplies the range by ~9-31: NO additive margin covers it. "
   "BLE RSSI is not a safety ranging method when the body can block the tag")
Z_NLOS_MARGIN_BY_TECH = {"uwb_twr": Z_NLOS_UWB, "wifi_ftm": Z_NLOS_FTM, "ble_rssi": Z_NLOS_BLE}

_c("SLOW_FACTOR", 1.5, "-", "[est]", _SRC_R29, "SLOW when r < SLOW_FACTOR * S_p")
_c("TTC_STOP", 1.5, "s", "[paper]", _SRC_TTC,
   "FHWA SSAM TTC threshold; STOP also when TTC < T_r + T_s")
_c("TTC_SLOW", 4.0, "s", "[paper]", "https://arxiv.org/pdf/2010.10262",
   "upper end of the 1.5-4 s TTC range in the literature")
_c("CLOSING_SPEED_FLOOR", 0.01, "m/s", "[est]", _SRC_R29, "TTC = gap / max(-rdot, floor)")
_c("HYST_DIST", 1.0, "m", "[est]", _SRC_SSM, "resume from STOP only when r > S_p + HYST_DIST ...")
_c("HYST_TIME", 2.0, "s", "[est]", _SRC_SSM, "... continuously for HYST_TIME")
_c("HYST_TIME_SLOW", 1.0, "s", "[est]", "unverified",
   "SLOW -> GO only after the GO conditions held this long (stops SLOW / GO chatter)")

# ------------------------------------------------------------------ fail-safe
_c("SOURCE_TIMEOUT_UWB", 0.5, "s", "[est]", _SRC_NAV2,
   "no fresh UWB range for 0.5 s (5 frames at 10 Hz) -> STOP (Nav2 default is 2.0 s)")
_c("SOURCE_TIMEOUT_FTM", 1.5, "s", "[est]", _SRC_NAV2, "3 frames at ~2 Hz")
_c("SOURCE_TIMEOUT_BLE", 1.5, "s", "[est]", _SRC_NAV2, "several adverts")
SOURCE_TIMEOUT_BY_TECH = {"uwb_twr": SOURCE_TIMEOUT_UWB, "wifi_ftm": SOURCE_TIMEOUT_FTM,
                          "ble_rssi": SOURCE_TIMEOUT_BLE}
_c("GO_TIMEOUT", 0.4, "s", "[est]", _SRC_HEARTBEAT,
   "actuator stops when no GO heartbeat for 0.4 s (research/29: 0.3-0.5 s)")
_c("GO_HEARTBEAT_PERIOD", 0.1, "s", "[est]", _SRC_R29, "GO sent every 100 ms")
_c("DETECT_SHADOW_K", 2.0, "-", "[est]", "unverified",
   "guaranteed detection range of a BLE tag = range where RSSI with the worst body loss and "
   "DETECT_SHADOW_K sigma of shadowing still reaches the sensitivity (UWB / FTM: max_range)")
_c("WATCH_RADIUS", 20.0, "m", "[est]", "unverified",
   "a worker lost while last seen inside max(WATCH_RADIUS, WATCH_SP_FACTOR * S_p) -> STOP")
_c("WATCH_SP_FACTOR", 2.0, "-", "[est]", "unverified", "see WATCH_RADIUS")
_c("LOST_EDGE_MARGIN", 1.0, "m", "[est]", "unverified",
   "a worker last ranged within this of the guaranteed detection range, not closing faster than "
   "LOST_EDGE_RDOT, and then not heard has stepped out of coverage (range noise and NLOS bias at "
   "the edge); only when that range is >= SLOW_FACTOR * S_p, so they are heard again before "
   "they matter (16-armband construction site)")
_c("LOST_EDGE_RDOT", 1.0, "m/s", "[est]", "unverified",
   "range-rate noise of a one-receiver NLOS track at the coverage edge (0.7 m/s seen in "
   "site_construction); below walking speed 1.3 m/s, so a worker walking in still fails safe; "
   "see LOST_EDGE_MARGIN")
_c("LOST_EDGE_NET_AGE", 1.0, "s", "[est]", "unverified",
   "the coverage-edge rule (LOST_EDGE_MARGIN) holds only while the tag is alive on the network: "
   "some anchor or other machine receiver heard it within this (anchors range at 2 Hz on the "
   "site); a tag nobody hears may be dead and falls back to the reachable-bound rule")
_c("LOST_EDGE_GRACE", 2.0, "s", "[est]", "unverified",
   "without network evidence (no anchors heard the tag, or no network data) the coverage-edge "
   "rule holds only this long; then the reachable-bound rule applies")
# Beyond the watch radius a lost worker is bounded by its reachable set: last range minus
# (vehicle speed + worker v_h) x time since the last range; STOP when that bound enters
# SLOW_FACTOR * S_p. A rostered worker never heard is assumed at the guaranteed detection range.

_c("REL_SIGMA_MAX_2D", 1.0, "m", "[est]", "unverified",
   "2D check only when the vehicle-frame position 1-sigma (largest axis) is below this; a poorer "
   "fix gives no 2D test (the range-only S_p test covers every direction)")

# ------------------------------------------------------------------ prediction
_c("SWEEP_DT", 0.1, "s", "[est]", _SRC_NAV2, "time step of the swept footprint (Nav2 uses 0.1 s)")

# ------------------------------------------------------------------ simulation, metrics, scenarios
_SRC_SPEC = "proximity-sim/SPEC.md (own design spec)"
_c("SIM_DT", 0.05, "s", "[spec]", _SRC_SPEC, "main loop tick")
_c("VIZ_HZ", 10.0, "Hz", "[spec]", _SRC_SPEC, "HTML replay frame rate (downsampled from the sim)")
_c("NUISANCE_CLEAR", 2.0, "m", "[spec]", _SRC_SPEC,
   "a STOP is a nuisance stop when the no-stop counterfactual clearance stays above this")
_c("NUISANCE_HORIZON", 8.0, "s", "[est]", "unverified",
   "look-ahead of the no-stop counterfactual (vehicle keeps its pre-stop speed on its path)")
_c("V_STOPPED", 0.05, "m/s", "[est]", "unverified", "vehicle counted as standing still below this")
_c("FALL_DETECT_DELAY", 1.0, "s", "[est]", "unverified",
   "armband IMU fall detection latency (fall event after the body hits the ground)")
_c("WALK_SPEED", 1.3, "m/s", "[est]", "unverified",
   "typical adult walking speed used to script workers (literature ~1.2-1.4 m/s, not re-read)")
_c("SPRINT_SPEED", 3.5, "m/s", "[est]", "unverified", "panic run speed of an impaired worker")
_c("MC_DEFAULT", 10, "-", "[est]", "unverified", "default Monte Carlo seeds per tech in tech_compare")
_c("PENDULUM_L", 2.5, "m", "[spec]", _SRC_SPEC, "scenario pendulum_load: hanging load length")
_c("PENDULUM_PIVOT_X", 2.5, "m", "[est]", "unverified",
   "pivot of the hanging load ahead of the tractor centre (front loader boom tip)")
_c("PENDULUM_A_BRAKE", 6.0, "m/s^2", "[est]", "unverified",
   "brake capability in pendulum_load, so the friction cap mu g (~4.9) binds and a* < a_max shows")
_c("TRACTOR_RX_INSET", 0.1, "m", "[est]", "unverified",
   "receivers mounted this far inside the footprint corners (front left / right) + rear centre")
_c("TRACTOR_TURN_RADIUS", 4.0, "m", "[est]", "unverified",
   "min turning radius of a small tractor: path corners are rounded with this radius")
_c("TURN_STEP_DEG", 10.0, "deg", "[est]", "unverified",
   "a rounded corner is drawn as straight steps of at most this heading change")
_c("JOS3_COOL_GAP_MIN", 10.0, "min", "[est]", "unverified",
   "jos3_shift: 'after cooling' sample at least this long after the peak sample")
_c("JOS3_COOL_DROP_M", 0.3, "m", "[est]", "unverified",
   "jos3_shift: 'after cooling' needs S_p this much below the peak, else the row is skipped")
_c("JOS3_APPEAR_FACTOR", 1.1, "-", "[est]", "unverified",
   "jos3_shift crossings: worker steps out of the shed at this x the largest S_p of the shift, so "
   "every sampled minute starts outside its own ring and the ring size decides when it stops")
_c("JOS3_FALL_LEAD_S", 5.0, "s", "[est]", "unverified",
   "jos3_shift: the extra crossing at an armband fall starts this long before the fall event")

DEFAULT_TECH = "uwb_twr"


# ------------------------------------------------------------------ helpers
def vehicle_class_of(spec_or_id: Any) -> str:
    """Class of a VehicleSpec: its `kind` when that is a VEHICLE_CLASSES key, else guessed from
    the id: 'robot' in the id -> cooling_robot, else tractor."""
    kind = getattr(spec_or_id, "kind", None)
    if kind is not None and kind in VEHICLE_CLASSES:
        return kind
    vid = getattr(spec_or_id, "id", spec_or_id)
    return "cooling_robot" if "robot" in str(vid).lower() else "tractor"


def vehicle_spec_for(kind: str, id: str, path: list, **overrides: Any):
    """Build a types.VehicleSpec from a class preset; keyword overrides win."""
    from .types import VehicleSpec
    c = VEHICLE_CLASSES[kind]
    kw = dict(v_cruise=c["v_cruise"], v_slow=c["v_slow"], a_brake=c["a_brake"],
              length=c["length"], width=c["width"], mass=c["mass"],
              receivers=[(c["length"] / 2.0, 0.0)])
    kw.update(overrides)
    return VehicleSpec(id=id, path=path, **kw)


def _coerce_row(name: str, row: Any) -> Optional[Const]:
    if isinstance(row, Const):
        return row
    if hasattr(row, "tag") and hasattr(row, "value"):
        return Const(name, row.value, getattr(row, "unit", ""), row.tag,
                     getattr(row, "source", "unverified"), getattr(row, "note", ""))
    if isinstance(row, dict) and "tag" in row:
        return Const(name, row.get("value"), row.get("unit", ""), row["tag"],
                     row.get("source", "unverified"), row.get("note", ""))
    if isinstance(row, (tuple, list)) and len(row) >= 4:
        return Const(name, row[0], row[1], row[2], row[3], row[4] if len(row) > 4 else "")
    return None


_EXTRA_MODULES = ("params_radio", "params_health")


_EXTRA_TABLE_ATTRS = ("TABLE", "PARAMS")   # dicts of tagged rows in the extra modules


def _extra_module(short: str):
    pkg = __name__.rsplit(".", 1)[0]
    return sys.modules.get(f"{pkg}.{short}")


def _extra_rows():
    """(module short name, row name, raw row) for every tagged row in the extra modules."""
    for short in _EXTRA_MODULES:
        mod = _extra_module(short)
        if mod is None:
            continue
        for attr in _EXTRA_TABLE_ATTRS:
            tab = getattr(mod, attr, None)
            if isinstance(tab, dict) and tab is not TABLE:
                for k, v in tab.items():
                    yield short, k, v


class _Params:
    """Read-only live view on params.py (+ params_radio / params_health names)."""

    def __getattr__(self, name: str) -> Any:
        if name.startswith("_"):
            raise AttributeError(name)
        g = globals()
        if name in g:
            return g[name]
        for short in _EXTRA_MODULES:
            mod = _extra_module(short)
            if mod is not None and hasattr(mod, name):
                return getattr(mod, name)
        for _short, k, row in _extra_rows():   # dotted names, e.g. P["uwb_twr.sigma_los"]
            if k == name:
                r = _coerce_row(k, row)
                if r is not None:
                    return r.value
        raise AttributeError(f"proxsim.params has no constant {name!r}")

    def __getitem__(self, name: str) -> Any:
        try:
            return getattr(self, name)
        except AttributeError as e:
            raise KeyError(name) from e

    def __contains__(self, name: str) -> bool:
        try:
            getattr(self, name)
            return True
        except AttributeError:
            return False

    def get(self, name: str, default: Any = None) -> Any:
        try:
            return getattr(self, name)
        except AttributeError:
            return default

    def meta(self, name: str) -> Const:
        if name in TABLE:
            return TABLE[name]
        for _short, k, row in _extra_rows():
            if k == name:
                r = _coerce_row(k, row)
                if r is not None:
                    return r
        for short in _EXTRA_MODULES:
            mod = _extra_module(short)
            if mod is not None and hasattr(mod, name):
                return Const(name, getattr(mod, name), "", "[est]", f"see {short}.py (no row)")
        raise KeyError(name)

    def table(self) -> list[Const]:
        rows = dict(TABLE)
        for _short, k, v in _extra_rows():
            r = _coerce_row(k, v)
            if r is not None and k not in rows:
                rows[k] = r
        return list(rows.values())

    def as_markdown(self) -> str:
        lines = ["| name | value | unit | tag | source | note |", "|---|---|---|---|---|---|"]
        for r in self.table():
            v = f"{r.value:.4g}" if isinstance(r.value, float) else str(r.value)
            lines.append(f"| `{r.name}` | {v} | {r.unit} | {r.tag} | {r.source} | {r.note} |")
        return "\n".join(lines)

    def __repr__(self) -> str:
        return f"<proxsim params: {len(self.table())} tagged constants>"


P = _Params()

# ------------------------------------------------------------------ other builders' tables (END)
_OWN_TABLE, _OWN_P = TABLE, P
_OWN_VALUES = {k: globals()[k] for k in TABLE}
try:
    from .params_radio import *  # noqa: F401,F403
except ImportError:
    pass
try:
    from .params_health import *  # noqa: F401,F403
except ImportError:
    pass
# A star-import may have rebound TABLE / P / our own names: keep ours, merge their rows.
_their_table = globals().get("TABLE")
TABLE, P = _OWN_TABLE, _OWN_P
if isinstance(_their_table, dict) and _their_table is not _OWN_TABLE:
    for _k, _v in _their_table.items():
        _row = _coerce_row(_k, _v)
        if _row is not None and _k not in TABLE:
            TABLE[_k] = _row
NAME_COLLISIONS = [k for k, v in _OWN_VALUES.items() if globals().get(k) is not v]
for _k in NAME_COLLISIONS:
    globals()[_k] = _OWN_VALUES[_k]

# ------------------------------------------------------------------ single access point
# Other modules import constants from here only. Re-export the radio / health helpers so that
# `from proxsim.params import ...` covers every table.
try:
    from . import params_radio as RADIO            # noqa: E402
    radio_value = RADIO.v                          # radio_value("uwb_twr.sigma_los")
    radio_tech = RADIO.tech_params                 # radio_tech("uwb_twr") -> {short: value}
    radio_group = RADIO.group                      # radio_group("world") -> {short: value}
except ImportError:                                # pragma: no cover
    RADIO = None
try:
    from . import params_health as HEALTH          # noqa: E402
    H = HEALTH.H                                   # flat {key: value} health table
    HEALTH_TABLE = HEALTH.HEALTH_TABLE
except ImportError:                                # pragma: no cover
    HEALTH = None
