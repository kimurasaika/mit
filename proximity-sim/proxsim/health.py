"""HealthState -> HumanEnvelope: how far and how unpredictably a worker may move.

Idea: a worker in poor health (heat strain), with low alertness, just after a fall,
or whose health we cannot see (band removed / stale data) is less predictable.
They may stagger, fall, freeze, dart or run in panic, and react late to the arm
vibration. So the protective radius used by the machine grows.

Mapping (all numbers in params_health.HEALTH_TABLE, with tags and sources):

  heat severity  s_heat  = max(s_risk, s_psi, s_core, s_hr, S_UNKNOWN if unknown)
                           (risk, PSI, core and HR measure the same strain -> max, no double count)
  alert severity s_alert = 0 at alertness >= ALERT_OK .. 1 at <= ALERT_LOW (None = 0)

  v_h          = V_H_BASE + (V_H_IMPAIRED_MAX - V_H_BASE) * s_heat
  a_h          = min(A_H_DART_MAX, A_H_BASE + (A_H_DART_MAX - A_H_BASE) * s_heat + A_H_HEAVY_ADD * heavy)
  t_react_h    = T_REACT_BASE + DT_REACT_HEAT_MAX * s_heat + DT_REACT_ALERT_MAX * s_alert
                 (floor T_REACT_UNRESPONSIVE when unresponsive)
  q_scale      = (1 + (Q_HEAT-1) s_heat) * (1 + (Q_ALERT-1) s_alert) * (Q_SCALE_HEAVY if heavy)
                 (floor Q_SCALE_FALL when fallen)
  extra_margin = max(STAGGER_MARGIN_MAX * s_heat + DROWSY_MARGIN_MAX * s_alert,  collapse_reach)
                 collapse_reach = FALL_REACH if fallen, else a ramp 0 -> FALL_REACH for
                 s_heat in [COLLAPSE_S_ON, 1]. Fall reach is counted ONCE (max, not sum).
  can_self_evade = not (fallen or alertness <= ALERT_UNRESPONSIVE or core_upper >= 40.5 C (s_core >= 1))
  tag_on_body    = state != 'removed'. A removed band still ranges, but from where it lies, not
                   from the worker: safety.py then treats the worker's position as UNKNOWN and holds
                   the machines (fail-safe STOP). The larger envelope alone would not protect them.

Monotone by construction: every severity is a non-decreasing function of its field
in the "worse" direction, and every output is a non-decreasing function of the
severities. So a WORSE state never gives a smaller envelope (tests/test_health.py
checks this on a grid).

Fallen worker: a lying body moves slowly, but we do NOT lower v_h. Lowering it would
make S_p smaller than for the same worker standing (breaks the monotone rule), and a
confused worker may get up and lurch within the 30 s fall hold. The fall shows up as
body-height reach in extra_margin and can_self_evade = False (safety.py must STOP).

The worker's reaction time t_react_h does NOT enter the machine's S_p. S_p already
assumes the worker keeps moving toward the machine at v_h for the whole machine
reaction + stop time. t_react_h only decides whether the worker can step out of the
way by themselves (see can_evade_in_time()).

k_total = S_p(env) / S_p(healthy) for the reference vehicle (params REF_*), with
S_p = v T_r + v^2/(2a) + v_h (T_r + v/a) + C + Z + extra_margin. For the health badge only: the
ratio for a real machine differs (its own T_r, a, C, Z); run_scenarios.py reports that one
(SafetyController.protective_distance(env) / protective_distance(healthy)).

Not validated. Not safety-certified. The design follows the idea of ISO/TS 15066 SSM.
"""
from __future__ import annotations

import math
from typing import Any, Optional

import numpy as np

from .params_health import H
from .types import HealthState, HumanEnvelope

_ACT_HEAVY = "heavy"
_UNKNOWN_STATES = ("removed", "worn")   # 'worn' = just put on, not enough data yet
_REMOVED = "removed"                     # band off the arm: the tag no longer marks the worker


# ---------------------------------------------------------------- params access
def _p(P: Any, key: str):
    """Value of `key`: from P if P has it (dict-like or attribute), else params_health.H."""
    if P is not None:
        try:
            return P[key]
        except (KeyError, TypeError, IndexError):
            pass
        val = getattr(P, key, None)
        if val is not None:
            return val
    return H[key]


def _interp(x: float, anchors) -> float:
    xs, ys = anchors
    return float(np.interp(float(x), xs, ys))


def _clip01(x: float) -> float:
    return 0.0 if x < 0.0 else (1.0 if x > 1.0 else x)


# ---------------------------------------------------------------- severities
def core_upper(h: HealthState, P: Any = None) -> Optional[float]:
    """Core estimate + 1 sigma (floor CORE_SIGMA_FLOOR), like the armband risk rule."""
    if h.core is None:
        return None
    sig = math.sqrt(h.core_var) if (h.core_var is not None and h.core_var > 0) else 0.0
    return float(h.core) + max(sig, float(_p(P, "CORE_SIGMA_FLOOR")))


def is_unknown(h: HealthState, P: Any = None) -> bool:
    """True when we cannot trust the health picture -> conservative floor."""
    return (h.risk == "unknown" or h.state in _UNKNOWN_STATES
            or h.stale_s > float(_p(P, "STALE_MAX_S")))


def severities(h: HealthState, P: Any = None) -> dict:
    """All intermediate severities (0..1) and flags. Useful for badges and debugging."""
    risk_map = dict(_p(P, "RISK_SEVERITY"))
    s_risk = float(risk_map.get(h.risk, 0.0))           # 'unknown' handled by the floor
    s_psi = _interp(h.psi, _p(P, "PSI_ANCHORS")) if h.psi is not None else 0.0
    cu = core_upper(h, P)
    s_core = _interp(cu, _p(P, "CORE_ANCHORS")) if cu is not None else 0.0
    s_hr = _interp(h.hr, _p(P, "HR_ANCHORS")) if (h.hr_ok and h.hr is not None) else 0.0
    unknown = is_unknown(h, P)
    s_unknown = float(_p(P, "S_UNKNOWN")) if unknown else 0.0
    s_heat = max(s_risk, s_psi, s_core, s_hr, s_unknown)

    a_ok, a_low = float(_p(P, "ALERT_OK")), float(_p(P, "ALERT_LOW"))
    if h.alertness is None:
        s_alert = 0.0
    else:
        s_alert = _clip01((a_ok - float(h.alertness)) / (a_ok - a_low))

    heavy = h.act_lvl == _ACT_HEAVY
    alert_unresp = h.alertness is not None and float(h.alertness) <= float(_p(P, "ALERT_UNRESPONSIVE"))
    heat_stroke = s_core >= 1.0
    unresponsive = bool(h.fall or alert_unresp or heat_stroke)
    return dict(s_risk=s_risk, s_psi=s_psi, s_core=s_core, s_hr=s_hr, s_unknown=s_unknown,
                s_heat=s_heat, s_alert=s_alert, core_upper=cu, unknown=unknown, heavy=heavy,
                fall=bool(h.fall), alert_unresponsive=alert_unresp, heat_stroke=heat_stroke,
                unresponsive=unresponsive)


# ---------------------------------------------------------------- S_p for k_total
def sp_reference(env: HumanEnvelope, P: Any = None, v: Optional[float] = None,
                 a: Optional[float] = None, T_r: Optional[float] = None,
                 C: Optional[float] = None, Z: Optional[float] = None) -> float:
    """S_p = v T_r + v^2/(2a) + v_h (T_r + v/a) + C + Z + extra_margin (reference vehicle by default)."""
    v = float(_p(P, "REF_V") if v is None else v)
    a = float(_p(P, "REF_A") if a is None else a)
    T_r = float(_p(P, "REF_TR") if T_r is None else T_r)
    C = float(_p(P, "REF_C") if C is None else C)
    Z = float(_p(P, "REF_Z") if Z is None else Z)
    return v * T_r + v * v / (2.0 * a) + env.v_h * (T_r + v / a) + C + Z + env.extra_margin


def healthy_envelope(P: Any = None) -> HumanEnvelope:
    """Baseline envelope of a healthy, alert, working worker (k_total = 1)."""
    return HumanEnvelope(v_h=float(_p(P, "V_H_BASE")), a_h=float(_p(P, "A_H_BASE")),
                         t_react_h=float(_p(P, "T_REACT_BASE")), q_scale=1.0, extra_margin=0.0,
                         can_self_evade=True, k_total=1.0, reasons=["healthy baseline"])


# ---------------------------------------------------------------- main API
def envelope(h: HealthState, P: Any = None, *, height: Optional[float] = None) -> HumanEnvelope:
    """Map a HealthState to a HumanEnvelope. `height` (m) overrides FALL_REACH (body height)."""
    s = severities(h, P)
    s_heat, s_alert, heavy = s["s_heat"], s["s_alert"], s["heavy"]
    reach = float(_p(P, "FALL_REACH") if height is None else height)

    v0, vmax = float(_p(P, "V_H_BASE")), float(_p(P, "V_H_IMPAIRED_MAX"))
    v_h = v0 + (vmax - v0) * s_heat

    a0, amax = float(_p(P, "A_H_BASE")), float(_p(P, "A_H_DART_MAX"))
    a_h = min(amax, a0 + (amax - a0) * s_heat + (float(_p(P, "A_H_HEAVY_ADD")) if heavy else 0.0))

    t_react = (float(_p(P, "T_REACT_BASE")) + float(_p(P, "DT_REACT_HEAT_MAX")) * s_heat
               + float(_p(P, "DT_REACT_ALERT_MAX")) * s_alert)
    if s["unresponsive"]:
        t_react = max(t_react, float(_p(P, "T_REACT_UNRESPONSIVE")))

    q = (1.0 + (float(_p(P, "Q_SCALE_HEAT_MAX")) - 1.0) * s_heat) \
        * (1.0 + (float(_p(P, "Q_SCALE_ALERT_MAX")) - 1.0) * s_alert)
    if heavy:
        q *= float(_p(P, "Q_SCALE_HEAVY"))
    if s["fall"]:
        q = max(q, float(_p(P, "Q_SCALE_FALL")))

    stagger = float(_p(P, "STAGGER_MARGIN_MAX")) * s_heat + float(_p(P, "DROWSY_MARGIN_MAX")) * s_alert
    s_on = float(_p(P, "COLLAPSE_S_ON"))
    collapse = reach * _clip01((s_heat - s_on) / (1.0 - s_on)) if s_on < 1.0 else 0.0
    if s["fall"]:
        collapse = reach
    extra = max(stagger, collapse)

    env = HumanEnvelope(v_h=v_h, a_h=a_h, t_react_h=t_react, q_scale=q, extra_margin=extra,
                        can_self_evade=not s["unresponsive"], k_total=1.0, reasons=_reasons(h, s, P),
                        tag_on_body=h.state != _REMOVED)
    env.k_total = sp_reference(env, P) / sp_reference(healthy_envelope(P), P)
    return env


def can_evade_in_time(env: HumanEnvelope, ttc: float, clear_m: float = 1.0, P: Any = None) -> bool:
    """Can the worker step `clear_m` out of the path before the time to collision `ttc`?

    This is where t_react_h matters: react, then walk out at EVADE_SPEED.
    Never True when env.can_self_evade is False.
    """
    if not env.can_self_evade:
        return False
    return env.t_react_h + clear_m / float(_p(P, "EVADE_SPEED")) < ttc


def _reasons(h: HealthState, s: dict, P: Any) -> list[str]:
    r: list[str] = []
    if h.state == _REMOVED:
        r.append("band removed: the tag is not on the worker, position unknown (machines hold)")
    if s["unknown"]:
        why = []
        if h.risk == "unknown":
            why.append("risk unknown")
        if h.state in _UNKNOWN_STATES:
            why.append(f"band {h.state}")
        if h.stale_s > float(_p(P, "STALE_MAX_S")):
            why.append(f"health stale {h.stale_s:.0f} s")
        r.append("health unknown (" + ", ".join(why) + "): conservative floor")
    if s["s_risk"] > 0:
        r.append(f"armband risk {h.risk}")
    if s["s_psi"] > 0:
        r.append(f"PSI {h.psi:.1f}")
    if s["s_core"] > 0:
        r.append(f"core upper {s['core_upper']:.2f} C")
    if s["s_hr"] > 0:
        r.append(f"HR {h.hr:.0f} bpm")
    if s["s_alert"] > 0:
        r.append(f"alertness {h.alertness:.2f} (hypothetical input)")
    if s["heavy"]:
        r.append("heavy activity")
    if s["fall"]:
        r.append("fallen: body-height reach, cannot self-evade (v_h not lowered: may get up confused)")
    if s["alert_unresponsive"]:
        r.append("unresponsive (alertness)")
    if s["heat_stroke"]:
        r.append("core >= heat-stroke level: CNS signs likely, cannot self-evade")
    if s["s_heat"] > 0:
        r.append(f"heat severity {s['s_heat']:.2f}")
    if not r:
        r.append("healthy baseline")
    return r
