"""Constants for health.py (HealthState -> HumanEnvelope) and jos3_bridge.py.

Every value is one row of HEALTH_TABLE with a tag:
  [std]   a standard (only public summaries were read; standards are paywalled)
  [paper] a paper / position statement
  [spec]  our own design spec or the armband data contract (armband-system/docs)
  [est]   our own estimate (no source, or a source used only as context)
and a source URL, or 'unverified' when no primary page was read.

The design follows the idea of ISO/TS 15066 speed and separation monitoring (SSM).
It is NOT a compliance claim. Not validated. Not safety-certified.
Web research for this table: 2026-12-15.

`H` is the flat {key: value} view used by the code. Any key can be overridden by
passing a dict-like or attribute object as `P` to `health.envelope(h, P)`.
"""
from __future__ import annotations

TAGS = ("[std]", "[paper]", "[spec]", "[est]")

# Sources used more than once.
_ISO13855 = (
    "ISO 13855 K = 1600 mm/s walking / 2000 mm/s upper limbs (Pilz summary) "
    "https://www.pilz.com/en-IE/support/law-standards-norms/iso-standards/efficiency-guards/en-iso-13855 ; "
    "used as human speed in TUM SSM reachability, https://arxiv.org/html/2412.10180v2"
)
_MORAN = (
    "Moran, Shitzer, Pandolf 1998, Am J Physiol 275:R129-R134, doi:10.1152/ajpregu.1998.275.1.R129 "
    "(PSI 0-10; bands 0-2 none/little, 3-4 low, 5-6 moderate, 7-8 high, 9-10 very high, as quoted in "
    "armband-system/docs/ALGORITHMS.md s.5; band table itself not read: unverified); "
    "Buller 2008 'at risk' cutoff PSI 7.5 (search summary)"
)
_NATA = (
    "Casa et al. 2015, NATA position statement: exertional heat illnesses, J Athl Train 50(9):986-1000, "
    "https://pmc.ncbi.nlm.nih.gov/articles/PMC4639891 (EHS = CNS dysfunction + core > 40.5 C; signs incl. "
    "disorientation, confusion, loss of balance, staggering, irrational behaviour, hysteria, collapse)"
)
_NIOSH = (
    "ACGIH TLV core limits 38.0 C (unacclimatized) / 38.5 C (acclimatized) as reproduced in NIOSH Pub. "
    "2016-106, https://www.cdc.gov/niosh/docs/2016-106/ (via armband-system/docs/ALGORITHMS.md s.8)"
)
_PIIL = (
    "Piil et al. 2017, Performance in complex motor tasks deteriorates in hyperthermic humans, "
    "Temperature 4(4):420-428, https://pmc.ncbi.nlm.nih.gov/articles/PMC5800368 (core ~39.5 C: complex "
    "and combined tasks impaired, simple tasks little changed)"
)
_SCHMIT = (
    "Schmit et al. 2017, Cognitive functioning and heat strain (review), "
    "https://www.springermedizin.de/cognitive-functioning-and-heat-strain-performance-responses-and-/12118552 "
    "(core ~38.5 C proposed as a 'threshold', inverted-U; other studies at 38.5 C found no impairment, "
    "https://pmc.ncbi.nlm.nih.gov/articles/PMC7797274): evidence mixed"
)
_HANCOCK = (
    "Hancock & Vasmatzidis 2003, Int J Hyperthermia 19(3):355-372, https://pubmed.ncbi.nlm.nih.gov/12745975/ "
    "(heat effect on cognition tracks deep body temperature; depends on task type; abstract only, "
    "no numeric threshold read)"
)
_GREEN = (
    "Green 2000, How long does it take to stop?, Transportation Human Factors 2(3):195-216, "
    "https://doi.org/10.1207/STHF0203_1 (brake reaction ~0.75 s expected, ~1.25 s unexpected but common "
    "signal, ~1.5 s surprise; drivers, read via search summary)"
)
_PVT = (
    "Lim & Dinges 2008, Sleep deprivation and vigilant attention, "
    "https://www.med.upenn.edu/uep/assets/user-content/documents/LimDinges2008VigilantAttention.pdf ; "
    "Basner & Dinges 2011, https://pmc.ncbi.nlm.nih.gov/articles/PMC3079937 (sleep loss: slower responses, "
    "lapses = RT >= 500 ms); Dawson & Reid 1997, https://www.nature.com/articles/40775 (17 h awake ~ BAC 0.05 %)"
)
_SWAY = (
    "NATA 2015 signs 'loss of balance, staggering' (https://pmc.ncbi.nlm.nih.gov/articles/PMC4639891); "
    "heat + workload worsen balance in workers, https://www.ncbi.nlm.nih.gov/pmc/articles/PMC4580810/ ; "
    "one field study of harvesters found no effect, https://pmc.ncbi.nlm.nih.gov/articles/PMC5912891 "
    "(no source gives a stagger distance in metres)"
)
_FALL_TIME = (
    "fall from standing reaches the ground in ~0.7 s (Hsiao & Robinovitch, as cited in "
    "https://www.frontiersin.org/articles/10.3389/fneur.2018.00986/full)"
)

# fmt: off
HEALTH_TABLE: list[dict] = [
    # ------------------------------------------------------------ speeds
    dict(key="V_H_BASE", condition="healthy, any activity", effect="v_h worst-case approach speed",
         value=1.6, unit="m/s", tag="[std]", source=_ISO13855),
    dict(key="V_H_CONSERVATIVE", condition="context only (not used in code)",
         effect="ISO 13855 upper-limb speed; also the usual walk-to-run transition ~2.0 m/s",
         value=2.0, unit="m/s", tag="[std]",
         source=_ISO13855 + " ; walk-run transition: https://www.wikipedia.org/wiki/Transition_from_walking_to_running , "
                "https://arxiv.org/html/2501.00720v1"),
    dict(key="V_H_IMPAIRED_MAX", condition="heat severity s_heat = 1 (very high strain / near heat stroke)",
         effect="v_h grows linearly to this: confused dart or panic run (a 3.5 m/s sprint, as in "
                "scenario panic_run, is OUTSIDE this envelope: there the TTC rule has to catch it)",
         value=3.0, unit="m/s", tag="[est]",
         source="unverified: a forensic summary gives running 1.5-4.0 m/s for pedestrians (search result, "
                "primary page not read); disoriented / irrational behaviour and hysteria are EHS signs: " + _NATA),
    # ------------------------------------------------------------ acceleration
    dict(key="A_H_BASE", condition="healthy", effect="a_h worst-case start-up accel (reachable disc growth)",
         value=2.0, unit="m/s^2", tag="[est]", source="unverified (no source found for adult start-up accel)"),
    dict(key="A_H_DART_MAX", condition="s_heat = 1, or cap for heat + heavy activity",
         effect="a_h grows linearly to this (sudden dart); also the cap", value=4.0, unit="m/s^2",
         tag="[est]", source="unverified"),
    dict(key="A_H_HEAVY_ADD", condition="act_lvl == heavy", effect="a_h + this (body already moving hard)",
         value=0.5, unit="m/s^2", tag="[est]", source="unverified"),
    # ------------------------------------------------------------ reaction to the arm vibration
    dict(key="T_REACT_BASE", condition="healthy", effect="t_react_h: vibration -> worker starts to move away",
         value=1.25, unit="s", tag="[paper]",
         source=_GREEN + " ; transfer from drivers to walking workers is our estimate"),
    dict(key="T_REACT_TOUCH_SIMPLE", condition="context only (not used in code)",
         effect="lab simple RT to touch / vibrotactile, best case", value=0.2, unit="s", tag="[paper]",
         source="RT to touch ~155 ms, https://pmc.ncbi.nlm.nih.gov/articles/PMC6069424 ; vibrotactile ~195 ms, "
                "https://pmc.ncbi.nlm.nih.gov/articles/PMC10977079 ; tactile collision warnings beat visual "
                "(Scott & Gray 2008, Human Factors 50:264-275, numbers not read)"),
    dict(key="DT_REACT_HEAT_MAX", condition="s_heat = 1", effect="t_react_h + this (linear in s_heat)",
         value=0.5, unit="s", tag="[est]",
         source="direction from " + _PIIL + " ; " + _HANCOCK + " ; size unverified (simple RT may not slow)"),
    dict(key="DT_REACT_ALERT_MAX", condition="alertness = 0 (hypothetical input)",
         effect="t_react_h + this (linear in s_alert)", value=1.0, unit="s", tag="[est]",
         source="direction from " + _PVT + " ; size unverified"),
    dict(key="T_REACT_UNRESPONSIVE", condition="fallen, alertness <= ALERT_UNRESPONSIVE, or core_upper >= 40.5 C",
         effect="t_react_h floor (finite stand-in for 'will not react'), can_self_evade = False",
         value=10.0, unit="s", tag="[est]", source="unverified"),
    # ------------------------------------------------------------ tracker process noise
    dict(key="Q_SCALE_HEAT_MAX", condition="s_heat = 1", effect="q_scale factor grows linearly 1 -> this",
         value=3.0, unit="-", tag="[est]", source="unverified (less predictable motion: stagger, dart, stop)"),
    dict(key="Q_SCALE_ALERT_MAX", condition="alertness = 0", effect="q_scale factor grows linearly 1 -> this",
         value=2.0, unit="-", tag="[est]", source="unverified"),
    dict(key="Q_SCALE_HEAVY", condition="act_lvl == heavy", effect="q_scale x this", value=1.25, unit="-",
         tag="[est]", source="unverified"),
    dict(key="Q_SCALE_FALL", condition="fall event in the last fall_hold_s", effect="q_scale floor",
         value=2.0, unit="-", tag="[est]", source="unverified (getting up / rolling; tag near the ground)"),
    # ------------------------------------------------------------ margins
    dict(key="STAGGER_MARGIN_MAX", condition="s_heat = 1", effect="extra_margin grows linearly 0 -> this",
         value=0.5, unit="m", tag="[est]", source=_SWAY),
    dict(key="DROWSY_MARGIN_MAX", condition="alertness = 0", effect="extra_margin grows linearly 0 -> this",
         value=0.3, unit="m", tag="[est]", source="unverified"),
    dict(key="FALL_REACH", condition="fallen, or collapse ramp near heat stroke",
         effect="extra_margin floor = body height (whole body may lie on the ground beyond the arm tag)",
         value=1.70, unit="m", tag="[est]",
         source="height of the JOS-3 reference person (armband-system/docs/SIMULATOR.md); " + _FALL_TIME
                + " = faster than any machine stop, so treated as instant reach"),
    dict(key="COLLAPSE_S_ON", condition="s_heat above this", effect="collapse reach ramps 0 -> FALL_REACH "
         "between this and s_heat = 1", value=0.85, unit="-", tag="[est]",
         source="s_heat 0.85 = PSI 9 / core 39.5 C; collapse is an EHS sign: " + _NATA),
    # ------------------------------------------------------------ heat severity anchors (piecewise linear)
    dict(key="PSI_ANCHORS", condition="psi (armband, Moran PSI)", effect="s_psi = interp(psi, x, y)",
         value=((0.0, 2.0, 3.0, 5.0, 7.0, 9.0, 10.0), (0.0, 0.0, 0.1, 0.35, 0.6, 0.85, 1.0)),
         unit="psi -> s", tag="[paper]", source=_MORAN + " ; the s values per band are [est]"),
    dict(key="CORE_ANCHORS", condition="core_upper = core + max(sqrt(core_var), CORE_SIGMA_FLOOR)",
         effect="s_core = interp(core_upper, x, y)",
         value=((37.5, 38.0, 38.5, 39.0, 39.5, 40.5), (0.0, 0.25, 0.5, 0.7, 0.85, 1.0)),
         unit="C -> s", tag="[paper]",
         source=_NIOSH + " ; " + _SCHMIT + " ; " + _PIIL + " ; " + _NATA + " ; the s values are [est]"),
    dict(key="CORE_SIGMA_FLOOR", condition="core_var missing or tiny", effect="min 1-sigma added to core",
         value=0.1, unit="C", tag="[spec]",
         source="same rule as the armband risk engine, armband-system/docs/ALGORITHMS.md s.8"),
    dict(key="HR_ANCHORS", condition="trusted hr only (hr_ok True)", effect="s_hr = interp(hr, x, y)",
         value=((130.0, 160.0, 185.0), (0.0, 0.25, 0.5)), unit="bpm -> s", tag="[est]",
         source="context: ACGIH sustained HR limit 180 - age (NIOSH Pub. 2016-106, "
                "https://www.cdc.gov/niosh/docs/2016-106/); HR already enters PSI, so s_hr is capped at 0.5"),
    dict(key="RISK_SEVERITY", condition="armband risk", effect="s_risk",
         value=(("ok", 0.0), ("caution", 0.15), ("warning", 0.4), ("danger", 0.7)), unit="-", tag="[est]",
         source="levels from the armband data contract armband-system/docs/DATA-CONTRACT.md [spec]; "
                "danger = PSI >= 7 or core >= 38.5 C there; numbers are our estimate"),
    # ------------------------------------------------------------ alertness (no sensor yet)
    dict(key="ALERT_OK", condition="alertness >= this", effect="s_alert = 0", value=0.8, unit="0..1",
         tag="[est]", source="unverified; alertness is a HYPOTHETICAL input, the armband has no such sensor"),
    dict(key="ALERT_LOW", condition="alertness <= this", effect="s_alert = 1", value=0.2, unit="0..1",
         tag="[est]", source="unverified"),
    dict(key="ALERT_UNRESPONSIVE", condition="alertness <= this", effect="can_self_evade = False",
         value=0.1, unit="0..1", tag="[est]", source="unverified"),
    # ------------------------------------------------------------ unknown health
    dict(key="STALE_MAX_S", condition="no health message for longer than this",
         effect="health 'unknown' -> conservative floor", value=60.0, unit="s", tag="[spec]",
         source="proxsim SPEC.md / build task (armband telemetry period is 2 s)"),
    dict(key="S_UNKNOWN", condition="risk unknown, band removed, state 'worn' (settling), or stale",
         effect="s_heat floor (= the 'warning' level; not healthy)", value=0.4, unit="-", tag="[est]",
         source="unverified"),
    dict(key="FALL_HOLD_S", condition="armband 'fall' event", effect="HealthState.fall stays True this long",
         value=30.0, unit="s", tag="[spec]", source="proxsim build task (jos3_bridge default)"),
    # ------------------------------------------------------------ reference vehicle for k_total only
    dict(key="REF_V", condition="k_total reference vehicle", effect="tractor speed (12 km/h)", value=3.33,
         unit="m/s", tag="[spec]", source="proxsim SPEC.md scenario 'crossing'"),
    dict(key="REF_A", condition="k_total reference vehicle", effect="braking decel", value=2.5,
         unit="m/s^2", tag="[est]",
         source="unverified (guess for a loaded tractor, research/29-human-machine-proximity/raw-2)"),
    dict(key="REF_TR", condition="k_total reference vehicle", effect="machine reaction time T_r",
         value=0.5, unit="s", tag="[est]", source="unverified (latency + brake lag, raw-2)"),
    dict(key="REF_C", condition="k_total reference vehicle", effect="intrusion margin C", value=1.0,
         unit="m", tag="[est]", source="unverified"),
    dict(key="REF_Z", condition="k_total reference vehicle", effect="position uncertainty Z", value=0.8,
         unit="m", tag="[est]", source="unverified (~3 sigma UWB + NLOS bias)"),
    dict(key="EVADE_SPEED", condition="helper can_evade_in_time()", effect="speed of a step out of the path",
         value=1.0, unit="m/s", tag="[est]", source="unverified"),
]
# fmt: on

H: dict = {r["key"]: r["value"] for r in HEALTH_TABLE}

# Shared-table hooks for params.py (it star-imports this module): module-level names
# (params.P.V_H_BASE works) and TABLE rows that params.P.table() merges.
globals().update(H)
TABLE: dict = {r["key"]: dict(value=r["value"], unit=r["unit"], tag=r["tag"], source=r["source"],
                              note=f"health: {r['condition']} -> {r['effect']}") for r in HEALTH_TABLE}
__all__ = ["HEALTH_TABLE", "TABLE", "health_table_md", *H.keys()]


def health_table_md() -> str:
    """HEALTH_TABLE as a markdown table (for README / HEALTH-MODEL.md)."""
    lines = ["| key | condition | effect | value | unit | tag | source |", "|---|---|---|---|---|---|---|"]
    for r in HEALTH_TABLE:
        cells = [r["key"], r["condition"], r["effect"], str(r["value"]), r["unit"], r["tag"], r["source"]]
        lines.append("| " + " | ".join(c.replace("|", "/") for c in cells) + " |")
    return "\n".join(lines)
