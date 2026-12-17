"""The 11 scenarios of SPEC.md (+ construction_site, proxsim/site_construction.py) as functions
returning (Scenario, HealthSource).

    from proxsim.scenarios import SCENARIOS, VARIANTS
    scen, health = SCENARIOS["crossing"]()            # healthy worker, UWB
    scen, health = SCENARIOS["body_block_nlos"](tag_side="right")

Field 100 x 60 m, flat. Tractors drive east along y = 30 unless noted. Every tractor carries
three receivers: front-left and front-right corners and rear centre (non-collinear, so the
vehicle-frame position rel_xy has no mirror ambiguity). The worker's armband is the tag.

Geometry is scripted so that, WITHOUT the safety layer, the crossing-type scenarios end in
contact (checked by the no-safety baseline in run_scenarios.py and tests/test_scenarios.py).

Roster: scenario.meta["roster"] = {worker: (t_in, t_out)} says when an armband is checked into
the machines' zone (sim.py passes it to SafetyController.decide). Default: every worker for the
whole run. A worker who comes out of a shed is outside the zone until then (the shed is a
blind spot for the radio: a metal wall, not a body, so the detection guarantee does not hold).

Scenario functions take `tech` (sim.run passes its tech) so geometry tuned on S_p (the shed
appear range) is computed for the ranging tech that actually runs.

VARIANTS lists the side-by-side runs shown on one HTML page per scenario.
Not safety-certified. A design study.
"""
from __future__ import annotations

import math
from pathlib import Path
from typing import Callable, Optional

from .jos3_bridge import Jos3JsonlHealth, ScriptedHealth, StaticHealth
from .params import P, vehicle_spec_for
from .predict import fillet_path
from .types import AnchorSpec, HealthState, Scenario, VehicleSpec, WorkerSpec

PATH_Y = 30.0                    # tractor lane (scenario layout)
X_START, X_END = 5.0, 95.0
DEFAULT_JOS3 = str(Path(__file__).resolve().parents[1] / "tests" / "fixtures"
                   / "jos3_full_shift_1min.jsonl")


# ---------------------------------------------------------------- health presets
def healthy_state() -> HealthState:
    return HealthState(t=0.0, risk="ok", psi=1.0, core=37.2, core_var=0.04, hr=90.0, hr_ok=True,
                       act_lvl="light", state="working")


def danger_state() -> HealthState:
    """SPEC crossing_heat: armband risk danger, PSI 8, core 39.2 C."""
    return HealthState(t=0.0, risk="danger", psi=8.0, core=39.2, core_var=0.04, hr=165.0,
                       hr_ok=True, act_lvl="moderate", state="working")


def impaired_state() -> HealthState:
    """Heat strain 'warning' plus low alertness (HYPOTHETICAL input, no sensor yet)."""
    return HealthState(t=0.0, risk="warning", psi=5.5, core=38.6, core_var=0.04, hr=150.0,
                       hr_ok=True, act_lvl="moderate", state="working", alertness=0.3)


HEALTH_PRESETS: dict[str, Callable[[], HealthState]] = {
    "healthy": healthy_state, "danger": danger_state, "impaired": impaired_state,
}


def static(name: str) -> StaticHealth:
    return StaticHealth(HEALTH_PRESETS[name]())


# ---------------------------------------------------------------- vehicles
def tractor_receivers(length: float, width: float) -> list:
    inset = P.TRACTOR_RX_INSET
    return [(length / 2 - inset, width / 2 - inset), (length / 2 - inset, -(width / 2 - inset)),
            (-length / 2 + inset, 0.0)]


def tractor(vid: str, path: list, **kw) -> VehicleSpec:
    c = P.VEHICLE_CLASSES["tractor"]
    kw.setdefault("receivers", tractor_receivers(kw.get("length", c["length"]),
                                                 kw.get("width", c["width"])))
    return vehicle_spec_for("tractor", vid, path, **kw)


def lane_tractor(**kw) -> VehicleSpec:
    return tractor("tractor-1", [(X_START, PATH_Y), (X_END, PATH_Y)], **kw)


def t_centre_at(x: float, v: Optional[float] = None) -> float:
    """Time when a lane tractor at constant cruise speed has its centre at x."""
    v = P.TRACTOR_V_CRUISE if v is None else v
    return (x - X_START) / v


# ---------------------------------------------------------------- workers
def crossing_worker(wid: str = "arm-02", x_c: float = 45.0, t_c: Optional[float] = None,
                    beyond: float = 16.0, tag_side: str = "left",
                    speed: Optional[float] = None) -> WorkerSpec:
    """Walks north across the lane at x_c and is ON the lane centre at t_c (default: when the
    tractor centre gets there, i.e. a sure hit without the safety layer)."""
    speed = P.WALK_SPEED if speed is None else speed
    t_c = t_centre_at(x_c) if t_c is None else t_c
    y0 = PATH_Y - speed * t_c
    return WorkerSpec(wid, [(0.0, x_c, y0), (t_c, x_c, PATH_Y),
                            (t_c + beyond / speed, x_c, PATH_Y + beyond)], tag_side=tag_side)


# ---------------------------------------------------------------- scenarios
APPEAR_FRAC = 0.9   # scenario design: where between the two S_p the worker steps out


def appear_range(tech: str = "uwb_twr") -> float:
    """Range at which the crossing worker steps out from behind the shed: between the healthy
    and the heat-'danger' S_p of the lane tractor at cruise (APPEAR_FRAC of the way, leaving
    room for the larger Z of a fresh track). So the healthy case starts with SLOW and the heat
    case with STOP (the visible health effect)."""
    from .health import envelope
    from .safety import SafetyController
    v = lane_tractor()
    c = SafetyController(v, P, tech=tech)
    sp_h = c.protective_distance(v.v_cruise, envelope(healthy_state()))[0]
    sp_d = c.protective_distance(v.v_cruise, envelope(danger_state()))[0]
    return sp_h + APPEAR_FRAC * (sp_d - sp_h)


def _first_time_within(w: WorkerSpec, v: VehicleSpec, r_target: float, dt: float = 0.01) -> float:
    """First time the worker's path comes within r_target of a receiver of a lane tractor that
    drives at cruise (scripting helper; uses the planned motion, not the sim)."""
    t = 0.0
    t_end = w.path[-1][0]
    while t <= t_end:
        i = max(k for k in range(len(w.path)) if w.path[k][0] <= t)
        if i + 1 < len(w.path):
            t0, x0, y0 = w.path[i]
            t1, x1, y1 = w.path[i + 1]
            f = (t - t0) / (t1 - t0)
            wx, wy = x0 + f * (x1 - x0), y0 + f * (y1 - y0)
        else:
            wx, wy = w.path[-1][1], w.path[-1][2]
        xc = X_START + v.v_cruise * t
        r = min(math.hypot(wx - (xc + mx), wy - (PATH_Y + my)) for mx, my in v.receivers)
        if r <= r_target:
            return t
        t += dt
    raise ValueError("worker never gets that close")


def _occlude(w: WorkerSpec, v: VehicleSpec, r_app: float, meta: dict) -> tuple:
    """Hide the worker behind a shed (range dropout) until the planned range drops to r_app.
    Returns (dropouts, note suffix); writes t_appear / r_appear / obstacles / roster into meta
    (the worker enters the machines' zone when stepping out of the shed)."""
    t_app = _first_time_within(w, v, r_app)
    y_app = w.path[0][2] + P.WALK_SPEED * t_app
    meta.update(t_appear=t_app, r_appear=r_app,
                obstacles=[[w.path[0][1] - 9.0, w.path[0][2] - 2.0, w.path[0][1] - 0.6, y_app]])
    meta.setdefault("roster", {})[w.id] = (t_app, math.inf)
    return ([(0.0, t_app, w.id, None)],
            f"; hidden behind a shed (radio blocked) until t={t_app:.2f} s, range {r_app:.1f} m")


def crossing(health: str = "healthy", tag_side: str = "left", occluded: bool = True,
             tech: Optional[str] = None, r_appear: Optional[float] = None, **_) -> tuple:
    """1. Worker walks across the tractor's path, tractor 12 km/h, UWB (or `tech`).

    Timed so that WITHOUT the safety layer the tractor hits the worker at x = 45. The worker
    comes out from behind a metal shed (it blocks the radio, modelled as a range dropout) when
    the range drops to appear_range(tech): between the healthy and the heat S_p at cruise for
    that tech (r_appear overrides it)."""
    tech = tech or "uwb_twr"
    w = crossing_worker(tag_side=tag_side)
    v = lane_tractor()
    meta = dict(label=f"crossing ({health})")
    dropouts, note = [], "worker crosses the lane; without safety the tractor hits at x=45"
    if occluded:
        r_app = appear_range(tech) if r_appear is None else float(r_appear)
        dropouts, suffix = _occlude(w, v, r_app, meta)
        note += suffix
    scen = Scenario("crossing", 32.0, [w], [v], tech=tech, note=note, dropouts=dropouts,
                    meta=meta)
    return scen, static(health)


def crossing_heat(health: str = "danger", **kw) -> tuple:
    """2. Same geometry, worker in heat 'danger' (PSI 8, core 39.2 C): bigger radius, earlier stop."""
    scen, src = crossing(health=health, **kw)
    scen.name = "crossing_heat"
    scen.meta["label"] = f"crossing ({health})"
    return scen, src


def fall_in_path(**_) -> tuple:
    """3. Worker stands 1.2 m from the lane edge, falls toward it (body-height reach) and cannot
    self-evade: the armband fall event arrives FALL_DETECT_DELAY later -> must STOP."""
    c = P.VEHICLE_CLASSES["tractor"]
    edge = PATH_Y - c["width"] / 2
    y_stand = edge - 1.2
    x_w = 60.0
    t_arrive = (y_stand - 18.0) / P.WALK_SPEED
    fall_at = t_arrive + 1.0
    w = WorkerSpec("arm-02", [(0.0, x_w, 18.0), (t_arrive, x_w, y_stand)], fall_at=fall_at,
                   fall_dir=math.pi / 2)
    fallen = HealthState(t=0.0, risk="warning", psi=4.0, core=38.2, core_var=0.04, hr=120.0,
                         hr_ok=True, act_lvl=None, state="working", fall=True)
    health = ScriptedHealth([(0.0, healthy_state()), (fall_at + P.FALL_DETECT_DELAY, fallen)])
    scen = Scenario("fall_in_path", 35.0, [w], [lane_tractor()], tech="uwb_twr",
                    note=f"fall at t={fall_at:.1f} s, armband fall event at "
                         f"t={fall_at + P.FALL_DETECT_DELAY:.1f} s",
                    meta=dict(label="fall in path", fall_at=fall_at,
                              fall_event_t=fall_at + P.FALL_DETECT_DELAY))
    return scen, health


def panic_run(health: str = "impaired", **_) -> tuple:
    """4. Impaired worker (heat 'warning' + low alertness) stands 8 m beside the lane and panics
    when the tractor comes close: sprints toward the lane, angled toward the tractor.

    The sprint is triggered by the true distance to the tractor centre (a reaction to the
    machine). The trigger distance is set so that a tractor at cruise (no safety) is hit."""
    x_w, y_w = 60.0, PATH_Y + 8.0
    v = P.SPRINT_SPEED
    ang = math.radians(-110.0)                        # south-west: toward the lane and the tractor
    vx, vy = v * math.cos(ang), v * math.sin(ang)
    tau = (PATH_Y - y_w) / vy                         # sprint start -> on the lane centre
    x_hit = x_w + vx * tau
    xc_at_trigger = x_hit - P.TRACTOR_V_CRUISE * tau  # tractor centre at the trigger (cruise)
    d_trig = math.hypot(x_w - xc_at_trigger, y_w - PATH_Y)
    dur = tau + 0.6                                   # ends just past the lane centre
    w = WorkerSpec("arm-02", [(0.0, x_w, y_w)], sprint=(0.0, dur, vx, vy),
                   sprint_trigger=("tractor-1", d_trig), tag_side="right")
    scen = Scenario("panic_run", 32.0, [w], [lane_tractor()], tech="uwb_twr",
                    note=f"sprint {v:g} m/s for {dur:.1f} s when the tractor centre is < "
                         f"{d_trig:.1f} m (faster than any envelope v_h: an out-of-envelope "
                         f"test the TTC rule must catch)",
                    meta=dict(label=f"panic run ({health} envelope)", sprint_trigger=d_trig))
    return scen, static(health)


def body_block_nlos(tag_side: str = "right", tech: Optional[str] = None, **_) -> tuple:
    """5. Crossing with the arm tag on the side AWAY from the tractor (torso blocks: NLOS
    positive bias) vs the side facing it (tag_side='left', LOS)."""
    scen, src = crossing(tag_side=tag_side, tech=tech)
    scen.name = "body_block_nlos"
    facing = "facing tractor (LOS)" if tag_side == "left" else "away from tractor (NLOS)"
    scen.meta["label"] = f"tag {facing}"
    return scen, src


def three_tractors_map(mode: str = "anchored", **_) -> tuple:
    """6. Three tractors + four workers, live map without GPS: 'anchored' (3 poles with known
    positions) or 'relative' (no anchors; rotation / reflection free)."""
    ox, oy = 30.0, 10.0
    sh = lambda pts: [(x + ox, y + oy) for x, y in pts]          # noqa: E731
    shw = lambda pts: [(t, x + ox, y + oy) for t, x, y in pts]   # noqa: E731
    # corners rounded with the tractor turning radius (no turn on the spot)
    rnd = lambda pts: fillet_path(sh(pts), P.TRACTOR_TURN_RADIUS, P.TURN_STEP_DEG)  # noqa: E731
    vehs = [
        tractor("tractor-1", rnd([(5, 5), (35, 5), (35, 25)])),
        tractor("tractor-2", rnd([(35, 30), (5, 30), (5, 10)]), v_cruise=2.5),
        tractor("tractor-3", sh([(20, 15), (20, 40)]), v_cruise=1.5),
    ]
    # workers keep >= 2.5 m from every lane (scripted workers do not avoid a stopped tractor)
    wks = [
        WorkerSpec("arm-01", shw([(0, 10, 10), (30, 16, 24)])),
        WorkerSpec("arm-02", shw([(0, 25, 24), (30, 30, 12)]), tag_side="right"),
        WorkerSpec("arm-03", shw([(0, 12, 26), (30, 9, 13)])),
        WorkerSpec("arm-04", shw([(0, 24, 9), (15, 24, 9), (30, 28, 20)])),
    ]
    anchors = [AnchorSpec("A1", ox, oy), AnchorSpec("A2", ox + 40, oy),
               AnchorSpec("A3", ox + 20, oy + 40)] if mode == "anchored" else []
    scen = Scenario("three_tractors_map", 36.0, wks, vehs, anchors, tech="uwb_twr", map_mode=mode,
                    note=f"map mode {mode}", meta=dict(label=f"map {mode}"))
    return scen, StaticHealth(healthy_state())


def cooling_robot_approach(**_) -> tuple:
    """7. SafeDor cooling robot (0.5 m/s) drives to a hot worker, stops at S_p; the worker walks
    up to it, cools down, leaves; the robot must stay stopped while the worker is close."""
    robot = vehicle_spec_for("cooling_robot", "robot-01", [(45.0, PATH_Y), (58.0, PATH_Y)])
    xw = 60.0
    w = WorkerSpec("arm-02", [(0.0, xw, PATH_Y), (24.0, xw, PATH_Y), (27.0, 56.6, PATH_Y),
                              (47.0, 56.6, PATH_Y), (58.0, 60.0, PATH_Y + 14.0)])
    health = ScriptedHealth([(0.0, danger_state()), (35.0, HealthState(
        t=0.0, risk="warning", psi=5.0, core=38.4, core_var=0.04, hr=130.0, hr_ok=True,
        act_lvl="light", state="resting"))])
    scen = Scenario("cooling_robot_approach", 75.0, [w], [robot], tech="uwb_twr",
                    note="worker walks up at t=24-27 s, stays to t=47 s, leaves",
                    meta=dict(label="cooling robot", close_t=(27.0, 47.0)))
    return scen, health


def radio_dropout(**_) -> tuple:
    """8. Worker beside the lane inside the watch radius; all ranges lost for 1.5 s -> fail-safe
    STOP (heartbeat_ok False). Later the GO link to the actuator drops for 1 s -> STOP."""
    w = WorkerSpec("arm-02", [(0.0, 40.0, PATH_Y + 20.0)])
    t0 = 9.5
    scen = Scenario("radio_dropout", 30.0, [w], [lane_tractor()], tech="uwb_twr",
                    note=f"ranges lost t={t0:g}-{t0 + 1.5:g} s; GO link lost t=22-23 s",
                    dropouts=[(t0, t0 + 1.5, "arm-02", None)], go_drops=[(22.0, 23.0, None)],
                    meta=dict(label="radio dropout", dropout=(t0, t0 + 1.5), go_drop=(22.0, 23.0)))
    return scen, StaticHealth(healthy_state())


def pendulum_tractor() -> VehicleSpec:
    return lane_tractor(a_brake=P.PENDULUM_A_BRAKE, pendulum_L=P.PENDULUM_L,
                        pendulum_x=P.PENDULUM_PIVOT_X)


def pendulum_load(brake_policy: str = "best", tech: Optional[str] = None, **_) -> tuple:
    """9. Tractor with a 2.5 m hanging load ahead of the cab: hard braking shortens S_m but swings
    the load forward. brake_policy 'spec' = a_eff = min(a_brake, mu g); 'best' = a* that
    minimises stop distance + forward swing (predict.best_brake_decel).

    The worker steps out from behind a shed at the smaller of the two S_p at cruise, so the
    tractor must brake hard from cruise (the case where the swing matters)."""
    from .safety import SafetyController
    v = pendulum_tractor()
    w = crossing_worker(x_c=50.0)
    tech = tech or "uwb_twr"
    sp = min(SafetyController(v, P, tech=tech, brake_policy=bp).protective_distance(v.v_cruise)[0]
             for bp in ("spec", "best"))
    meta = dict(label=f"pendulum, brake {brake_policy}", brake_policy=brake_policy)
    dropouts, suffix = _occlude(w, v, sp, meta)
    scen = Scenario("pendulum_load", 30.0, [w], [v], tech=tech, dropouts=dropouts,
                    note="hard stop from cruise with a hanging load" + suffix, meta=meta)
    return scen, StaticHealth(healthy_state())


def jos3_shift(jos3: Optional[str] = None, t0_min: float = 0.0, source=None,
               tech: Optional[str] = None, r_appear: Optional[float] = None, **_) -> tuple:
    """10. Crossing with health from the JOS-3 armband JSONL at shift minute t0_min.
    run_scenarios.py also sweeps S_p over the whole shift and passes r_appear (the worker steps
    out above the largest S_p of the shift, so each minute's own ring decides)."""
    src = source if source is not None else Jos3JsonlHealth(jos3 or DEFAULT_JOS3, t0_min=t0_min)
    if source is not None:
        src = _ShiftedSource(source, t0_min)
    scen, _ = crossing(tech=tech, r_appear=r_appear)
    scen.name = "jos3_shift"
    scen.meta["label"] = f"JOS-3 minute {t0_min:g}"
    scen.meta["t0_min"] = t0_min
    return scen, src


class _ShiftedSource:
    """View of a Jos3JsonlHealth at a different shift minute (shares the parsed data)."""

    def __init__(self, src: Jos3JsonlHealth, t0_min: float):
        self.src, self.t0_min = src, float(t0_min)

    def get(self, t: float, worker_id: str = ""):
        h = self.src.get(t + (self.t0_min - self.src.t0_min) * 60.0, worker_id)
        h.t = float(t)
        return h


def tech_compare(tech: str = "uwb_twr", tag_side: str = "left", **_) -> tuple:
    """11. The crossing with uwb_twr, wifi_ftm or ble_rssi, arm tag facing the tractor (LOS) or on
    the far side of the body (NLOS) (Monte Carlo in run_scenarios.py)."""
    scen, src = crossing(tech=tech, tag_side=tag_side)
    scen.name = "tech_compare"
    scen.meta["label"] = f"{tech} {'LOS' if tag_side == 'left' else 'NLOS'}"
    return scen, src


SCENARIOS: dict[str, Callable[..., tuple]] = {
    "crossing": crossing,
    "crossing_heat": crossing_heat,
    "fall_in_path": fall_in_path,
    "panic_run": panic_run,
    "body_block_nlos": body_block_nlos,
    "three_tractors_map": three_tractors_map,
    "cooling_robot_approach": cooling_robot_approach,
    "radio_dropout": radio_dropout,
    "pendulum_load": pendulum_load,
    "jos3_shift": jos3_shift,
    "tech_compare": tech_compare,
}
from .site_construction import construction_site  # noqa: E402  (12. construction site)
SCENARIOS["construction_site"] = construction_site

# side-by-side runs per HTML page: (scenario function name, kwargs)
VARIANTS: dict[str, list] = {
    "crossing": [("crossing", {})],
    "crossing_heat": [("crossing", {}), ("crossing_heat", {})],
    "fall_in_path": [("fall_in_path", {})],
    "panic_run": [("panic_run", {"health": "impaired"}), ("panic_run", {"health": "healthy"})],
    "body_block_nlos": [("body_block_nlos", {"tag_side": "left"}),
                        ("body_block_nlos", {"tag_side": "right"})],
    "three_tractors_map": [("three_tractors_map", {"mode": "anchored"}),
                           ("three_tractors_map", {"mode": "relative"})],
    "cooling_robot_approach": [("cooling_robot_approach", {})],
    "radio_dropout": [("radio_dropout", {})],
    "pendulum_load": [("pendulum_load", {"brake_policy": "spec"}),
                      ("pendulum_load", {"brake_policy": "best"})],
    "tech_compare": [("tech_compare", {"tech": t, "tag_side": side})
                     for side in ("left", "right") for t in ("uwb_twr", "wifi_ftm", "ble_rssi")],
}
VARIANTS["construction_site"] = [("construction_site", {"mode": "anchored", "crew": 16})]
