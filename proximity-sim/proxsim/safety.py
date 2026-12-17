"""Per-vehicle STOP / SLOW / GO decision from range-only pair tracks + health envelopes.

NOT safety-certified. The design follows the idea of ISO/TS 15066 speed and separation
monitoring (SSM), adapted from robot arms to vehicles, plus the fail-safe patterns of a
wireless e-stop ("no fresh GO = stop") and the Nav2 collision monitor (`source_timeout`).

Protective distance (range-only, any direction):
    S_p = S_m + S_h + C + Z
    S_m = v T_r + v^2 / (2a) + S_rot    machine travel until rest     (predict.stopping_distance)
          S_rot = 2 rho sin(dpsi/2): extra travel of the farthest hazard point (radius rho from
          the vehicle origin) when the planned path turns by dpsi within the stop (worst window
          of the path when the pose is unknown; 0 on a straight lane)
    S_h = v_h (T_r + T_s), T_s = v/a    worker travel meanwhile        (v_h from the envelope)
    T_r = T_R_SENSE_<tech> + GO_TIMEOUT + actuator delay  (GO_TIMEOUT: a lost STOP message is only
          noticed by the actuator's GO watchdog)
    C   = body_reach + swing + c_margin + C_HUMAN_BODY + env.extra_margin
          body_reach = max distance from a hazard point (footprint + load hanging at rest)
          to its nearest receiver, so  clearance >= r - body_reach  in any direction;
          swing = pendulum_reach(L, a, v=v_cruise, theta0), the forward swing of a hanging load
          for a stop from cruise (braking time included), plus theta0 = 2 * theta_a,
          theta_a = 2 atan(a_accel/g): a swing left over from the last speed-up. Swing settle
          hold: every slow-down (GO -> SLOW, -> STOP) adds the swing of that speed change to a
          modelled amplitude (linear superposition, undamped until the vehicle is at rest, then
          decaying as exp(-c t/2)); the controller does not speed up again (STOP -> SLOW / GO,
          SLOW -> GO) before that amplitude is below theta_a. A speed-up adds at most theta_a,
          so every stop starts with a swing <= theta0 and the bound holds (no pumping by
          SLOW / GO / STOP cycles)
    Z   = Z_SIGMA_K * sigma_r + NLOS margin (per tech, = the worst body-block bias of the radio)
    a   = min(a_brake, mu g)  (or the load-aware best decel, brake_policy="best")

Rules per worker (evaluated at the current speed, and at the speed a GO / SLOW would reach):
    STOP if r < S_p, or TTC < max(TTC_STOP, T_r + T_s), or the 2D check overlaps, or
         (can_self_evade False and r < SLOW_FACTOR * S_p)
    SLOW if r < SLOW_FACTOR * S_p or TTC < TTC_SLOW
    else GO.          The most restrictive worker wins.
    TTC = gap / max(-rdot, CLOSING_SPEED_FLOOR), gap = r - (body_reach + swing +
          C_HUMAN_BODY + extra_margin) (time to contact, not to the receiver); inf if opening.
    2D check (track has rel_xy with 1-sigma <= REL_SIGMA_MAX_2D, vehicle frame): worker reach disc
          reachable_radius(env, tau) + Z_2d + C_HUMAN_BODY + c_margin  vs  the swept
          footprint at tau, tau in [0, T_r + T_s]; any overlap -> STOP.
Hysteresis: from STOP resume only when every fresh worker has r > S_p(v_resume) + HYST_DIST
    continuously for HYST_TIME (v_resume = max(v_now, v_slow)). A worker who cannot
    self-evade (fallen / unresponsive) latches the STOP while inside the watch radius.
    From SLOW, return to GO only after the GO conditions held for HYST_TIME_SLOW.
Fail-safe (heartbeat_ok False -> STOP, then the hysteresis applies). No fresh range for
SOURCE_TIMEOUT_<tech> (track stale, or track gone) from a worker this vehicle has heard before:
    - last seen within the watch radius max(WATCH_RADIUS, WATCH_SP_FACTOR * S_p), or
    - reachable set: r_last - (v_go + v_h) * age < SLOW_FACTOR * S_p(v_go), unless the track
      itself says the worker walked out of radio coverage (r_last + rdot * age > the guaranteed
      detection range, then the next rule applies), or the worker was last heard at the coverage
      edge (within LOST_EDGE_MARGIN of it, not closing faster than LOST_EDGE_RDOT) AND the tag is
      still alive on the network (decide(..., net_heard=): an anchor or another receiver heard it
      within LOST_EDGE_NET_AGE); without that evidence the edge rule holds for LOST_EDGE_GRACE
      only, so a tag that dies at the edge while its wearer walks in still fails safe,
    - out of coverage and the guaranteed detection range < SLOW_FACTOR * S_p(v_go).
Roster (armbands checked into this vehicle's zone, decide(..., roster=)): a rostered worker this
    vehicle has NEVER heard for SOURCE_TIMEOUT is assumed at the guaranteed detection range
    (guaranteed_detect_range: UWB / FTM max_range; BLE: the range where the worst body loss
    still reaches the sensitivity, < 1 m): STOP when that is inside SLOW_FACTOR * S_p.
    This assumes a working radio and no metal obstacle in between (a shed is a blind spot).
Band removed (envelope.tag_on_body False) for a rostered worker: the tag ranges from where the
    band lies, not from the worker: position unknown -> STOP until it is back on.
decide() not called for more than GO_TIMEOUT (controller loop / GO heartbeat lost) -> STOP.
Actuator side: GoHeartbeat. Motion only while fresh GO / SLOW messages keep arriving.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any, Iterable, Optional, Sequence

import numpy as np

from .params import P as _DEFAULT_P
from .params import vehicle_class_of
from .predict import (cover_radius, effective_decel, inverse_transform, best_brake_decel,
                      max_turn_within, pendulum_reach, pendulum_swing_angle,
                      point_convex_polys_distance, project_on_path, reachable_radius,
                      rotation_sweep, stop_time, stopping_distance, swept_until_stop,
                      swing_settle_time, vehicle_footprint)
from .types import Cmd, Decision, HumanEnvelope, PairTrack, VehicleSpec

_SEVERITY = {"GO": 0, "SLOW": 1, "STOP": 2}


def _param(params: Any, name: str) -> Any:
    if isinstance(params, dict):
        return params[name] if name in params else getattr(_DEFAULT_P, name)
    v = getattr(params, name, None)
    return getattr(_DEFAULT_P, name) if v is None else v


def guaranteed_detect_range(tech: str, params: Any = _DEFAULT_P) -> float:
    """Range within which a working arm tag is always heard by a receiver, even with the torso
    in between (no metal obstacle, radio not jammed). UWB / FTM: the body adds a bias but does
    not stop the exchange in the radio model -> max_range. BLE RSSI: the worst body loss plus
    DETECT_SHADOW_K sigma of shadowing must still reach the sensitivity -> well under 2 m."""
    max_r = float(_param(params, f"{tech}.max_range"))
    if tech != "ble_rssi":
        return max_r
    p0 = float(_param(params, "ble_rssi.p0_dbm"))
    n = float(_param(params, "ble_rssi.path_loss_n"))
    loss = float(_param(params, "ble_rssi.body_loss_max"))
    sig = float(_param(params, "ble_rssi.shadow_sigma_db"))
    sens = float(_param(params, "ble_rssi.sensitivity_dbm"))
    k = float(_param(params, "DETECT_SHADOW_K"))
    return min(max_r, 10.0 ** ((p0 - loss - k * sig - sens) / (10.0 * n)))


def healthy_envelope(params: Any = _DEFAULT_P) -> HumanEnvelope:
    """Envelope used when no health envelope is given for a worker."""
    return HumanEnvelope(v_h=_param(params, "V_H_WALK"), a_h=_param(params, "A_H_DEFAULT"),
                         t_react_h=_param(params, "T_REACT_H_DEFAULT"), q_scale=1.0,
                         extra_margin=0.0, can_self_evade=True, k_total=1.0,
                         reasons=["default healthy envelope (no health data given)"])


class GoHeartbeat:
    """Actuator-side watchdog ("cut power = stop").

    The actuator holds motion only while GO / SLOW messages keep arriving; a STOP message
    or no message for more than go_timeout -> STOP. The sim can model a lossy link by
    calling receive() only for delivered messages.
    """

    def __init__(self, go_timeout: Optional[float] = None, params: Any = _DEFAULT_P):
        self.go_timeout = _param(params, "GO_TIMEOUT") if go_timeout is None else go_timeout
        self.last_t: Optional[float] = None
        self.last_cmd: Cmd = "STOP"

    def receive(self, t: float, cmd: Cmd) -> None:
        self.last_t, self.last_cmd = t, cmd

    def ok(self, t: float) -> bool:
        return self.last_t is not None and (t - self.last_t) <= self.go_timeout

    def command(self, t: float) -> Cmd:
        """Command the actuator applies at time t."""
        return self.last_cmd if self.ok(t) else "STOP"


@dataclass
class _Assess:
    worker_id: str
    v: float
    r: float
    rdot: float
    S_p: float
    parts: dict
    ttc: float
    ttc_stop: float
    overlap: bool
    overlap_tau: Optional[float]
    stop: bool
    slow: bool
    why: list = field(default_factory=list)


class SafetyController:
    """One per vehicle. decide() each tick -> Decision.

    Args:
        vehicle_spec: types.VehicleSpec of this vehicle.
        params: params.P (or the params module / a dict of overrides).
        tech: ranging tech of the tags ("uwb_twr", "wifi_ftm", "ble_rssi").
        vehicle_class: "tractor" | "cooling_robot" (default: guessed from the id).
        T_r: override the reaction time (default T_R_SENSE_<tech> + GO_TIMEOUT + actuator delay).
        brake_policy: "spec" = brake at min(a_brake, mu g) (what world.py applies);
            "best" = the decel that minimises stop + load swing (predict.best_brake_decel),
            exposed as self.a for the world to apply.
    Attributes worth reading: a, T_r, swing, footprint, body_reach, state, heartbeat.
    """

    def __init__(self, vehicle_spec: VehicleSpec, params: Any = _DEFAULT_P,
                 tech: Optional[str] = None, vehicle_class: Optional[str] = None,
                 T_r: Optional[float] = None, brake_policy: str = "spec"):
        self.spec = vehicle_spec
        self.params = params
        self.tech = tech or _param(params, "DEFAULT_TECH")
        self.kind = vehicle_class or vehicle_class_of(vehicle_spec)
        cls = _param(params, "VEHICLE_CLASSES")[self.kind]
        self.mu = cls["mu"]
        self.c_margin = cls["c_margin"]
        self.T_r = (_param(params, "T_R_SENSE_BY_TECH")[self.tech] + _param(params, "GO_TIMEOUT")
                    + cls["actuator_delay"] if T_r is None else T_r)
        g = _param(params, "G")
        self.a_eff = effective_decel(vehicle_spec.a_brake, self.mu, g)
        L = vehicle_spec.pendulum_L
        # swing already present when a stop starts: the acceleration swing of a resume
        # (GO accel is rate limited to a_accel) + what is left after the settle hold
        th_acc = 2.0 * math.atan(float(_param(params, "world.a_accel")) / g)
        self.swing_theta0 = 2.0 * th_acc if L > 0.0 else 0.0
        if brake_policy == "best" and L > 0.0:
            self.a = best_brake_decel(vehicle_spec.v_cruise, L, self.a_eff, self.T_r,
                                      pivot_x=vehicle_spec.pendulum_x,
                                      front_x=vehicle_spec.length / 2.0, g=g,
                                      theta0=self.swing_theta0)
        elif brake_policy in ("spec", "best"):
            self.a = self.a_eff
        else:
            raise ValueError(f"brake_policy {brake_policy!r}")
        self.brake_policy = brake_policy
        self.swing = pendulum_reach(L, self.a, g, v=vehicle_spec.v_cruise,
                                    theta0=self.swing_theta0)
        self._swing_g = g
        self._swing_theta_allow = th_acc
        self._swing_damping = float(_param(params, "world.pendulum_damping"))
        self.footprint = vehicle_footprint(vehicle_spec, swing_reach=self.swing,
                                           load_radius=_param(params, "LOAD_RADIUS"))
        receivers = vehicle_spec.receivers or [(0.0, 0.0)]
        # body_reach from the footprint with the load hanging at rest; the swing is added
        # on top (triangle inequality: a swung load point = rest point + swing forward).
        rest = vehicle_footprint(vehicle_spec, swing_reach=0.0,
                                 load_radius=_param(params, "LOAD_RADIUS"))
        self.body_reach = cover_radius(receivers, rest)
        self.c_human = _param(params, "C_HUMAN_BODY")
        self.C_static = self.body_reach + self.swing + self.c_margin + self.c_human
        self.C_contact = self.body_reach + self.swing + self.c_human
        self._R_fp = float(np.max(np.hypot(self.footprint[:, 0], self.footprint[:, 1])))

        self._path = list(vehicle_spec.path) if vehicle_spec.path else None
        self.detect_range = guaranteed_detect_range(self.tech, params)

        self.source_timeout = _param(params, "SOURCE_TIMEOUT_BY_TECH")[self.tech]
        self.go_timeout = _param(params, "GO_TIMEOUT")
        self.default_env = healthy_envelope(params)
        self.heartbeat = GoHeartbeat(self.go_timeout, params)

        self.state: Optional[Cmd] = None     # None = first tick, no hysteresis yet
        self._clear_since: Optional[float] = None
        self._go_since: Optional[float] = None
        self._last_t: Optional[float] = None
        self._seen: dict[str, tuple[float, float, float]] = {}  # worker -> (t last fresh, r, rdot)
        self._sp_watch: dict[str, float] = {}             # worker -> S_p at cruise
        self._roster_since: dict[str, float] = {}         # worker -> time it entered the roster
        self._amp = 0.0                                   # modelled swing amplitude (rad) ...
        self._amp_t = -math.inf                           # ... decaying from this time on
        self._sweep_cache: dict = {}
        self.last: Optional[Decision] = None

    # ------------------------------------------------------------------ building blocks
    def turn_sweep(self, d: float, pose: Optional[Sequence[float]] = None) -> float:
        """S_rot: extra travel of the farthest hazard point when the path turns within the next
        d metres (from the pose's projection on the path; worst window if pose is None)."""
        if self._path is None or len(self._path) < 3 or d <= 0.0:
            return 0.0
        s0 = None if pose is None else project_on_path(pose[:2], self._path)
        return rotation_sweep(self._R_fp, max_turn_within(self._path, d, s0))

    def protective_distance(self, v: float, env: Optional[HumanEnvelope] = None,
                            var_r: Optional[float] = None,
                            pose: Optional[Sequence[float]] = None) -> tuple[float, dict]:
        """S_p at vehicle speed v for a worker with envelope env and range variance var_r."""
        env = env or self.default_env
        v = max(float(v), 0.0)
        S_lin = stopping_distance(v, self.a, self.T_r)
        S_rot = self.turn_sweep(S_lin, pose)
        S_m = S_lin + S_rot
        T_s = stop_time(v, self.a)
        S_h = env.v_h * (self.T_r + T_s)
        C = self.C_static + env.extra_margin
        sig = max(math.sqrt(var_r) if var_r is not None and var_r > 0 else 0.0,
                  _param(self.params, "SIGMA_R_FLOOR"))
        Z = (_param(self.params, "Z_SIGMA_K") * sig
             + _param(self.params, "Z_NLOS_MARGIN_BY_TECH")[self.tech])
        S_p = S_m + S_h + C + Z
        return S_p, dict(S_m=S_m, S_rot=S_rot, S_h=S_h, C=C, Z=Z, T_s=T_s, T_r=self.T_r, a=self.a,
                         body_reach=self.body_reach, swing=self.swing, v=v, v_h=env.v_h)

    def _swept(self, v: float, pose: Optional[Sequence[float]]):
        key = (round(v, 6), None if pose is None else tuple(round(x, 6) for x in pose))
        if key in self._sweep_cache:
            return self._sweep_cache[key]
        path_local = None
        if pose is not None and self.spec.path and len(self.spec.path) >= 2:
            path_local = inverse_transform(np.asarray(self.spec.path, dtype=float), pose)
        sw = swept_until_stop((0.0, 0.0, 0.0), path_local, v, self.a, self.T_r,
                              _param(self.params, "SWEEP_DT"), self.footprint)
        taus = np.array([s[0] for s in sw])
        polys = np.stack([s[1] for s in sw])
        self._sweep_cache[key] = (taus, polys)
        return taus, polys

    def overlap_2d(self, tr: PairTrack, env: HumanEnvelope, v: float,
                   pose: Optional[Sequence[float]] = None) -> tuple[bool, Optional[float], float]:
        """Worker reach disc vs swept footprint over [0, T_r + T_s]. -> (overlap, tau, min gap)."""
        if tr.rel_xy is None:
            return False, None, math.inf
        if tr.rel_cov is not None:
            sxx, sxy, syy = tr.rel_cov
            lam = 0.5 * (sxx + syy) + math.sqrt(max(0.25 * (sxx - syy) ** 2 + sxy * sxy, 0.0))
            sig = math.sqrt(max(lam, 0.0))
        else:
            sig = math.sqrt(max(tr.var_r, 0.0))
        sig = max(sig, _param(self.params, "SIGMA_R_FLOOR"))
        if sig > _param(self.params, "REL_SIGMA_MAX_2D"):
            # 2D fix too poor (far away / bad receiver geometry): a huge disc would only add
            # nuisance stops. The range-only check (any direction) still applies.
            return False, None, math.inf
        z2d = (_param(self.params, "Z_SIGMA_K") * sig
               + _param(self.params, "Z_NLOS_MARGIN_BY_TECH")[self.tech])
        fixed = z2d + self.c_human + self.c_margin
        t_end = self.T_r + stop_time(v, self.a)
        # quick reject: worker too far for any footprint along the stop
        d0 = math.hypot(*tr.rel_xy)
        if d0 - self._R_fp - stopping_distance(v, self.a, self.T_r) > \
                reachable_radius(env, t_end) + fixed:
            return False, None, math.inf
        taus, polys = self._swept(v, pose)
        d = point_convex_polys_distance(tr.rel_xy, polys)
        # = reachable_radius(env, tau) with unknown worker speed, vectorised over tau
        rad = env.v_h * taus + env.extra_margin + fixed
        gap = d - rad
        k = int(np.argmin(gap))
        hit = np.nonzero(gap <= 0.0)[0]
        if len(hit):
            return True, float(taus[hit[0]]), float(gap[k])
        return False, None, float(gap[k])

    def _assess(self, tr: PairTrack, env: HumanEnvelope, v: float, v_now: float,
                pose: Optional[Sequence[float]]) -> _Assess:
        S_p, parts = self.protective_distance(v, env, tr.var_r, pose)
        # rdot at speed v: credit nothing for slowing; going faster closes at most dv faster
        dv = max(v - v_now, 0.0)
        if dv > 0.0:
            if tr.rel_xy is not None and math.hypot(*tr.rel_xy) > 1e-9:
                ux = max(tr.rel_xy[0] / math.hypot(*tr.rel_xy), 0.0)
            else:
                ux = 1.0
            rdot = tr.rdot - dv * ux
        else:
            rdot = tr.rdot
        gap = max(tr.r - (self.C_contact + env.extra_margin), 0.0)
        floor = _param(self.params, "CLOSING_SPEED_FLOOR")
        ttc = math.inf if rdot >= 0.0 else gap / max(-rdot, floor)
        ttc_stop = max(_param(self.params, "TTC_STOP"), self.T_r + parts["T_s"])
        k_slow = _param(self.params, "SLOW_FACTOR")
        overlap, tau, _ = self.overlap_2d(tr, env, v, pose)
        why = []
        w = tr.worker_id
        if tr.r < S_p:
            why.append(f"{w}: r={tr.r:.2f} < S_p={S_p:.2f} m (S_m {parts['S_m']:.2f} + S_h "
                       f"{parts['S_h']:.2f} + C {parts['C']:.2f} + Z {parts['Z']:.2f}) at "
                       f"v={v:.2f}")
        if ttc < ttc_stop:
            why.append(f"{w}: TTC={ttc:.2f} s < {ttc_stop:.2f} s (max(TTC_STOP, T_r+T_s))")
        if overlap:
            why.append(f"{w}: 2D reach disc overlaps swept footprint at tau={tau:.2f} s")
        if not env.can_self_evade and tr.r < k_slow * S_p:
            why.append(f"{w}: cannot self-evade and r={tr.r:.2f} < {k_slow:g}*S_p="
                       f"{k_slow * S_p:.2f} m")
        stop = bool(why)
        slow_why = []
        if tr.r < k_slow * S_p:
            slow_why.append(f"{w}: r={tr.r:.2f} < {k_slow:g}*S_p={k_slow * S_p:.2f} m at "
                            f"v={v:.2f}")
        if ttc < _param(self.params, "TTC_SLOW"):
            slow_why.append(f"{w}: TTC={ttc:.2f} s < TTC_SLOW="
                            f"{_param(self.params, 'TTC_SLOW'):g} s")
        return _Assess(w, v, tr.r, tr.rdot, S_p, parts, ttc, ttc_stop, overlap, tau, stop,
                       bool(slow_why), why if stop else slow_why)

    def _watch_radius(self, w: str) -> float:
        return max(_param(self.params, "WATCH_RADIUS"),
                   _param(self.params, "WATCH_SP_FACTOR") * self._sp_watch.get(w, 0.0))

    def _lost_check(self, w: str, age: float, r_last: float, rd_last: float, v_go: float,
                    env: HumanEnvelope, alive: bool = False) -> tuple[Optional[str], str]:
        """A worker heard before, with no fresh range for `age` > source_timeout.
        -> (fail-safe reason or None, short note for the GO reason)."""
        k_slow = _param(self.params, "SLOW_FACTOR")
        sp_go = self._sp_watch.get(w) or self.protective_distance(v_go, env)[0]
        head = (f"{w}: no fresh range for {age:.2f} s > source_timeout {self.source_timeout:g} s, "
                f"last seen r={r_last:.2f} m")
        watch = self._watch_radius(w)
        if r_last < watch:
            return f"{head} inside watch radius {watch:.1f} m", ""
        r_pred = r_last + rd_last * age
        # last heard at the coverage edge and not clearly closing: losing the range there means
        # "stepped out" within the range noise / NLOS bias (LOST_EDGE_MARGIN, LOST_EDGE_RDOT),
        # but only while the tag is alive on the network (alive: an anchor or another receiver
        # heard it recently) or for LOST_EDGE_GRACE s; a dead tag gets the reachable bound below.
        # A short guaranteed detection range (BLE) below still fails safe
        at_edge = (r_last > self.detect_range - _param(self.params, "LOST_EDGE_MARGIN")
                   and rd_last > -_param(self.params, "LOST_EDGE_RDOT")
                   and (alive or age <= _param(self.params, "LOST_EDGE_GRACE")))
        if r_pred > self.detect_range or at_edge:
            # the track itself says the worker walked out of radio coverage: they are heard
            # again when they come back within the guaranteed detection range
            if self.detect_range < k_slow * sp_go:
                return (f"{head}, out of radio coverage: detection only guaranteed within "
                        f"{self.detect_range:.1f} m < {k_slow:g}*S_p={k_slow * sp_go:.2f} m"), ""
            return None, f"{w} out of radio coverage (no range for {age:.1f} s)"
        r_lb = r_last - (v_go + env.v_h) * age
        if r_lb < k_slow * sp_go:
            return (f"{head}: reachable bound r >= {r_lb:.2f} m (closing at <= v {v_go:.2f} + v_h "
                    f"{env.v_h:.2f} m/s) < {k_slow:g}*S_p={k_slow * sp_go:.2f} m"), ""
        return None, (f"{w} stale {age:.1f} s, reachable bound r >= {r_lb:.1f} m > "
                      f"{k_slow:g}*S_p {k_slow * sp_go:.1f} m")

    # ------------------------------------------------------------------ main entry
    def decide(self, t: float, tracks: Sequence[PairTrack],
               envelopes: Optional[dict[str, HumanEnvelope]] = None,
               v_now: Optional[float] = None,
               pose: Optional[Sequence[float]] = None,
               roster: Optional[Iterable[str]] = None,
               net_heard: Optional[dict] = None) -> Decision:
        """One control tick.

        tracks: PairTracks (others' vehicle_ids are ignored). envelopes: worker_id ->
        HumanEnvelope (missing = healthy default). v_now: own speed from odometry (None =
        assume v_cruise). pose: own (x, y, yaw) in the frame of spec.path, if known (from
        odometry / map); then the 2D check follows the planned path, else straight ahead.
        roster: worker ids whose armbands are checked into this vehicle's zone now (None = no
        roster: only workers heard before are watched; a never-heard tag is invisible).
        net_heard: worker_id -> last time ANY anchor or receiver on the network heard the tag
        (None = unknown): the coverage-edge rule needs it within LOST_EDGE_NET_AGE.
        """
        envelopes = envelopes or {}
        spec = self.spec
        v_now = spec.v_cruise if v_now is None else max(float(v_now), 0.0)
        if len(self._sweep_cache) > 64:
            self._sweep_cache = {}
        reasons: list[str] = []
        failsafe: list[str] = []
        failsafe_worker: Optional[str] = None

        # 0) controller loop / GO heartbeat
        if self._last_t is not None and (t - self._last_t) > self.go_timeout:
            failsafe.append(f"GO heartbeat lost: no decision for {t - self._last_t:.2f} s "
                            f"> GO_TIMEOUT {self.go_timeout:g} s")
        self._last_t = t

        # 1) freshness and the watch list
        roster_set = None if roster is None else set(roster)
        fresh: list[PairTrack] = []
        for tr in tracks:
            if tr.vehicle_id != spec.id:
                continue
            w = tr.worker_id
            age = t - tr.last_meas_t
            if age <= self.source_timeout and math.isfinite(tr.r):
                self._seen[w] = (tr.last_meas_t, tr.r, tr.rdot)
                fresh.append(tr)
                continue
            if w not in self._seen and tr.last_meas_t > -1e8 and math.isfinite(tr.r):
                self._seen[w] = (tr.last_meas_t, tr.r, tr.rdot)
        fresh_ids = {tr.worker_id for tr in fresh}
        v_go = max(v_now, spec.v_cruise)
        k_slow = _param(self.params, "SLOW_FACTOR")
        stale_notes: list[str] = []
        for w, (t_last, r_last, rd_last) in self._seen.items():
            if w in fresh_ids or (roster_set is not None and w not in roster_set):
                continue                       # fresh, or checked out of the zone
            age = t - t_last
            if age <= self.source_timeout:
                continue
            env = envelopes.get(w) or self.default_env
            alive = (net_heard is not None and
                     t - net_heard.get(w, -math.inf) <= _param(self.params, "LOST_EDGE_NET_AGE"))
            msg, note = self._lost_check(w, age, r_last, rd_last, v_go, env, alive)
            if msg:
                failsafe.append(msg)
                failsafe_worker = failsafe_worker or w
            elif note:
                stale_notes.append(note)
        if roster_set is not None:
            for w in list(self._roster_since):
                if w not in roster_set:
                    del self._roster_since[w]
            for w in sorted(roster_set):
                since = self._roster_since.setdefault(w, t)
                if w in fresh_ids or w in self._seen or t - since <= self.source_timeout:
                    continue
                env = envelopes.get(w) or self.default_env
                sp_go = self.protective_distance(v_go, env)[0]
                if self.detect_range < k_slow * sp_go:
                    failsafe.append(f"{w}: on the roster but never heard for {t - since:.2f} s; "
                                    f"detection is only guaranteed within "
                                    f"{self.detect_range:.2f} m (worst body loss) < "
                                    f"{k_slow:g}*S_p={k_slow * sp_go:.2f} m: position unknown")
                    failsafe_worker = failsafe_worker or w
                else:
                    stale_notes.append(f"{w} not heard yet (beyond {self.detect_range:.0f} m)")
        for w, env in envelopes.items():
            if getattr(env, "tag_on_body", True):
                continue
            if roster_set is not None and w not in roster_set:
                continue
            failsafe.append(f"{w}: armband removed: the tag no longer marks the worker, "
                            f"position unknown -> hold until it is worn again")
            failsafe_worker = failsafe_worker or w

        # 2) assess every fresh worker at: now, GO speed, SLOW speed
        v_sl = max(v_now, spec.v_slow)
        per = []
        for tr in fresh:
            env = envelopes.get(tr.worker_id) or self.default_env
            a_now = self._assess(tr, env, v_now, v_now, pose)
            a_go = self._assess(tr, env, v_go, v_now, pose)
            a_sl = self._assess(tr, env, v_sl, v_now, pose)
            self._sp_watch[tr.worker_id] = a_go.S_p
            if a_now.stop:
                cmd_w, why = "STOP", a_now.why
            elif not a_go.stop and not a_go.slow:
                cmd_w, why = "GO", []
            elif not a_sl.stop:
                cmd_w, why = "SLOW", (a_go.why or a_sl.why)
            else:
                cmd_w, why = "STOP", ["(at SLOW speed) " + s for s in a_sl.why]
            per.append((tr, env, cmd_w, why, a_now, a_sl))

        cand: Cmd = "GO"
        for _, _, cmd_w, _, _, _ in per:
            if _SEVERITY[cmd_w] > _SEVERITY[cand]:
                cand = cmd_w
        if failsafe:
            cand = "STOP"

        # 3) hysteresis: leave STOP only after HYST_TIME of r > S_p(v_resume) + HYST_DIST
        hyst_d = _param(self.params, "HYST_DIST")
        hyst_t = _param(self.params, "HYST_TIME")
        hyst_note = None
        if self.state == "STOP" and cand != "STOP":
            # release uses the same threshold that stops: k_slow * S_p for a worker who
            # cannot self-evade (else STOP / SLOW would chatter at that boundary)
            # A worker who cannot self-evade (fallen / unresponsive) latches the STOP while
            # inside the watch radius: no creeping toward a person lying on the ground.
            blocking = []
            for tr, env, _, _, _, a_sl in per:
                if not env.can_self_evade:
                    thr = max(self._watch_radius(tr.worker_id) - hyst_d, a_sl.S_p)
                else:
                    thr = a_sl.S_p
                if tr.r <= thr + hyst_d:
                    blocking.append((tr.worker_id, tr.r, thr))
            settle_left = self.swing_settle_left(t)
            if blocking:
                self._clear_since = None
                w, r, sp = min(blocking, key=lambda b: b[1] - b[2])
                hyst_note = (f"hold STOP (hysteresis): {w} r={r:.2f} <= S_p+{hyst_d:g}="
                             f"{sp + hyst_d:.2f} m")
                cand = "STOP"
            elif settle_left > 0.0:
                self._clear_since = None
                hyst_note = self._settle_note("STOP", settle_left)
                cand = "STOP"
            else:
                if self._clear_since is None:
                    self._clear_since = t
                held = t - self._clear_since
                if held < hyst_t - 1e-9:
                    hyst_note = (f"hold STOP (hysteresis): clear for {held:.2f} s of "
                                 f"{hyst_t:g} s")
                    cand = "STOP"
                else:
                    hyst_note = f"resume: clear (r > S_p+{hyst_d:g} m) for {held:.2f} s"
                    self._clear_since = None
        elif cand == "STOP":
            self._clear_since = None
        # SLOW -> GO only after HYST_TIME_SLOW of GO conditions (no SLOW / GO chatter)
        settle_left = self.swing_settle_left(t)
        if self.state == "SLOW" and cand == "GO" and settle_left > 0.0:
            cand = "SLOW"
            hyst_note = self._settle_note("SLOW", settle_left)
            self._go_since = None
        elif self.state == "SLOW" and cand == "GO":
            hyst_s = _param(self.params, "HYST_TIME_SLOW")
            if self._go_since is None:
                self._go_since = t
            held = t - self._go_since
            if held < hyst_s - 1e-9:
                cand = "SLOW"
                hyst_note = f"hold SLOW (hysteresis): GO conditions for {held:.2f} s of {hyst_s:g} s"
            else:
                self._go_since = None
        elif cand != "GO":
            self._go_since = None

        # 4) pick the worker to report and write the reasons
        worst = None
        if per:
            worst = max(per, key=lambda p: (_SEVERITY[p[2]], -(p[0].r - p[4].S_p)))
        reasons.extend(failsafe)
        for tr, env, cmd_w, why, a_now, _ in sorted(per, key=lambda p: -_SEVERITY[p[2]]):
            if cmd_w != "GO":
                reasons.extend(why or [f"{tr.worker_id}: {cmd_w}"])
            if env is not self.default_env and env.k_total != 1.0 and cmd_w != "GO":
                reasons.append(f"{tr.worker_id}: health envelope k_total={env.k_total:.2f} "
                               f"(v_h={env.v_h:.2f}, extra_margin={env.extra_margin:.2f}, "
                               f"self_evade={env.can_self_evade})")
        if hyst_note:
            reasons.append(hyst_note)
        if cand == "GO" and not hyst_note:
            if worst is not None:
                a = worst[4]
                reasons.append(f"GO: closest {a.worker_id} r={a.r:.2f} >= "
                               f"{_param(self.params, 'SLOW_FACTOR'):g}*S_p(v={v_go:.2f}), "
                               f"TTC={a.ttc:.2f} s")
            elif stale_notes:
                reasons.append("GO: no fresh worker track; " + "; ".join(stale_notes))
            else:
                reasons.append("GO: no worker tracked near this vehicle")

        if worst is not None:
            a = worst[4]
            r, rdot, S_p, ttc = a.r, a.rdot, a.S_p, a.ttc
            worst_id = a.worker_id
        else:
            r, rdot, ttc = math.inf, 0.0, math.inf
            S_p = self.protective_distance(v_now)[0]
            worst_id = None
        if failsafe_worker is not None and (worst is None or worst[2] != "STOP"):
            worst_id = failsafe_worker

        if _SEVERITY[cand] > _SEVERITY.get(self.state, 0):    # a slow-down: swing of that step
            target = spec.v_slow if cand == "SLOW" else 0.0
            self._note_decel(t, v_now - target)
        self.state = cand
        self.heartbeat.receive(t, cand)
        dec = Decision(t=t, vehicle_id=spec.id, cmd=cand, worst_worker=worst_id, r=r,
                       rdot=rdot, S_p=S_p, ttc=ttc, reasons=reasons,
                       heartbeat_ok=not failsafe)
        self.last = dec
        return dec

    def _note_decel(self, t: float, dv: float) -> None:
        """Add the swing of a slow-down by dv (from t) to the modelled amplitude."""
        L = self.spec.pendulum_L
        if L <= 0.0 or dv <= 0.0:
            return
        # residual now + at most one speed-up swing since the last slow-down + this step
        self._amp = (self.swing_amplitude(t) + self._swing_theta_allow
                     + pendulum_swing_angle(L, self.a, self._swing_g, v=dv))
        self._amp_t = t + self.T_r + stop_time(dv, self.a)

    def swing_amplitude(self, t: float) -> float:
        """Modelled swing amplitude bound (rad) at t: undamped until the slow-down is over."""
        if self._amp <= 0.0 or t <= self._amp_t:
            return self._amp
        return self._amp * math.exp(-0.5 * self._swing_damping * (t - self._amp_t))

    def swing_settle_left(self, t: float) -> float:
        """Seconds until the modelled swing is below theta_a (0 = may speed up now)."""
        if self._amp <= self._swing_theta_allow:
            return 0.0
        t_ok = self._amp_t + swing_settle_time(self._amp, self._swing_theta_allow,
                                               self._swing_damping)
        return max(t_ok - t, 0.0)

    def _settle_note(self, hold: str, left: float) -> str:
        return (f"hold {hold}: hanging load still swinging, settle {left:.1f} s more (modelled "
                f"swing must fall to {math.degrees(self._swing_theta_allow):.0f} deg before a "
                f"speed-up)")

    def actuator_command(self, t: float) -> Cmd:
        """What a loss-free actuator link would apply at t (STOP if decide() stalled)."""
        return self.heartbeat.command(t)
