"""Main simulation loop: truth -> radio -> trackers / map -> health -> safety -> actuators.

    from proxsim.sim import run
    log = run("crossing", seed=0)                       # scenario name from scenarios.SCENARIOS
    log = run("crossing", health=my_health_source)      # plug in any types.HealthSource
    m = log.metrics()                                   # metrics.Metrics

One tick (dt = SIM_DT = 0.05 s):
    1. world.step(dt, commands)            truth moves; commands act after the actuator delay
    2. radio.measure(truth)                ranges delivered by now (latency, loss, NLOS, dropouts)
    3. health.get(t, worker) -> envelope   HumanEnvelope per worker (q_scale feeds the trackers)
    4. PairTracker.update per (worker, vehicle); MapBuilder.update when scenario.map_mode is set
    5. SafetyController.decide per vehicle (speed from odometry; pose from the anchored map;
       roster = armbands checked into the zone now, from scenario.meta["roster"] =
       {worker: (t_in, t_out)}, default every worker for the whole run; net_heard = when any
       anchor or receiver last heard each tag, for the coverage-edge rule)
    6. GO link: the decision reaches the actuator unless a scripted GO-link drop is active;
       GoHeartbeat turns a missing GO (> GO_TIMEOUT) into STOP. The STOP decel is the
       controller's `a` (min(a_brake, mu g), or the load-aware a* with brake_policy "best").
    7. log: truth, measurement counts, tracks, map, envelopes, decisions, swing, clearance.

safety=False gives the no-safety baseline: every vehicle keeps GO (decisions are not computed).

Live hooks (all default None = the plain batch run, bit-identical results):
    on_tick(t, decisions, health)  called after the decision loop each tick; decisions =
                                   {vehicle_id: Decision} (empty when safety=False), health =
                                   {worker_id: HealthState} as used this tick (hub_bridge.HubWarner)
    realtime=r                     pace the loop so sim time runs r sim-s per wall-s (never sleeps
                                   when behind)
    stop_event                     threading.Event: when set, the run ends early and returns a
                                   valid Log truncated to the ticks done (extra["stopped_early"]).
                                   A Log with 0 ticks (event already set) is metrics-only: metrics()
                                   and events() work; viz refuses it, export3d needs >= 1 tick.
Scenario extras (all optional, absent in the farm scenarios):
    scenario.meta["overrides"]     radio/world/track/map overrides merged UNDER the run's explicit
                                   `overrides` (explicit wins)
    scenario.meta["sitemap"]       {bounds, privacy}: with a map, a sitemap.SiteMapper turns the
                                   MapBuilder estimates into the site map (log.extra["sitemap"])
Logged extras: log.extra["vtool"] (N, V, 4) = task index (params.TASK_NAMES), tool_a, tool_b,
tool_c and log.extra["vact"] (N, V) = command acting at the machine (truth, after the actuator
delay) per tick when a vehicle has a `kind` or scheduled stops; log.extra["map_rmse_lm"] (N,)
RMSE of the located crowd anchors vs their true mounts (scoring only).
Estimators never read truth; truth is only used to make measurements, to score, and to draw.
Not safety-certified. A design study.
"""
from __future__ import annotations

import dataclasses
import math
import time
from dataclasses import dataclass, field
from typing import Any, Optional

import numpy as np

from .health import envelope
from .jos3_bridge import RISKS, StaticHealth
from .metrics import CMD_CODE, Metrics, clearance_matrix
from .params import H, P
from .predict import convex_hull, reachable_radius, stop_time, swept_until_stop
from .radio import Radio
from .safety import GoHeartbeat, SafetyController
from .tracking import MapBuilder, PairTracker, map_rmse, procrustes
from .types import HealthState, Scenario
from .world import World

RISK_CODE = {r: i for i, r in enumerate(RISKS)}


def healthy_state() -> HealthState:
    """A healthy, alert worker with fresh armband data (k_total = 1)."""
    return HealthState(t=0.0, risk="ok", psi=1.0, core=37.2, core_var=0.04, hr=90.0, hr_ok=True,
                       act_lvl="light", state="working")


# ---------------------------------------------------------------- log
@dataclass
class Log:
    """Everything one run produced. Arrays are indexed [frame, vehicle, worker]."""
    name: str
    label: str
    scenario: Scenario
    seed: int
    tech: str
    safety: bool
    brake_policy: str
    t: np.ndarray
    worker_ids: list
    vehicle_ids: list
    vspecs: list
    vpath_len: list
    wbody: list
    wheight: list
    wxy: np.ndarray             # (N, W, 2) body centre
    wfallen: np.ndarray         # (N, W)
    vpose: np.ndarray           # (N, V, 3)
    vv: np.ndarray              # (N, V) true speed
    vs: np.ndarray              # (N, V) arc length on the path
    vload: np.ndarray           # (N, V, 2) load position (nan if none)
    vswing: np.ndarray          # (N, V) pendulum angle, rad
    cmd: np.ndarray             # (N, V) decision code (GO 0, SLOW 1, STOP 2)
    act: np.ndarray             # (N, V) command applied at the actuator
    S_p: np.ndarray             # (N, V) protective distance of the reported worker
    r_dec: np.ndarray           # (N, V) range estimate of the reported worker
    ttc: np.ndarray             # (N, V)
    hb_ok: np.ndarray           # (N, V) False = fail-safe STOP
    worst: np.ndarray           # (N, V) worker index (-1 none)
    r_est: np.ndarray           # (N, V, W) PairTrack r (inf before the first range)
    r_true: np.ndarray          # (N, V, W) true tag -> nearest receiver distance
    var_r: np.ndarray           # (N, V, W)
    clear: np.ndarray           # (N, V, W) true clearance (metrics.clearance_matrix)
    k_total: np.ndarray         # (N, W)
    v_h: np.ndarray             # (N, W)
    extra_margin: np.ndarray    # (N, W)
    evade: np.ndarray           # (N, W) can_self_evade
    risk: np.ndarray            # (N, W) code into jos3_bridge.RISKS
    n_ok: np.ndarray            # (N,) delivered good ranges (worker tags)
    n_lost: np.ndarray          # (N,) lost ranges
    n_nlos: np.ndarray          # (N,) NLOS-flagged ranges
    map_rmse_w: np.ndarray      # (N,) worker map RMSE (nan without map)
    map_rmse_v: np.ndarray      # (N,)
    reason_idx: np.ndarray      # (N, V) index into reason_table
    reason_table: list
    frames: list                # viz frames (VIZ_HZ), empty when lean
    ctrl: dict                  # vehicle_id -> controller facts (a, T_r, swing, body_reach, ...)
    runtime_s: float = 0.0
    extra: dict = field(default_factory=dict)

    def reasons_at(self, k: int, i: int) -> list:
        return list(self.reason_table[int(self.reason_idx[k, i])])

    def metrics(self) -> Metrics:
        if "_metrics" not in self.extra:
            self.extra["_metrics"] = Metrics.from_log(self)
        return self.extra["_metrics"]

    def events(self) -> list:
        """[(t, vehicle_id, cmd, reasons)] at every change of the decision."""
        out = []
        for i, vid in enumerate(self.vehicle_ids):
            prev = None
            for k in range(len(self.t)):
                c = int(self.cmd[k, i])
                if c != prev:
                    out.append((float(self.t[k]), vid, ("GO", "SLOW", "STOP")[c],
                                self.reasons_at(k, i)))
                    prev = c
        out.sort(key=lambda e: e[0])
        return out


# ---------------------------------------------------------------- helpers
def _in_windows(t: float, windows, vid: str) -> bool:
    for w in windows or ():
        t0, t1 = float(w[0]), float(w[1])
        who = w[2] if len(w) > 2 else None
        if t0 <= t < t1 and (who is None or who == vid):
            return True
    return False


def _env_key(h: HealthState) -> tuple:
    return (h.risk, h.psi, h.core, h.core_var, h.hr, h.hr_ok, h.act_lvl, h.state, h.fall,
            h.alertness, h.stale_s > float(H["STALE_MAX_S"]))


def _ellipse(cov, rot: float, k: float = 2.0):
    """(semi-axis a, semi-axis b, angle) of the k-sigma ellipse of a 2x2 cov, rotated by rot."""
    sxx, sxy, syy = cov
    tr, det = sxx + syy, sxx * syy - sxy * sxy
    disc = math.sqrt(max(0.25 * tr * tr - det, 0.0))
    l1, l2 = 0.5 * tr + disc, max(0.5 * tr - disc, 0.0)
    ang = 0.5 * math.atan2(2.0 * sxy, sxx - syy)
    return k * math.sqrt(max(l1, 0.0)), k * math.sqrt(l2), ang + rot


def _to_world(pose, p):
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    return x + c * p[0] - s * p[1], y + s * p[0] + c * p[1]


def resolve(name_or_scenario: Any, **scen_kw):
    """-> (Scenario, HealthSource or None, label)."""
    if isinstance(name_or_scenario, Scenario):
        return name_or_scenario, None, name_or_scenario.name
    from .scenarios import SCENARIOS
    if name_or_scenario not in SCENARIOS:
        raise KeyError(f"unknown scenario {name_or_scenario!r}; known: {sorted(SCENARIOS)}")
    scen, health = SCENARIOS[name_or_scenario](**scen_kw)
    return scen, health, scen.meta.get("label", scen.name)


# ---------------------------------------------------------------- main entry
def run(name: Any, seed: int = 0, tech: Optional[str] = None, health: Any = None,
        safety: bool = True, brake_policy: Optional[str] = None, lean: bool = False,
        duration: Optional[float] = None, label: Optional[str] = None,
        overrides: Optional[dict] = None, on_tick: Any = None, realtime: Optional[float] = None,
        stop_event: Any = None, **scen_kw) -> Log:
    """Run one scenario and return its Log.

    name: scenario name (scenarios.SCENARIOS) or a types.Scenario.
    seed: master seed; world and radio draw from independent child streams.
    tech: override the ranging tech ("uwb_twr" | "wifi_ftm" | "ble_rssi").
    health: any types.HealthSource (e.g. jos3_bridge.Jos3JsonlHealth), or a preset name of
        scenarios.HEALTH_PRESETS ("healthy", "danger", "impaired"); default = the scenario's
        own source, else a healthy StaticHealth.
    safety: False = no-safety baseline (vehicles keep GO).
    brake_policy: "spec" | "best" (default: scenario.meta or "spec").
    lean: skip the viz frames (Monte Carlo).
    overrides: radio/world/track/map parameter overrides {full_name: value}.
    on_tick: callable(t, decisions, health) after the decision loop of every tick (live use).
    realtime: r > 0 paces the loop to r sim-s per wall-s (perf_counter + sleep, no sleep when behind).
    stop_event: threading.Event; when set the run stops early and the Log is cut to the ticks done.
    scen_kw: passed to the scenario function (variants, e.g. tag_side="right").
    """
    t_wall = time.perf_counter()
    if isinstance(health, str):                   # a scenario health preset name
        scen_kw["health"], health = health, None
    if brake_policy is not None:                  # scenarios that label the policy read it
        scen_kw.setdefault("brake_policy", brake_policy)
    if tech is not None:                          # scenarios that tune geometry per tech read it
        scen_kw.setdefault("tech", tech)
    scen, scen_health, scen_label = resolve(name, **scen_kw)
    scen = dataclasses.replace(scen)
    if scen.meta.get("overrides"):               # scenario defaults under the explicit overrides
        merged = dict(scen.meta["overrides"])
        merged.update(overrides or {})
        overrides = merged
    if tech is not None:
        scen.tech = tech
    if duration is not None:
        scen.duration = float(duration)
    health = health if health is not None else (scen_health or StaticHealth(healthy_state()))
    bp = brake_policy or scen.meta.get("brake_policy", "spec")

    ss = np.random.SeedSequence(int(seed))
    rng_world, rng_radio = (np.random.default_rng(s) for s in ss.spawn(2))
    world = World(scen, rng_world, overrides)
    radio = Radio.from_scenario(scen, rng_radio, overrides)   # reads scen.dropouts

    wids = [w.id for w in scen.workers]
    vids = [v.id for v in scen.vehicles]
    wspec = {w.id: w for w in scen.workers}
    W, V = len(wids), len(vids)
    ctrls = {v.id: SafetyController(v, P, tech=scen.tech, brake_policy=bp) for v in scen.vehicles}
    hbs = {vid: GoHeartbeat(P.GO_TIMEOUT) for vid in vids}
    trackers = {(w, v.id): PairTracker(w, v, overrides) for w in wids for v in scen.vehicles}
    mapb = (MapBuilder(scen.map_mode, scen.vehicles, scen.anchors, wids, overrides)
            if scen.map_mode else None)
    smap = None
    if mapb is not None and scen.meta.get("sitemap"):
        from .sitemap import SiteMapper
        smap = SiteMapper.for_scenario(scen, overrides)
    smap_stride = max(1, int(round(1.0 / (smap.sample_hz * scen.dt)))) if smap else 0
    smap_score = max(1, int(round(1.0 / scen.dt))) if smap else 0
    track_tools = any(v.kind or v.stops for v in scen.vehicles)
    lm_ids = [a.id for a in scen.anchors if not a.known] if mapb is not None else []
    lm_truth = {a.id: (a.x, a.y) for a in scen.anchors if not a.known}   # scoring only

    roster_spec = {w: (0.0, math.inf) for w in wids}
    roster_spec.update({w: (float(a), float(b)) for w, (a, b) in
                        (scen.meta.get("roster") or {}).items() if w in roster_spec})

    def roster_at(t_: float) -> list:
        return [w for w in wids if roster_spec[w][0] <= t_ < roster_spec[w][1]]

    dt = scen.dt
    N = int(round(scen.duration / dt))
    stride = max(1, int(round(1.0 / (P.VIZ_HZ * dt))))
    f64 = lambda *s: np.full(s, np.nan)          # noqa: E731
    t_arr = np.zeros(N)
    wxy, wfallen = f64(N, W, 2), np.zeros((N, W), bool)
    vpose, vv, vs = f64(N, V, 3), f64(N, V), f64(N, V)
    vload, vswing = f64(N, V, 2), np.zeros((N, V))
    cmd_a, act_a = np.zeros((N, V), np.int8), np.zeros((N, V), np.int8)
    S_p_a, r_dec, ttc_a = f64(N, V), f64(N, V), f64(N, V)
    hb_ok = np.ones((N, V), bool)
    worst_a = np.full((N, V), -1, np.int16)
    r_est, r_true, var_r, clear = f64(N, V, W), f64(N, V, W), f64(N, V, W), f64(N, V, W)
    k_tot, v_h, xm = f64(N, W), f64(N, W), f64(N, W)
    evade, risk = np.ones((N, W), bool), np.zeros((N, W), np.int8)
    n_ok, n_lost, n_nlos = np.zeros(N, np.int32), np.zeros(N, np.int32), np.zeros(N, np.int32)
    m_w, m_v = f64(N), f64(N)
    m_lm = f64(N) if lm_ids else None
    vtool = np.zeros((N, V, 4)) if track_tools else None
    vact = np.zeros((N, V), np.int8) if track_tools else None     # truth cmd_active (after delay)
    reason_idx = np.zeros((N, V), np.int32)
    reason_table: list = [("baseline: no safety layer, vehicle keeps GO",)]
    reason_map = {reason_table[0]: 0}
    frames: list = []
    net_heard: dict = {}                         # worker -> last time any receiver heard its tag
    env_cache: dict = {}
    vpath_len = [world.vehicles[v].total for v in vids]
    cmds: dict = {}
    est = None
    pace = float(realtime) if realtime is not None and float(realtime) > 0 else None
    t_pace0 = time.perf_counter()
    n_done = N

    for k in range(N):
        if stop_event is not None and stop_event.is_set():
            n_done = k
            break
        truth = world.step(dt, cmds)
        t = truth.t
        t_arr[k] = t
        meas = radio.measure(truth)
        tag_meas = [m for m in meas if m.tag_id in wspec]
        for m in tag_meas:                      # tag alive on the network (any anchor / receiver)
            if m.ok and m.t > net_heard.get(m.tag_id, -math.inf):
                net_heard[m.tag_id] = m.t
        n_ok[k] = sum(1 for m in tag_meas if m.ok)
        n_lost[k] = sum(1 for m in tag_meas if not m.ok)
        n_nlos[k] = sum(1 for m in tag_meas if m.ok and m.nlos_flag)

        # health -> envelopes
        envs = {}
        hs = {}
        for j, wid in enumerate(wids):
            h = health.get(t, wid)
            hs[wid] = h
            key = (wid, _env_key(h))
            env = env_cache.get(key)
            if env is None:
                env = envelope(h, height=wspec[wid].height)
                env_cache[key] = env
            envs[wid] = env
            k_tot[k, j], v_h[k, j], xm[k, j] = env.k_total, env.v_h, env.extra_margin
            evade[k, j] = env.can_self_evade
            risk[k, j] = RISK_CODE.get(h.risk, RISK_CODE["unknown"])

        # trackers
        tracks: dict = {vid: [] for vid in vids}
        for (wid, vid), trk in trackers.items():
            tr = trk.update(meas, envs[wid], t=t)
            tracks[vid].append(tr)
            i, j = vids.index(vid), wids.index(wid)
            r_est[k, i, j], var_r[k, i, j] = tr.r, tr.var_r

        odom = world.odometry()
        if mapb is not None:
            est = mapb.update(meas, odom, t=t, q_scale={w: envs[w].q_scale for w in wids})
            tw = {wid: (truth.workers[wid].x, truth.workers[wid].y) for wid in wids}
            tv = {vid: (truth.vehicles[vid].x, truth.vehicles[vid].y) for vid in vids}
            m_w[k], m_v[k] = map_rmse(est, tw), map_rmse(est, tv)
            if m_lm is not None:
                loc = [a for a, L in mapb.lm.items() if L["t_located"] is not None]
                m_lm[k] = map_rmse(est, lm_truth, loc) if loc else np.nan

        # decisions -> GO link -> actuator
        decs: dict = {}
        for i, vid in enumerate(vids):
            ctrl = ctrls[vid]
            if safety:
                pose = None
                if est is not None and est.mode == "anchored" and vid in est.nodes:
                    nd = est.nodes[vid]
                    pose = (nd.x, nd.y, odom[vid].heading)
                dec = ctrl.decide(t, tracks[vid], envs, v_now=odom[vid].v, pose=pose,
                                  roster=roster_at(t), net_heard=net_heard)
                decs[vid] = dec
                if not _in_windows(t, scen.go_drops, vid):
                    hbs[vid].receive(t, dec.cmd)
                applied = hbs[vid].command(t)
                cmds[vid] = (applied, ctrl.a)
                cmd_a[k, i], act_a[k, i] = CMD_CODE[dec.cmd], CMD_CODE[applied]
                S_p_a[k, i], r_dec[k, i], ttc_a[k, i] = dec.S_p, dec.r, dec.ttc
                hb_ok[k, i] = dec.heartbeat_ok
                worst_a[k, i] = wids.index(dec.worst_worker) if dec.worst_worker in wids else -1
                reasons = list(dec.reasons)
                if applied != dec.cmd:
                    reasons.insert(0, f"actuator: no GO for > GO_TIMEOUT {P.GO_TIMEOUT:g} s "
                                      f"(GO link lost) -> {applied}")
                key = tuple(reasons)
                if key not in reason_map:
                    reason_map[key] = len(reason_table)
                    reason_table.append(key)
                reason_idx[k, i] = reason_map[key]
            else:
                cmds[vid] = ("GO", ctrl.a)
        if smap is not None:                      # site map: estimates + decisions only
            smap.note_decisions(t, est, decs)
            if k % smap_stride == smap_stride - 1:
                smap.update(est, t, decs)
                if k % smap_score == smap_score - 1:  # 1 Hz scoring against simulated truth
                    smap.score_sample(t, {w: (truth.workers[w].x, truth.workers[w].y)
                                          for w in wids}, lm_truth, rmse_w=m_w[k],
                                      rmse_lm=None if m_lm is None else m_lm[k])
                else:
                    smap.truth_sample(t, {w: (truth.workers[w].x, truth.workers[w].y)
                                          for w in wids})
        if on_tick is not None:
            on_tick(t, decs, hs)

        # truth log
        for j, wid in enumerate(wids):
            w = truth.workers[wid]
            wxy[k, j] = (w.x, w.y)
            wfallen[k, j] = w.fallen
        rxs = truth.receivers()
        for i, vid in enumerate(vids):
            vt = truth.vehicles[vid]
            vpose[k, i] = (vt.x, vt.y, vt.heading)
            vv[k, i], vs[k, i], vswing[k, i] = vt.v, vt.s, vt.swing
            if vtool is not None:
                vtool[k, i] = (P.TASK_NAMES.index(vt.task) if vt.task in P.TASK_NAMES else 0,
                               vt.tool_a, vt.tool_b, vt.tool_c)
                vact[k, i] = CMD_CODE[vt.cmd_active]
            if vt.load_x is not None:
                vload[k, i] = (vt.load_x, vt.load_y)
            for j, wid in enumerate(wids):
                w = truth.workers[wid]
                r_true[k, i, j] = min(math.hypot(w.tag_x - x, w.tag_y - y)
                                      for _, x, y in vt.receivers)
        clear[k] = clearance_matrix(truth, vids, wids)

        if not lean and k % stride == 0:
            frames.append(_viz_frame(truth, wids, vids, trackers, ctrls, envs, est, scen,
                                     k, cmd_a, act_a, S_p_a, reason_idx, safety, t, risk[k]))

        if pace is not None:                     # live: r sim-s per wall-s, never sleep when behind
            wait = t_pace0 + t / pace - time.perf_counter()
            if wait > 0:
                if stop_event is not None:
                    stop_event.wait(wait)
                else:
                    time.sleep(wait)

    stopped_early = n_done < N
    extra_arrays = {}
    if vtool is not None:
        extra_arrays["vtool"] = vtool[:n_done].copy() if stopped_early else vtool
        extra_arrays["vact"] = vact[:n_done].copy() if stopped_early else vact
    if m_lm is not None:
        extra_arrays["map_rmse_lm"] = m_lm[:n_done].copy() if stopped_early else m_lm
    if smap is not None:
        smap.set_landmark_info(mapb.landmark_info())
        extra_arrays["sitemap"] = smap.export(radio_load=radio.n_sent / max(scen.duration, 1e-9))
        extra_arrays["landmark_states"] = mapb.landmark_states()
    if stopped_early:                            # cut every per-tick array to the ticks done
        n = n_done
        (t_arr, wxy, wfallen, vpose, vv, vs, vload, vswing, cmd_a, act_a, S_p_a, r_dec, ttc_a, hb_ok,
         worst_a, r_est, r_true, var_r, clear, k_tot, v_h, xm, evade, risk, n_ok, n_lost, n_nlos, m_w,
         m_v, reason_idx) = (a[:n].copy() for a in (
            t_arr, wxy, wfallen, vpose, vv, vs, vload, vswing, cmd_a, act_a, S_p_a, r_dec, ttc_a, hb_ok,
            worst_a, r_est, r_true, var_r, clear, k_tot, v_h, xm, evade, risk, n_ok, n_lost, n_nlos, m_w,
            m_v, reason_idx))

    ctrl_info = {}
    for v in scen.vehicles:
        c = ctrls[v.id]
        ctrl_info[v.id] = dict(a=c.a, a_eff=c.a_eff, T_r=c.T_r, swing=c.swing,
                               body_reach=c.body_reach, C_static=c.C_static,
                               footprint=np.round(c.footprint, 3).tolist(),
                               receivers=[list(r) for r in v.receivers], path=v.path,
                               v_cruise=v.v_cruise, v_slow=v.v_slow, length=v.length,
                               width=v.width, pendulum_L=v.pendulum_L, pendulum_x=v.pendulum_x,
                               mass=v.mass, kind=c.kind)
    return Log(
        name=scen.name, label=label or scen_label, scenario=scen, seed=int(seed), tech=scen.tech,
        safety=safety, brake_policy=bp, t=t_arr, worker_ids=wids, vehicle_ids=vids,
        vspecs=list(scen.vehicles), vpath_len=vpath_len,
        wbody=[wspec[w].body_radius for w in wids], wheight=[wspec[w].height for w in wids],
        wxy=wxy, wfallen=wfallen, vpose=vpose, vv=vv, vs=vs, vload=vload, vswing=vswing,
        cmd=cmd_a, act=act_a, S_p=S_p_a, r_dec=r_dec, ttc=ttc_a, hb_ok=hb_ok, worst=worst_a,
        r_est=r_est, r_true=r_true, var_r=var_r, clear=clear, k_total=k_tot, v_h=v_h,
        extra_margin=xm, evade=evade, risk=risk, n_ok=n_ok, n_lost=n_lost, n_nlos=n_nlos,
        map_rmse_w=m_w, map_rmse_v=m_v, reason_idx=reason_idx, reason_table=reason_table,
        frames=frames, ctrl=ctrl_info, runtime_s=time.perf_counter() - t_wall,
        extra=dict(health=type(health).__name__, radio_sent=radio.n_sent,
                   radio_lost=radio.n_lost,
                   sprint_t0={w: world.workers[w].sprint_t0 for w in wids}, **extra_arrays,
                   **({"stopped_early": True, "ticks_done": n_done, "ticks_planned": N}
                      if stopped_early else {})),
    )


def _viz_frame(truth, wids, vids, trackers, ctrls, envs, est, scen, k, cmd_a, act_a, S_p_a,
               reason_idx, safety, t, risk_row) -> dict:
    """Compact per-frame record for viz.py (world frame, rounded)."""
    R = lambda x: round(float(x), 2) if math.isfinite(x) else 0.0   # noqa: E731
    fr: dict = {"t": round(t, 2), "w": [], "v": [], "est": [], "rings": [], "reach": [],
                "sweep": [], "map": []}
    for j, wid in enumerate(wids):
        w = truth.workers[wid]
        env = envs[wid]
        fr["w"].append([R(w.x), R(w.y), R(w.facing), int(w.fallen), R(w.tag_x), R(w.tag_y),
                        round(env.k_total, 2), int(env.can_self_evade), int(risk_row[j])])
    for i, vid in enumerate(vids):
        vt = truth.vehicles[vid]
        ctrl = ctrls[vid]
        rx = [[R(x), R(y)] for _, x, y in vt.receivers]
        load = [R(vt.load_x), R(vt.load_y), R(vt.pivot_x), R(vt.pivot_y)] \
            if vt.load_x is not None else None
        sp = S_p_a[k, i]
        if not safety or not math.isfinite(sp):
            sp = ctrl.protective_distance(vt.v)[0]
        fr["v"].append([R(vt.x), R(vt.y), R(vt.heading), R(vt.v), int(cmd_a[k, i]),
                        R(sp), int(act_a[k, i]), rx, load, int(reason_idx[k, i]),
                        round(float(vt.swing), 3)])
        pose = (vt.x, vt.y, vt.heading)
        if vt.v > 1e-3 and len(scen.vehicles[i].path) >= 2:
            sw = swept_until_stop(pose, scen.vehicles[i].path, vt.v, ctrl.a, ctrl.T_r,
                                  P.SWEEP_DT * 2, ctrl.footprint)
            hull = convex_hull(np.vstack([p for _, p in sw]))
            fr["sweep"].append([i, [[R(x), R(y)] for x, y in hull]])
    # estimated workers: vehicle-frame rel_xy shown with the vehicle's TRUE pose (display only)
    for j, wid in enumerate(wids):
        best = None
        for i, vid in enumerate(vids):
            trk = trackers[(wid, vid)]
            tr = trk.track(t)
            if not math.isfinite(tr.r):
                continue
            if best is None or tr.r < best[1].r:
                best = (i, tr, trk)
        if best is None:
            continue
        i, tr, trk = best
        vt = truth.vehicles[vids[i]]
        pose = (vt.x, vt.y, vt.heading)
        ctrl = ctrls[vids[i]]
        tau = ctrl.T_r + stop_time(vt.v, ctrl.a)
        rad = reachable_radius(envs[wid], tau)
        if tr.rel_xy is not None and tr.rel_cov is not None:
            ex, ey = _to_world(pose, tr.rel_xy)
            a, b, ang = _ellipse(tr.rel_cov, vt.heading)
            fr["est"].append([j, i, R(ex), R(ey), R(min(a, 50)), R(min(b, 50)), R(ang)])
            fr["reach"].append([j, R(ex), R(ey), R(rad)])
        elif trk.last_rx is not None:
            mount = trk.mounts[trk.last_rx]
            rx_w = _to_world(pose, mount)
            fr["rings"].append([j, i, R(rx_w[0]), R(rx_w[1]), R(tr.r)])
    if est is not None and est.nodes:
        nodes = {nid: nd for nid, nd in est.nodes.items() if "/" not in nid}
        ids = list(nodes)
        X = np.array([[nodes[n].x, nodes[n].y] for n in ids])
        if est.mode == "relative":
            tru = {**{w: (truth.workers[w].x, truth.workers[w].y) for w in wids},
                   **{v: (truth.vehicles[v].x, truth.vehicles[v].y) for v in vids}}
            common = [n for n in ids if n in tru]
            if len(common) >= 3:
                Y = np.array([tru[n] for n in common])
                Xc = np.array([[nodes[n].x, nodes[n].y] for n in common])
                R_, tvec, _ = procrustes(Xc, Y, allow_reflection=True)
                X = X @ R_ + tvec
        for n, (x, y) in zip(ids, X):
            cov = nodes[n].cov
            a, b, ang = _ellipse(cov, 0.0)
            fr["map"].append([n, R(x), R(y), R(min(a, 20)), R(min(b, 20)), R(ang)])
    return fr
