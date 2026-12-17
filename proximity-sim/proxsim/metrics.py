"""Scenario metrics computed from ground truth (never from the estimators).

Clearance (per frame, per vehicle x worker), metres:
    worker = disc around the body centre, radius body_radius while standing; a fallen worker
             is a disc of radius max(body_radius, height / 2) (bounding disc of a body lying in
             an unknown direction around its centre).
    vehicle = footprint rectangle (length x width at the true pose) plus the hanging load as a
             disc of radius LOAD_RADIUS at its true (swinging) position.
    clearance = min(distance to rectangle, distance to load disc) - worker radius.
    collision = clearance <= 0 at any frame (SPEC). `moving_contact` additionally requires the
             vehicle to be moving (speed > V_STOPPED), i.e. the machine hit the person.

Stops: first STOP time, STOP count (transitions into STOP of the controller decision), and the
share of time the decision was STOP.

Nuisance stops (approximate, documented): for each transition into STOP at time t_s we replay a
no-intervention counterfactual: the vehicle drives on along its planned path from its true arc
length at t_s at its planned speed v_cruise (as if no safety layer acted from t_s on; the speed
jump is not rate-limited, which errs toward "needed"), for NUISANCE_HORIZON seconds, with the
load hanging at rest. Workers follow their logged true
trajectories (scripted in these scenarios, so they do not depend on the vehicle). If the minimum
counterfactual clearance stays > NUISANCE_CLEAR the STOP is counted as a nuisance stop.
Limits: ignores other STOP reasons that might still be justified (lost data), and a worker who
would have reacted to the machine.

Stop not needed (% of the run, availability): the same counterfactual, but for EVERY frame in
which the decision is STOP: drive on from the true arc length of that frame at v_cruise for
NUISANCE_HORIZON; if the clearance stays > NUISANCE_CLEAR the frame counts. A machine that stops
once and never resumes after the worker has left gets a high value here even with 0 nuisance
stops (the nuisance count only looks at the moment a stop starts).

Not safety-certified. A design-study metric set.
"""
from __future__ import annotations

import math
from dataclasses import asdict, dataclass, field
from typing import Optional

import numpy as np

from .params import P
from .predict import pose_on_path

CMD_NAMES = ("GO", "SLOW", "STOP")
CMD_CODE = {c: i for i, c in enumerate(CMD_NAMES)}


# ---------------------------------------------------------------- geometry
def rect_distance(px, py, cx, cy, yaw, length, width):
    """Distance from point(s) (px, py) to a yawed rectangle centred at (cx, cy); 0 inside.
    Works on scalars or numpy arrays (broadcast)."""
    c, s = np.cos(yaw), np.sin(yaw)
    dx, dy = np.asarray(px) - cx, np.asarray(py) - cy
    lx = np.abs(c * dx + s * dy) - 0.5 * length
    ly = np.abs(-s * dx + c * dy) - 0.5 * width
    return np.hypot(np.maximum(lx, 0.0), np.maximum(ly, 0.0))


def worker_radius(body_radius: float, height: float, fallen: bool) -> float:
    return max(body_radius, 0.5 * height) if fallen else body_radius


def clearance_matrix(truth, vehicle_ids, worker_ids, load_radius: Optional[float] = None):
    """(V, W) true clearance between every vehicle hazard set and every worker body."""
    lr = P.LOAD_RADIUS if load_radius is None else load_radius
    out = np.full((len(vehicle_ids), len(worker_ids)), np.inf)
    for j, wid in enumerate(worker_ids):
        w = truth.workers[wid]
        rw = worker_radius(w.body_radius, w.height, w.fallen)
        for i, vid in enumerate(vehicle_ids):
            v = truth.vehicles[vid]
            d = float(rect_distance(w.x, w.y, v.x, v.y, v.heading, v.length, v.width))
            if v.load_x is not None:
                d = min(d, math.hypot(w.x - v.load_x, w.y - v.load_y) - lr)
            out[i, j] = d - rw
    return out


# ---------------------------------------------------------------- metrics
@dataclass
class StopInfo:
    t: float
    vehicle: str
    cmd_before: str
    cf_clearance: float           # min counterfactual (no-stop) clearance over the horizon
    nuisance: bool
    reasons: list = field(default_factory=list)


@dataclass
class Metrics:
    name: str
    tech: str
    safety: bool
    collision: bool
    moving_contact: bool
    min_clearance: float
    t_min_clearance: float
    min_pair: tuple
    first_stop_t: float           # nan if never
    stop_count: int
    pct_stopped: float            # % of frames with decision STOP (mean over vehicles)
    nuisance_stops: int
    stops: list
    failsafe_frames: int          # frames with heartbeat_ok False (any vehicle)
    extra: dict = field(default_factory=dict)
    unneeded_stop_pct: float = 0.0   # % of frames STOP while the no-stop counterfactual stays clear

    @classmethod
    def from_log(cls, log) -> "Metrics":
        clr = log.clear                           # (N, V, W)
        N = len(log.t)
        if clr.size:
            flat = int(np.argmin(clr))
            k, i, j = np.unravel_index(flat, clr.shape)
            min_c = float(clr[k, i, j])
            t_min = float(log.t[k])
            pair = (log.vehicle_ids[i], log.worker_ids[j])
            moving = (log.vv[:, :, None] > P.V_STOPPED) & (clr <= 0.0)
        else:
            min_c, t_min, pair, moving = math.inf, math.nan, ("", ""), np.zeros(1, bool)
        stop = log.cmd == CMD_CODE["STOP"]        # (N, V)
        any_stop = np.nonzero(stop.any(axis=1))[0]
        first = float(log.t[any_stop[0]]) if len(any_stop) else math.nan
        stops = nuisance_analysis(log) if log.safety else []
        return cls(
            name=log.name, tech=log.tech, safety=log.safety,
            collision=bool(min_c <= 0.0), moving_contact=bool(moving.any()),
            min_clearance=min_c, t_min_clearance=t_min, min_pair=pair,
            first_stop_t=first, stop_count=len(stops),
            pct_stopped=float(100.0 * stop.mean()) if N else 0.0,
            nuisance_stops=sum(1 for s in stops if s.nuisance), stops=stops,
            failsafe_frames=int((~log.hb_ok).any(axis=1).sum()) if N else 0,
            unneeded_stop_pct=unneeded_stop_pct(log) if log.safety else 0.0,
        )

    def first_stop_reasons(self) -> list:
        return self.stops[0].reasons if self.stops else []

    def to_dict(self) -> dict:
        d = asdict(self)
        d["stops"] = [asdict(s) for s in self.stops]
        return d


def nuisance_analysis(log) -> list:
    """One StopInfo per transition into STOP (see module docstring for the method)."""
    dt = float(log.t[1] - log.t[0]) if len(log.t) > 1 else P.SIM_DT
    H = int(round(P.NUISANCE_HORIZON / dt))
    lr = P.LOAD_RADIUS
    out = []
    W = len(log.worker_ids)
    radii = np.array([[worker_radius(log.wbody[j], log.wheight[j], bool(f)) for j, f in
                       enumerate(row)] for row in log.wfallen]) if W else np.zeros((len(log.t), 0))
    for i, vid in enumerate(log.vehicle_ids):
        spec = log.vspecs[i]
        cmds = log.cmd[:, i]
        for k in range(1, len(cmds)):
            if cmds[k] != CMD_CODE["STOP"] or cmds[k - 1] == CMD_CODE["STOP"]:
                continue
            before = CMD_NAMES[int(cmds[k - 1])]
            v_cf = spec.v_cruise
            s0 = float(log.vs[k, i])
            k1 = min(len(log.t), k + H + 1)
            taus = log.t[k:k1] - log.t[k]
            total = log.vpath_len[i]
            best = math.inf
            if W:
                for n, tau in enumerate(taus):
                    s = min(s0 + v_cf * tau, total)
                    x, y, yaw = pose_on_path(s, spec.path) if total > 0 else \
                        (spec.path[0][0], spec.path[0][1], 0.0)
                    wx, wy = log.wxy[k + n, :, 0], log.wxy[k + n, :, 1]
                    d = rect_distance(wx, wy, x, y, yaw, spec.length, spec.width)
                    if spec.pendulum_L > 0:
                        px = x + math.cos(yaw) * spec.pendulum_x
                        py = y + math.sin(yaw) * spec.pendulum_x
                        d = np.minimum(d, np.hypot(wx - px, wy - py) - lr)
                    best = min(best, float(np.min(d - radii[k + n])))
            reasons = log.reasons_at(k, i)
            out.append(StopInfo(float(log.t[k]), vid, before, best,
                                bool(best > P.NUISANCE_CLEAR), reasons))
    out.sort(key=lambda s: s.t)
    return out


def _poses_on_path(s: np.ndarray, path) -> tuple:
    """Vectorised pose_on_path for arc lengths s (any shape), clipped to the path."""
    pts = np.asarray(path, dtype=float).reshape(-1, 2)
    seg = np.diff(pts, axis=0)
    seg_len = np.hypot(seg[:, 0], seg[:, 1])
    keep = seg_len > 1e-9
    pts = np.vstack([pts[:1], pts[1:][keep]])
    seg, seg_len = seg[keep], seg_len[keep]
    if not len(seg):
        z = np.zeros_like(s)
        return z + pts[0, 0], z + pts[0, 1], z
    cum = np.concatenate([[0.0], np.cumsum(seg_len)])
    s = np.clip(s, 0.0, cum[-1])
    k = np.clip(np.searchsorted(cum, s, side="right") - 1, 0, len(seg) - 1)
    u = seg[k] / seg_len[k][..., None]
    p = pts[k] + u * (s - cum[k])[..., None]
    return p[..., 0], p[..., 1], np.arctan2(u[..., 1], u[..., 0])


def unneeded_stop_pct(log) -> float:
    """% of frames (mean over vehicles) with decision STOP whose no-stop counterfactual from that
    frame (drive on at v_cruise for NUISANCE_HORIZON) keeps every worker > NUISANCE_CLEAR away."""
    N, W = len(log.t), len(log.worker_ids)
    if N == 0 or W == 0:
        return 0.0
    dt = float(log.t[1] - log.t[0]) if N > 1 else P.SIM_DT
    H = int(round(P.NUISANCE_HORIZON / dt))
    lr = P.LOAD_RADIUS
    radii = np.array([[worker_radius(log.wbody[j], log.wheight[j], bool(f)) for j, f in
                       enumerate(row)] for row in log.wfallen])            # (N, W)
    taus = np.arange(H + 1) * dt
    out = []
    for i in range(len(log.vehicle_ids)):
        spec = log.vspecs[i]
        ks = np.nonzero(log.cmd[:, i] == CMD_CODE["STOP"])[0]
        if not len(ks):
            out.append(0.0)
            continue
        idx = np.minimum(ks[:, None] + np.arange(H + 1)[None, :], N - 1)   # (K, H+1)
        valid = (ks[:, None] + np.arange(H + 1)[None, :]) < N
        s = log.vs[ks, i][:, None] + spec.v_cruise * taus[None, :]
        x, y, yaw = _poses_on_path(s, spec.path)
        best = np.full(len(ks), np.inf)
        for j in range(W):
            wx, wy = log.wxy[idx, j, 0], log.wxy[idx, j, 1]
            d = rect_distance(wx, wy, x, y, yaw, spec.length, spec.width)
            if spec.pendulum_L > 0:
                px = x + np.cos(yaw) * spec.pendulum_x
                py = y + np.sin(yaw) * spec.pendulum_x
                d = np.minimum(d, np.hypot(wx - px, wy - py) - lr)
            d = np.where(valid, d - radii[idx, j], np.inf)
            best = np.minimum(best, d.min(axis=1))
        out.append(100.0 * float(np.sum(best > P.NUISANCE_CLEAR)) / N)
    return float(np.mean(out))


def summarize_mc(ms: list) -> dict:
    """Aggregate a list of Metrics from Monte Carlo seeds."""
    if not ms:
        return {}
    fs = np.array([m.first_stop_t for m in ms], float)
    return dict(
        n=len(ms),
        collisions=sum(m.collision for m in ms),
        collision_rate=float(np.mean([m.collision for m in ms])),
        min_clearance=float(min(m.min_clearance for m in ms)),
        mean_min_clearance=float(np.mean([m.min_clearance for m in ms])),
        first_stop_mean=float(np.nanmean(fs)) if np.isfinite(fs).any() else math.nan,
        nuisance_mean=float(np.mean([m.nuisance_stops for m in ms])),
        stops_mean=float(np.mean([m.stop_count for m in ms])),
        pct_stopped_mean=float(np.mean([m.pct_stopped for m in ms])),
        unneeded_mean=float(np.mean([m.unneeded_stop_pct for m in ms])),
    )
