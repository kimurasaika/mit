"""Estimators from ranges only (no GPS, never reads truth).

(a) PairTracker(worker_id, vehicle_spec): Kalman filter on x = [r, rdot] for one (worker, vehicle)
    pair. r = range from the tag to the CLOSEST receiver on that vehicle (min over the receivers of
    one round; min of continuous distances is continuous, and NLOS bias is positive, so the min also
    prefers a LOS receiver).
    - process model: constant range-rate, white-noise accel PSD q = track.q_rel * q_scale
      (q_scale from HumanEnvelope: a less predictable worker -> faster-growing uncertainty).
    - NLOS: a flagged range gets sigma^2 += (nlos_inflate_sigma + nlos_inflate_frac * r)^2.
    - innovation gate (chi2, 1 dof) is ASYMMETRIC: a range that is too LONG is rejected (UWB errors
      are mostly positive NLOS bias). After soft_reject_n long rejects in a row the range is retried
      as an undetected NLOS range (inflated); after reset_reject_n the filter re-initialises.
      A range that is too SHORT is never thrown away: it is treated as a manoeuvre (P inflated so
      the filter jumps toward it). Safety direction: closer wins.
    - latency: the posterior lives at the last measurement time; outputs are extrapolated to the
      query time, so late measurements (FTM ~0.35 s) are used at their own time stamp.
    - packet loss: ok=False ranges are counted and skipped; the prediction keeps running and var_r
      grows. Staleness is visible in PairTrack.last_meas_t (safety owns the fail-safe).
    rel_xy: with >=2 receivers in one round, nonlinear least squares in the VEHICLE frame.
      Candidates come from the two-circle intersection of the widest-baseline receiver pair, each
      refined by Gauss-Newton on all receivers. If the best two candidates fit equally well
      (cost difference < gate_chi2_2d: always the case with 2 receivers or collinear receivers), the
      mirror ambiguity is resolved CONSERVATIVELY: pick the candidate nearer to the vehicle's
      forward path (ray from the front bumper (length/2, 0) along +x). Exact ties (receivers on the
      centre line, mirrors at (x, +-y)) keep continuity with the previous estimate. Covariance is
      (J^T W J)^-1 at the chosen point; it blows up when the worker is near the receiver baseline.

(b) MapBuilder(mode, vehicles, anchors, worker_ids): live 2D map.
    'anchored' (>=3 anchors with known positions define the frame):
      vehicles = 2-state EKF [x, y] per vehicle, predicted with odometry (speed + heading with noise
      and drift), updated by ranges receiver->anchor and receiver->other vehicle's receiver (the
      other vehicle's uncertainty is added to R; cross-correlation ignored, so slightly
      over-confident). Initialised by multilateration from >=3 anchors.
      workers = 4-state EKF [x, y, vx, vy] constant velocity (q = map.q_worker * q_scale), ranges to
      every receiver; a vehicle receiver's position uncertainty (vehicle P + heading sigma) is added
      to R. Late ranges use the receiver position back-propagated along the odometry velocity.
      Initialised by multilateration from >=3 non-collinear receivers.
      Track integrity check (map.wk_check_hz > 0; 0 = off, every farm scenario): at that rate a
      worker's predicted position is compared with its own ranges of the last map.init_buffer_age
      s (>= 4 references, not collinear). When their RMS residual exceeds map.wk_check_rms, a
      fresh multilateration of the same ranges fits below half of that, and the two positions are
      more than map.wk_check_rms apart, the EKF restarts at the fix (a track that locked onto a
      wrong solution, e.g. pulled by one biased range at 10 Hz while the anchors report at 2 Hz).
    Crowd-located anchors (AnchorSpec.known=False, anchored mode only): their positions are NOT
      given to the estimator (only the radio uses the true mounts). Each is a 2-state landmark
      [x, y] with states searching (no estimate) -> rough -> located (2-sigma major axis first
      below map.lm_located_2sigma; from then on it is a reference like a surveyed anchor).
      "Better-known end teaches": a range between a landmark and a worker with an EKF (or a
      receiver of an initialised vehicle) updates the LANDMARK when the landmark is not located
      or the teacher's covariance trace is smaller than the landmark's (and the teacher's own
      2-sigma major axis is below map.lm_teacher_2sigma); otherwise it updates the worker /
      vehicle as for a surveyed anchor, with the landmark covariance added to R. Each range is
      used in one direction only; cross-correlations are ignored. Correlated errors are bounded
      per link (map.lm_link_window, a link = landmark + one worker, or + one machine's receivers
      as one rigid body): the teacher's position error and an NLOS bias stay the same for many
      ranges, so the ranges of one link inside the window share that persistent part once (it is
      multiplied by their number in R); a link flagged NLOS inside the window is NLOS for every
      range; a node the landmark corrected does not teach it back inside the window. Without
      these bounds the 2-sigma of a landmark taught by a standing worker with an undetected NLOS
      bias was 5x smaller than its true error (seed 0, U1: 0.15 m vs 0.74 m); the 3-sigma
      consistency of every located landmark is a test (test_construction).
      A teacher's track must be map.lm_teacher_settle s old (a fresh track is over-confident).
      First fix: >= map.lm_init_min_obs teacher observations younger than map.lm_init_age from
      >= 3 links whose teacher positions span >= map.lm_init_spread in BOTH principal directions
      (blocks the straight-line mirror fix), multilaterated (same per-link weighting), accepted
      when the RMS residual < 3 sigma. Provenance (landmark_info): first range time and the observations used
      by kind (armband walking > 0.3 m/s estimated, armband standing, machine receiver).
    'relative' (no anchors): classical MDS on the node range matrix (nodes = vehicle receivers +
      worker tags; intra-vehicle receiver spacings are known; worker-worker ranges are missing and
      are filled by graph shortest paths), refined by weighted SMACOF on the measured entries only,
      then Procrustes (rotation + reflection + translation) onto the previous frame for continuity.
      The frame is free: note says "relative: rotation/reflection/translation free".
Design study only, not safety-certified.
"""
from __future__ import annotations

import math
from itertools import groupby
from typing import Iterable, Mapping, Optional, Sequence

import numpy as np

from . import params_radio as PR
from .types import (AnchorSpec, HumanEnvelope, MapEstimate, NodeEstimate, PairTrack, RangeMeas,
                    VehicleSpec)

INF = float("inf")


def _nlos_sigma(tp: Mapping, r: float) -> float:
    return tp["nlos_inflate_sigma"] + tp["nlos_inflate_frac"] * max(r, 0.0)


class _TechCache:
    def __init__(self, overrides: Optional[Mapping]):
        self.overrides = overrides
        self.cache: dict = {}

    def __call__(self, tech: str) -> dict:
        p = self.cache.get(tech)
        if p is None:
            p = PR.tech_params(tech, self.overrides)
            self.cache[tech] = p
        return p


# ====================================================================== vehicle-frame position
def _gn_refine(A: np.ndarray, r: np.ndarray, w: np.ndarray, x0: np.ndarray, iters: int = 10):
    x = x0.astype(float).copy()
    for _ in range(iters):
        diff = x[None, :] - A
        dist = np.maximum(np.linalg.norm(diff, axis=1), 1e-9)
        J = diff / dist[:, None]
        res = r - dist
        JtW = J.T * w
        H = JtW @ J + 1e-9 * np.eye(2)
        step = np.linalg.solve(H, JtW @ res)
        x += step
        if float(step @ step) < 1e-12:
            break
    diff = x[None, :] - A
    dist = np.maximum(np.linalg.norm(diff, axis=1), 1e-9)
    J = diff / dist[:, None]
    res = r - dist
    cost = float(np.sum(w * res * res))
    H = (J.T * w) @ J
    return x, cost, H


def _circle_pair(a: np.ndarray, ra: float, b: np.ndarray, rb: float) -> list[np.ndarray]:
    d = float(np.linalg.norm(b - a))
    if d < 1e-9:
        return []
    e = (b - a) / d
    n = np.array([-e[1], e[0]])
    along = (ra * ra - rb * rb + d * d) / (2.0 * d)
    h2 = ra * ra - along * along
    base = a + along * e
    if h2 <= 0:
        return [base]
    h = math.sqrt(h2)
    return [base + h * n, base - h * n]


def _dist_to_forward_path(p: np.ndarray, front_x: float) -> float:
    if p[0] >= front_x:
        return abs(float(p[1]))
    return math.hypot(front_x - float(p[0]), float(p[1]))


def rel_position(mounts: Sequence[tuple[float, float]], ranges: Sequence[float],
                 sigmas: Sequence[float], front_x: float = 0.0,
                 prev: Optional[tuple[float, float]] = None, gate_2d: float = 11.83,
                 tie_m: float = 0.05):
    """Worker position in the VEHICLE frame from ranges to >=2 receivers on that vehicle.

    Returns (xy, cov(sxx, sxy, syy), ambiguous) or None. See module docstring for the mirror rule.
    """
    A = np.asarray(mounts, float)
    r = np.asarray(ranges, float)
    s = np.maximum(np.asarray(sigmas, float), 1e-3)
    w = 1.0 / (s * s)
    n = len(r)
    if n < 2:
        return None
    # widest baseline pair
    best, bi, bj = -1.0, 0, 1
    for i in range(n):
        for j in range(i + 1, n):
            dd = float(np.linalg.norm(A[i] - A[j]))
            if dd > best:
                best, bi, bj = dd, i, j
    if best < 1e-6:
        return None
    cands = _circle_pair(A[bi], r[bi], A[bj], r[bj])
    refined = []
    for c in cands:
        x, cost, H = _gn_refine(A, r, w, c)
        if all(np.linalg.norm(x - q[0]) > 0.1 for q in refined):
            refined.append((x, cost, H))
    if not refined:
        return None
    refined.sort(key=lambda q: q[1])
    ambiguous = len(refined) >= 2 and (refined[1][1] - refined[0][1]) < gate_2d
    if ambiguous:
        a, b = refined[0], refined[1]
        da = _dist_to_forward_path(a[0], front_x)
        db = _dist_to_forward_path(b[0], front_x)
        if abs(da - db) <= tie_m:
            if prev is not None:
                pv = np.asarray(prev, float)
                pick = a if np.linalg.norm(a[0] - pv) <= np.linalg.norm(b[0] - pv) else b
            else:
                pick = a if a[0][1] >= b[0][1] else b      # arbitrary but fixed: +y side
        else:
            pick = a if da < db else b
    else:
        pick = refined[0]
    x, _, H = pick
    try:
        C = np.linalg.inv(H + 1e-9 * np.eye(2))
    except np.linalg.LinAlgError:
        C = np.eye(2) * 1e6
    C = np.minimum(C, 1e6)
    return (float(x[0]), float(x[1])), (float(C[0, 0]), float(C[0, 1]), float(C[1, 1])), bool(ambiguous)


# ====================================================================== PairTracker
class PairTracker:
    """Range-only KF for one (worker, vehicle) pair. See module docstring."""

    def __init__(self, worker_id: str, vehicle: VehicleSpec, overrides: Optional[Mapping] = None):
        self.worker_id = worker_id
        self.vehicle = vehicle
        self.vehicle_id = vehicle.id
        self.mounts = {f"{vehicle.id}/{k}": (float(m[0]), float(m[1]))
                       for k, m in enumerate(vehicle.receivers)}
        self.kp = PR.group("track", overrides)
        self._tech = _TechCache(overrides)
        self.front_x = vehicle.length / 2.0
        # posterior [r, rdot] at t_post
        self.x: Optional[list[float]] = None
        self.P = [[0.0, 0.0], [0.0, 0.0]]
        self.t_post = -INF
        self.last_meas_t = -1e9
        self.q_scale = 1.0
        self.n_reject = 0
        self.n_ok = 0
        self.n_lost = 0
        self.n_gated = 0
        self.nlos_ema = 0.0            # recent fraction of NLOS-flagged accepted ranges
        self.last_rx: Optional[str] = None
        self.rel_xy: Optional[tuple[float, float]] = None
        self.rel_cov: Optional[tuple[float, float, float]] = None
        self.rel_t = -INF
        self.rel_ambiguous = False

    # ---------------------------------------------------------------- KF pieces
    def _q(self) -> float:
        return self.kp["q_rel"] * self.q_scale

    def _predict(self, dt: float) -> None:
        if dt <= 0 or self.x is None:
            return
        q = self._q()
        r, rd = self.x
        P = self.P
        p00 = P[0][0] + dt * (P[1][0] + P[0][1]) + dt * dt * P[1][1] + q * dt ** 3 / 3.0
        p01 = P[0][1] + dt * P[1][1] + q * dt * dt / 2.0
        p11 = P[1][1] + q * dt
        self.x = [r + rd * dt, rd]
        self.P = [[p00, p01], [p01, p11]]

    def _correct(self, z: float, R: float) -> None:
        P = self.P
        S = P[0][0] + R
        k0, k1 = P[0][0] / S, P[1][0] / S
        y = z - self.x[0]
        self.x = [max(0.0, self.x[0] + k0 * y), self.x[1] + k1 * y]
        p00 = (1 - k0) * P[0][0]
        p01 = (1 - k0) * P[0][1]
        p11 = P[1][1] - k1 * P[0][1]
        self.P = [[p00, p01], [p01, max(p11, 1e-9)]]

    def _init(self, z: float, R: float, t: float, keep_rdot: bool = False) -> None:
        rd = self.x[1] if (keep_rdot and self.x is not None) else 0.0
        self.x = [z, rd]
        v0 = self.kp["v0_sigma"]
        self.P = [[R, 0.0], [0.0, v0 * v0]]
        self.t_post = t
        self.last_meas_t = t
        self.n_reject = 0

    def _kf_update(self, m: RangeMeas) -> None:
        tp = self._tech(m.tech)
        R = m.sigma * m.sigma
        infl = _nlos_sigma(tp, m.r)
        if m.nlos_flag:
            R += infl * infl
        if self.x is None:
            self._init(m.r, R, m.t)
            return
        self._predict(max(0.0, m.t - self.t_post))
        self.t_post = max(self.t_post, m.t)
        gate = self.kp["gate_chi2"]
        y = m.r - self.x[0]
        S = self.P[0][0] + R
        accepted = False
        if y * y <= gate * S:
            self._correct(m.r, R)
            accepted = True
        elif y < 0:
            # closer than predicted: manoeuvre (sprint, fall toward). Inflate and accept.
            self.P[0][0] += y * y                                      # m^2
            self.P[1][1] += (y / self.kp["manoeuvre_tau"]) ** 2         # (m/s)^2: rdot adapts in ~tau
            self._correct(m.r, R)
            accepted = True
        else:
            self.n_gated += 1
            self.n_reject += 1
            if self.n_reject >= self.kp["soft_reject_n"] and not m.nlos_flag:
                R2 = R + infl * infl
                if y * y <= gate * (self.P[0][0] + R2):
                    self._correct(m.r, R2)
                    accepted = True
            if not accepted and self.n_reject >= self.kp["reset_reject_n"]:
                self._init(m.r, R + infl * infl, m.t, keep_rdot=True)
                accepted = True
        if accepted:
            self.n_reject = 0
            self.last_meas_t = max(self.last_meas_t, m.t)
            self.n_ok += 1
            a = 0.1
            self.nlos_ema = (1 - a) * self.nlos_ema + a * (1.0 if m.nlos_flag else 0.0)

    def _update_rel(self, oks: list[RangeMeas]) -> None:
        mounts, rs, ss = [], [], []
        for m in oks:
            tp = self._tech(m.tech)
            sig = m.sigma
            if m.nlos_flag:
                sig = math.hypot(sig, _nlos_sigma(tp, m.r))
            mounts.append(self.mounts[m.rx_id])
            rs.append(m.r)
            ss.append(sig)
        prev = self.rel_xy if (oks[0].t - self.rel_t) < 2.0 else None
        res = rel_position(mounts, rs, ss, self.front_x, prev, self.kp["gate_chi2_2d"],
                           self.kp["rel_tie_m"])
        if res is None:
            return
        self.rel_xy, self.rel_cov, self.rel_ambiguous = res
        self.rel_t = oks[0].t

    # ---------------------------------------------------------------- public
    def update(self, meas: Iterable[RangeMeas], env: Optional[HumanEnvelope] = None,
               t: Optional[float] = None) -> PairTrack:
        """Feed this tick's measurements (any list; only this pair's are used) and return the
        track extrapolated to `t` (default: latest measurement time seen)."""
        if env is not None:
            self.q_scale = float(env.q_scale)
        mine = [m for m in meas if m.tag_id == self.worker_id and m.rx_id in self.mounts]
        mine.sort(key=lambda m: m.t)
        for _, grp in groupby(mine, key=lambda m: m.t):
            grp = list(grp)
            oks = [m for m in grp if m.ok and math.isfinite(m.r)]
            self.n_lost += len(grp) - len(oks)
            if not oks:
                continue
            best = min(oks, key=lambda m: m.r)
            self.last_rx = best.rx_id
            self._kf_update(best)
            if len(oks) >= 2:
                self._update_rel(oks)
        if t is None:
            t = self.t_post if self.x is not None else 0.0
        return self.track(t)

    def track(self, t: float) -> PairTrack:
        """Extrapolate the posterior to time t (does not change the filter)."""
        if self.x is None:
            return PairTrack(self.worker_id, self.vehicle_id, t, INF, 0.0, INF, None, None, -1e9)
        dt = max(0.0, t - self.t_post)
        q = self._q()
        P = self.P
        r = max(0.0, self.x[0] + self.x[1] * dt)
        var = P[0][0] + 2 * dt * P[0][1] + dt * dt * P[1][1] + q * dt ** 3 / 3.0
        rel_ok = self.rel_xy is not None and (t - self.rel_t) <= self.kp["rel_max_age"]
        return PairTrack(self.worker_id, self.vehicle_id, t, r, self.x[1], var,
                         self.rel_xy if rel_ok else None, self.rel_cov if rel_ok else None,
                         self.last_meas_t)


# ====================================================================== map utilities
def classical_mds(D: np.ndarray, dim: int = 2) -> np.ndarray:
    """Torgerson MDS from a full distance matrix. Returns n x dim coordinates (centred)."""
    D = np.asarray(D, float)
    n = D.shape[0]
    J = np.eye(n) - np.ones((n, n)) / n
    B = -0.5 * J @ (D * D) @ J
    vals, vecs = np.linalg.eigh(B)
    idx = np.argsort(vals)[::-1][:dim]
    lam = np.clip(vals[idx], 0.0, None)
    return vecs[:, idx] * np.sqrt(lam)[None, :]


def shortest_path_fill(D: np.ndarray, known: np.ndarray) -> np.ndarray:
    """Fill unknown entries with graph shortest-path lengths over the known edges."""
    from scipy.sparse.csgraph import shortest_path
    G = np.where(known, D, 0.0)
    np.fill_diagonal(G, 0.0)
    SP = shortest_path(G, method="D", directed=False)
    out = np.where(known, D, SP)
    np.fill_diagonal(out, 0.0)
    return out


def _stress(X: np.ndarray, D: np.ndarray, W: np.ndarray) -> float:
    dist = np.linalg.norm(X[:, None, :] - X[None, :, :], axis=2)
    return float(np.sum(np.triu(W * (dist - D) ** 2, 1)))


def smacof(D: np.ndarray, W: np.ndarray, X0: np.ndarray, iters: int = 60, tol: float = 1e-9) -> np.ndarray:
    """Weighted SMACOF stress majorisation (Guttman transform). W = 0 for missing entries."""
    W = np.asarray(W, float).copy()
    np.fill_diagonal(W, 0.0)
    n = W.shape[0]
    V = -W.copy()
    V[np.diag_indices(n)] = W.sum(axis=1)
    Vp = np.linalg.pinv(V)
    X = np.asarray(X0, float).copy()

    def stress(X):
        return _stress(X, D, W)

    s_old = stress(X)
    for _ in range(iters):
        dist = np.linalg.norm(X[:, None, :] - X[None, :, :], axis=2)
        with np.errstate(divide="ignore", invalid="ignore"):
            ratio = np.where(dist > 1e-12, W * D / dist, 0.0)
        Bm = -ratio
        Bm[np.diag_indices(n)] = ratio.sum(axis=1)
        X = Vp @ Bm @ X
        s_new = stress(X)
        if s_old - s_new < tol * max(s_old, 1e-12):
            break
        s_old = s_new
    return X


def refine_lm(X: np.ndarray, D: np.ndarray, W: np.ndarray, iters: int = 20) -> np.ndarray:
    """Levenberg-Marquardt on the weighted stress (measured entries W > 0 only). SMACOF converges
    slowly near the optimum; a few LM steps finish the job."""
    X = np.asarray(X, float)
    n = X.shape[0]
    I, J = np.nonzero(np.triu(W > 0, 1))
    m = len(I)
    if m == 0:
        return X.copy()
    w = np.sqrt(W[I, J])
    d = D[I, J]
    rows = np.arange(m)

    def resid(x):
        P = x.reshape(n, 2)
        diff = P[I] - P[J]
        dist = np.maximum(np.linalg.norm(diff, axis=1), 1e-9)
        return w * (dist - d), diff, dist

    x = X.ravel().copy()
    r, diff, dist = resid(x)
    cost = float(r @ r)
    lam = 1e-3
    for _ in range(iters):
        u = diff / dist[:, None]
        Jm = np.zeros((m, 2 * n))
        Jm[rows, 2 * I] = w * u[:, 0]
        Jm[rows, 2 * I + 1] = w * u[:, 1]
        Jm[rows, 2 * J] = -w * u[:, 0]
        Jm[rows, 2 * J + 1] = -w * u[:, 1]
        A = Jm.T @ Jm
        g = Jm.T @ r
        improved = False
        for _ in range(6):
            try:
                step = np.linalg.solve(A + lam * (np.diag(np.diag(A)) + 1e-9 * np.eye(2 * n)), -g)
            except np.linalg.LinAlgError:
                lam *= 10.0
                continue
            r2, diff2, dist2 = resid(x + step)
            c2 = float(r2 @ r2)
            if c2 < cost:
                x, r, diff, dist = x + step, r2, diff2, dist2
                rel = (cost - c2) / max(cost, 1e-30)
                cost = c2
                lam = max(lam / 3.0, 1e-9)
                improved = True
                break
            lam *= 5.0
        if not improved or rel < 1e-12:
            break
    return x.reshape(n, 2)


def mds_layout(D: np.ndarray, W: np.ndarray, known: Optional[np.ndarray] = None,
               X_init: Optional[np.ndarray] = None, smacof_iters: int = 60,
               lm_iters: int = 20) -> np.ndarray:
    """Positions from a partial distance matrix: shortest-path fill -> classical MDS (or X_init)
    -> weighted SMACOF -> LM polish. W = 0 where the distance is unknown."""
    if known is None:
        known = W > 0
    X0 = classical_mds(shortest_path_fill(D, known)) if X_init is None else np.asarray(X_init, float)
    X = smacof(D, W, X0, smacof_iters)
    return refine_lm(X, D, W, lm_iters)


def procrustes(X: np.ndarray, Y: np.ndarray, allow_reflection: bool = True):
    """Rigid fit X @ R + t ~ Y (no scale). Returns (R, t, X_aligned)."""
    X = np.asarray(X, float)
    Y = np.asarray(Y, float)
    mx, my = X.mean(axis=0), Y.mean(axis=0)
    H = (X - mx).T @ (Y - my)
    U, _, Vt = np.linalg.svd(H)
    R = U @ Vt
    if not allow_reflection and np.linalg.det(R) < 0:
        U[:, -1] *= -1
        R = U @ Vt
    t = my - mx @ R
    return R, t, X @ R + t


def map_rmse(est: MapEstimate, truth_xy: Mapping[str, tuple[float, float]],
             ids: Optional[Iterable[str]] = None, align: Optional[bool] = None) -> float:
    """RMSE between map nodes and truth positions. align=None -> rigid alignment (reflection
    allowed) for 'relative' maps, none for 'anchored'."""
    if align is None:
        align = est.mode == "relative"
    keys = [k for k in (ids if ids is not None else truth_xy) if k in est.nodes and k in truth_xy]
    if not keys:
        return float("nan")
    X = np.array([[est.nodes[k].x, est.nodes[k].y] for k in keys])
    Y = np.array([truth_xy[k] for k in keys], float)
    if align and len(keys) >= 2:
        _, _, X = procrustes(X, Y, allow_reflection=True)
    return float(np.sqrt(np.mean(np.sum((X - Y) ** 2, axis=1))))


def _multilaterate(P: np.ndarray, r: np.ndarray, s: np.ndarray):
    """Position from ranges to >=3 known points. Multi-start Gauss-Newton. Returns (x, cov) or None."""
    if len(r) < 3:
        return None
    c = P.mean(axis=0)
    spread = max(float(np.max(np.linalg.norm(P - c, axis=1))), 1.0)
    w = 1.0 / np.maximum(s, 1e-3) ** 2
    best = None
    starts = [c] + [c + spread * np.array([math.cos(a), math.sin(a)])
                    for a in np.linspace(0, 2 * math.pi, 6, endpoint=False)]
    for x0 in starts:
        x, cost, H = _gn_refine(P, r, w, x0, iters=20)
        if best is None or cost < best[1]:
            best = (x, cost, H)
    x, cost, H = best
    if np.linalg.cond(H) > 1e8:
        return None
    return x, np.linalg.inv(H)


# ====================================================================== MapBuilder
class MapBuilder:
    """Live 2D map from ranges. See module docstring."""

    def __init__(self, mode: str, vehicles: Sequence[VehicleSpec],
                 anchors: Sequence[AnchorSpec] = (), worker_ids: Sequence[str] = (),
                 overrides: Optional[Mapping] = None):
        if mode not in ("anchored", "relative"):
            raise ValueError(f"bad map mode {mode!r}")
        known = [a for a in anchors if getattr(a, "known", True)]
        if mode == "anchored" and len(known) < 3:
            raise ValueError("anchored mode needs >= 3 anchors with known positions"
                             + (f" (got {len(known)} known of {len(anchors)})"
                                if len(known) != len(anchors) else ""))
        self.mode = mode
        self.kp = PR.group("map", overrides)
        self.tk = PR.group("track", overrides)
        self._tech = _TechCache(overrides)
        self.vehicles = {vh.id: vh for vh in vehicles}
        self.rx_mount = {f"{vh.id}/{k}": (vh.id, (float(m[0]), float(m[1])))
                         for vh in vehicles for k, m in enumerate(vh.receivers)}
        # only KNOWN anchors give positions; unknown ones are landmarks (their x, y never read)
        self.anchor_xy = {a.id: (float(a.x), float(a.y)) for a in known} if mode == "anchored" else {}
        self.anchor_ids = {a.id for a in anchors}
        self.lm: dict = ({a.id: self._lm_new() for a in anchors if not getattr(a, "known", True)}
                         if mode == "anchored" else {})
        self.worker_ids = list(worker_ids)
        self.t: Optional[float] = None
        # anchored state
        self.veh: dict = {}       # vid -> {"x": (2,), "P": (2,2)}
        self.odom: dict = {}      # vid -> (v, heading, sigma_v, sigma_h)
        self.wk: dict = {}        # wid -> {"x": (4,), "P": (4,4), "t": t_post, "rej": n}
        self.buf: dict = {}       # node -> {other: (r, sigma, t)} for (re)initialisation
        # relative state
        self.rng_tab: dict = {}   # (a, b) sorted -> (r, sigma, t)
        self.prev_xy: dict = {}
        self.prev_cent: dict = {}
        self.hand_votes = 0.0
        self.last_solve_t = -INF
        self.wk_resets: dict = {}  # wid -> number of integrity-check restarts (map.wk_check_hz)
        self.last: MapEstimate = MapEstimate(0.0, mode, {}, self._note())
        self.q_scale: dict = {}

    def _note(self) -> str:
        if self.mode == "relative":
            return ("relative: rotation/reflection/translation free (no anchors); aligned to the "
                    "previous frame by Procrustes for continuity")
        return "anchored: frame defined by fixed anchors with known positions"

    # ---------------------------------------------------------------- helpers
    def _is_worker(self, node: str) -> bool:
        return node not in self.rx_mount and node not in self.anchor_ids

    def _sigma_eff(self, m: RangeMeas) -> float:
        s = m.sigma
        if m.nlos_flag:
            s = math.hypot(s, _nlos_sigma(self._tech(m.tech), m.r))
        return s

    def _rx_pos(self, rx_id: str, t_meas: float):
        """(position(2,), var along any direction is returned as a 2x2 cov, d_pos/d_heading(2,), sigma_h)
        or None if unknown."""
        if rx_id in self.anchor_xy:
            return np.array(self.anchor_xy[rx_id]), np.zeros((2, 2)), np.zeros(2), 0.0
        if rx_id in self.lm:                     # crowd-located landmark: only once located
            L = self.lm[rx_id]
            if L["t_located"] is None:
                return None
            return L["x"].copy(), L["P"].copy(), np.zeros(2), 0.0
        if rx_id not in self.rx_mount:
            return None
        vid, (mx, my) = self.rx_mount[rx_id]
        st = self.veh.get(vid)
        if st is None:
            return None
        v, h, _, sh = self.odom.get(vid, (0.0, 0.0, 0.0, math.pi))
        ch, s_ = math.cos(h), math.sin(h)
        age = max(0.0, (self.t or t_meas) - t_meas)
        base = st["x"] - age * v * np.array([ch, s_])
        pos = base + np.array([ch * mx - s_ * my, s_ * mx + ch * my])
        dpdh = np.array([-s_ * mx - ch * my, ch * mx - s_ * my])
        return pos, st["P"], dpdh, sh

    # ---------------------------------------------------------------- anchored: vehicles
    def _veh_predict(self, dt: float) -> None:
        if dt <= 0:
            return
        for vid, st in self.veh.items():
            od = self.odom.get(vid)
            if od is None:
                st["P"] = st["P"] + np.eye(2) * self.kp["q_vehicle_noodom"] * dt
                continue
            v, h, sv, sh = od
            u = np.array([math.cos(h), math.sin(h)])
            n = np.array([-u[1], u[0]])
            st["x"] = st["x"] + v * dt * u
            Q = (np.outer(u, u) * (sv * dt) ** 2 + np.outer(n, n) * (v * sh * dt) ** 2
                 + np.eye(2) * self.kp["q_vehicle_floor"] * dt)
            st["P"] = st["P"] + Q

    def _ekf_scalar(self, x: np.ndarray, P: np.ndarray, H: np.ndarray, y: float, R: float,
                    gate: float):
        S = float(H @ P @ H) + R
        if y * y > gate * S:
            return None
        K = (P @ H) / S
        x2 = x + K * y
        IKH = np.eye(len(x)) - np.outer(K, H)
        P2 = IKH @ P @ IKH.T + np.outer(K, K) * R
        return x2, P2

    def _veh_range_update(self, m: RangeMeas) -> None:
        a, b = m.tag_id, m.rx_id
        sig = self._sigma_eff(m)
        gate = self.tk["gate_chi2"]
        pa = self._rx_pos(a, m.t)
        pb = self._rx_pos(b, m.t)
        if pa is None or pb is None:
            return
        d = pa[0] - pb[0]
        pred = float(np.linalg.norm(d))
        if pred < 1e-6:
            return
        u = d / pred
        y = m.r - pred
        base_R = sig * sig + float(u @ pa[2]) ** 2 * pa[3] ** 2 + float(u @ pb[2]) ** 2 * pb[3] ** 2
        updates = []
        for node, sign, other in ((a, 1.0, pb), (b, -1.0, pa)):
            if node not in self.rx_mount:
                continue
            vid = self.rx_mount[node][0]
            st = self.veh[vid]
            R = base_R + float(u @ other[1] @ u)
            res = self._ekf_scalar(st["x"], st["P"], sign * u, y, R, gate)
            if res is not None:
                updates.append((st, res))
        for st, (x2, P2) in updates:
            st["x"], st["P"] = x2, P2

    def _try_init_vehicle(self, vid: str) -> None:
        od = self.odom.get(vid)
        if od is None:
            return
        _, h, _, _ = od
        ch, sh = math.cos(h), math.sin(h)
        # known points = anchors + receivers of already initialised vehicles
        pts, rs, ss, seen = [], [], [], set()
        for k, (mx, my) in enumerate(self.vehicles[vid].receivers):
            rid = f"{vid}/{k}"
            off = np.array([ch * mx - sh * my, sh * mx + ch * my])
            for other, (r, s, tm) in self.buf.get(rid, {}).items():
                if (self.t - tm) > self.kp["init_buffer_age"] or self._is_worker(other):
                    continue
                rp = self._rx_pos(other, tm)
                if rp is None:
                    continue
                pts.append(rp[0] - off)
                rs.append(r)
                ss.append(math.hypot(s, math.sqrt(max(np.trace(rp[1]) / 2, 0.0))))
                seen.add(other)
        if len(seen) < 3:
            return
        Pk = np.array(pts)
        if np.linalg.matrix_rank(Pk[1:] - Pk[0], tol=0.5) < 2:
            return
        res = _multilaterate(Pk, np.array(rs), np.array(ss))
        if res is None:
            return
        x, C = res
        self.veh[vid] = {"x": x, "P": C + np.eye(2) * 0.25, "t0": self.t}

    # ---------------------------------------------------------------- anchored: workers
    def _wk_predict(self, st: dict, t: float, q: float) -> None:
        dt = t - st["t"]
        if dt <= 0:
            return
        F = np.eye(4)
        F[0, 2] = F[1, 3] = dt
        Q = np.zeros((4, 4))
        q3, q2, q1 = q * dt ** 3 / 3, q * dt ** 2 / 2, q * dt
        Q[0, 0] = Q[1, 1] = q3
        Q[0, 2] = Q[2, 0] = Q[1, 3] = Q[3, 1] = q2
        Q[2, 2] = Q[3, 3] = q1
        st["x"] = F @ st["x"]
        st["P"] = F @ st["P"] @ F.T + Q
        st["t"] = t

    def _wk_update(self, wid: str, m: RangeMeas) -> None:
        st = self.wk[wid]
        rp = self._rx_pos(m.rx_id, m.t)
        if rp is None:
            return
        q = self.kp["q_worker"] * self.q_scale.get(wid, 1.0)
        self._wk_predict(st, max(st["t"], m.t), q)
        d = st["x"][:2] - rp[0]
        pred = float(np.linalg.norm(d))
        if pred < 1e-6:
            return
        u = d / pred
        H = np.array([u[0], u[1], 0.0, 0.0])
        sig = self._sigma_eff(m)
        R = sig * sig + float(u @ rp[1] @ u) + float(u @ rp[2]) ** 2 * rp[3] ** 2
        y = m.r - pred
        gate = self.tk["gate_chi2"]
        res = self._ekf_scalar(st["x"], st["P"], H, y, R, gate)
        if res is None and not m.nlos_flag:
            infl = _nlos_sigma(self._tech(m.tech), m.r)
            res = self._ekf_scalar(st["x"], st["P"], H, y, R + infl * infl, gate)
        if res is None:
            st["rej"] += 1
            if st["rej"] >= self.tk["reset_reject_n"]:
                del self.wk[wid]
            return
        st["x"], st["P"] = res
        st["rej"] = 0

    def _try_init_worker(self, wid: str) -> None:
        pts, rs, ss = [], [], []
        for other, (r, s, tm) in self.buf.get(wid, {}).items():
            if (self.t - tm) > self.kp["init_buffer_age"]:
                continue
            rp = self._rx_pos(other, tm)
            if rp is None:
                continue
            pts.append(rp[0])
            rs.append(r)
            ss.append(math.hypot(s, math.sqrt(max(np.trace(rp[1]) / 2, 0.0))))
        if len(pts) < 3:
            return
        P = np.array(pts)
        if np.linalg.matrix_rank(P[1:] - P[0], tol=0.5) < 2:      # collinear receivers
            return
        res = _multilaterate(P, np.array(rs), np.array(ss))
        if res is None:
            return
        x, C = res
        st = {"x": np.array([x[0], x[1], 0.0, 0.0]), "P": np.zeros((4, 4)), "t": self.t, "rej": 0,
              "t0": self.t}
        st["P"][:2, :2] = C + np.eye(2) * self.kp["init_var_worker"]
        st["P"][2, 2] = st["P"][3, 3] = self.kp["init_var_v_worker"]
        self.wk[wid] = st

    def _wk_check(self, wid: str) -> None:
        """Integrity check of one worker track (map.wk_check_hz): restart the EKF at a fresh
        multilateration fix when the track no longer fits its own recent ranges."""
        st = self.wk[wid]
        if self.t - st.get("chk", -INF) < 1.0 / self.kp["wk_check_hz"] - 1e-9:
            return
        st["chk"] = self.t
        pts, rs, ss = [], [], []
        for other, (r, s, tm) in self.buf.get(wid, {}).items():
            if (self.t - tm) > self.kp["init_buffer_age"]:
                continue
            rp = self._rx_pos(other, tm)
            if rp is None:
                continue
            pts.append(rp[0])
            rs.append(r)
            ss.append(math.hypot(s, math.sqrt(max(np.trace(rp[1]) / 2, 0.0))))
        if len(pts) < 4:
            return
        P = np.array(pts)
        if np.linalg.matrix_rank(P[1:] - P[0], tol=0.5) < 2:
            return
        r = np.array(rs)
        lim = self.kp["wk_check_rms"]
        dt = max(0.0, self.t - st["t"])
        p_e = st["x"][:2] + st["x"][2:] * dt
        rms_e = float(np.sqrt(np.mean((np.linalg.norm(P - p_e, axis=1) - r) ** 2)))
        if rms_e <= lim:
            return
        res = _multilaterate(P, r, np.array(ss))
        if res is None:
            return
        x, C = res
        rms_m = float(np.sqrt(np.mean((np.linalg.norm(P - x, axis=1) - r) ** 2)))
        if rms_m >= 0.5 * lim or float(np.linalg.norm(x - p_e)) <= lim:
            return
        st["x"] = np.array([x[0], x[1], 0.0, 0.0])
        st["P"] = np.zeros((4, 4))
        st["P"][:2, :2] = C + np.eye(2) * self.kp["init_var_worker"]
        st["P"][2, 2] = st["P"][3, 3] = self.kp["init_var_v_worker"]
        st["t"], st["rej"], st["t0"] = self.t, 0, self.t
        self.wk_resets[wid] = self.wk_resets.get(wid, 0) + 1

    # ---------------------------------------------------------------- anchored: landmarks
    @staticmethod
    def _lm_new() -> dict:
        return {"x": None, "P": None, "t": None, "obs": [], "t_seen": None, "t_located": None,
                "rej": 0, "n_upd": 0, "links": {}, "taught": {}, "kinds": [0, 0, 0],
                "kinds_loc": None}

    def _lm_group(self, node: str) -> str:
        """Link owner of a teacher: the machine for its receivers (one rigid body), else the tag."""
        return self.rx_mount[node][0] if node in self.rx_mount else node

    def _lm_kind(self, node: str) -> int:
        """0 armband walking (estimated speed > 0.3 m/s), 1 armband standing, 2 machine receiver."""
        if node in self.rx_mount:
            return 2
        st = self.wk.get(node)
        return 0 if st is not None and float(np.hypot(st["x"][2], st["x"][3])) > 0.3 else 1

    @staticmethod
    def _lm_R(s_w: float, B: float, k: int) -> float:
        """R of the k-th range of one link in the window: k ranges with white noise s_w and a
        shared bias of variance B carry the information 1 / (B + s_w^2 / k) together, so the k-th
        adds 1 / (B + s_w^2/k) - 1 / (B + s_w^2/(k-1)) = s_w^2 / ((kB + s_w^2)((k-1)B + s_w^2))."""
        a = max(s_w * s_w, 1e-6)
        return (k * B + a) * ((k - 1) * B + a) / a

    def _lm_link_sig(self, L: dict, g: str, m: RangeMeas) -> tuple:
        """(white sigma, persistent variance, n ranges of this link in the window) of one range."""
        lk = L["links"].setdefault(g, [-INF, []])   # [last NLOS flag time, range times]
        win = self.kp["lm_link_window"]
        if m.nlos_flag:
            lk[0] = m.t
        lk[1] = [x for x in lk[1] if m.t - x < win] + [m.t]
        s_w = float(m.sigma)
        pers = 0.0
        if m.nlos_flag or m.t - lk[0] <= win:
            pers = _nlos_sigma(self._tech(m.tech), m.r) ** 2
        return s_w, pers, len(lk[1])

    @staticmethod
    def _two_sigma_major(C: np.ndarray) -> float:
        return 2.0 * math.sqrt(max(float(np.max(np.linalg.eigvalsh(C))), 0.0))

    def _teacher(self, node: str, t_meas: float):
        """(position(2,), cov(2,2)) of the better-known end of a landmark range: a worker with an
        EKF (predicted to the range time) or a receiver of an initialised vehicle; else None."""
        settle = self.kp["lm_teacher_settle"]
        if node in self.rx_mount:
            vst = self.veh.get(self.rx_mount[node][0])
            if vst is None or (self.t or 0.0) - vst.get("t0", -INF) < settle:
                return None
            rp = self._rx_pos(node, t_meas)
            if rp is None:
                return None
            return rp[0], rp[1] + np.outer(rp[2], rp[2]) * rp[3] ** 2
        st = self.wk.get(node)
        if st is None or (self.t or 0.0) - st.get("t0", -INF) < settle:
            return None
        tmp = {"x": st["x"].copy(), "P": st["P"].copy(), "t": st["t"]}
        q = self.kp["q_worker"] * self.q_scale.get(node, 1.0)
        self._wk_predict(tmp, max(st["t"], t_meas), q)
        return tmp["x"][:2].copy(), tmp["P"][:2, :2].copy()

    def _lm_check_located(self, L: dict) -> None:
        if L["t_located"] is None and L["P"] is not None and \
                self._two_sigma_major(L["P"]) < self.kp["lm_located_2sigma"]:
            L["t_located"] = self.t
            L["kinds_loc"] = list(L["kinds"])

    def _lm_try_init(self, L: dict) -> None:
        kp = self.kp
        obs = L["obs"]
        if len(obs) < int(kp["lm_init_min_obs"]):
            return
        Pts = np.array([o[0] for o in obs])
        X = Pts - Pts.mean(axis=0)
        _, vec = np.linalg.eigh(X.T @ X)
        proj = X @ vec
        if float(np.min(proj.max(axis=0) - proj.min(axis=0))) < kp["lm_init_spread"]:
            return                               # teachers on a line: mirror fix possible
        r = np.array([o[2] for o in obs])
        n_g: dict = {}
        for o in obs:
            n_g[o[5]] = n_g.get(o[5], 0) + 1
        if len(n_g) < 3:
            return                               # fewer than 3 independent teachers (links)
        # one range's own error (residual check) and its weight: the persistent part of a link
        # (teacher position, NLOS bias) counts once, so it is multiplied by the link's ranges
        s1 = np.array([math.sqrt(o[3] ** 2 + o[6] + max(np.trace(o[1]) / 2.0, 0.0)) for o in obs])
        s = np.array([math.sqrt(o[3] ** 2 + n_g[o[5]] * (o[6] + max(np.trace(o[1]) / 2.0, 0.0)))
                      for o in obs])
        res = _multilaterate(Pts, r, s)
        if res is None:
            return
        x, C = res
        resid = np.linalg.norm(Pts - x, axis=1) - r
        if float(np.sqrt(np.mean(resid ** 2))) >= 3.0 * float(np.mean(s1)):
            return
        L["x"] = np.asarray(x, float)
        L["P"] = C + np.mean([o[1] for o in obs], axis=0)
        L["t"] = self.t
        for o in obs:
            L["kinds"][o[7]] += 1
        L["obs"] = []
        L["rej"] = 0
        self._lm_check_located(L)

    def _lm_learn(self, L: dict, p: np.ndarray, C: np.ndarray, m: RangeMeas, node: str) -> None:
        """One range teaches the landmark (teacher `node` at position p, covariance C)."""
        kp = self.kp
        g = self._lm_group(node)
        s_w, pers, n_g = self._lm_link_sig(L, g, m)
        if L["t_seen"] is None:
            L["t_seen"] = m.t
        if L["x"] is None:
            L["obs"].append((p.copy(), C.copy(), float(m.r), s_w, float(m.t), g, pers,
                             self._lm_kind(node)))
            L["obs"] = [o for o in L["obs"] if self.t - o[4] <= kp["lm_init_age"]][-40:]
            self._lm_try_init(L)
            return
        dt = max(0.0, self.t - L["t"])
        L["P"] = L["P"] + np.eye(2) * kp["lm_q"] * dt
        L["t"] = self.t
        d = L["x"] - p
        pred = float(np.linalg.norm(d))
        if pred < 1e-6:
            return
        u = d / pred
        uCu = float(u @ C @ u)
        y = m.r - pred
        gate = self.tk["gate_chi2"]
        HPH = float(u @ L["P"] @ u)
        res = None
        # gate on the range's own error; update with the link's persistent part counted once
        if y * y <= gate * (HPH + s_w * s_w + pers + uCu):
            res = self._ekf_scalar(L["x"], L["P"], u, y, self._lm_R(s_w, pers + uCu, n_g), INF)
        elif pers == 0.0:
            pers = _nlos_sigma(self._tech(m.tech), m.r) ** 2
            if y * y <= gate * (HPH + s_w * s_w + pers + uCu):
                res = self._ekf_scalar(L["x"], L["P"], u, y, self._lm_R(s_w, pers + uCu, n_g), INF)
        if res is None:
            L["rej"] += 1
            if L["t_located"] is None and L["rej"] >= self.tk["reset_reject_n"]:
                L.update(x=None, P=None, t=None, obs=[], rej=0)    # bad rough fix: start again
            return
        L["x"], L["P"] = res
        L["rej"] = 0
        L["n_upd"] += 1
        L["kinds"][self._lm_kind(node)] += 1
        self._lm_check_located(L)

    def _lm_range(self, m: RangeMeas) -> None:
        """A range with a landmark at one end: the better-known end teaches the other."""
        lid = m.tag_id if m.tag_id in self.lm else m.rx_id
        other = m.rx_id if lid == m.tag_id else m.tag_id
        if other in self.lm or other in self.anchor_xy:
            return
        L = self.lm[lid]
        tch = self._teacher(other, m.t)
        if tch is None:
            return
        p, C = tch
        g = self._lm_group(other)
        if L["t_located"] is None or float(np.trace(C)) < float(np.trace(L["P"])):
            if self._two_sigma_major(C) < self.kp["lm_teacher_2sigma"] and \
                    m.t - L["taught"].get(g, -INF) > self.kp["lm_link_window"]:
                self._lm_learn(L, p, C, m, other)
            return
        L["taught"][g] = m.t                     # it learns from the landmark: no teaching back
        if other in self.rx_mount:               # located landmark teaches the vehicle
            self._veh_range_update(m)
        elif other in self.wk:                   # ... or the worker
            self._wk_update(other, m)

    def landmark_info(self) -> dict:
        """{id: {t_heard, kinds}}: first teaching range and the observations used by kind
        [armband walking, armband standing, machine receiver] up to 'located' (else so far)."""
        return {lid: dict(t_heard=L["t_seen"],
                          kinds=list(L["kinds_loc"] if L["kinds_loc"] is not None else L["kinds"]))
                for lid, L in self.lm.items()}

    def landmark_states(self) -> dict:
        """{id: (state, t_seen, t_located)} with state 'searching' | 'rough' | 'located'."""
        out = {}
        for lid, L in self.lm.items():
            st = "located" if L["t_located"] is not None else (
                "rough" if L["x"] is not None else "searching")
            out[lid] = (st, L["t_seen"], L["t_located"])
        return out

    def _update_anchored(self, oks: list[RangeMeas], dt: float) -> MapEstimate:
        self._veh_predict(dt)
        rr = [m for m in oks if not self._is_worker(m.tag_id)]
        ww = [m for m in oks if self._is_worker(m.tag_id)]
        lm = self.lm
        for m in rr:
            if lm and (m.tag_id in lm or m.rx_id in lm):
                self._lm_range(m)
                continue
            if (m.tag_id in self.rx_mount and self.rx_mount[m.tag_id][0] in self.veh) or \
                    (m.rx_id in self.rx_mount and self.rx_mount[m.rx_id][0] in self.veh):
                self._veh_range_update(m)
        for vid in self.vehicles:
            if vid not in self.veh:
                self._try_init_vehicle(vid)
        for m in ww:
            wid = m.tag_id
            if lm and m.rx_id in lm:
                self._lm_range(m)
                continue
            if wid in self.wk:
                self._wk_update(wid, m)
        if self.kp["wk_check_hz"]:
            for wid in sorted({m.tag_id for m in ww}):
                if wid in self.wk:
                    self._wk_check(wid)
        for wid in {m.tag_id for m in ww}:
            if wid not in self.wk:
                self._try_init_worker(wid)
        nodes: dict = {}
        for aid, (x, y) in self.anchor_xy.items():
            nodes[aid] = NodeEstimate(aid, x, y, (0.0, 0.0, 0.0))
        for lid, L in lm.items():
            if L["x"] is not None:
                P = L["P"] + np.eye(2) * self.kp["lm_q"] * max(0.0, self.t - L["t"])
                nodes[lid] = NodeEstimate(lid, float(L["x"][0]), float(L["x"][1]),
                                          (float(P[0, 0]), float(P[0, 1]), float(P[1, 1])))
        for vid, st in self.veh.items():
            P = st["P"]
            nodes[vid] = NodeEstimate(vid, float(st["x"][0]), float(st["x"][1]),
                                      (float(P[0, 0]), float(P[0, 1]), float(P[1, 1])))
        for wid, st in self.wk.items():
            q = self.kp["q_worker"] * self.q_scale.get(wid, 1.0)
            tmp = {"x": st["x"].copy(), "P": st["P"].copy(), "t": st["t"]}
            self._wk_predict(tmp, self.t, q)
            P = tmp["P"]
            nodes[wid] = NodeEstimate(wid, float(tmp["x"][0]), float(tmp["x"][1]),
                                      (float(P[0, 0]), float(P[0, 1]), float(P[1, 1])))
        return MapEstimate(self.t, "anchored", nodes, self._note())

    # ---------------------------------------------------------------- relative
    def _solve_relative(self) -> MapEstimate:
        t = self.t
        max_age = self.kp["max_age"]
        fresh = {k: v for k, v in self.rng_tab.items() if t - v[2] <= max_age}
        names = sorted({n for k in fresh for n in k})
        # add sibling receivers of every vehicle that appears
        for vid, vh in self.vehicles.items():
            ids = [f"{vid}/{k}" for k in range(len(vh.receivers))]
            if any(i in names for i in ids):
                names = sorted(set(names) | set(ids))
        n = len(names)
        if n < 3:
            return MapEstimate(t, "relative", {}, self._note())
        idx = {nm: i for i, nm in enumerate(names)}
        D = np.zeros((n, n))
        W = np.zeros((n, n))
        known = np.zeros((n, n), bool)
        measured = np.zeros((n, n), bool)
        for (a, b), (r, s, _) in fresh.items():
            i, j = idx[a], idx[b]
            D[i, j] = D[j, i] = r
            W[i, j] = W[j, i] = 1.0 / max(s, 1e-3) ** 2
            known[i, j] = known[j, i] = True
            measured[i, j] = measured[j, i] = True
        wr = 1.0 / self.kp["rigid_sigma"] ** 2
        for vid, vh in self.vehicles.items():
            ks = [k for k in range(len(vh.receivers)) if f"{vid}/{k}" in idx]
            for x1 in range(len(ks)):
                for x2 in range(x1 + 1, len(ks)):
                    i, j = idx[f"{vid}/{ks[x1]}"], idx[f"{vid}/{ks[x2]}"]
                    dd = math.dist(vh.receivers[ks[x1]], vh.receivers[ks[x2]])
                    D[i, j] = D[j, i] = dd
                    W[i, j] = W[j, i] = wr
                    known[i, j] = known[j, i] = True
        # keep the largest connected component
        from scipy.sparse.csgraph import connected_components
        ncomp, lab = connected_components(known.astype(int), directed=False)
        if ncomp > 1:
            big = np.argmax(np.bincount(lab))
            keep = np.where(lab == big)[0]
            names = [names[i] for i in keep]
            D, W, known, measured = (D[np.ix_(keep, keep)], W[np.ix_(keep, keep)],
                                     known[np.ix_(keep, keep)], measured[np.ix_(keep, keep)])
            n = len(names)
            idx = {nm: i for i, nm in enumerate(names)}
            if n < 3:
                return MapEstimate(t, "relative", {}, self._note())
        Dfull = shortest_path_fill(D, known)
        X0 = classical_mds(Dfull)
        iters = int(self.kp["smacof_iters"])
        lm = int(self.kp["lm_iters"])
        X = mds_layout(D, W, known, X0, iters, lm)
        common = [nm for nm in names if nm in self.prev_xy]
        if len(common) >= 3:
            # second start: previous frame (new nodes placed by the aligned MDS); keep lower stress
            ci = [idx[nm] for nm in common]
            Yp = np.array([self.prev_xy[nm] for nm in common])
            R, tt, _ = procrustes(X0[ci], Yp, True)
            Xw = X0 @ R + tt
            for nm in common:
                Xw[idx[nm]] = self.prev_xy[nm]
            Xw = mds_layout(D, W, known, Xw, iters, lm)
            if _stress(Xw, D, W) < _stress(X, D, W):
                X = Xw
        if len(common) >= 3:
            ci = [idx[nm] for nm in common]
            Yp = np.array([self.prev_xy[nm] for nm in common])
            R, tt, _ = procrustes(X[ci], Yp, True)
            X = X @ R + tt
        else:
            X = X - X.mean(axis=0)
        self.prev_xy = {nm: (float(X[i, 0]), float(X[i, 1])) for nm, i in idx.items()}
        # per-node spread from residuals of measured links
        dist = np.linalg.norm(X[:, None, :] - X[None, :, :], axis=2)
        res2 = np.where(measured, (dist - D) ** 2, 0.0)
        cnt = measured.sum(axis=1)
        sig2 = np.zeros(n)
        for i in range(n):
            s_meas = np.min(1.0 / np.sqrt(W[i][measured[i]])) if cnt[i] else 1.0
            rms2 = res2[i].sum() / cnt[i] if cnt[i] else 1.0
            sig2[i] = max(s_meas ** 2, rms2)
        nodes: dict = {}
        for nm, i in idx.items():
            if self._is_worker(nm):
                nodes[nm] = NodeEstimate(nm, float(X[i, 0]), float(X[i, 1]), (sig2[i], 0.0, sig2[i]))
            elif nm in self.anchor_ids:
                nodes[nm] = NodeEstimate(nm, float(X[i, 0]), float(X[i, 1]), (sig2[i], 0.0, sig2[i]))
        # Map handedness vote: with 2 receivers a vehicle's own reflection is undetermined, so we
        # learn whether the (free) map frame is mirrored from vehicle motion: a vehicle drives along
        # its +x axis, so its receiver centroid moves along +x in the map.
        fits = {}
        for vid, vh in self.vehicles.items():
            ks = [k for k in range(len(vh.receivers)) if f"{vid}/{k}" in idx]
            if len(ks) < 2:
                continue
            M = np.array([vh.receivers[k] for k in ks], float)
            Y = np.array([X[idx[f"{vid}/{k}"]] for k in ks])
            Rp, tp, _ = procrustes(M, Y, allow_reflection=False)
            Mr = M * np.array([1.0, -1.0])
            Rm, tm, _ = procrustes(Mr, Y, allow_reflection=False)
            Rm = np.diag([1.0, -1.0]) @ Rm                 # so that M @ Rm + tm ~ Y
            fits[vid] = (Rp, tp, Rm, tm)
            c = Y.mean(axis=0)
            pc = self.prev_cent.get(vid)
            self.prev_cent[vid] = c
            if pc is not None:
                dvec = c - pc
                dn = float(np.linalg.norm(dvec))
                if dn > 0.3:
                    u = dvec / dn
                    sp, sm = float(Rp[0] @ u), float(Rm[0] @ u)
                    self.hand_votes += dn * (1.0 if sp > sm else -1.0)
        hand = 1.0 if self.hand_votes >= 0 else -1.0
        for vid, vh in self.vehicles.items():
            ks = [k for k in range(len(vh.receivers)) if f"{vid}/{k}" in idx]
            if not ks:
                continue
            Y = np.array([X[idx[f"{vid}/{k}"]] for k in ks])
            s2 = float(np.mean([sig2[idx[f"{vid}/{k}"]] for k in ks]))
            if len(ks) >= 2:
                Rp, tp, Rm, tm = fits[vid]
                o = tp if hand > 0 else tm             # image of the vehicle origin (0, 0)
            else:
                o = Y[0]                                # 1 receiver: offset error <= |mount|
                s2 += float(np.sum(np.square(vh.receivers[ks[0]])))
            nodes[vid] = NodeEstimate(vid, float(o[0]), float(o[1]), (s2, 0.0, s2))
        return MapEstimate(t, "relative", nodes, self._note())

    # ---------------------------------------------------------------- public
    def update(self, meas: Iterable[RangeMeas], odom: Optional[Mapping] = None,
               t: Optional[float] = None, q_scale: Optional[Mapping[str, float]] = None) -> MapEstimate:
        """Feed this tick's ranges and odometry {vehicle_id: Odom or (v, heading[, sigma_v,
        sigma_h])}; returns the map at time t (default: latest measurement time)."""
        meas = list(meas)
        oks = sorted([m for m in meas if m.ok and math.isfinite(m.r)], key=lambda m: m.t)
        if t is None:
            t = max([m.t for m in meas], default=self.t if self.t is not None else 0.0)
            if odom:
                t = max(t, max(getattr(o, "t", t) for o in odom.values()))
        dt = 0.0 if self.t is None else max(0.0, t - self.t)
        self.t = t
        if q_scale:
            self.q_scale.update(q_scale)
        if odom:
            for vid, o in odom.items():
                if hasattr(o, "heading"):
                    self.odom[vid] = (float(o.v), float(o.heading), float(o.sigma_v), float(o.sigma_h))
                else:
                    o = tuple(o)
                    self.odom[vid] = (float(o[0]), float(o[1]),
                                      float(o[2]) if len(o) > 2 else 0.1,
                                      float(o[3]) if len(o) > 3 else math.radians(2.0))
        for m in oks:
            s = self._sigma_eff(m)
            self.buf.setdefault(m.tag_id, {})[m.rx_id] = (m.r, s, m.t)
            self.buf.setdefault(m.rx_id, {})[m.tag_id] = (m.r, s, m.t)
        if self.mode == "anchored":
            self.last = self._update_anchored(oks, dt)
            return self.last
        for m in oks:
            key = (m.tag_id, m.rx_id) if m.tag_id < m.rx_id else (m.rx_id, m.tag_id)
            old = self.rng_tab.get(key)
            if old is None or m.t >= old[2]:
                self.rng_tab[key] = (m.r, self._sigma_eff(m), m.t)
        if t - self.last_solve_t >= 1.0 / self.kp["rate_hz"] - 1e-9:
            self.last_solve_t = t
            self.last = self._solve_relative()
        return self.last
