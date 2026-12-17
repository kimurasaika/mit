"""Prediction tools (no training): machine stopping, momentum, swinging load, swept footprint,
worker reach disc, constant-velocity worker prediction.

Not safety-certified. The design follows the idea of ISO/TS 15066 speed-and-separation
monitoring and of reachability analysis (worst-case discs), adapted to vehicles.

Frames: a vehicle frame has x forward, y left, origin at the footprint centre (same as
VehicleSpec.receivers). World frame: x east, y north. Poses are (x, y, yaw).
"""
from __future__ import annotations

import math
from typing import Optional, Sequence

import numpy as np
from scipy.optimize import minimize_scalar

from .params import P

Polygon = np.ndarray  # (N, 2) float, vertices in order


# ====================================================================== stopping / momentum
def stopping_distance(v: float, a: float, T_r: float) -> float:
    """S_m = v*T_r + v^2/(2a): travel during the reaction time, then constant decel to rest."""
    v = max(float(v), 0.0)
    if v == 0.0:
        return 0.0
    if a <= 0.0:
        return math.inf
    return v * T_r + v * v / (2.0 * a)


def stop_time(v: float, a: float) -> float:
    """T_s = v / a (braking time, reaction time excluded)."""
    v = max(float(v), 0.0)
    if v == 0.0:
        return 0.0
    return math.inf if a <= 0.0 else v / a


def kinetic_energy(m: float, v: float) -> float:
    """E = 0.5 m v^2 (J). What the brakes must remove."""
    return 0.5 * m * v * v


def momentum(m: float, v: float) -> float:
    """p = m v (kg m/s)."""
    return m * v


def effective_decel(a_brake: float, mu: float, g: Optional[float] = None) -> float:
    """a = min(a_brake, mu*g): brakes cannot decelerate faster than tyre friction allows.

    Mass cancels (friction force mu*m*g over mass m), so a heavier machine does not stop
    faster; it carries more energy E = 0.5 m v^2 into whatever it hits.
    """
    g = P.G if g is None else g
    return min(float(a_brake), float(mu) * g)


def brake_energy_work(m: float, v: float, a: float) -> dict:
    """Momentum view of one stop: energy, momentum, braking force, braking distance."""
    return dict(E=kinetic_energy(m, v), p=momentum(m, v), F=m * a,
                d_brake=(v * v / (2 * a)) if a > 0 else math.inf)


# ====================================================================== swinging load
def pendulum_swing_angle(L: float, a: float, g: Optional[float] = None,
                         v: Optional[float] = None) -> float:
    """Largest forward angle (rad) of a load hanging at rest when the vehicle brakes from v at a.

    Undamped point load on a rigid link of length L, pivot fixed to the vehicle. While braking
    the load feels g down and a forward, i.e. an effective gravity g_eff = sqrt(g^2 + a^2) tilted
    forward by theta_eq = atan(a/g). From rest at theta = 0 it swings symmetrically about
    theta_eq (exact for the nonlinear pendulum):
        phi = theta - theta_eq,  L phi'' = -g_eff sin(phi),  phi(0) = -theta_eq,
        sin(phi(t)/2) = k sn(w0 t - K(m), m),  k = sin(theta_eq/2), m = k^2, w0 = sqrt(g_eff/L)
    so theta rises monotonically from 0 to 2 theta_eq in half a swing period T_half = 2K/w0.
    The vehicle is at rest after T_s = v/a; then the load swings freely under g. Energy:
        1 - cos(theta_after) = (a/g) sin(theta_s)      (theta_s, theta at the moment of rest)
    - v None (or T_s >= T_half): the long-brake bound 2 atan(a/g) (also covers the free swing
      after any stop time, see the case analysis in the code).
    - T_s < T_half (short stop, e.g. 12 km/h at 4.9 m/s^2 stops in 0.68 s while T_half = 1.5 s
      for L = 2.5 m): theta_s < 2 theta_eq, the load still moves forward at rest, and the peak
      is theta_after = acos(1 - (a/g) sin theta_s). 2 atan(a/g) over-predicts this by ~40 %.
    Limits: no damping (conservative), lateral swing in turns ignored, rigid link.
    """
    from scipy.special import ellipj, ellipk
    g = P.G if g is None else g
    if L <= 0.0 or a <= 0.0:
        return 0.0
    th_eq = math.atan(a / g)
    two = 2.0 * th_eq
    # free swing after a stop at any theta_s in [0, 2 theta_eq]: worst sin(theta_s)
    s_max = 1.0 if two >= math.pi / 2.0 else math.sin(two)
    after_worst = math.acos(max(-1.0, 1.0 - (a / g) * s_max))
    if v is None or v <= 0.0:
        return max(two, after_worst) if v is None else 0.0
    T_s = v / a
    g_eff = math.hypot(g, a)
    w0 = math.sqrt(g_eff / L)
    m = math.sin(th_eq / 2.0) ** 2
    K = float(ellipk(m))
    if T_s >= 2.0 * K / w0:
        return max(two, after_worst)
    sn = float(ellipj(w0 * T_s - K, m)[0])
    phi = 2.0 * math.asin(max(-1.0, min(1.0, math.sqrt(m) * sn)))
    th_s = th_eq + phi
    th_after = math.acos(max(-1.0, min(1.0, 1.0 - (a / g) * math.sin(th_s))))
    return max(th_s, th_after)


def pendulum_reach(L: float, a: float, g: Optional[float] = None, v: Optional[float] = None,
                   theta0: float = 0.0) -> float:
    """Max forward horizontal reach of a hanging load when the vehicle brakes at constant a.

    reach = L * sin(min(theta_b + theta0, pi/2)),  theta_b = pendulum_swing_angle(L, a, g, v)

    v None = the long-brake bound theta_b = 2 atan(a/g) ("the swing amplitude doubles"); with v
    the braking time T_s = v/a is taken into account (a short stop swings the load much less).
    theta0 (rad) = allowance for a swing already present when braking starts (acceleration after
    a resume, a load not yet settled); added linearly (small-angle superposition, approximate
    for large angles). Beyond pi/2 the horizontal reach cannot exceed L.
    """
    if L <= 0.0:
        return 0.0
    th = pendulum_swing_angle(L, a, g, v) + max(float(theta0), 0.0)
    if th <= 0.0:
        return 0.0
    return L * math.sin(min(th, math.pi / 2.0))


def swing_settle_time(theta_b: float, theta_allow: float, damping: float) -> float:
    """Time for a damped swing of amplitude theta_b to decay to theta_allow.

    theta'' + c theta' + w^2 theta = 0 decays as exp(-c t / 2): t = (2/c) ln(theta_b/theta_allow).
    """
    if theta_b <= theta_allow or theta_b <= 0.0:
        return 0.0
    if damping <= 0.0 or theta_allow <= 0.0:
        return math.inf
    return 2.0 / damping * math.log(theta_b / theta_allow)


def total_forward_reach(a: float, v: float, L: float, T_r: float, pivot_x: float = 0.0,
                        front_x: Optional[float] = None, g: Optional[float] = None,
                        theta0: float = 0.0) -> float:
    """Forward-most hazard point at the end of a stop, measured from the vehicle origin now.

    = S_m(a) + max(front_x, pivot_x + pendulum_reach(L, a, v=v))   (front_x None -> load only)
    """
    swing = pivot_x + pendulum_reach(L, a, g, v=v, theta0=theta0)
    front = swing if front_x is None else max(front_x, swing)
    return stopping_distance(v, a, T_r) + front


def best_brake_decel(v: float, L: float, a_max: float, T_r: float, pivot_x: float = 0.0,
                     front_x: Optional[float] = None, g: Optional[float] = None,
                     n_grid: int = 401, theta0: float = 0.0) -> float:
    """Decel a in (0, a_max] that minimises the total forward reach (stop + load swing).

    Harder braking shortens S_m = v T_r + v^2/(2a) but can swing the load further forward. The
    swing uses the braking time (pendulum_swing_angle with v). For a load hanging at rest the
    result is a_max in every case we checked: a short stop gives the load an impulse ~ v that
    hardly depends on a, and once the stop lasts half a swing period (T_s >= pi sqrt(L/g)) the
    S_m slope v^2/(2a^2) >= pi^2 L/(2g) beats the swing slope (<= 2L/g). The search is kept so
    other swing models (measured, damped, a different theta0) plug in unchanged.
    Bounded scalar minimisation plus a grid check (the objective can be flat or kinked). With no
    load (L = 0) the answer is a_max.
    """
    if a_max <= 0.0:
        raise ValueError("a_max must be > 0")
    if L <= 0.0 or v <= 0.0:
        return float(a_max)

    def f(a: float) -> float:
        return total_forward_reach(a, v, L, T_r, pivot_x, front_x, g, theta0)

    a_lo = a_max * 1e-3
    grid = np.linspace(a_lo, a_max, n_grid)
    vals = np.array([f(a) for a in grid])
    k = int(np.argmin(vals))
    best_a, best_f = float(grid[k]), float(vals[k])
    lo = float(grid[max(k - 1, 0)])
    hi = float(grid[min(k + 1, n_grid - 1)])
    if hi > lo:
        res = minimize_scalar(f, bounds=(lo, hi), method="bounded",
                              options={"xatol": 1e-6 * a_max})
        if res.success and float(res.fun) <= best_f:
            best_a, best_f = float(res.x), float(res.fun)
    if f(a_max) <= best_f + 1e-9:   # prefer the hardest brake on ties (shorter S_m)
        best_a = float(a_max)
    return best_a


def brake_tradeoff(v: float, L: float, a_max: float, T_r: float, pivot_x: float = 0.0,
                   front_x: Optional[float] = None, n: int = 200,
                   g: Optional[float] = None, theta0: float = 0.0) -> dict:
    """Arrays for the trade-off plot: a, S_m(a), swing reach(a) (with the braking time),
    the long-brake bound L sin(2 atan(a/g)), total(a), and a*."""
    a = np.linspace(a_max / n, a_max, n)
    S_m = np.array([stopping_distance(v, x, T_r) for x in a])
    swing = np.array([pendulum_reach(L, x, g, v=v, theta0=theta0) for x in a])
    swing_long = np.array([pendulum_reach(L, x, g) for x in a])
    total = np.array([total_forward_reach(x, v, L, T_r, pivot_x, front_x, g, theta0) for x in a])
    a_star = best_brake_decel(v, L, a_max, T_r, pivot_x, front_x, g, theta0=theta0)
    return dict(a=a, S_m=S_m, swing=swing, swing_long=swing_long, total=total, a_star=a_star,
                total_star=total_forward_reach(a_star, v, L, T_r, pivot_x, front_x, g, theta0))


# ====================================================================== geometry
def rect_footprint(length: float, width: float) -> Polygon:
    """Vehicle-frame rectangle centred on the origin (CCW)."""
    hl, hw = length / 2.0, width / 2.0
    return np.array([[hl, hw], [-hl, hw], [-hl, -hw], [hl, -hw]], dtype=float)


def convex_hull(points: np.ndarray) -> Polygon:
    """Monotone-chain convex hull, CCW, no repeated end point."""
    pts = np.unique(np.asarray(points, dtype=float), axis=0)
    if len(pts) <= 2:
        return pts
    pts = pts[np.lexsort((pts[:, 1], pts[:, 0]))]

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    lower: list = []
    for p in pts:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], p) <= 0:
            lower.pop()
        lower.append(p)
    upper: list = []
    for p in pts[::-1]:
        while len(upper) >= 2 and cross(upper[-2], upper[-1], p) <= 0:
            upper.pop()
        upper.append(p)
    return np.array(lower[:-1] + upper[:-1])


def vehicle_footprint(spec=None, length: Optional[float] = None, width: Optional[float] = None,
                      swing_reach: float = 0.0, load_radius: Optional[float] = None) -> Polygon:
    """Hazard polygon in the vehicle frame: body rectangle, plus the hanging load's forward
    swing (pivot_x .. pivot_x + swing_reach, half-size load_radius) as a convex hull."""
    length = spec.length if length is None else length
    width = spec.width if width is None else width
    poly = rect_footprint(length, width)
    L = getattr(spec, "pendulum_L", 0.0) if spec is not None else 0.0
    if L > 0.0:
        lr = P.LOAD_RADIUS if load_radius is None else load_radius
        px = spec.pendulum_x
        x0, x1 = px - lr, px + swing_reach + lr
        load = np.array([[x1, lr], [x0, lr], [x0, -lr], [x1, -lr]])
        poly = convex_hull(np.vstack([poly, load]))
    return poly


def transform(poly: np.ndarray, pose: Sequence[float]) -> np.ndarray:
    """Vehicle-frame points -> frame of `pose` (x, y, yaw)."""
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    R = np.array([[c, -s], [s, c]])
    return np.asarray(poly, dtype=float) @ R.T + np.array([x, y])


def inverse_transform(points: np.ndarray, pose: Sequence[float]) -> np.ndarray:
    """Frame-of-`pose` points -> vehicle frame at that pose."""
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    R = np.array([[c, -s], [s, c]])
    return (np.asarray(points, dtype=float) - np.array([x, y])) @ R


def point_in_polygon(p: Sequence[float], poly: np.ndarray) -> bool:
    """Even-odd ray test (works for any simple polygon)."""
    x, y = float(p[0]), float(p[1])
    inside = False
    n = len(poly)
    for i in range(n):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % n]
        if (y1 > y) != (y2 > y):
            xin = x1 + (y - y1) * (x2 - x1) / (y2 - y1)
            if x < xin:
                inside = not inside
    return inside


def point_polygon_distance(p: Sequence[float], poly: np.ndarray) -> float:
    """Euclidean distance from p to the polygon (0 if inside or on the edge)."""
    poly = np.asarray(poly, dtype=float)
    if len(poly) >= 3 and point_in_polygon(p, poly):
        return 0.0
    q = np.asarray(p, dtype=float)
    a = poly
    b = np.roll(poly, -1, axis=0)
    ab = b - a
    denom = np.einsum("ij,ij->i", ab, ab)
    denom[denom == 0.0] = 1.0
    t = np.clip(np.einsum("ij,ij->i", q - a, ab) / denom, 0.0, 1.0)
    proj = a + ab * t[:, None]
    return float(np.min(np.hypot(*(proj - q).T)))


def point_convex_polys_distance(p: Sequence[float], polys: np.ndarray) -> np.ndarray:
    """Distances from p to K convex polygons at once. polys: (K, N, 2). 0 inside."""
    polys = np.asarray(polys, dtype=float)
    q = np.asarray(p, dtype=float)
    a = polys
    b = np.roll(polys, -1, axis=1)
    ab = b - a
    aq = q - a
    cr = ab[..., 0] * aq[..., 1] - ab[..., 1] * aq[..., 0]
    inside = np.all(cr >= 0.0, axis=1) | np.all(cr <= 0.0, axis=1)
    denom = np.einsum("kij,kij->ki", ab, ab)
    denom = np.where(denom == 0.0, 1.0, denom)
    t = np.clip(np.einsum("kij,kij->ki", aq, ab) / denom, 0.0, 1.0)
    proj = a + ab * t[..., None]
    d = np.min(np.hypot(proj[..., 0] - q[0], proj[..., 1] - q[1]), axis=1)
    return np.where(inside, 0.0, d)


def cover_radius(receivers: Sequence[Sequence[float]], poly: np.ndarray, n_edge: int = 50) -> float:
    """max over hazard points h of min_k |R_k - h|.

    Used for the range-only check: for a worker at range r_min from the nearest receiver,
    the distance to the hazard set is >= r_min - cover_radius (triangle inequality via the
    receiver nearest to the closest hazard point).
    """
    R = np.asarray(receivers, dtype=float).reshape(-1, 2)
    poly = np.asarray(poly, dtype=float)
    pts = [poly]
    b = np.roll(poly, -1, axis=0)
    for s in np.linspace(0.0, 1.0, n_edge, endpoint=False)[1:]:
        pts.append(poly + (b - poly) * s)
    H = np.vstack(pts)
    d = np.hypot(H[:, None, 0] - R[None, :, 0], H[:, None, 1] - R[None, :, 1])
    return float(np.max(np.min(d, axis=1)))


# ====================================================================== path following
def _path_arrays(path: Sequence[Sequence[float]]):
    pts = np.asarray(path, dtype=float).reshape(-1, 2)
    seg = np.diff(pts, axis=0)
    seg_len = np.hypot(seg[:, 0], seg[:, 1])
    keep = seg_len > 1e-9
    pts = np.vstack([pts[:1], pts[1:][keep]])
    seg, seg_len = seg[keep], seg_len[keep]
    cum = np.concatenate([[0.0], np.cumsum(seg_len)])
    return pts, seg, seg_len, cum


def fillet_path(path: Sequence[Sequence[float]], radius: float,
                step_deg: float = 10.0) -> list[tuple[float, float]]:
    """Round every corner of a polyline with a circular arc of `radius` (clipped so the arc fits
    in half of each adjacent segment), drawn as straight steps of <= step_deg heading change.
    A vehicle cannot turn on the spot; a sharp vertex would rotate its footprint instantly."""
    pts = [tuple(map(float, p)) for p in path]
    if len(pts) < 3 or radius <= 0.0:
        return pts
    out = [pts[0]]
    for i in range(1, len(pts) - 1):
        p0, p1, p2 = np.array(pts[i - 1]), np.array(pts[i]), np.array(pts[i + 1])
        d1, d2 = p1 - p0, p2 - p1
        l1, l2 = float(np.hypot(*d1)), float(np.hypot(*d2))
        if l1 < 1e-9 or l2 < 1e-9:
            continue
        u1, u2 = d1 / l1, d2 / l2
        turn = math.atan2(u1[0] * u2[1] - u1[1] * u2[0], float(u1 @ u2))
        if abs(turn) < 1e-6:
            out.append(tuple(p1))
            continue
        tan_len = min(radius * math.tan(abs(turn) / 2.0), 0.5 * l1, 0.5 * l2)
        r = tan_len / math.tan(abs(turn) / 2.0)
        a = p1 - u1 * tan_len
        side = 1.0 if turn > 0 else -1.0
        n1 = np.array([-u1[1], u1[0]]) * side
        centre = a + n1 * r
        n = max(1, int(math.ceil(math.degrees(abs(turn)) / step_deg)))
        start = math.atan2(a[1] - centre[1], a[0] - centre[0])
        for k in range(n + 1):
            ang = start + side * abs(turn) * k / n
            out.append((float(centre[0] + r * math.cos(ang)), float(centre[1] + r * math.sin(ang))))
    out.append(pts[-1])
    return out


def path_turns(path: Sequence[Sequence[float]]) -> tuple[np.ndarray, np.ndarray]:
    """(arc length of each inner vertex, |heading change| there in rad)."""
    pts, seg, seg_len, cum = _path_arrays(path)
    if len(seg) < 2:
        return np.zeros(0), np.zeros(0)
    hd = np.arctan2(seg[:, 1], seg[:, 0])
    dpsi = np.abs((np.diff(hd) + math.pi) % (2.0 * math.pi) - math.pi)
    return cum[1:-1], dpsi


def max_turn_within(path: Optional[Sequence[Sequence[float]]], d: float,
                    s0: Optional[float] = None) -> float:
    """Total |heading change| of the path over the next d metres of arc length from s0
    (s0 None = the worst window anywhere on the path). 0 for a straight or missing path."""
    if path is None or len(path) < 3 or d <= 0.0:
        return 0.0
    cs, dpsi = path_turns(path)
    if not len(cs):
        return 0.0
    if s0 is not None:
        sel = (cs > s0 - 1e-9) & (cs <= s0 + d)
        return float(dpsi[sel].sum())
    best = 0.0
    for i in range(len(cs)):
        sel = (cs >= cs[i]) & (cs <= cs[i] + d)
        best = max(best, float(dpsi[sel].sum()))
    return best


def rotation_sweep(rho: float, dpsi: float) -> float:
    """Extra travel of a hazard point at radius rho from the vehicle origin when the heading
    turns by dpsi during the stop: chord 2 rho sin(dpsi/2) (dpsi capped at pi)."""
    return 2.0 * rho * math.sin(min(abs(dpsi), math.pi) / 2.0)


def project_on_path(xy: Sequence[float], path: Sequence[Sequence[float]]) -> float:
    """Arc length s of the closest point of the polyline to xy."""
    pts, seg, seg_len, cum = _path_arrays(path)
    q = np.asarray(xy, dtype=float)
    t = np.clip(np.einsum("ij,ij->i", q - pts[:-1], seg) / seg_len ** 2, 0.0, 1.0)
    proj = pts[:-1] + seg * t[:, None]
    k = int(np.argmin(np.hypot(*(proj - q).T)))
    return float(cum[k] + t[k] * seg_len[k])


def pose_on_path(s: float, path: Sequence[Sequence[float]]) -> tuple[float, float, float]:
    """(x, y, yaw) at arc length s; beyond the ends the last segment is extended straight."""
    pts, seg, seg_len, cum = _path_arrays(path)
    k = int(np.clip(np.searchsorted(cum, s, side="right") - 1, 0, len(seg) - 1))
    u = seg[k] / seg_len[k]
    p = pts[k] + u * (s - cum[k])
    return float(p[0]), float(p[1]), float(math.atan2(u[1], u[0]))


def travel_until_stop(t: float, v: float, a: float, T_r: float) -> tuple[float, float]:
    """Distance travelled and speed at time t after a STOP request (reaction, then decel)."""
    v = max(v, 0.0)
    if t <= T_r:
        return v * t, v
    tb = min(t - T_r, stop_time(v, a))
    return v * T_r + v * tb - 0.5 * a * tb * tb, max(v - a * tb, 0.0)


def swept_until_stop(pose: Sequence[float], path: Optional[Sequence[Sequence[float]]], v: float,
                     a: float, T_r: float, dt: Optional[float] = None,
                     footprint: Optional[np.ndarray] = None) -> list[tuple[float, np.ndarray]]:
    """Footprint polygons (in the frame of `pose`/`path`) from now until the vehicle is at rest.

    The vehicle keeps speed v for T_r, then brakes at a. It follows `path` (a polyline in the
    same frame as pose), starting from the projection of pose; heading = segment direction.
    path None (or < 2 points) = straight ahead along the pose heading.
    Returns [(t, polygon)], t = 0, dt, ..., T_r + v/a (last time included exactly).
    """
    dt = P.SWEEP_DT if dt is None else dt
    poly = rect_footprint(P.TRACTOR_LENGTH, P.TRACTOR_WIDTH) if footprint is None else footprint
    t_end = T_r + stop_time(v, a) if v > 0 else 0.0
    if not math.isfinite(t_end):
        raise ValueError("a must be > 0 to stop")
    times = list(np.arange(0.0, t_end, dt)) + [t_end] if t_end > 0 else [0.0]
    straight = path is None or len(path) < 2
    if straight:
        x0, y0, yaw0 = pose
        path = [(x0, y0), (x0 + math.cos(yaw0), y0 + math.sin(yaw0))]
        s0 = 0.0
    else:
        s0 = project_on_path(pose[:2], path)
    out = []
    for t in times:
        s, _ = travel_until_stop(t, v, a, T_r)
        if straight:
            x0, y0, yaw0 = pose
            p = (x0 + s * math.cos(yaw0), y0 + s * math.sin(yaw0), yaw0)
        else:
            p = pose_on_path(s0 + s, path)
        out.append((float(t), transform(poly, p)))
    return out


# ====================================================================== worker
def reachable_radius(env, tau: float, v_est=None) -> float:
    """Worst-case distance a worker can move in tau seconds, plus env.extra_margin.

        r(tau) = min(|v| tau + 0.5 a_h tau^2,  max(v_h, |v|) tau) + extra_margin

    Choice: the first term is accel-limited (a worker standing still cannot be at v_h at
    once), the second is the speed cap. min() of the two is never below the true reach of
    "accelerate at a_h up to v_max, then hold" (that curve is v_max tau - (v_max-|v|)^2/2a_h
    after the knee), so it is conservative yet tighter than v_h tau for short horizons.
    The cap uses max(v_h, |v|) so a worker already moving faster than v_h is not
    under-predicted. v_est None = speed unknown -> assume |v| = v_h, giving v_h tau.
    A worse health envelope (bigger v_h, a_h, extra_margin) never gives a smaller radius.
    """
    tau = max(float(tau), 0.0)
    if v_est is None:
        r = env.v_h * tau
    else:
        s = float(np.linalg.norm(np.atleast_1d(np.asarray(v_est, dtype=float))))
        r = min(s * tau + 0.5 * env.a_h * tau * tau, max(env.v_h, s) * tau)
    return r + env.extra_margin


def cv_predict(x: Sequence[float], Pcov: Optional[np.ndarray], tau: float,
               q_acc: Optional[float] = None, q_scale: float = 1.0):
    """Constant-velocity prediction of a KF state x = [px, py, vx, vy] by tau seconds.

    Process noise: continuous white-noise acceleration with density q = q_acc * q_scale
    per axis (q_scale comes from the health envelope: an impaired worker is less
    predictable). Returns (x_pred, P_pred). The CV model is the no-training baseline that
    matches or beats many learned pedestrian predictors (Schoeller et al., RA-L 2020).
    """
    q = (P.Q_ACC_WORKER if q_acc is None else q_acc) * q_scale
    x = np.asarray(x, dtype=float)
    F = np.eye(4)
    F[0, 2] = F[1, 3] = tau
    q1 = np.array([[tau ** 3 / 3.0, tau ** 2 / 2.0], [tau ** 2 / 2.0, tau]]) * q
    Q = np.zeros((4, 4))
    Q[np.ix_([0, 2], [0, 2])] = q1
    Q[np.ix_([1, 3], [1, 3])] = q1
    Pc = np.zeros((4, 4)) if Pcov is None else np.asarray(Pcov, dtype=float)
    return F @ x, F @ Pc @ F.T + Q


def cv_predict_path(x: Sequence[float], Pcov: Optional[np.ndarray], taus: Sequence[float],
                    q_acc: Optional[float] = None, q_scale: float = 1.0):
    """cv_predict at several horizons: returns (means (K,2), covs (K,2,2))."""
    means, covs = [], []
    for tau in taus:
        xp, Pp = cv_predict(x, Pcov, tau, q_acc, q_scale)
        means.append(xp[:2])
        covs.append(Pp[:2, :2])
    return np.array(means), np.array(covs)
