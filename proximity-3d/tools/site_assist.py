"""site_assist.py - the construction drive's help walk (ASSIST), used by tools/server.py.

On the construction site the person wearing the real armband drives ONE worker; the rest of the
crew follow their scripted walks. When the driven worker is down (the band's fall countdown or
help, or Fall (test)), the nearest crew members walk over to help:

    - at most 2, by WALKING distance (not straight distance), within 40 m, never the driven worker,
      never a fallen one;
    - around the site plan: a 0.5 m grid over the site, every blocking feature, building column,
      west infill wall and the hoarding fence grown by 0.4 m (body radius + clearance); the
      building bays, the scaffold, roads, footpaths and the gate gap are walkable;
    - they hurry (up to 1.6 m/s, 1.2 m/s^2 up, braking to 0) and stop 1.2 m from the worker
      ("with you");
    - when the band clears they walk back (at least 1.3 m/s) and rejoin their script where it is
      by then (no jump), then follow it again.

Machines: every plan (pick, walk back, re-route) also blocks each machine's body where it is now
(its footprint's bounding box + 1 m, and the hanging load), so a helper walks around a stopped,
digging or parked machine. While walking, a helper checks the next 3 m of its path against the
machines every tick: when a machine has come into the way (closer than 0.15 m of clearance) it
re-plans around it (at most every 0.5 s), else it waits (speed 0); with 3 m or less to go it
stops there ("with you"). The machines' SLOW / STOP decisions still apply to helpers like to any
worker: nothing in safety is switched off. Positions are simulated; a real system would use the
UWB positions.

No proxsim edit: like server.DriveStepper, a helper is moved by rewriting its WorkerSpec.path to
ONE point every tick (world._Worker re-reads spec.path each step and returns path[0] for a
one-point path; its path times, cached at init, are only used again once the ORIGINAL path
object is put back). Pure Python + numpy; scipy.sparse.csgraph when present (else a heapq
Dijkstra). No server import, so it can be tested alone (tools/test_assist.py).

Simulation only. Not safety-certified.
"""
from __future__ import annotations

import heapq
import math
import sys
import threading
import time
from pathlib import Path
from typing import Optional

import numpy as np

_SIM = Path(__file__).resolve().parent.parent.parent / "proximity-sim"
if str(_SIM) not in sys.path:
    sys.path.insert(0, str(_SIM))
from proxsim import site_construction as SCN  # noqa: E402  (read only)
from proxsim.params import P as PRM  # noqa: E402  (read only: LOAD_RADIUS)

try:                                                  # optional: 10x faster floods
    from scipy.sparse import csr_matrix
    from scipy.sparse.csgraph import dijkstra as _sp_dijkstra
    HAVE_SCIPY = True
except Exception:                                     # pragma: no cover - fallback path
    HAVE_SCIPY = False

ASSIST = dict(radius_m=40.0, n=2, hurry_mps=1.6, stop_m=1.2, acc_up=1.2, acc_down=2.0,
              cell_m=0.5, pad_m=0.4, snap_m=2.0, refill_s=1.0, min_gap_m=0.8,
              # machines: plan pad around the body's box, the clearance a walk keeps, the
              # look-ahead checked every tick, re-plans at most this often, stop when this close
              mach_pad_m=1.0, guard_m=0.15, look_m=3.0, replan_s=0.5, near_m=3.0)
STATES = ("going", "arrived", "returning")
COLS = ["worker", "state", "rem_m", "dist_m", "eta_s"]
NOTE = "Simulated: the crew walk the site plan; a real system would use UWB positions."
GRID_BOUNDS = (-6.0, -6.0, 126.0, 78.0)               # site [0, 0, 120, 72] plus 6 m
RETURN_MIN_MPS = 1.3                                  # walk back at max(this, the script speed)
SHORTLIST = 1.1                                       # flood distance <= 1.1 x radius to be tried
COL_HALF = 0.3                                        # building column half size (col_size 0.6)
INFILL_HALF = 0.1                                     # west infill wall: x0 +/- 0.1 m
FENCE_HALF = 0.05                                     # hoarding panel: 0.1 m thick
_SQ2 = math.sqrt(2.0)
_STEPS = ((1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
          (1, 1, _SQ2), (1, -1, _SQ2), (-1, 1, _SQ2), (-1, -1, _SQ2))


def meta_block() -> dict:
    """meta.assist of a construction drive (live header and final export)."""
    a = ASSIST
    return dict(radius_m=a["radius_m"], n=a["n"], hurry_mps=a["hurry_mps"], stop_m=a["stop_m"],
                cell_m=a["cell_m"], pad_m=a["pad_m"], states=list(STATES), cols=list(COLS),
                note=NOTE)


def _r(x, nd: int = 1):
    """Round for JSON like export3d._r: None for None / NaN / inf, int when integral."""
    if x is None:
        return None
    x = float(x)
    if not math.isfinite(x):
        return None
    v = round(x, nd)
    return int(v) if v == int(v) and abs(v) < 1e15 else v


# ---------------------------------------------------------------- the walkable site plan
def site_obstacles(pad: float = ASSIST["pad_m"]) -> list:
    """Padded rects (x0, y0, x1, y1) nobody walks through: blocking features (block: True), the
    building's columns and west infill walls, and the hoarding fence minus its gate gaps."""
    out = [r for _fid, r in SCN.blocking_rects(pad)]
    h = COL_HALF + pad
    out += [(cx - h, cy - h, cx + h, cy + h) for cx, cy in SCN.column_centres()]
    bld = next(f for f in SCN.SITE["features"] if f["id"] == "building")
    x0 = float(bld["rect"][0])
    for y0, y1 in bld.get("infill_west_bays") or []:
        out.append((x0 - INFILL_HALF - pad, y0 - pad, x0 + INFILL_HALF + pad, y1 + pad))
    hx0, hy0, hx1, hy1 = SCN.SITE["hoarding"]["rect"]
    t = FENCE_HALF
    walls = [(hx0 - t, hy0 - t, hx0 + t, hy1 + t), (hx1 - t, hy0 - t, hx1 + t, hy1 + t),
             (hx0 - t, hy1 - t, hx1 + t, hy1 + t)]
    xs = hx0
    for g0, g1 in sorted((g[0], g[2]) for g in SCN.SITE["hoarding"].get("gaps") or []):
        walls.append((xs - t, hy0 - t, g0 + t, hy0 + t))     # the south side minus the gate gaps
        xs = g1
    walls.append((xs - t, hy0 - t, hx1 + t, hy0 + t))
    out += [(a - pad, b - pad, c + pad, d + pad) for a, b, c, d in walls]
    return [tuple(float(v) for v in r) for r in out]


def _seg_rect(a, b, r) -> bool:
    """True when segment a-b meets the closed rect r (Liang-Barsky)."""
    x0, y0, x1, y1 = r
    dx, dy = b[0] - a[0], b[1] - a[1]
    t0, t1 = 0.0, 1.0
    for p, q in ((-dx, a[0] - x0), (dx, x1 - a[0]), (-dy, a[1] - y0), (dy, y1 - a[1])):
        if abs(p) < 1e-12:
            if q < 0:
                return False
        else:
            u = q / p
            if p < 0:
                t0 = max(t0, u)
            else:
                t1 = min(t1, u)
            if t0 > t1:
                return False
    return True


def plen(pts) -> float:
    return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(pts, pts[1:]))


def poly_at(pts, s: float) -> tuple:
    """Point at arc length s along the polyline pts (clamped to its ends)."""
    if s <= 0.0 or len(pts) == 1:
        return pts[0]
    acc = 0.0
    for a, b in zip(pts, pts[1:]):
        L = math.hypot(b[0] - a[0], b[1] - a[1])
        if L > 0.0 and acc + L >= s:
            f = (s - acc) / L
            return (a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1]))
        acc += L
    return pts[-1]


def cut_at_circle(pts, c, r: float) -> list:
    """The polyline up to where it first enters the circle (c, r) (exact)."""
    out = [pts[0]]
    if math.hypot(pts[0][0] - c[0], pts[0][1] - c[1]) <= r:
        return out
    for a, b in zip(pts, pts[1:]):
        dx, dy = b[0] - a[0], b[1] - a[1]
        fx, fy = a[0] - c[0], a[1] - c[1]
        A = dx * dx + dy * dy
        if A > 0.0:
            B = 2.0 * (fx * dx + fy * dy)
            C = fx * fx + fy * fy - r * r
            disc = B * B - 4.0 * A * C
            if disc >= 0.0:
                u = (-B - math.sqrt(disc)) / (2.0 * A)
                if 0.0 <= u <= 1.0:
                    out.append((a[0] + u * dx, a[1] + u * dy))
                    return out
        out.append(b)
    return out


def path_pos(path, t: float) -> tuple:
    """(x, y) of a WorkerSpec path [(t, x, y)] at time t (as world._Worker._path_pos)."""
    if t <= path[0][0] or len(path) == 1:
        return float(path[0][1]), float(path[0][2])
    if t >= path[-1][0]:
        return float(path[-1][1]), float(path[-1][2])
    for (t0, x0, y0), (t1, x1, y1) in zip(path, path[1:]):
        if t0 <= t <= t1:
            f = 0.0 if t1 <= t0 else (t - t0) / (t1 - t0)
            return x0 + f * (x1 - x0), y0 + f * (y1 - y0)
    return float(path[-1][1]), float(path[-1][2])


def walk_speed(path) -> float:
    """The script's walking speed (first moving segment), else 1.3 m/s."""
    for (t0, x0, y0), (t1, x1, y1) in zip(path, path[1:]):
        d = math.hypot(x1 - x0, y1 - y0)
        if t1 > t0 and d > 1e-6:
            return d / (t1 - t0)
    return RETURN_MIN_MPS


# ---------------------------------------------------------------- machines (where they are now)
def machine_shapes(world) -> list:
    """Every machine's hazard now, as proxsim's clearance sees it (metrics.clearance_matrix): the
    body ("box", cx, cy, cos, sin, half length, half width) and a hanging load ("disc", x, y, r).
    A world without vehicles (test stubs) has none."""
    out = []
    for vh in (getattr(world, "vehicles", None) or {}).values():
        tr = vh.truth()                                   # pure: no state change
        c, s = math.cos(tr.heading), math.sin(tr.heading)
        out.append(("box", float(tr.x), float(tr.y), c, s, 0.5 * float(tr.length),
                    0.5 * float(tr.width)))
        if tr.load_x is not None:
            out.append(("disc", float(tr.load_x), float(tr.load_y), float(PRM.LOAD_RADIUS)))
    return out


def machine_rects(shapes: list, pad: float) -> list:
    """Axis-aligned boxes (x0, y0, x1, y1) around the shapes, grown by pad (for the plan)."""
    out = []
    for sh in shapes:
        if sh[0] == "box":
            _k, x, y, c, s, hl, hw = sh
            ex, ey = abs(c) * hl + abs(s) * hw, abs(s) * hl + abs(c) * hw
        else:
            _k, x, y, r = sh
            ex = ey = r
        out.append((x - ex - pad, y - ey - pad, x + ex + pad, y + ey + pad))
    return out


def machine_dist(shapes: list, x: float, y: float) -> float:
    """Distance from (x, y) to the nearest shape (0 inside a body; a load: to its sphere)."""
    d = math.inf
    for sh in shapes:
        if sh[0] == "box":
            _k, cx, cy, c, s, hl, hw = sh
            dx, dy = x - cx, y - cy
            lx = abs(c * dx + s * dy) - hl
            ly = abs(-s * dx + c * dy) - hw
            d = min(d, math.hypot(max(lx, 0.0), max(ly, 0.0)))
        else:
            _k, cx, cy, r = sh
            d = min(d, math.hypot(x - cx, y - cy) - r)
    return d


class SiteGrid:
    """0.5 m occupancy grid of the padded obstacles: a cell is free when its centre lies outside
    every padded rect. 8-connected moves (cost 1 or sqrt 2 times the cell size); a diagonal only
    when both side cells are free (no corner cutting), so a move between two free centres never
    crosses a padded rect (every rect is wider than a cell)."""

    def __init__(self, rects: Optional[list] = None, cell: float = ASSIST["cell_m"],
                 bounds: tuple = GRID_BOUNDS, pad: float = ASSIST["pad_m"]):
        self.rects = list(rects) if rects is not None else site_obstacles(pad)
        self.cell, self.b = float(cell), tuple(float(v) for v in bounds)
        self.nx = int(round((self.b[2] - self.b[0]) / self.cell))
        self.ny = int(round((self.b[3] - self.b[1]) / self.cell))
        free = bytearray(b"\x01") * (self.nx * self.ny)
        self._block(free, self.rects)
        self.free = bytes(free)
        self._csr = None
        self._lock = threading.Lock()

    def _block(self, free: bytearray, rects) -> None:
        """Mark every cell whose centre lies in one of the rects as blocked."""
        for x0, y0, x1, y1 in rects:
            i0 = max(0, math.ceil((x0 - self.b[0]) / self.cell - 0.5))
            i1 = min(self.nx - 1, math.floor((x1 - self.b[0]) / self.cell - 0.5))
            j0 = max(0, math.ceil((y0 - self.b[1]) / self.cell - 0.5))
            j1 = min(self.ny - 1, math.floor((y1 - self.b[1]) / self.cell - 0.5))
            for j in range(j0, j1 + 1):
                for i in range(i0, i1 + 1):
                    free[j * self.nx + i] = 0

    def with_rects(self, extra: list) -> "SiteGrid":
        """A copy with more blocked rects (the machines now): same bounds and cells, its own
        graph (prepare() about 10 ms)."""
        g = SiteGrid.__new__(SiteGrid)
        g.rects = self.rects + [tuple(float(v) for v in r) for r in extra]
        g.cell, g.b, g.nx, g.ny = self.cell, self.b, self.nx, self.ny
        free = bytearray(self.free)
        g._block(free, extra)
        g.free = bytes(free)
        g._csr = None
        g._lock = threading.Lock()
        return g

    @property
    def n_free(self) -> int:
        return sum(self.free)

    def centre(self, k: int) -> tuple:
        j, i = divmod(k, self.nx)
        return (self.b[0] + (i + 0.5) * self.cell, self.b[1] + (j + 0.5) * self.cell)

    def cell_of(self, x: float, y: float) -> Optional[int]:
        i = math.floor((x - self.b[0]) / self.cell)
        j = math.floor((y - self.b[1]) / self.cell)
        if not (0 <= i < self.nx and 0 <= j < self.ny):
            return None
        return j * self.nx + i

    def is_free(self, x: float, y: float) -> bool:
        k = self.cell_of(x, y)
        return k is not None and bool(self.free[k])

    def snap(self, x: float, y: float, max_m: float = ASSIST["snap_m"]) -> Optional[int]:
        """The point's own cell when free, else the free cell whose centre is nearest (within
        max_m), else None."""
        k = self.cell_of(x, y)
        if k is not None and self.free[k]:
            return k
        best, bd = None, math.inf
        n = int(max_m / self.cell) + 1
        i0 = math.floor((x - self.b[0]) / self.cell)
        j0 = math.floor((y - self.b[1]) / self.cell)
        for dj in range(-n, n + 1):
            for di in range(-n, n + 1):
                i, j = i0 + di, j0 + dj
                if 0 <= i < self.nx and 0 <= j < self.ny and self.free[j * self.nx + i]:
                    cx, cy = self.centre(j * self.nx + i)
                    d = math.hypot(cx - x, cy - y)
                    if d <= max_m and d < bd:
                        best, bd = j * self.nx + i, d
        return best

    def _moves(self, k: int):
        """(neighbour, cost) of every allowed move from cell k."""
        nx, ny, free, c = self.nx, self.ny, self.free, self.cell
        j, i = divmod(k, nx)
        for di, dj, w in _STEPS:
            ii, jj = i + di, j + dj
            if not (0 <= ii < nx and 0 <= jj < ny):
                continue
            kk = jj * nx + ii
            if not free[kk]:
                continue
            if di and dj and not (free[j * nx + ii] and free[jj * nx + i]):
                continue
            yield kk, w * c

    def flood_py(self, src: int, limit: float = math.inf) -> np.ndarray:
        """Walking distance (m) from cell src to every cell (inf = unreachable or over limit):
        heapq Dijkstra over the allowed moves."""
        dist = [math.inf] * (self.nx * self.ny)
        dist[src] = 0.0
        pq = [(0.0, src)]
        while pq:
            d, k = heapq.heappop(pq)
            if d > dist[k]:
                continue
            for kk, w in self._moves(k):
                nd = d + w
                if nd < dist[kk] and nd <= limit:
                    dist[kk] = nd
                    heapq.heappush(pq, (nd, kk))
        return np.array(dist)

    def prepare(self) -> None:
        """Build the scipy graph once (about 0.2 s), so the first fall costs about 10 ms."""
        if not HAVE_SCIPY or self._csr is not None:
            return
        with self._lock:
            if self._csr is not None:
                return
            nx, ny, c = self.nx, self.ny, self.cell
            free = np.frombuffer(self.free, dtype=np.uint8).reshape(ny, nx).astype(bool)
            J, I = np.nonzero(free)
            rows, cols, ws = [], [], []
            for di, dj, w in ((1, 0, 1.0), (0, 1, 1.0), (1, 1, _SQ2), (1, -1, _SQ2)):
                I2, J2 = I + di, J + dj
                ok = (I2 >= 0) & (I2 < nx) & (J2 >= 0) & (J2 < ny)
                ia, ja, ib, jb = I[ok], J[ok], I2[ok], J2[ok]
                ok2 = free[jb, ib]
                if di and dj:                                   # no corner cutting
                    ok2 &= free[ja, ib] & free[jb, ia]
                rows.append((ja * nx + ia)[ok2])
                cols.append((jb * nx + ib)[ok2])
                ws.append(np.full(int(ok2.sum()), w * c))
            r, cc, w = np.concatenate(rows), np.concatenate(cols), np.concatenate(ws)
            self._csr = csr_matrix((np.concatenate([w, w]),
                                    (np.concatenate([r, cc]), np.concatenate([cc, r]))),
                                   shape=(nx * ny, nx * ny))

    def flood(self, src: int, limit: float = math.inf) -> np.ndarray:
        """flood_py with scipy when present (same values)."""
        if not HAVE_SCIPY:
            return self.flood_py(src, limit)
        self.prepare()
        return _sp_dijkstra(self._csr, directed=False, indices=int(src), limit=limit)

    def descend(self, dist, k: int) -> list:
        """Cells from k down the flood to its source (each step to a predecessor: an allowed move
        with dist[next] + cost == dist[here]). [k] when k is the source or unreachable."""
        out = [k]
        d = float(dist[k])
        if not math.isfinite(d):
            return out
        while d > 1e-9:
            best, bv = None, math.inf
            for kk, w in self._moves(k):
                v = float(dist[kk]) + w
                if v < bv:
                    best, bv = kk, v
            if best is None or not float(dist[best]) < d:
                break
            k, d = best, float(dist[best])
            out.append(k)
        return out

    def seg_free(self, a, b) -> bool:
        """Segment a -> b clear of every padded rect (exact, no grid)."""
        lo_x, hi_x = min(a[0], b[0]), max(a[0], b[0])
        lo_y, hi_y = min(a[1], b[1]), max(a[1], b[1])
        for r in self.rects:
            if r[0] > hi_x or r[2] < lo_x or r[1] > hi_y or r[3] < lo_y:
                continue
            if _seg_rect(a, b, r):
                return False
        return True

    def smooth(self, pts: list) -> list:
        """String pulling: keep a point only when the straight line skipping it is blocked."""
        if len(pts) <= 2:
            return list(pts)
        out = [pts[0]]
        i = 0
        while i < len(pts) - 1:
            j = len(pts) - 1
            while j > i + 1 and not self.seg_free(pts[i], pts[j]):
                j -= 1
            out.append(pts[j])
            i = j
        return out

    def route(self, dist, start: tuple, k_start: int, goal: tuple) -> list:
        """Walk from start (its snapped cell k_start) to goal, the source of the flood dist:
        start, the cells down the flood, goal; string-pulled."""
        cells = self.descend(dist, k_start)
        return self.smooth([tuple(start)] + [self.centre(c) for c in cells] + [tuple(goal)])


_GRID: Optional[SiteGrid] = None
_GRID_LOCK = threading.Lock()


def site_grid() -> SiteGrid:
    """The construction site's grid, built once per process (the site plan never changes)."""
    global _GRID
    with _GRID_LOCK:
        if _GRID is None:
            g = SiteGrid()
            g.prepare()
            _GRID = g
        return _GRID


# ---------------------------------------------------------------- the helpers
class AssistStepper:
    """The help walk of one construction drive (sim thread; tick() from on_tick of tick t, after
    DriveStepper.tick). It sets the helpers' spec.path for the step t -> t+dt and returns the
    frame block of tick t (DATA-SCHEMA.md "Construction drive and help"), or None.

    Episode: starts on the tick the driven worker turns fallen (target T = where it will lie:
    position + World fall_dir * fall_dist), ends at the clear (helpers walk back) or a re-fall
    (a new episode; returning helpers may be picked again).

    Every plan (pick, walk back, re-route) uses the site plan plus the machines where they are at
    that tick (plan_grid); every tick a walking helper checks the next look_m of its path against
    the machines (_blocked)."""

    def __init__(self, scen, driven_id: str, dt: float, grid: Optional[SiteGrid] = None,
                 cfg: Optional[dict] = None):
        self.cfg = dict(ASSIST, **(cfg or {}))
        self.g = grid if grid is not None else site_grid()
        self.dt = float(dt)
        self.ids = [w.id for w in scen.workers]
        self.index = {wid: j for j, wid in enumerate(self.ids)}
        self.specs = {w.id: w for w in scen.workers}
        self.driven = driven_id
        # the ORIGINAL path objects: world._Worker cached its path times from these
        self.orig = {w.id: w.path for w in scen.workers if w.id != driven_id}
        self.v_ret = {wid: max(RETURN_MIN_MPS, walk_speed(p)) for wid, p in self.orig.items()}
        # a walk keeps this far from a machine's body (proxsim clearance >= guard_m)
        self.keep = {w.id: float(getattr(w, "body_radius", 0.3)) + self.cfg["guard_m"]
                     for w in scen.workers}
        self.h: dict = {}              # worker id -> helper state (going / arrived / returning)
        self.down = False
        self.ep = 0
        self.target: Optional[tuple] = None
        self.flood = None              # walking distance to T (None: no route, T in an obstacle)
        self.next_sel = 0.0
        self.eps: list = []
        self.lock = threading.Lock()
        self._last: Optional[dict] = None
        self._gkey = None              # the plan with the machines: rects key -> grid (one kept)
        self._gdyn: Optional[SiteGrid] = None
        self._fT = None                # (t, grid, flood to T) of the last flood to T
        self.timing_ms: list = []      # (t, what, ms) of the planning steps (tests, measurements)

    # -- one tick
    def tick(self, t: float, world, driven_fallen: bool) -> Optional[dict]:
        t = float(t)
        if driven_fallen and not self.down:
            self._start(t, world.workers[self.driven])
        elif not driven_fallen and self.down:
            self._clear(t, world)
        for wid in [w for w in self.h if world.workers[w].fallen(t)]:
            self._drop(wid)                          # a helper that falls stops helping
        if self.down and t >= self.next_sel - 1e-9:
            self._select(t, world)
            self.next_sel = t + self.cfg["refill_s"]
        block = self._block(t, world)
        self._move(t, world)
        with self.lock:
            self._last = block
        return block

    def _busy(self) -> list:
        return [w for w, h in self.h.items() if h["st"] in ("going", "arrived")]

    # -- the plan with the machines where they are now
    def plan_grid(self, world) -> SiteGrid:
        """The site plan plus every machine's body box (+ mach_pad_m) and hanging load at this
        tick. Kept while the machines stand still (same boxes to 0.1 m)."""
        rects = machine_rects(machine_shapes(world), self.cfg["mach_pad_m"])
        if not rects:
            return self.g
        key = tuple(round(v, 1) for r in rects for v in r)
        if key != self._gkey:
            a = time.perf_counter()
            g = self.g.with_rects(rects)
            g.prepare()
            self._gkey, self._gdyn = key, g
            self.timing_ms.append((None, "grid", (time.perf_counter() - a) * 1000.0))
        return self._gdyn

    def _flood_T(self, t: float, world):
        """(grid, walking distance to T) at tick t (one flood per tick at most); dist None when T
        has no free cell within snap_m."""
        if self._fT is not None and self._fT[0] == t:
            return self._fT[1], self._fT[2]
        G = self.plan_grid(world)
        T = self.target
        kt = G.snap(T[0], T[1], self.cfg["snap_m"])
        dist = G.flood(kt, limit=self.cfg["radius_m"] * SHORTLIST + 1.0) if kt is not None else None
        self._fT = (t, G, dist)
        return G, dist

    def _start(self, t: float, wk) -> None:
        self.down = True
        self.ep += 1
        T = (float(wk.x + wk.fall_dir[0] * wk.fall_dist),
             float(wk.y + wk.fall_dir[1] * wk.fall_dist))
        self.target = T
        self.flood = None
        self._fT = None
        self.next_sel = t
        with self.lock:
            self.eps.append(dict(ep=self.ep, t_fall=t, t_clear=None, x=T[0], y=T[1],
                                 route=True, helpers=[]))

    def _select(self, t: float, world) -> None:
        cfg = self.cfg
        busy = self._busy()
        if len(busy) >= cfg["n"]:
            return
        a = time.perf_counter()
        G, self.flood = self._flood_T(t, world)
        self.timing_ms.append((t, "flood", (time.perf_counter() - a) * 1000.0))
        with self.lock:
            self.eps[-1]["route"] = self.flood is not None
        if self.flood is None:
            return
        a = time.perf_counter()
        T, R = self.target, cfg["radius_m"]
        cands = []
        for wid in self.ids:
            if wid == self.driven or wid in busy:
                continue
            wk = world.workers.get(wid)
            if wk is None or wk.fallen(t):
                continue
            if math.hypot(wk.x - T[0], wk.y - T[1]) > R:
                continue
            k = G.snap(wk.x, wk.y, cfg["snap_m"])
            if k is None:
                continue
            d = float(self.flood[k])
            if not math.isfinite(d) or d > R * SHORTLIST:
                continue
            cands.append((d, wid, k))
        cands.sort(key=lambda c: (c[0], c[1]))
        slots = [self.h[w]["pts"][-1] for w in busy]
        for _d, wid, k in cands:
            if len(busy) >= cfg["n"]:
                break
            wk = world.workers[wid]
            start = (float(wk.x), float(wk.y))
            pts = G.route(self.flood, start, k, T)
            if plen(pts) > R:                        # the radius: the walk to the lying worker
                continue
            pts = self._stop_path(G, pts, slots)
            v0 = min(math.hypot(wk.vx, wk.vy), cfg["hurry_mps"])
            rec = dict(worker=wid, index=self.index[wid], t_start=t, t_arrive=None,
                       walk_m=plen(pts), straight_m=math.hypot(start[0] - T[0], start[1] - T[1]),
                       t_back=None)
            with self.lock:
                self.eps[-1]["helpers"].append(rec)
            self.h[wid] = dict(st="going", pts=pts, L=plen(pts), s=0.0, v=v0, rec=rec)
            busy.append(wid)
            slots.append(pts[-1])
        self.timing_ms.append((t, "select", (time.perf_counter() - a) * 1000.0))

    def _stop_path(self, G: SiteGrid, pts: list, slots: list) -> list:
        """The route to T cut where it enters the stop circle; moved along the circle when another
        helper already stands within min_gap_m of that stop point."""
        T = self.target
        pts = cut_at_circle(pts, T, self.cfg["stop_m"])
        end = pts[-1]
        if any(math.hypot(end[0] - s[0], end[1] - s[1]) < self.cfg["min_gap_m"] for s in slots):
            q = self._free_slot(G, end, slots)
            if q is not None:
                pts = pts + [q]
        return pts

    def _free_slot(self, G: SiteGrid, end: tuple, slots: list) -> Optional[tuple]:
        """First point on the stop circle at +60, -60, +120, -120, 180 degrees from `end` that is
        free, reachable in a straight line and min_gap_m from every taken stop point."""
        T, r = self.target, self.cfg["stop_m"]
        base = math.atan2(end[1] - T[1], end[0] - T[0])
        for da in (60, -60, 120, -120, 180):
            a = base + math.radians(da)
            q = (T[0] + r * math.cos(a), T[1] + r * math.sin(a))
            if G.is_free(*q) and G.seg_free(end, q) and \
                    all(math.hypot(q[0] - s[0], q[1] - s[1]) >= self.cfg["min_gap_m"]
                        for s in slots):
                return q
        return None

    def _clear(self, t: float, world) -> None:
        self.down = False
        with self.lock:
            if self.eps:
                self.eps[-1]["t_clear"] = t
        for wid in list(self.h):
            if self.h[wid]["st"] in ("going", "arrived"):
                self._plan_return(wid, t, world)

    def _plan_return(self, wid: str, t: float, world) -> None:
        """Rejoin plan: the earliest t' on a 0.5 s grid from now at which the helper can stand at
        its scripted position S(t') (walk bound <= t' - now at max(1.3, script speed); S(t') not
        within mach_pad_m of a machine now); none until the script ends -> its final spot. Walk
        there at that constant speed, wait, and put the original path back at the tick where
        t + dt >= t'."""
        a = time.perf_counter()
        wk = world.workers[wid]
        start = (float(wk.x), float(wk.y))
        G = self.plan_grid(world)
        shapes = machine_shapes(world)
        k0 = G.snap(start[0], start[1], self.cfg["snap_m"])
        if k0 is None and G is not self.g:           # boxed in by a machine: the site plan only
            G, shapes = self.g, []
            k0 = G.snap(start[0], start[1], self.cfg["snap_m"])
        orig, v = self.orig[wid], self.v_ret[wid]
        h = self.h[wid]
        if k0 is None:                               # off the plan: back on the script at once
            h.update(st="returning", pts=[start], L=0.0, s=0.0, v=v, t_rejoin=t, jump=True)
            return
        dist = G.flood(k0)
        c0 = G.centre(k0)
        off0 = math.hypot(start[0] - c0[0], start[1] - c0[1])
        t_end = float(orig[-1][0])
        goal, tp, kg = None, None, None
        n = 0
        while True:
            tt = t + 0.5 * n
            if tt > max(t_end, t) + 0.5 + 1e-9:
                break
            n += 1
            sx, sy = path_pos(orig, tt)
            if shapes and machine_dist(shapes, sx, sy) < self.cfg["mach_pad_m"]:
                continue                             # a machine stands there now
            ks = G.snap(sx, sy, self.cfg["snap_m"])
            if ks is None or not math.isfinite(float(dist[ks])):
                continue
            cs = G.centre(ks)
            bound = float(dist[ks]) + off0 + math.hypot(sx - cs[0], sy - cs[1])
            if bound / v <= tt - t + 1e-9:
                goal, tp, kg = (sx, sy), tt, ks
                break
        if goal is None:                             # the final spot, once the script has ended
            sx, sy = path_pos(orig, max(t_end, t))
            kg = G.snap(sx, sy, self.cfg["snap_m"])
            goal = (sx, sy)
        if kg is None or not math.isfinite(float(dist[kg])):
            pts = [start, goal]                      # no route on the plan: straight back
        else:
            cells = G.descend(dist, kg)[::-1]        # helper cell ... goal cell
            pts = G.smooth([start] + [G.centre(c) for c in cells] + [goal])
        L = plen(pts)
        if tp is None:
            tp = max(t + L / v, t_end)
        h.update(st="returning", pts=pts, L=L, s=0.0, v=v, t_rejoin=tp, jump=False)
        self.timing_ms.append((t, "return", (time.perf_counter() - a) * 1000.0))

    def _drop(self, wid: str) -> None:
        self.specs[wid].path = self.orig[wid]
        self.h.pop(wid, None)

    # -- machines in the way of a walk
    def _blocked(self, wid: str, h: dict, shapes: list) -> bool:
        """The next look_m of the helper's path comes closer to a machine than keep (body radius +
        guard_m) and closer than the helper is now (walking away from a machine is never
        blocked). Sampled every 0.1 m."""
        if not shapes:
            return False
        s0, L = h["s"], h["L"]
        s1 = min(L, s0 + self.cfg["look_m"])
        if s1 - s0 < 1e-6:
            return False
        pts, keep = h["pts"], self.keep.get(wid, 0.45)
        d0 = machine_dist(shapes, *poly_at(pts, s0))
        n = max(1, int(math.ceil((s1 - s0) / 0.1)))
        for i in range(1, n + 1):
            d = machine_dist(shapes, *poly_at(pts, s0 + (s1 - s0) * i / n))
            if d < keep and d < d0 - 1e-6:
                return True
        return False

    def _reroute(self, wid: str, h: dict, t: float, world) -> bool:
        """A machine is in the way: plan again from where the helper is, around the machines as
        they are now (at most once per replan_s). True when a new path was set."""
        if t < h.get("next_replan", -math.inf) - 1e-9:
            return False
        h["next_replan"] = t + self.cfg["replan_s"]
        a = time.perf_counter()
        wk = world.workers[wid]
        start = (float(wk.x), float(wk.y))
        if h["st"] == "returning":
            self._plan_return(wid, t, world)         # keeps rec and next_replan
            ok = True
        else:
            G, dist = self._flood_T(t, world)
            k = G.snap(start[0], start[1], self.cfg["snap_m"]) if dist is not None else None
            ok = k is not None and math.isfinite(float(dist[k]))
            if ok:
                slots = [self.h[w]["pts"][-1] for w in self._busy() if w != wid]
                pts = self._stop_path(G, G.route(dist, start, k, self.target), slots)
                h.update(pts=pts, L=plen(pts), s=0.0)
        self.timing_ms.append((t, "reroute", (time.perf_counter() - a) * 1000.0))
        return ok

    # -- motion (the waypoint for the step t -> t+dt)
    def _move(self, t: float, world) -> None:
        cfg, dt = self.cfg, self.dt
        shapes = None
        for wid in list(self.h):
            h = self.h[wid]
            sp = self.specs[wid]
            if h["st"] in ("going", "returning") and h["s"] < h["L"] - 1e-6:
                if shapes is None:
                    shapes = machine_shapes(world)
                if self._blocked(wid, h, shapes) and \
                        (not self._reroute(wid, h, t, world) or self._blocked(wid, h, shapes)):
                    x, y = poly_at(h["pts"], h["s"])
                    if h["st"] == "going" and h["L"] - h["s"] <= cfg["near_m"]:
                        # a machine is in the way of the last metres: stop here, with the worker
                        h.update(pts=[(x, y)], L=0.0, s=0.0, v=0.0, st="arrived")
                        with self.lock:
                            h["rec"]["t_arrive"] = t
                    elif h["st"] == "going":
                        h["v"] = 0.0                 # wait for the machine (it stops for us)
                    sp.path = [(0.0, x, y)]
                    continue
            if h["st"] == "going":
                rem = h["L"] - h["s"]
                vmax = min(cfg["hurry_mps"], math.sqrt(max(0.0, 2.0 * cfg["acc_down"] * rem)))
                h["v"] = min(vmax, h["v"] + cfg["acc_up"] * dt)
                h["s"] = min(h["L"], h["s"] + h["v"] * dt)
                if h["L"] - h["s"] < 1e-3:
                    h["s"], h["v"], h["st"] = h["L"], 0.0, "arrived"
                    with self.lock:
                        h["rec"]["t_arrive"] = t + dt
                x, y = poly_at(h["pts"], h["s"])
                sp.path = [(0.0, x, y)]
            elif h["st"] == "arrived":
                x, y = h["pts"][-1]
                sp.path = [(0.0, x, y)]
            else:                                    # returning
                h["s"] = min(h["L"], h["s"] + h["v"] * dt)
                if h["s"] >= h["L"] - 1e-6 and t + dt >= h["t_rejoin"] - 1e-9:
                    gx, gy = h["pts"][-1]
                    sx, sy = path_pos(self.orig[wid], t + dt)
                    if not h.get("jump") and math.hypot(sx - gx, sy - gy) > 0.1:
                        # late (it waited for a machine): the script has moved on, plan again
                        self._plan_return(wid, t, world)
                        x, y = poly_at(h["pts"], 0.0)
                        sp.path = [(0.0, x, y)]
                        continue
                    sp.path = self.orig[wid]         # on the script again from t + dt
                    with self.lock:
                        h["rec"]["t_back"] = t + dt
                    del self.h[wid]
                    continue
                x, y = poly_at(h["pts"], h["s"])
                sp.path = [(0.0, x, y)]

    # -- outputs
    def _block(self, t: float, world) -> Optional[dict]:
        """frames[k].assist of tick t (positions at t, this tick's selection included)."""
        if not self.down and not self.h:
            return None
        T = self.target
        rows = []
        for wid in sorted(self.h, key=lambda w: self.index[w]):
            h = self.h[wid]
            wk = world.workers[wid]
            rem = 0.0 if h["st"] == "arrived" else max(0.0, h["L"] - h["s"])
            if h["st"] == "going":
                eta = rem / self.cfg["hurry_mps"]
            elif h["st"] == "arrived":
                eta = 0.0
            else:
                eta = max(rem / h["v"] if h["v"] > 0 else 0.0, h["t_rejoin"] - t)
            rows.append([self.index[wid], STATES.index(h["st"]), _r(rem, 1),
                         _r(math.hypot(wk.x - T[0], wk.y - T[1]), 1), _r(eta, 1)])
        b = {"ep": self.ep, "to": self.index[self.driven], "x": _r(T[0], 2), "y": _r(T[1], 2),
             "down": int(self.down), "h": rows}
        if self.down and not self._busy():
            b["why"] = "route" if self.flood is None else "radius"
        return b

    def summary(self) -> Optional[dict]:
        """drive.assist for the LIVE DRIVE card (any thread): the newest block in words, or None
        when no episode is active."""
        with self.lock:
            b = self._last
        if b is None:
            return None
        return dict(ep=b["ep"], down=bool(b["down"]), radius_m=self.cfg["radius_m"],
                    why=b.get("why"), target=dict(worker=self.driven, x=b["x"], y=b["y"]),
                    helpers=[dict(worker=self.ids[r[0]], index=r[0], state=STATES[r[1]],
                                  rem_m=r[2], dist_m=r[3], eta_s=r[4]) for r in b["h"]])

    def episodes(self) -> list:
        """sandbox.live.assist: one row per fall episode (times 2 dp, distances 1 dp)."""
        with self.lock:
            eps = [dict(e, helpers=[dict(h) for h in e["helpers"]]) for e in self.eps]
        out = []
        for e in eps:
            why = None if e["helpers"] else ("radius" if e["route"] else "route")
            out.append(dict(ep=e["ep"], t_fall=_r(e["t_fall"], 2), t_clear=_r(e["t_clear"], 2),
                            x=_r(e["x"], 2), y=_r(e["y"], 2), why=why,
                            helpers=[dict(worker=h["worker"], index=h["index"],
                                          t_start=_r(h["t_start"], 2),
                                          t_arrive=_r(h["t_arrive"], 2),
                                          walk_m=_r(h["walk_m"], 1),
                                          straight_m=_r(h["straight_m"], 1),
                                          t_back=_r(h["t_back"], 2)) for h in e["helpers"]]))
        return out

    def finish(self) -> None:
        """The run ended: every helper still off its script gets its original path object back
        (the export's meta.workers[j].path is the script; the frames hold the true positions)."""
        for wid in list(self.h):
            self.specs[wid].path = self.orig[wid]
        self.h.clear()
