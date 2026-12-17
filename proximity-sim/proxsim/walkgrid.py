"""Walk graph of the construction site (site_construction.SITE) for scripted walkers.

    from proxsim.walkgrid import WalkGrid
    g = WalkGrid()                          # 0.5 m grid over the 120 x 72 m site, pad 0.4 m
    pts = g.path((44, 3), (42, 32))         # [(x, y), ...]: 8-connected A* + string pulling
    m = g.dist((44, 3), (42, 32))           # length of that path (m)
    p = g.nearest_free((50, 9))             # nearest walkable cell centre (the pit is blocked)

Blocked (all padded by `pad`): every feature with block True (site_construction.blocking_rects():
booth, barracks, toilets, office, store, sand, rebar bundles, pipes, pit, spoil heap, stair core),
the RC frame's columns (square, half-size 0.3 m column + site_construction.walk_problems col_pad
0.6 m + 0.1 m, so a planned path never "hits a column"), the south / east / north roads (people
cross the south road only on the zebra [40, 18, 46, 24]: a corridor 'pad' inside the zebra's x
edges stays open) and everything outside the hoarding. The workers' camp is walkable (people live
there) but random_target() never picks a cell in it. `keep_out` adds rectangles (e.g. a machine
work box) that are blocked as well.

Search: 8-connected A* on the free cell centres (octile heuristic, no corner cutting: a diagonal
step needs both orthogonal neighbours free), then greedy string pulling with a line-of-sight test
that samples the segment every 0.1 m against the same continuous blocked test. Every path the
story scripts use is checked with site_construction.walk_problems() (tests/test_walkgrid.py).

Scenario script helper only (proxsim/story.py, proxsim/story_shifts.py). Simulation only.
Not safety-certified.
"""
from __future__ import annotations

import heapq
import math
from typing import Iterable, Optional, Sequence

import numpy as np

from . import site_construction as SCN

CELL = 0.5                    # m, grid cell
PAD = 0.4                     # m, clearance kept from every blocked shape
COL_HALF = 0.3 + 0.6 + 0.1    # m, column half-size + walk_problems col_pad + margin
LOS_STEP = 0.1                # m, line-of-sight sample step
_SQ2 = math.sqrt(2.0)


def _rect_of(zone_id: str) -> tuple:
    for z in SCN.SITE["zones"]:
        if z["id"] == zone_id:
            return tuple(float(v) for v in z["rect"])
    raise KeyError(zone_id)


def path_length(pts: Sequence[Sequence[float]]) -> float:
    return float(sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(pts, pts[1:])))


class WalkGrid:
    """Walkable cells of SITE on a `cell` grid; paths keep `pad` from every blocked shape."""

    def __init__(self, site: Optional[dict] = None, cell: float = CELL, pad: float = PAD,
                 keep_out: Iterable[Sequence[float]] = ()):
        self.site = site or SCN.SITE
        self.cell = float(cell)
        self.pad = float(pad)
        x0, y0, x1, y1 = (float(v) for v in self.site["bounds"])
        self.bounds = (x0, y0, x1, y1)
        self.nx = int(round((x1 - x0) / self.cell))
        self.ny = int(round((y1 - y0) / self.cell))
        p = self.pad
        rects = [r for _, r in SCN.blocking_rects(p)]
        rects += [(r[0] - p, r[1] - p, r[2] + p, r[3] + p) for r in keep_out]
        self._rects = np.array(rects, dtype=float).reshape(-1, 4)
        self._cols = np.array(SCN.column_centres(), dtype=float).reshape(-1, 2)
        roads = {r["id"]: tuple(float(v) for v in r["rect"]) for r in self.site["roads"]}
        self._roads = np.array([(r[0] - p, r[1] - p, r[2] + p, r[3] + p) for r in roads.values()],
                               dtype=float).reshape(-1, 4)
        zebra = next(tuple(float(v) for v in q["rect"]) for q in self.site["paths"]
                     if q["id"] == "zebra")
        south = roads["south_road"]
        # open corridor across the south road: inside the zebra's x edges (minus pad), over the
        # road's padded y extent
        self._zebra = (zebra[0] + p, south[1] - p - 1e-6, zebra[2] - p, south[3] + p + 1e-6)
        self._camp = _rect_of("camp")
        xs = x0 + (np.arange(self.nx) + 0.5) * self.cell
        ys = y0 + (np.arange(self.ny) + 0.5) * self.cell
        self.xs, self.ys = xs, ys
        X, Y = np.meshgrid(xs, ys, indexing="ij")
        self.free = ~self.blocked_many(X.ravel(), Y.ravel()).reshape(self.nx, self.ny)
        self._fi, self._fj = np.nonzero(self.free)
        self._fx, self._fy = xs[self._fi], ys[self._fj]
        self._comp: Optional[np.ndarray] = None
        self._cache: dict = {}

    # ------------------------------------------------------------ blocked test (continuous)
    def blocked_many(self, x, y) -> np.ndarray:
        x = np.asarray(x, dtype=float)
        y = np.asarray(y, dtype=float)
        bx0, by0, bx1, by1 = self.bounds
        p = self.pad
        out = (x < bx0 + p) | (x > bx1 - p) | (y < by0 + p) | (y > by1 - p)
        for r in self._rects:
            out |= (x >= r[0]) & (x <= r[2]) & (y >= r[1]) & (y <= r[3])
        for cx, cy in self._cols:
            out |= (np.abs(x - cx) < COL_HALF) & (np.abs(y - cy) < COL_HALF)
        z = self._zebra
        in_zebra = (x >= z[0]) & (x <= z[2]) & (y >= z[1]) & (y <= z[3])
        for r in self._roads:
            out |= (x >= r[0]) & (x <= r[2]) & (y >= r[1]) & (y <= r[3]) & ~in_zebra
        return out

    def blocked(self, p: Sequence[float]) -> bool:
        return bool(self.blocked_many([p[0]], [p[1]])[0])

    def in_camp(self, p: Sequence[float]) -> bool:
        c = self._camp
        return c[0] <= p[0] <= c[2] and c[1] <= p[1] <= c[3]

    def los(self, a: Sequence[float], b: Sequence[float]) -> bool:
        """True when the segment a-b stays out of every blocked shape (sampled every LOS_STEP)."""
        L = math.hypot(b[0] - a[0], b[1] - a[1])
        n = max(1, int(math.ceil(L / LOS_STEP)))
        f = np.linspace(0.0, 1.0, n + 1)
        return not bool(np.any(self.blocked_many(a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1]))))

    # ------------------------------------------------------------ cells
    def cell_of(self, p: Sequence[float]) -> tuple:
        i = int(math.floor((p[0] - self.bounds[0]) / self.cell))
        j = int(math.floor((p[1] - self.bounds[1]) / self.cell))
        return min(max(i, 0), self.nx - 1), min(max(j, 0), self.ny - 1)

    def centre(self, ij: tuple) -> tuple:
        return float(self.xs[ij[0]]), float(self.ys[ij[1]])

    def nearest_free(self, p: Sequence[float]) -> tuple:
        """p itself when walkable, else the nearest free cell centre."""
        if not self.blocked(p):
            return float(p[0]), float(p[1])
        return self.centre(self._nearest_free_cell(p))

    def _nearest_free_cell(self, p: Sequence[float]) -> tuple:
        k = int(np.argmin((self._fx - p[0]) ** 2 + (self._fy - p[1]) ** 2))
        return int(self._fi[k]), int(self._fj[k])

    def _start_cell(self, p: Sequence[float]) -> tuple:
        ij = self.cell_of(p)
        if self.free[ij] and self.los(p, self.centre(ij)):
            return ij
        return self._nearest_free_cell(p)

    # ------------------------------------------------------------ connected walkable area
    def component(self, ref: Sequence[float] = (44.0, 3.0)) -> np.ndarray:
        """Boolean mask of the free cells reachable from `ref` (8-connected, no corner cutting)."""
        if self._comp is not None:
            return self._comp
        seen = np.zeros_like(self.free)
        s = self._nearest_free_cell(ref)
        seen[s] = True
        stack = [s]
        while stack:
            i, j = stack.pop()
            for (ni, nj), _c in self._nbrs(i, j):
                if not seen[ni, nj]:
                    seen[ni, nj] = True
                    stack.append((ni, nj))
        self._comp = seen
        return seen

    def random_target(self, rng: np.random.Generator, rect: Optional[Sequence[float]] = None,
                      no_camp: bool = True) -> tuple:
        """Centre of a random reachable free cell (inside rect when given; never in the camp)."""
        comp = self.component()
        m = comp[self._fi, self._fj]
        if rect is not None:
            m &= ((self._fx >= rect[0]) & (self._fx <= rect[2]) & (self._fy >= rect[1])
                  & (self._fy <= rect[3]))
        if no_camp:
            c = self._camp
            m &= ~((self._fx >= c[0]) & (self._fx <= c[2]) & (self._fy >= c[1]) & (self._fy <= c[3]))
        idx = np.nonzero(m)[0]
        if not len(idx):
            raise ValueError(f"no reachable free cell in {rect}")
        k = int(idx[int(rng.integers(0, len(idx)))])
        return float(self._fx[k]), float(self._fy[k])

    # ------------------------------------------------------------ search
    def _nbrs(self, i: int, j: int):
        fr = self.free
        nx, ny = self.nx, self.ny
        for di, dj in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            a, b = i + di, j + dj
            if 0 <= a < nx and 0 <= b < ny and fr[a, b]:
                yield (a, b), 1.0
        for di, dj in ((1, 1), (1, -1), (-1, 1), (-1, -1)):
            a, b = i + di, j + dj
            if (0 <= a < nx and 0 <= b < ny and fr[a, b] and fr[i + di, j] and fr[i, j + dj]):
                yield (a, b), _SQ2

    def _astar(self, s: tuple, g: tuple) -> list:
        if s == g:
            return [s]

        def h(c):
            dx, dy = abs(c[0] - g[0]), abs(c[1] - g[1])
            return (dx + dy) + (_SQ2 - 2.0) * min(dx, dy)
        best = {s: 0.0}
        came: dict = {}
        heap = [(h(s), 0.0, s)]
        while heap:
            _f, gc, c = heapq.heappop(heap)
            if c == g:
                out = [c]
                while c in came:
                    c = came[c]
                    out.append(c)
                return out[::-1]
            if gc > best.get(c, math.inf) + 1e-12:
                continue
            for n, w in self._nbrs(*c):
                ng = gc + w
                if ng < best.get(n, math.inf) - 1e-12:
                    best[n] = ng
                    came[n] = c
                    heapq.heappush(heap, (ng + h(n), ng, n))
        raise ValueError(f"no walkable path from cell {s} to cell {g}")

    def _pull(self, pts: list) -> list:
        """Greedy string pulling: from each kept point, go as far along pts as the line of sight
        reaches (a run of straight cells is first merged into its end points)."""
        if len(pts) <= 2:
            return pts
        simp = [pts[0]]
        for k in range(1, len(pts) - 1):           # drop interior points of straight runs
            ax, ay = pts[k - 1]
            bx, by = pts[k]
            cx, cy = pts[k + 1]
            if abs((bx - ax) * (cy - by) - (by - ay) * (cx - bx)) > 1e-9:
                simp.append(pts[k])
        simp.append(pts[-1])
        out = [simp[0]]
        i = 0
        while i < len(simp) - 1:
            k = i + 1
            while k + 1 < len(simp) and self.los(simp[i], simp[k + 1]):
                k += 1
            out.append(simp[k])
            i = k
        return out

    def path(self, a: Sequence[float], b: Sequence[float]) -> list:
        """Walkable polyline [(x, y), ...] from a to b (both kept as the end points)."""
        key = (round(float(a[0]), 3), round(float(a[1]), 3), round(float(b[0]), 3),
               round(float(b[1]), 3))
        if key in self._cache:
            return list(self._cache[key])
        a = (float(a[0]), float(a[1]))
        b = (float(b[0]), float(b[1]))
        if not self.blocked(a) and not self.blocked(b) and self.los(a, b):
            out = [a, b]
        else:
            sa, sb = self._start_cell(a), self._start_cell(b)
            cells = self._astar(sa, sb)
            pts = [a] + [self.centre(c) for c in cells] + [b]
            # a / b may sit off their cell centre: drop a centre the end point already sees past
            if len(pts) > 3 and self.los(pts[0], pts[2]):
                pts.pop(1)
            if len(pts) > 3 and self.los(pts[-3], pts[-1]):
                pts.pop(-2)
            out = self._pull(pts)
            # remove zero-length steps
            clean = [out[0]]
            for q in out[1:]:
                if math.hypot(q[0] - clean[-1][0], q[1] - clean[-1][1]) > 1e-9:
                    clean.append(q)
            out = clean if len(clean) > 1 else [a, b]
        self._cache[key] = list(out)
        return out

    def dist(self, a: Sequence[float], b: Sequence[float]) -> float:
        return path_length(self.path(a, b))


_DEFAULT: Optional[WalkGrid] = None


def default_grid() -> WalkGrid:
    """Shared WalkGrid() of SITE (built once per process, ~0.1 s)."""
    global _DEFAULT
    if _DEFAULT is None:
        _DEFAULT = WalkGrid()
    return _DEFAULT
