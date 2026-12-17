"""Site map from UWB estimates: where people walked and machines drove (no GPS, no drawings).

    m = SiteMapper(bounds=(-2, -2, 122, 74), privacy=[(2, 50, 34, 70)], worker_ids=..., ...)
    m.note_decisions(t, est, decisions)   # every tick: close-call events, landmark states
    m.update(est, t, decisions)           # every 1 / sample_hz s: cells from ESTIMATES only
    m.truth_sample(t, truth_workers)      # scoring only (truth walk cells for precision/recall)
    m.score_sample(t, truth_workers, truth_anchors, rmse_w, rmse_lm)   # 1 Hz series row
    m.export(radio_load) -> dict          # meta.sitemap of the 3D export (DATA-SCHEMA.md)

Input = the tracking.MapEstimate of the MapBuilder (estimated positions + covariances) and the
safety decisions. `update` has no truth parameter: every cell, landmark state and close-call
position comes from estimates. Truth enters only score_sample / truth_sample (precision, recall,
RMSE, err_vs_truth, truth_walk) and is labelled as scoring in the export.

Layers (1 m cells): walk = a worker estimate with 2-sigma major axis < gate_2sigma, outside the
privacy rects, adds one sample to its cell; drive = a machine estimate under the same gate marks
the cells within its half-width; shared = a walk cell with a drive cell within 1 cell (times =
the later of both). Per cell and layer: t1, t8, t40 = when its sample count first reached the
levels (null = never). The map shows where people and machines were, not walls.
Simulation only. Not safety-certified.
"""
from __future__ import annotations

import math
from typing import Mapping, Optional

import numpy as np

from . import params_radio as PR

LAYERS = ("walk", "drive", "shared")
CMD_IDX = {"GO": 0, "SLOW": 1, "STOP": 2}
NOTE = ("proxsim.sitemap: built from MapBuilder estimates only; truth_* and "
        "precision/recall/rmse/err are scoring against simulated truth")


def _r(x, nd: int = 2):
    if x is None:
        return None
    x = float(x)
    if not math.isfinite(x):
        return None
    v = round(x, nd)
    return int(v) if v == int(v) and abs(v) < 1e15 else v


def two_sigma_major(cov) -> float:
    """2 x the largest axis (1-sigma) of a (sxx, sxy, syy) covariance."""
    sxx, sxy, syy = cov
    tr, det = sxx + syy, sxx * syy - sxy * sxy
    l1 = 0.5 * tr + math.sqrt(max(0.25 * tr * tr - det, 0.0))
    return 2.0 * math.sqrt(max(l1, 0.0))


def _dilate(mask: np.ndarray) -> np.ndarray:
    """3x3 binary dilation (no scipy needed)."""
    out = mask.copy()
    ny, nx = mask.shape
    for dy in (-1, 0, 1):
        for dx in (-1, 0, 1):
            if dx == 0 and dy == 0:
                continue
            ys0, ys1 = max(0, dy), ny + min(0, dy)
            xs0, xs1 = max(0, dx), nx + min(0, dx)
            out[ys0:ys1, xs0:xs1] |= mask[ys0 - dy:ys1 - dy, xs0 - dx:xs1 - dx]
    return out


def _min_filter3(a: np.ndarray) -> np.ndarray:
    """3x3 minimum of a float grid with NaN = empty (NaN where the whole window is empty)."""
    b = np.where(np.isnan(a), np.inf, a)
    out = b.copy()
    ny, nx = a.shape
    for dy in (-1, 0, 1):
        for dx in (-1, 0, 1):
            if dx == 0 and dy == 0:
                continue
            ys0, ys1 = max(0, dy), ny + min(0, dy)
            xs0, xs1 = max(0, dx), nx + min(0, dx)
            out[ys0:ys1, xs0:xs1] = np.minimum(out[ys0:ys1, xs0:xs1],
                                               b[ys0 - dy:ys1 - dy, xs0 - dx:xs1 - dx])
    return np.where(np.isinf(out), np.nan, out)


class SiteMapper:
    """Grid site map from MapBuilder estimates (see module docstring)."""

    def __init__(self, bounds, cell: float = 1.0, sample_hz: float = 4.0, gate_2sigma: float = 1.5,
                 levels=(1, 8, 40), privacy=(), worker_ids=(), vehicle_halfwidth=None,
                 landmark_ids=(), known_ids=(), vehicle_ids=(), located_2sigma: float = 0.5):
        x0, y0, x1, y1 = (float(b) for b in bounds)
        self.cell = float(cell)
        self.x0, self.y0 = x0, y0
        self.nx = int(round((x1 - x0) / self.cell))
        self.ny = int(round((y1 - y0) / self.cell))
        self.sample_hz = float(sample_hz)
        self.gate = float(gate_2sigma)
        self.levels = tuple(int(v) for v in levels)
        self.privacy = [tuple(float(v) for v in r) for r in privacy]
        self.worker_ids = list(worker_ids)
        self.vehicle_ids = list(vehicle_ids)
        self.vehicle_halfwidth = dict(vehicle_halfwidth or {})
        self.known_ids = list(known_ids)
        self.landmark_ids = list(landmark_ids)
        self.located_2sigma = float(located_2sigma)
        shape = (self.ny, self.nx)
        self.count = {lay: np.zeros(shape, np.int32) for lay in ("walk", "drive")}
        self.tlev = {lay: np.full((len(self.levels),) + shape, np.nan) for lay in ("walk", "drive")}
        cx = self.x0 + (np.arange(self.nx) + 0.5) * self.cell
        cy = self.y0 + (np.arange(self.ny) + 0.5) * self.cell
        gx, gy = np.meshgrid(cx, cy)
        self.priv = np.zeros(shape, bool)
        for r in self.privacy:
            self.priv |= (gx >= r[0]) & (gx <= r[2]) & (gy >= r[1]) & (gy <= r[3])
        self.truth_t1 = np.full(shape, np.nan)
        self.events: list = []
        self._prev_cmd: dict = {}
        self.lm: dict = {lid: dict(t_seen=None, t_located=None, two_sigma=None, x=None, y=None)
                         for lid in self.landmark_ids}
        self.lm_info: dict = {}                  # MapBuilder.landmark_info(): t_heard, kinds
        self.truth_anchors: dict = {}
        self.series: list = []
        self.on_map = 0
        self._disc: dict = {}

    @classmethod
    def for_scenario(cls, scen, overrides: Optional[Mapping] = None) -> "SiteMapper":
        cfg = scen.meta.get("sitemap") or {}
        sp = PR.group("sitemap", overrides)
        mp = PR.group("map", overrides)
        return cls(bounds=cfg.get("bounds", (0.0, 0.0) + tuple(scen.field_size)),
                   cell=cfg.get("cell", sp["cell"]), sample_hz=cfg.get("sample_hz", sp["sample_hz"]),
                   gate_2sigma=cfg.get("gate_2sigma", sp["gate_2sigma"]),
                   levels=cfg.get("levels", sp["levels"]), privacy=cfg.get("privacy", ()),
                   worker_ids=[w.id for w in scen.workers],
                   vehicle_ids=[v.id for v in scen.vehicles],
                   vehicle_halfwidth={v.id: 0.5 * v.width for v in scen.vehicles},
                   landmark_ids=[a.id for a in scen.anchors if not a.known],
                   known_ids=[a.id for a in scen.anchors if a.known],
                   located_2sigma=mp["lm_located_2sigma"])

    # ---------------------------------------------------------------- helpers
    def _cell_of(self, x: float, y: float):
        ix = int(math.floor((x - self.x0) / self.cell))
        iy = int(math.floor((y - self.y0) / self.cell))
        if 0 <= ix < self.nx and 0 <= iy < self.ny:
            return ix, iy
        return None

    def in_privacy(self, x: float, y: float) -> bool:
        return any(r[0] <= x <= r[2] and r[1] <= y <= r[3] for r in self.privacy)

    def _gated(self, nd) -> bool:
        return two_sigma_major(nd.cov) < self.gate

    def _add(self, layer: str, ix: int, iy: int, t: float) -> None:
        if self.priv[iy, ix]:
            return
        c = self.count[layer]
        c[iy, ix] += 1
        n = c[iy, ix]
        for q, lev in enumerate(self.levels):
            if n == lev:
                self.tlev[layer][q, iy, ix] = t

    def _disc_offsets(self, radius: float) -> list:
        key = round(radius, 3)
        if key not in self._disc:
            n = int(math.ceil(radius / self.cell)) + 1
            self._disc[key] = [(dx, dy) for dx in range(-n, n + 1) for dy in range(-n, n + 1)]
        return self._disc[key]

    # ---------------------------------------------------------------- estimates in
    def note_decisions(self, t: float, est, decisions: Optional[Mapping] = None) -> None:
        """Every tick: close-call events (decision changes to SLOW / STOP, worst worker at its
        gated ESTIMATE, null if none or inside privacy) and landmark states (from estimates)."""
        nodes = est.nodes if est is not None else {}
        for vid, dec in (decisions or {}).items():
            prev = self._prev_cmd.get(vid)
            self._prev_cmd[vid] = dec.cmd
            if dec.cmd == prev or dec.cmd not in ("SLOW", "STOP"):
                continue
            w = dec.worst_worker
            x = y = None
            nd = nodes.get(w) if w else None
            if nd is not None and self._gated(nd) and not self.in_privacy(nd.x, nd.y):
                x, y = _r(nd.x), _r(nd.y)
            self.events.append([_r(t), self.vehicle_ids.index(vid) if vid in self.vehicle_ids else -1,
                                self.worker_ids.index(w) if w in self.worker_ids else -1,
                                CMD_IDX[dec.cmd], x, y])
        for lid, st in self.lm.items():
            nd = nodes.get(lid)
            if nd is None:
                continue
            if st["t_seen"] is None:
                st["t_seen"] = t
            st["two_sigma"] = two_sigma_major(nd.cov)
            st["x"], st["y"] = nd.x, nd.y
            if st["t_located"] is None and st["two_sigma"] < self.located_2sigma:
                st["t_located"] = t

    def update(self, est, t: float, decisions: Optional[Mapping] = None,
               cmd_codes: Optional[Mapping] = None) -> None:
        """One map sample (every 1 / sample_hz s): cells from the estimates only."""
        nodes = est.nodes if est is not None else {}
        on = 0
        for wid in self.worker_ids:
            nd = nodes.get(wid)
            if nd is None or not self._gated(nd) or self.in_privacy(nd.x, nd.y):
                continue
            on += 1
            c = self._cell_of(nd.x, nd.y)
            if c is not None:
                self._add("walk", c[0], c[1], t)
        self.on_map = on
        for vid in self.vehicle_ids:
            nd = nodes.get(vid)
            if nd is None or not self._gated(nd):
                continue
            hw = self.vehicle_halfwidth.get(vid, 1.0)
            c = self._cell_of(nd.x, nd.y)
            if c is None:
                continue
            for dx, dy in self._disc_offsets(hw):
                ix, iy = c[0] + dx, c[1] + dy
                if not (0 <= ix < self.nx and 0 <= iy < self.ny):
                    continue
                cx = self.x0 + (ix + 0.5) * self.cell
                cy = self.y0 + (iy + 0.5) * self.cell
                if math.hypot(cx - nd.x, cy - nd.y) <= hw:
                    self._add("drive", ix, iy, t)

    # ---------------------------------------------------------------- scoring (truth)
    def truth_sample(self, t: float, truth_workers: Mapping) -> None:
        """Scoring only: cells where the simulated workers really were (outside privacy)."""
        for x, y in truth_workers.values():
            c = self._cell_of(x, y)
            if c is None or self.priv[c[1], c[0]] or self.in_privacy(x, y):
                continue
            if np.isnan(self.truth_t1[c[1], c[0]]):
                self.truth_t1[c[1], c[0]] = t

    def _shared_t(self, q: int) -> np.ndarray:
        walk = self.tlev["walk"][q]
        near = _min_filter3(self.tlev["drive"][q])
        return np.where(np.isnan(walk) | np.isnan(near), np.nan, np.maximum(walk, near))

    def score_sample(self, t: float, truth_workers: Mapping, truth_anchors: Mapping,
                     rmse_w: Optional[float] = None, rmse_lm: Optional[float] = None) -> None:
        """1 Hz series row [t, walk_m2, drive_m2, shared_m2, located, on_map, precision, recall,
        rmse_w, rmse_lm]; precision / recall = estimated vs simulated-truth walk cells (within
        1 cell). Scoring only."""
        self.truth_sample(t, truth_workers)
        self.truth_anchors = {k: (float(v[0]), float(v[1])) for k, v in truth_anchors.items()}
        a = self.cell * self.cell
        E = ~np.isnan(self.tlev["walk"][0])
        D = ~np.isnan(self.tlev["drive"][0])
        S = ~np.isnan(self._shared_t(0))
        T = ~np.isnan(self.truth_t1)
        prec = float(np.sum(E & _dilate(T)) / np.sum(E)) if E.any() else None
        rec = float(np.sum(T & _dilate(E)) / np.sum(T)) if T.any() else None
        located = sum(1 for st in self.lm.values() if st["t_located"] is not None)
        self.series.append([_r(t), _r(float(np.sum(E)) * a, 1), _r(float(np.sum(D)) * a, 1),
                            _r(float(np.sum(S)) * a, 1), located, self.on_map, _r(prec, 3),
                            _r(rec, 3), _r(rmse_w, 3), _r(rmse_lm, 3)])

    def set_landmark_info(self, info: Mapping) -> None:
        """MapBuilder.landmark_info() at the end of the run (estimator provenance, no truth)."""
        self.lm_info = dict(info or {})

    # ---------------------------------------------------------------- out
    def cells(self) -> list:
        """[[ix, iy, layer, t1, t8, t40]] sorted by t1 (layer 0 walk, 1 drive, 2 shared)."""
        rows = []
        grids = [self.tlev["walk"], self.tlev["drive"],
                 np.stack([self._shared_t(q) for q in range(len(self.levels))])]
        for li, g in enumerate(grids):
            iy, ix = np.nonzero(~np.isnan(g[0]))
            for y_, x_ in zip(iy.tolist(), ix.tolist()):
                rows.append([x_, y_, li] + [_r(g[q, y_, x_]) for q in range(len(self.levels))])
        rows.sort(key=lambda r: (r[3], r[2], r[1], r[0]))
        return rows

    def landmarks(self) -> list:
        """[id, known, t_seen, t_located, two_sigma_final, err_vs_truth, t_heard, n_walk,
        n_stand, n_machine] for every anchor. t_seen = first estimate, t_heard = first teaching
        range (MapBuilder); n_* = observations used up to 'located' by teacher kind (armband
        walking, armband standing, machine receiver; null without landmark_info)."""
        out = [[k, 1, 0, 0, 0, 0, 0, 0, 0, 0] for k in self.known_ids]
        for lid in self.landmark_ids:
            st = self.lm[lid]
            err = None
            if st["x"] is not None and lid in self.truth_anchors:
                tx, ty = self.truth_anchors[lid]
                err = math.hypot(st["x"] - tx, st["y"] - ty)
            info = self.lm_info.get(lid) or {}
            kinds = list(info.get("kinds") or [None, None, None])
            out.append([lid, 0, _r(st["t_seen"]), _r(st["t_located"]), _r(st["two_sigma"], 3),
                        _r(err, 3), _r(info.get("t_heard"))] + kinds)
        return out

    def export(self, radio_load: Optional[float] = None) -> dict:
        iy, ix = np.nonzero(~np.isnan(self.truth_t1))
        truth = sorted(([int(x_), int(y_), _r(self.truth_t1[y_, x_])] for y_, x_ in zip(iy, ix)),
                       key=lambda r: (r[2], r[1], r[0]))
        return dict(
            cell=_r(self.cell, 3), x0=_r(self.x0, 3), y0=_r(self.y0, 3), nx=self.nx, ny=self.ny,
            sample_hz=_r(self.sample_hz, 3), gate_2sigma=_r(self.gate, 3), layers=list(LAYERS),
            levels=list(self.levels), privacy=[[_r(v, 3) for v in r] for r in self.privacy],
            cols=["ix", "iy", "layer", "t1", "t8", "t40"], cells=self.cells(),
            landmarks_cols=["id", "known", "t_seen", "t_located", "two_sigma", "err", "t_heard",
                            "n_walk", "n_stand", "n_machine"],
            landmarks=self.landmarks(), located_2sigma=_r(self.located_2sigma, 3),
            events_cols=["t", "v_idx", "w_idx", "cmd_idx", "x", "y"], events=list(self.events),
            series_cols=["t", "walk_m2", "drive_m2", "shared_m2", "located", "on_map",
                         "precision", "recall", "rmse_w", "rmse_lm"],
            series=list(self.series), truth_cols=["ix", "iy", "t1"], truth_walk=truth,
            radio_load=_r(radio_load, 1), note=NOTE)


