"""Tests for the map: classical MDS / SMACOF / Procrustes and MapBuilder (anchored, relative)."""
import math
import unittest

import numpy as np

from proxsim.radio import Radio
from proxsim.tracking import (MapBuilder, classical_mds, map_rmse, mds_layout, procrustes,
                              shortest_path_fill, smacof)
from proxsim.types import AnchorSpec, MapEstimate, NodeEstimate, Scenario, VehicleSpec, WorkerSpec
from proxsim.world import World

# 7 nodes: 2 vehicles x 2 receivers + 3 workers (metres)
LAYOUT = np.array([
    [10.0, 5.0], [10.0, 7.0],       # vehicle A receivers
    [30.0, 20.0], [28.0, 20.5],     # vehicle B receivers
    [18.0, 12.0], [25.0, 4.0], [14.0, 25.0],   # workers
])


def dist_matrix(X):
    return np.linalg.norm(X[:, None, :] - X[None, :, :], axis=2)


def rmse_aligned(X, Y):
    _, _, Xa = procrustes(X, Y, allow_reflection=True)
    return float(np.sqrt(np.mean(np.sum((Xa - Y) ** 2, axis=1))))


class TestMDS(unittest.TestCase):
    def test_classical_mds_recovers_7_nodes(self):
        X = classical_mds(dist_matrix(LAYOUT))
        e = rmse_aligned(X, LAYOUT)
        print(f"\n[test_map] classical MDS 7 nodes noise-free RMSE = {e:.2e} m")
        self.assertLess(e, 0.2)

    def test_mds_with_missing_worker_worker_ranges(self):
        D = dist_matrix(LAYOUT)
        known = np.ones_like(D, bool)
        for i in (4, 5, 6):
            for j in (4, 5, 6):
                if i != j:
                    known[i, j] = False
        W = known.astype(float)
        np.fill_diagonal(W, 0.0)
        Dk = np.where(known, D, 0.0)
        X0 = classical_mds(shortest_path_fill(Dk, known))
        e_smacof = rmse_aligned(smacof(Dk, W, X0, iters=60), LAYOUT)
        X = mds_layout(Dk, W, known)                    # fill -> MDS -> SMACOF -> LM polish
        e = rmse_aligned(X, LAYOUT)
        print(f"[test_map] worker-worker ranges missing, noise-free: SMACOF(60) RMSE = {e_smacof:.3f} m, "
              f"+LM polish RMSE = {e:.2e} m")
        self.assertLess(e, 0.2)

    def test_procrustes_handles_reflection(self):
        Y = LAYOUT
        th = 0.7
        R = np.array([[math.cos(th), math.sin(th)], [-math.sin(th), math.cos(th)]])
        X = (Y * np.array([1.0, -1.0])) @ R + np.array([3.0, -8.0])
        self.assertLess(rmse_aligned(X, Y), 1e-9)
        _, _, Xa = procrustes(X, Y, allow_reflection=False)
        self.assertGreater(float(np.sqrt(np.mean(np.sum((Xa - Y) ** 2, axis=1)))), 1.0)

    def test_map_rmse_helper(self):
        nodes = {k: NodeEstimate(k, x + 1.0, y, (0, 0, 0)) for k, (x, y) in
                 {"a": (0, 0), "b": (5, 0), "c": (0, 5)}.items()}
        truth = {"a": (0, 0), "b": (5, 0), "c": (0, 5)}
        self.assertAlmostEqual(map_rmse(MapEstimate(0, "anchored", nodes), truth), 1.0, delta=1e-9)
        self.assertAlmostEqual(map_rmse(MapEstimate(0, "relative", nodes), truth), 0.0, delta=1e-9)


def field_scenario(mode):
    vehs = [
        VehicleSpec("tractor-1", [(5, 5), (35, 5), (35, 25)], 3.33, 1.0, 2.5,
                    receivers=[(1.75, 0.9), (1.75, -0.9)]),
        VehicleSpec("tractor-2", [(35, 30), (5, 30), (5, 10)], 2.5, 1.0, 2.5,
                    receivers=[(1.75, 0.9), (-1.75, 0.0)]),
        VehicleSpec("tractor-3", [(20, 15), (20, 40)], 1.5, 1.0, 2.5,
                    receivers=[(1.75, 0.0), (-1.75, 0.0)]),
    ]
    wks = [
        WorkerSpec("arm-01", [(0, 10, 10), (30, 30, 20)]),
        WorkerSpec("arm-02", [(0, 25, 25), (30, 12, 18)], tag_side="right"),
        WorkerSpec("arm-03", [(0, 15, 32), (30, 28, 8)]),
        WorkerSpec("arm-04", [(0, 30, 12), (15, 30, 12), (30, 22, 28)]),
    ]
    anchors = [AnchorSpec("A1", 0, 0), AnchorSpec("A2", 40, 0), AnchorSpec("A3", 20, 40)] \
        if mode == "anchored" else []
    return Scenario("map", 30.0, wks, vehs, anchors, map_mode=mode)


def run_map(mode, seed=3, tech="uwb_twr", seconds=30.0):
    scen = field_scenario(mode)
    world = World(scen, np.random.default_rng(seed))
    radio = Radio(tech, np.random.default_rng(seed + 100))
    mb = MapBuilder(mode, scen.vehicles, scen.anchors, [w.id for w in scen.workers])
    ew, ev = [], []
    est = None
    while world.t < seconds - 1e-9:
        truth = world.step(0.05)
        est = mb.update(radio.measure(truth), world.odometry(), t=truth.t)
        if truth.t > 5.0:
            tw = {k: (w.x, w.y) for k, w in truth.workers.items()}
            tv = {k: (v.x, v.y) for k, v in truth.vehicles.items()}
            ew.append(map_rmse(est, tw))
            ev.append(map_rmse(est, tv))
    return np.array(ew), np.array(ev), est


class TestMapBuilder(unittest.TestCase):
    def test_anchored_requires_three_anchors(self):
        with self.assertRaises(ValueError):
            MapBuilder("anchored", [], [AnchorSpec("A1", 0, 0), AnchorSpec("A2", 1, 0)])

    def test_anchored_uwb(self):
        ew, ev, est = run_map("anchored")
        print(f"[test_map] anchored UWB (3 anchors, 3 tractors, 4 workers, 30 s): worker RMSE "
              f"mean {ew.mean():.2f} m, p95 {np.percentile(ew, 95):.2f} m; vehicle RMSE mean "
              f"{ev.mean():.2f} m")
        self.assertEqual(est.mode, "anchored")
        self.assertTrue({"arm-01", "arm-02", "arm-03", "arm-04", "tractor-1", "tractor-2",
                         "tractor-3", "A1"} <= set(est.nodes))
        self.assertFalse(np.isnan(ew).any())
        self.assertLess(ew.mean(), 0.5)
        self.assertLess(ev.mean(), 0.3)

    def test_relative_uwb(self):
        ew, ev, est = run_map("relative")
        ew = ew[~np.isnan(ew)]
        print(f"[test_map] relative UWB (no anchors), after best rigid alignment: worker RMSE "
              f"mean {ew.mean():.2f} m, p95 {np.percentile(ew, 95):.2f} m; vehicle RMSE mean "
              f"{np.nanmean(ev):.2f} m")
        self.assertEqual(est.mode, "relative")
        self.assertIn("rotation/reflection", est.note)
        self.assertGreater(len(ew), 100)
        self.assertLess(ew.mean(), 1.0)

    def test_relative_frame_is_continuous(self):
        """Consecutive relative maps stay in one frame (Procrustes to the previous frame)."""
        scen = field_scenario("relative")
        world = World(scen, np.random.default_rng(5))
        radio = Radio("uwb_twr", np.random.default_rng(6))
        mb = MapBuilder("relative", scen.vehicles, [], [w.id for w in scen.workers])
        prev, jumps = None, []
        while world.t < 15.0 - 1e-9:
            truth = world.step(0.05)
            est = mb.update(radio.measure(truth), None, t=truth.t)
            if prev is not None and est is not prev and est.nodes and prev.nodes:
                common = set(est.nodes) & set(prev.nodes)
                for k in common:
                    jumps.append(math.hypot(est.nodes[k].x - prev.nodes[k].x,
                                            est.nodes[k].y - prev.nodes[k].y))
            prev = est
        self.assertTrue(jumps)
        # 0.5 s between solves, nodes move <= 3.33 m/s -> a frame flip would give jumps >> 5 m
        self.assertLess(float(np.percentile(jumps, 99)), 5.0)


if __name__ == "__main__":
    unittest.main()
