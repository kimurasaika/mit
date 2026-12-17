"""Tests for tracking.PairTracker and tracking.rel_position."""
import math
import unittest

import numpy as np

from proxsim.radio import Radio
from proxsim.tracking import PairTracker, rel_position
from proxsim.types import HumanEnvelope, RangeMeas, Scenario, VehicleSpec, WorkerSpec
from proxsim.world import World

RX2 = [(1.75, 0.9), (1.75, -0.9)]


def approach_scene(v=3.33, worker=(30.0, 0.5), facing_to=(-1.0, 0.0), receivers=RX2):
    """Tractor drives straight at a standing worker. Worker faces the tractor (LOS)."""
    veh = VehicleSpec("tractor-1", [(0.0, 0.0), (200.0, 0.0)], v_cruise=v, v_slow=1.0, a_brake=2.5,
                      receivers=list(receivers))
    x, y = worker
    fx, fy = facing_to
    wk = WorkerSpec("arm-01", [(0.0, x - 0.05 * fx, y - 0.05 * fy), (0.05, x, y)])
    return Scenario("approach", 20.0, [wk], [veh]), veh


def true_closest(truth):
    w = truth.workers["arm-01"]
    v = truth.vehicles["tractor-1"]
    return min(math.hypot(w.tag_x - x, w.tag_y - y) for _, x, y in v.receivers)


def run_pair(seed=0, seconds=7.0, overrides=None, dropout=None, env=None):
    scen, veh = approach_scene()
    world = World(scen, np.random.default_rng(seed))
    radio = Radio("uwb_twr", np.random.default_rng(seed + 100), overrides)
    if dropout:
        radio.add_dropout(*dropout)
    trk = PairTracker("arm-01", veh)
    rows = []
    while world.t < seconds - 1e-9:
        truth = world.step(0.05)
        pt = trk.update(radio.measure(truth), env, t=truth.t)
        rows.append((truth.t, pt, true_closest(truth)))
    return rows, trk


def meas(t, r, sigma=0.1, flag=False, rx="tractor-1/0", ok=True):
    return RangeMeas(t, "arm-01", rx, r, sigma, "uwb_twr", flag, ok)


class TestPairTrackerConvergence(unittest.TestCase):
    def test_straight_approach_uwb(self):
        worst = 0.0
        for seed in range(3):
            rows, _ = run_pair(seed)
            for t, pt, r_true in rows:
                if t >= 1.0:
                    worst = max(worst, abs(pt.r - r_true))
                    self.assertLess(abs(pt.r - r_true), 0.3, f"seed {seed} t {t:.2f}")
            late = [pt.rdot for t, pt, _ in rows if t >= 2.0]
            self.assertAlmostEqual(float(np.mean(late)), -3.33, delta=0.15)
        print(f"\n[test_tracking] straight approach UWB: max |r err| after 1 s = {worst:.3f} m")

    def test_uninitialised_track_is_infinite(self):
        scen, veh = approach_scene()
        trk = PairTracker("arm-01", veh)
        pt = trk.track(0.0)
        self.assertTrue(math.isinf(pt.r) and math.isinf(pt.var_r))


class TestPacketLoss(unittest.TestCase):
    def test_heavy_packet_loss_still_tracks(self):
        rows, trk = run_pair(seed=1, overrides={"uwb_twr.packet_loss": 0.5})
        self.assertGreater(trk.n_lost, 20)
        for t, pt, r_true in rows:
            if t >= 1.5:
                self.assertLess(abs(pt.r - r_true), 0.35)

    def test_dropout_window(self):
        rows, _ = run_pair(seed=2, overrides={"uwb_twr.packet_loss": 0.0},
                           dropout=(3.0, 4.5, "arm-01", None))
        inside = [(t, pt) for t, pt, _ in rows if 3.1 <= t < 4.5]
        # no fresh range in the window: last_meas_t frozen, variance grows
        lm = {pt.last_meas_t for _, pt in inside}
        self.assertEqual(len(lm), 1)
        self.assertLess(max(lm), 3.0 + 1e-9)
        vars_ = [pt.var_r for _, pt in inside]
        self.assertTrue(all(b >= a for a, b in zip(vars_, vars_[1:])))
        self.assertGreater(vars_[-1], 10 * vars_[0])
        # recovers quickly after the window
        for t, pt, r_true in rows:
            if t >= 5.2:
                self.assertLess(abs(pt.r - r_true), 0.3)
                self.assertGreater(pt.last_meas_t, 4.5)


class TestFilterRules(unittest.TestCase):
    def setUp(self):
        _, self.veh = approach_scene()

    def _warm(self, trk, n=20, r0=20.0, rdot=-1.0):
        for k in range(n):
            t = 0.1 * k
            trk.update([meas(t, r0 + rdot * t)], t=t)
        return 0.1 * (n - 1)

    def test_nlos_flag_inflates_variance(self):
        a, b = PairTracker("arm-01", self.veh), PairTracker("arm-01", self.veh)
        t = self._warm(a)
        self._warm(b)
        t += 0.1
        pa = a.update([meas(t, 20.0 - t)], t=t)
        pb = b.update([meas(t, 20.0 - t, flag=True)], t=t)
        self.assertGreater(pb.var_r, pa.var_r)

    def test_long_outlier_rejected_short_accepted(self):
        trk = PairTracker("arm-01", self.veh)
        t = self._warm(trk) + 0.1
        pred = trk.track(t).r
        p1 = trk.update([meas(t, pred + 5.0)], t=t)          # NLOS-like long outlier
        self.assertLess(abs(p1.r - pred), 0.2)
        self.assertEqual(trk.n_gated, 1)
        t += 0.1
        pred = trk.track(t).r
        p2 = trk.update([meas(t, pred - 3.0)], t=t)          # closer than predicted: accept
        self.assertLess(p2.r, pred - 2.0)

    def test_persistent_bias_eventually_accepted(self):
        trk = PairTracker("arm-01", self.veh)
        t = self._warm(trk, rdot=0.0)
        for _ in range(15):
            t += 0.1
            trk.update([meas(t, 20.8)], t=t)                  # undetected NLOS, +0.8 m
        self.assertGreater(trk.track(t).r, 20.5)              # filter followed it (no lock-out)

    def test_q_scale_grows_uncertainty(self):
        a, b = PairTracker("arm-01", self.veh), PairTracker("arm-01", self.veh)
        env1 = HumanEnvelope(1.6, 1.0, 0.5, 1.0, 0.0, True, 1.0)
        env4 = HumanEnvelope(2.0, 3.0, 1.0, 4.0, 0.5, True, 1.5)
        for k in range(20):
            t = 0.1 * k
            a.update([meas(t, 20.0)], env1, t=t)
            b.update([meas(t, 20.0)], env4, t=t)
        self.assertGreater(b.track(t + 1.0).var_r, a.track(t + 1.0).var_r)

    def test_late_measurement_extrapolated(self):
        trk = PairTracker("arm-01", self.veh)
        self._warm(trk, rdot=-2.0)
        pt = trk.update([meas(2.0, 16.0)], t=2.35)           # 0.35 s old range (FTM-like)
        self.assertAlmostEqual(pt.r, 16.0 - 2.0 * 0.35, delta=0.15)

    def test_lost_packets_ignored(self):
        trk = PairTracker("arm-01", self.veh)
        t = self._warm(trk)
        pt0 = trk.track(t)
        pt = trk.update([meas(t + 0.1, float("nan"), ok=False)], t=t + 0.1)
        self.assertEqual(pt.last_meas_t, pt0.last_meas_t)
        self.assertGreater(pt.var_r, pt0.var_r)

    def test_closest_receiver_used(self):
        trk = PairTracker("arm-01", self.veh)
        pt = trk.update([meas(0.0, 12.0, rx="tractor-1/0"), meas(0.0, 10.0, rx="tractor-1/1")], t=0.0)
        self.assertAlmostEqual(pt.r, 10.0, delta=1e-9)
        self.assertEqual(trk.last_rx, "tractor-1/1")


class TestRelPosition(unittest.TestCase):
    def _ranges(self, mounts, p):
        return [math.hypot(p[0] - mx, p[1] - my) for mx, my in mounts]

    def test_three_receivers_exact(self):
        mounts = [(1.75, 0.9), (1.75, -0.9), (-1.75, 0.0)]
        p = (6.0, 2.5)
        xy, cov, amb = rel_position(mounts, self._ranges(mounts, p), [0.1] * 3, front_x=1.75)
        self.assertAlmostEqual(xy[0], p[0], delta=1e-6)
        self.assertAlmostEqual(xy[1], p[1], delta=1e-6)
        self.assertFalse(amb)
        self.assertGreater(cov[0], 0)

    def test_two_receivers_conservative_mirror(self):
        mounts = [(1.75, 0.9), (1.75, -0.9)]          # front corners: mirror = across x = 1.75
        for p in [(6.0, 1.0), (0.0, 3.0), (-1.0, -2.0)]:
            xy, _, amb = rel_position(mounts, self._ranges(mounts, p), [0.1] * 2, front_x=1.75)
            self.assertTrue(amb)
            self.assertGreaterEqual(xy[0], 1.75 - 1e-6, f"picks the mirror ahead of the bumper for {p}")
            self.assertAlmostEqual(abs(xy[1]), abs(p[1]), delta=1e-6)

    def test_centreline_tie_keeps_continuity(self):
        mounts = [(1.75, 0.0), (-1.75, 0.0)]          # centre line: mirror = (x, -y), a tie
        p = (3.0, -2.0)
        r = self._ranges(mounts, p)
        xy, _, amb = rel_position(mounts, r, [0.1] * 2, front_x=1.75, prev=(3.1, -1.9))
        self.assertTrue(amb)
        self.assertAlmostEqual(xy[1], -2.0, delta=1e-6)
        xy2, _, _ = rel_position(mounts, r, [0.1] * 2, front_x=1.75, prev=(3.1, 1.9))
        self.assertAlmostEqual(xy2[1], 2.0, delta=1e-6)

    def test_tracker_reports_rel_xy_with_noise(self):
        mounts = [(1.75, 0.9), (1.75, -0.9), (-1.75, 0.0)]
        scen, veh = approach_scene(worker=(12.0, 3.0), receivers=mounts, v=0.5)
        world = World(scen, np.random.default_rng(0))
        radio = Radio("uwb_twr", np.random.default_rng(1), {"uwb_twr.packet_loss": 0.0})
        trk = PairTracker("arm-01", veh)
        errs = []
        while world.t < 4.0 - 1e-9:
            truth = world.step(0.05)
            pt = trk.update(radio.measure(truth), t=truth.t)
            if pt.rel_xy is not None:
                w, v = truth.workers["arm-01"], truth.vehicles["tractor-1"]
                c, s = math.cos(v.heading), math.sin(v.heading)
                dx, dy = w.tag_x - v.x, w.tag_y - v.y
                tx, ty = c * dx + s * dy, -s * dx + c * dy
                errs.append(math.hypot(pt.rel_xy[0] - tx, pt.rel_xy[1] - ty))
        self.assertGreater(len(errs), 20)
        self.assertLess(float(np.median(errs)), 1.0)


if __name__ == "__main__":
    unittest.main()
