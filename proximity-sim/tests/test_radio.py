"""Tests for world.py (truth) and radio.py (range measurements)."""
import math
import unittest

import numpy as np

from proxsim import params_radio as PR
from proxsim.radio import Radio, body_blocks
from proxsim.types import AnchorSpec, Scenario, VehicleSpec, WorkerSpec
from proxsim.world import World


def static_scene(worker_xy=(0.0, 0.0), facing_to=(1.0, 0.0), anchors=((10.0, 0.0),), tag_side="left",
                 vehicles=()):
    """A worker that stands still at worker_xy facing toward `facing_to` (a tiny initial walk sets
    the facing direction, then the worker stops)."""
    x, y = worker_xy
    fx, fy = facing_to
    n = math.hypot(fx, fy)
    path = [(0.0, x - 0.05 * fx / n, y - 0.05 * fy / n), (0.05, x, y)]
    w = WorkerSpec("arm-01", path, tag_side=tag_side)
    an = [AnchorSpec(f"A{i}", ax, ay) for i, (ax, ay) in enumerate(anchors)]
    return Scenario("static", 60.0, [w], list(vehicles), an)


def run(scen, tech, seconds, seed=0, overrides=None, radio=None, cmds=None):
    world = World(scen, np.random.default_rng(seed))
    radio = radio or Radio(tech, np.random.default_rng(seed + 1000), overrides)
    out = []
    while world.t < seconds - 1e-9:
        truth = world.step(0.05, cmds(world.t) if cmds else None)
        out.extend((m, truth) for m in radio.measure(truth))
    return out, world, radio


class TestBodyBlocking(unittest.TestCase):
    def test_geometry(self):
        half = 75.0
        f = math.pi / 2  # facing north; left arm points west
        self.assertTrue(body_blocks(f, "left", 0, 0, 10, 0, half))     # receiver east: torso between
        self.assertFalse(body_blocks(f, "left", 0, 0, -10, 0, half))   # receiver west: same side as tag
        self.assertFalse(body_blocks(f, "right", 0, 0, 10, 0, half))   # right arm faces east
        self.assertTrue(body_blocks(f, "right", 0, 0, -10, 0, half))
        self.assertFalse(body_blocks(f, "left", 0, 0, 0, 10, half))    # straight ahead: LOS
        self.assertFalse(body_blocks(f, "left", 0, 0, 0, -10, half))   # straight behind: LOS (edge)


class TestUWB(unittest.TestCase):
    def test_los_noise(self):
        # facing the anchor: LOS. No packet loss, no false alarm.
        scen = static_scene(facing_to=(1, 0), anchors=((10.0, 0.0),))
        ov = {"uwb_twr.packet_loss": 0.0}
        res, _, _ = run(scen, "uwb_twr", 30.0, overrides=ov)
        err = np.array([m.r - math.hypot(tr.workers["arm-01"].tag_x - 10.0, tr.workers["arm-01"].tag_y)
                        for m, tr in res if m.ok])
        self.assertGreater(len(err), 250)
        self.assertLess(abs(err.mean()), 0.03)
        self.assertAlmostEqual(err.std(), PR.v("uwb_twr.sigma_los"), delta=0.02)

    def test_nlos_bias_positive(self):
        # left tag, facing north, anchor east -> torso blocks -> positive bias
        scen = static_scene(facing_to=(0, 1), anchors=((10.0, 0.0),))
        ov = {"uwb_twr.packet_loss": 0.0}
        res, _, _ = run(scen, "uwb_twr", 30.0, seed=3, overrides=ov)
        err = np.array([m.r - math.hypot(tr.workers["arm-01"].tag_x - 10.0, tr.workers["arm-01"].tag_y)
                        for m, tr in res if m.ok])
        flags = np.array([m.nlos_flag for m, _ in res if m.ok])
        self.assertGreater(err.mean(), PR.v("uwb_twr.nlos_bias_min") - 0.05)
        self.assertLess(err.mean(), PR.v("uwb_twr.nlos_bias_max") + 0.1)
        self.assertGreater(np.mean(err > 0), 0.95)
        self.assertAlmostEqual(flags.mean(), PR.v("uwb_twr.nlos_detect_prob"), delta=0.1)

    def test_rate_and_latency(self):
        scen = static_scene(anchors=((10.0, 0.0),))
        ov = {"uwb_twr.packet_loss": 0.0}
        world = World(scen, np.random.default_rng(0))
        radio = Radio("uwb_twr", np.random.default_rng(1), ov)
        n = 0
        lat = PR.v("uwb_twr.latency")
        while world.t < 20.0 - 1e-9:
            truth = world.step(0.05)
            for m in radio.measure(truth):
                self.assertLessEqual(m.t, truth.t - lat + 1e-9)
                n += 1
        self.assertAlmostEqual(n / 20.0, PR.v("uwb_twr.rate_hz"), delta=0.6)

    def test_ftm_rate(self):
        scen = static_scene(anchors=((10.0, 0.0),))
        res, _, _ = run(scen, "wifi_ftm", 20.0, overrides={"wifi_ftm.packet_loss": 0.0})
        self.assertAlmostEqual(len(res) / 20.0, PR.v("wifi_ftm.rate_hz"), delta=0.3)

    def test_max_range(self):
        scen = static_scene(anchors=((PR.v("uwb_twr.max_range") + 5.0, 0.0), (5.0, 0.0)))
        res, _, _ = run(scen, "uwb_twr", 5.0)
        self.assertTrue(res)
        self.assertTrue(all(m.rx_id == "A1" for m, _ in res))

    def test_packet_loss_fraction(self):
        scen = static_scene(anchors=((10.0, 0.0),))
        res, _, radio = run(scen, "uwb_twr", 30.0, overrides={"uwb_twr.packet_loss": 0.3})
        lost = np.mean([not m.ok for m, _ in res])
        self.assertAlmostEqual(lost, 0.3, delta=0.06)
        for m, _ in res:
            if not m.ok:
                self.assertTrue(math.isnan(m.r))

    def test_dropout_window(self):
        scen = static_scene(anchors=((10.0, 0.0),))
        radio = Radio("uwb_twr", np.random.default_rng(5), {"uwb_twr.packet_loss": 0.0})
        radio.add_dropout(5.0, 6.5, worker_id="arm-01")
        res, _, _ = run(scen, "uwb_twr", 10.0, radio=radio)
        inside = [m for m, _ in res if 5.0 <= m.t < 6.5]
        outside = [m for m, _ in res if not (5.0 <= m.t < 6.5)]
        self.assertGreater(len(inside), 10)
        self.assertTrue(all(not m.ok for m in inside))
        self.assertTrue(all(m.ok for m in outside))

    def test_deterministic(self):
        scen = static_scene(facing_to=(0, 1), anchors=((10.0, 0.0), (0.0, 8.0)))
        a, _, _ = run(scen, "uwb_twr", 5.0, seed=7)
        b, _, _ = run(scen, "uwb_twr", 5.0, seed=7)
        key = lambda m: (m.t, m.rx_id, None if math.isnan(m.r) else m.r, m.nlos_flag, m.ok)
        self.assertEqual([key(m) for m, _ in a], [key(m) for m, _ in b])


class TestBLEandFTM(unittest.TestCase):
    def test_ble_body_loss_inflates_range(self):
        los, _, _ = run(static_scene(facing_to=(1, 0), anchors=((5.0, 0.0),)), "ble_rssi", 30.0,
                        overrides={"ble_rssi.packet_loss": 0.0})
        nlos, _, _ = run(static_scene(facing_to=(0, 1), anchors=((5.0, 0.0),)), "ble_rssi", 30.0,
                         overrides={"ble_rssi.packet_loss": 0.0})
        med_los = np.median([m.r for m, _ in los if m.ok])
        med_nlos = np.median([m.r for m, _ in nlos if m.ok])
        self.assertLess(abs(med_los - 5.0), 1.5)
        self.assertGreater(med_nlos / 5.0, 5.0)      # 19-30 dB body loss at n=2 -> x9..x32

    def test_ftm_nlos_bias_positive(self):
        res, _, _ = run(static_scene(facing_to=(0, 1), anchors=((10.0, 0.0),)), "wifi_ftm", 60.0,
                        overrides={"wifi_ftm.packet_loss": 0.0})
        err = np.array([m.r - math.hypot(tr.workers["arm-01"].tag_x - 10.0, tr.workers["arm-01"].tag_y)
                        for m, tr in res if m.ok])
        self.assertGreater(err.mean(), PR.v("wifi_ftm.nlos_bias_min") * 0.8)


class TestReceiverRanging(unittest.TestCase):
    def test_rr_pairs(self):
        v1 = VehicleSpec("tractor-1", [(0, 0), (1, 0)], 0.0, 0.0, 2.5, receivers=[(1.0, 0.5), (1.0, -0.5)])
        v2 = VehicleSpec("tractor-2", [(10, 0), (11, 0)], 0.0, 0.0, 2.5, receivers=[(1.0, 0.0)])
        scen = static_scene(anchors=((0.0, 10.0), (10.0, 10.0), (5.0, -10.0)), vehicles=[v1, v2])
        res, _, _ = run(scen, "uwb_twr", 5.0, overrides={"uwb_twr.packet_loss": 0.0})
        rr = [m for m, _ in res if m.tag_id != "arm-01"]
        pairs = {(m.tag_id, m.rx_id) for m in rr}
        self.assertTrue(rr)
        for a, b in pairs:
            self.assertFalse(a.startswith("A") and b.startswith("A"), "anchor-anchor not ranged")
            self.assertFalse(a.split("/")[0] == b.split("/")[0] and "/" in a and "/" in b,
                             "same-vehicle receivers not ranged")
        self.assertIn(("tractor-1/0", "tractor-2/0"), pairs)
        self.assertTrue(any(b.startswith("tractor") and a.startswith("A") for a, b in pairs))


class TestWorld(unittest.TestCase):
    def _veh_scene(self, L=0.0):
        v = VehicleSpec("tractor-1", [(0, 0), (200, 0)], v_cruise=3.33, v_slow=1.0, a_brake=2.5,
                        pendulum_L=L, pendulum_x=-1.0)
        return Scenario("veh", 30.0, [WorkerSpec("arm-01", [(0, 0, 50)])], [v])

    def test_stop_delay_and_decel(self):
        scen = self._veh_scene()
        world = World(scen, np.random.default_rng(0))
        for _ in range(20):
            world.step(0.05)
        s0 = world.truth().vehicles["tractor-1"].s
        world.step(0.05, {"tractor-1": "STOP"})
        for _ in range(100):
            world.step(0.05)
        tv = world.truth().vehicles["tractor-1"]
        self.assertEqual(tv.v, 0.0)
        veh = world.vehicles["tractor-1"]
        v, a, d = 3.33, veh.a_max, veh.delay
        expect = v * d + v * v / (2 * a)
        self.assertAlmostEqual(tv.s - s0, expect, delta=v * 0.05 * 2 + 0.05)

    def test_soft_decel_command(self):
        scen = self._veh_scene()
        world = World(scen, np.random.default_rng(0))
        world.step(0.05, {"tractor-1": ("STOP", 1.0)})
        for _ in range(20):
            world.step(0.05)
        self.assertAlmostEqual(world.truth().vehicles["tractor-1"].a_long, -1.0, delta=1e-6)

    def test_pendulum_swings_forward_on_braking(self):
        scen = self._veh_scene(L=2.5)
        world = World(scen, np.random.default_rng(0))
        for _ in range(20):
            world.step(0.05)
        self.assertAlmostEqual(world.truth().vehicles["tractor-1"].swing, 0.0, delta=1e-9)
        world.step(0.05, {"tractor-1": "STOP"})
        mx = 0.0
        for _ in range(80):
            tv = world.step(0.05).vehicles["tractor-1"]
            mx = max(mx, tv.swing)
        self.assertGreater(mx, 0.05)                                   # load swings forward
        self.assertLess(mx, 2 * math.atan(2.5 / 9.80665) + 0.02)       # bounded by undamped peak
        self.assertIsNotNone(tv.load_x)

    def test_fall_and_sprint(self):
        w1 = WorkerSpec("a", [(0, 0, 0), (10, 10, 0)], fall_at=3.0, height=1.8)
        w2 = WorkerSpec("b", [(0, 0, 5), (10, 10, 5)], sprint=(2.0, 3.0, 0.0, 4.0))
        scen = Scenario("w", 10.0, [w1, w2], [])
        world = World(scen, np.random.default_rng(4))
        tr = None
        while world.t < 8.0 - 1e-9:
            tr = world.step(0.05)
            if abs(world.t - 3.0) < 1e-6:
                pos_fall = (tr.workers["a"].x, tr.workers["a"].y)
        a = tr.workers["a"]
        self.assertTrue(a.fallen)
        self.assertLess(a.speed, 1e-9)
        shift = math.hypot(a.x - pos_fall[0], a.y - pos_fall[1])
        self.assertLessEqual(shift, 1.8 * 0.5 + 1e-6)
        b = tr.workers["b"]
        self.assertAlmostEqual(b.y, 5.0 + 4.0, delta=1e-6)             # sprint offset kept
        self.assertAlmostEqual(b.x, 7.0, delta=1e-6)                   # path resumes, shifted by sprint (-1 m in x)
        self.assertAlmostEqual(b.facing, 0.0, delta=1e-6)              # walking east again

    def test_odometry_is_separate_stream(self):
        scen = self._veh_scene()
        w1 = World(scen, np.random.default_rng(9))
        w2 = World(scen, np.random.default_rng(9))
        for _ in range(40):
            t1 = w1.step(0.05)
            w1.odometry()
            t2 = w2.step(0.05)
        self.assertEqual(t1.to_dict(), t2.to_dict())


if __name__ == "__main__":
    unittest.main()
