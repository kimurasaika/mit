"""Tests for proxsim.predict (stopping, momentum, pendulum, swept footprint, reach disc)."""
import math
import unittest

import numpy as np

from proxsim import predict as pr
from proxsim.params import P
from proxsim.types import HumanEnvelope

G = 9.80665


def env(v_h=1.6, a_h=2.0, extra=0.0, evade=True):
    return HumanEnvelope(v_h=v_h, a_h=a_h, t_react_h=1.0, q_scale=1.0, extra_margin=extra,
                         can_self_evade=evade, k_total=1.0)


class TestStopping(unittest.TestCase):
    def test_stopping_distance_hand_values(self):
        # tractor 12 km/h, a = 2.5, T_r = 0.5: 3.3333*0.5 + 3.3333^2/5 = 1.6667 + 2.2222
        self.assertAlmostEqual(pr.stopping_distance(12 / 3.6, 2.5, 0.5), 3.888889, places=5)
        # cooling robot 0.5 m/s, a = 1, T_r = 0.3: 0.15 + 0.125
        self.assertAlmostEqual(pr.stopping_distance(0.5, 1.0, 0.3), 0.275, places=9)
        # road tractor 40 km/h, a = 2.5, T_r = 0.5: 5.5556 + 24.6914 (research/29 table ~30 m)
        self.assertAlmostEqual(pr.stopping_distance(40 / 3.6, 2.5, 0.5), 30.246914, places=5)
        self.assertEqual(pr.stopping_distance(0.0, 2.5, 0.5), 0.0)
        self.assertEqual(pr.stopping_distance(1.0, 0.0, 0.5), math.inf)

    def test_stop_time_energy_friction(self):
        self.assertAlmostEqual(pr.stop_time(12 / 3.6, 2.5), 1.333333, places=5)
        self.assertAlmostEqual(pr.kinetic_energy(3000.0, 12 / 3.6), 16666.6667, places=3)
        self.assertAlmostEqual(pr.momentum(3000.0, 2.0), 6000.0)
        self.assertEqual(pr.effective_decel(2.5, 0.5), 2.5)            # brakes limit
        self.assertAlmostEqual(pr.effective_decel(6.0, 0.5), 0.5 * G)  # friction limits
        w = pr.brake_energy_work(3000.0, 2.0, 2.0)
        self.assertAlmostEqual(w["F"], 6000.0)
        self.assertAlmostEqual(w["d_brake"], 1.0)


class TestPendulum(unittest.TestCase):
    def test_reach_hand_values(self):
        # sin(2 atan x) = 2x / (1 + x^2), x = a/g = 2.5/9.80665 = 0.254929
        x = 2.5 / G
        hand = 2.5 * 2 * x / (1 + x * x)
        self.assertAlmostEqual(hand, 1.19686, places=4)
        self.assertAlmostEqual(pr.pendulum_reach(2.5, 2.5), hand, places=9)
        self.assertAlmostEqual(pr.pendulum_reach(2.5, G), 2.5, places=9)       # 2 atan 1 = pi/2
        self.assertAlmostEqual(pr.pendulum_reach(2.5, 3 * G), 2.5, places=9)   # capped at L
        self.assertEqual(pr.pendulum_reach(2.5, 0.0), 0.0)
        self.assertEqual(pr.pendulum_reach(0.0, 3.0), 0.0)
        self.assertAlmostEqual(pr.pendulum_reach(1.0, 0.1), 2 * 0.1 / G, places=5)  # small angle

    def _simulate(self, L, a, t_brake, t_total, dt=2e-4):   # self unused (also called unbound)
        """RK4 of L th'' = a(t) cos th - g sin th; a(t) = a while braking, 0 after."""
        th, om, t, best = 0.0, 0.0, 0.0, 0.0

        def acc(th_, t_):
            ac = a if t_ < t_brake else 0.0
            return (ac * math.cos(th_) - G * math.sin(th_)) / L

        while t < t_total:
            k1 = (om, acc(th, t))
            k2 = (om + 0.5 * dt * k1[1], acc(th + 0.5 * dt * k1[0], t + 0.5 * dt))
            k3 = (om + 0.5 * dt * k2[1], acc(th + 0.5 * dt * k2[0], t + 0.5 * dt))
            k4 = (om + dt * k3[1], acc(th + dt * k3[0], t + dt))
            th += dt / 6 * (k1[0] + 2 * k2[0] + 2 * k3[0] + k4[0])
            om += dt / 6 * (k1[1] + 2 * k2[1] + 2 * k3[1] + k4[1])
            t += dt
            best = max(best, L * math.sin(min(th, math.pi / 2)))
        return best

    def test_reach_matches_ode_while_braking(self):
        for L, a in [(2.5, 2.5), (1.5, 4.0), (2.5, 0.8)]:
            period = 2 * math.pi * math.sqrt(L / math.hypot(G, a))
            sim = self._simulate(L, a, t_brake=10.0, t_total=1.2 * period)
            self.assertAlmostEqual(sim, pr.pendulum_reach(L, a), delta=2e-3 * L)

    def test_v_aware_reach_matches_ode(self):
        """phys-F3: with the braking time T_s = v/a the swing matches the ODE (stop from v, then
        free swing under g), and never under-predicts it. 12 km/h at 4.9 m/s^2: 1.46 m, while
        the long-brake bound says 2.0 m."""
        v = 12 / 3.6
        for L, a in [(2.5, 4.9033), (2.5, 2.5), (1.5, 4.0), (2.5, 6.0), (2.5, 0.8), (1.0, 3.0)]:
            sim = self._simulate(L, a, t_brake=v / a, t_total=v / a + 6.0)
            pred = pr.pendulum_reach(L, a, v=v)
            self.assertGreaterEqual(pred, sim - 1e-3 * L, (L, a))
            self.assertAlmostEqual(pred, sim, delta=5e-3 * L, msg=(L, a))
            self.assertLessEqual(pred, pr.pendulum_reach(L, a) + 1e-9)
        self.assertAlmostEqual(pr.pendulum_reach(2.5, 4.9033, v=v), 1.461, delta=0.005)
        self.assertEqual(pr.pendulum_reach(2.5, 3.0, v=0.0), 0.0)
        # theta0 allowance adds to the angle; capped at L
        self.assertGreater(pr.pendulum_reach(2.5, 3.0, v=v, theta0=0.2), pr.pendulum_reach(2.5, 3.0, v=v))
        self.assertAlmostEqual(pr.pendulum_reach(2.5, 3.0, v=v, theta0=3.0), 2.5)

    def test_swing_settle_time(self):
        self.assertAlmostEqual(pr.swing_settle_time(0.4, 0.1, 0.2), 2 / 0.2 * math.log(4.0))
        self.assertEqual(pr.swing_settle_time(0.1, 0.2, 0.2), 0.0)
        self.assertEqual(pr.swing_settle_time(0.4, 0.1, 0.0), math.inf)

    def test_reach_bound_holds_after_stop(self):
        L, a = 2.5, 3.0
        bound = pr.pendulum_reach(L, a)
        for t_brake in (0.2, 0.5, 0.8, 1.1, 1.6):
            self.assertLessEqual(self._simulate(L, a, t_brake, 6.0), bound + 1e-3)


class TestBestBrake(unittest.TestCase):
    def test_minimises_total_reach_on_fine_grid(self):
        cases = [(12 / 3.6, 2.5, 6.0, 0.5, 0.0, None),
                 (12 / 3.6, 2.5, 6.0, 0.5, 1.0, 1.75),
                 (2.0, 1.5, 4.0, 0.3, 0.0, None),
                 (12 / 3.6, 2.5, 2.5, 0.5, 0.0, None)]
        for v, L, a_max, T_r, px, fx in cases:
            a_star = pr.best_brake_decel(v, L, a_max, T_r, px, fx)
            self.assertGreater(a_star, 0.0)
            self.assertLessEqual(a_star, a_max)
            grid = np.linspace(a_max * 1e-3, a_max, 20001)
            tot = np.array([pr.total_forward_reach(a, v, L, T_r, px, fx) for a in grid])
            f_star = pr.total_forward_reach(a_star, v, L, T_r, px, fx)
            self.assertLessEqual(f_star, tot.min() + 1e-6)

    def test_interior_optimum_and_limits(self):
        """phys-F3 regression: with the braking time in the swing, a short stop from 12 km/h
        gives the load an impulse ~ v that hardly depends on a, so the hardest brake wins
        (the old long-brake bound put a* at ~4.5 m/s^2 and made the reach LONGER)."""
        v, L, T_r = 12 / 3.6, 2.5, 0.5
        a_star = pr.best_brake_decel(v, L, 6.0, T_r)
        self.assertEqual(a_star, 6.0)
        self.assertEqual(pr.best_brake_decel(v, L, 4.9033, T_r, 2.5, 1.75), 4.9033)
        # the true (ODE) total reach at a_eff is shorter than at the old interior a* = 4.49
        sim = lambda a: (pr.stopping_distance(v, a, T_r)               # noqa: E731
                         + TestPendulum._simulate(None, L, a, v / a, v / a + 6.0))
        self.assertLess(sim(4.9033), sim(4.49))
        # for a load hanging at rest the hardest allowed brake is best on a grid of cases too
        # (long brakes: the S_m slope v^2/(2a^2) >= pi^2 L/(2g) always beats the swing slope)
        for v_, L_, am in [(2.0, 1.5, 4.0), (8.0, 0.5, 9.0), (1.0, 2.5, 6.0), (5.0, 4.0, 3.0)]:
            self.assertEqual(pr.best_brake_decel(v_, L_, am, T_r), am, (v_, L_, am))
        self.assertEqual(pr.best_brake_decel(v, 0.0, 3.0, T_r), 3.0)   # no load
        self.assertEqual(pr.best_brake_decel(v, L, 2.5, T_r), 2.5)     # still on the S_m side
        # load far behind the front: its swing never leads, so brake as hard as allowed
        self.assertEqual(pr.best_brake_decel(v, L, 6.0, T_r, pivot_x=-5.0, front_x=1.75), 6.0)

    def test_tradeoff_arrays(self):
        tr = pr.brake_tradeoff(12 / 3.6, 2.5, 6.0, 0.5, n=100)
        self.assertEqual(len(tr["a"]), 100)
        np.testing.assert_allclose(tr["total"], tr["S_m"] + tr["swing"])
        self.assertTrue(np.all(tr["swing"] <= tr["swing_long"] + 1e-9))
        self.assertLessEqual(tr["total_star"], tr["total"].min() + 1e-9)


class TestTurns(unittest.TestCase):
    def test_fillet_and_turn_window(self):
        path = [(0.0, 0.0), (30.0, 0.0), (30.0, 20.0)]
        f = pr.fillet_path(path, 4.0, 10.0)
        self.assertEqual(f[0], (0.0, 0.0))
        self.assertEqual(f[-1], (30.0, 20.0))
        # every step turns <= 10 deg, total 90 deg
        pts = np.array(f)
        hd = np.arctan2(np.diff(pts[:, 1]), np.diff(pts[:, 0]))
        dpsi = np.abs((np.diff(hd) + math.pi) % (2 * math.pi) - math.pi)
        self.assertLessEqual(float(dpsi.max()), math.radians(10.0) + 1e-9)
        self.assertAlmostEqual(float(dpsi.sum()), math.pi / 2, places=6)
        # arc of radius 4 around (26, 4)
        for x, y in f[1:-1]:
            self.assertAlmostEqual(math.hypot(x - 26.0, y - 4.0), 4.0, places=6)
        part = pr.max_turn_within(f, 3.0)            # 3 m of a 6.3 m arc: about half the turn
        self.assertTrue(math.radians(30) < part < math.radians(60), math.degrees(part))
        self.assertAlmostEqual(pr.max_turn_within(f, 100.0), math.pi / 2, places=6)
        self.assertEqual(pr.max_turn_within(f, 5.0, s0=0.0), 0.0)        # straight part
        self.assertEqual(pr.max_turn_within([(0, 0), (10, 0)], 50.0), 0.0)

    def test_rotation_sweep_covers_corner(self):
        """phys-F6: a footprint corner at radius rho moves by the chord 2 rho sin(dpsi/2) when
        the heading turns by dpsi about the vehicle origin."""
        rho, dpsi = math.hypot(1.75, 1.0), math.radians(60)
        c0 = np.array([1.75, 1.0])
        R = np.array([[math.cos(dpsi), -math.sin(dpsi)], [math.sin(dpsi), math.cos(dpsi)]])
        moved = float(np.hypot(*(R @ c0 - c0)))
        self.assertAlmostEqual(pr.rotation_sweep(rho, dpsi), moved, places=9)
        self.assertAlmostEqual(pr.rotation_sweep(rho, 4.0), 2 * rho)      # capped at pi


class TestGeometry(unittest.TestCase):
    def test_cover_radius(self):
        fp = pr.rect_footprint(3.5, 2.0)
        self.assertAlmostEqual(pr.cover_radius([(1.75, 0.0)], fp), math.hypot(3.5, 1.0), places=6)
        self.assertAlmostEqual(pr.cover_radius([(1.75, 0.0), (-1.75, 0.0)], fp),
                               math.hypot(1.75, 1.0), places=6)

    def test_distances_agree(self):
        rng = np.random.default_rng(3)
        fp = pr.rect_footprint(3.5, 2.0)
        polys = np.stack([pr.transform(fp, (x, 0.0, 0.3 * x)) for x in range(4)])
        for _ in range(200):
            p = rng.uniform(-6, 9, size=2)
            vec = pr.point_convex_polys_distance(p, polys)
            ref = [pr.point_polygon_distance(p, poly) for poly in polys]
            np.testing.assert_allclose(vec, ref, atol=1e-9)
        self.assertEqual(pr.point_polygon_distance((0, 0), fp), 0.0)
        self.assertAlmostEqual(pr.point_polygon_distance((3.75, 0), fp), 2.0)

    def test_load_footprint_extends_forward(self):
        from proxsim.params import vehicle_spec_for
        spec = vehicle_spec_for("tractor", "tractor-1", [(0, 0), (10, 0)],
                                pendulum_L=2.5, pendulum_x=1.75)
        fp = pr.vehicle_footprint(spec, swing_reach=1.2, load_radius=0.3)
        self.assertAlmostEqual(fp[:, 0].max(), 1.75 + 1.2 + 0.3)


class TestSwept(unittest.TestCase):
    def test_straight_ends_at_stopping_distance(self):
        v, a, T_r = 12 / 3.6, 2.5, 0.5
        sw = pr.swept_until_stop((0.0, 0.0, 0.0), None, v, a, T_r, 0.1,
                                 pr.rect_footprint(3.5, 2.0))
        self.assertAlmostEqual(sw[-1][0], T_r + v / a)
        self.assertAlmostEqual(sw[0][0], 0.0)
        centre = sw[-1][1].mean(axis=0)
        self.assertAlmostEqual(centre[0], pr.stopping_distance(v, a, T_r), places=6)
        self.assertAlmostEqual(centre[1], 0.0, places=9)
        xs = [poly.mean(axis=0)[0] for _, poly in sw]
        self.assertTrue(all(b >= a_ - 1e-12 for a_, b in zip(xs, xs[1:])))

    def test_follows_path_corner(self):
        path = [(0, 0), (10, 0), (10, 10)]
        sw = pr.swept_until_stop((8.0, 0.0, 0.0), path, 3.0, 1.0, 0.0, 0.05,
                                 pr.rect_footprint(2.0, 1.0))
        c = sw[-1][1].mean(axis=0)              # s = 8 + 4.5 = 12.5 -> (10, 2.5), heading north
        self.assertAlmostEqual(c[0], 10.0, places=6)
        self.assertAlmostEqual(c[1], 2.5, places=6)
        front = sw[-1][1][:, 1].max()
        self.assertAlmostEqual(front, 3.5, places=6)

    def test_zero_speed(self):
        sw = pr.swept_until_stop((1.0, 2.0, 0.0), None, 0.0, 1.0, 0.3)
        self.assertEqual(len(sw), 1)


class TestWorker(unittest.TestCase):
    def test_reachable_radius(self):
        e = env()
        self.assertAlmostEqual(pr.reachable_radius(e, 2.0), 3.2)                 # unknown speed
        self.assertAlmostEqual(pr.reachable_radius(e, 0.5, v_est=0.0), 0.25)     # accel-limited
        self.assertAlmostEqual(pr.reachable_radius(e, 3.0, v_est=0.0), 4.8)      # speed cap
        self.assertAlmostEqual(pr.reachable_radius(e, 1.0, v_est=(3.0, 4.0)), 5.0)  # |v| > v_h
        self.assertAlmostEqual(pr.reachable_radius(env(extra=1.0), 0.0), 1.0)
        taus = np.linspace(0, 5, 51)
        for ve in (None, 0.0, 1.0, 2.5):
            r = [pr.reachable_radius(e, t, ve) for t in taus]
            self.assertTrue(all(b >= a - 1e-12 for a, b in zip(r, r[1:])))
            worse = [pr.reachable_radius(env(v_h=2.0, a_h=3.0, extra=0.5), t, ve) for t in taus]
            self.assertTrue(all(w >= x - 1e-12 for w, x in zip(worse, r)))

    def test_reach_covers_accel_then_cap_motion(self):
        e = env(v_h=1.6, a_h=2.0)
        for v0 in (0.0, 0.5, 1.2):
            for tau in np.linspace(0.05, 4, 40):
                tk = (e.v_h - v0) / e.a_h
                true = v0 * tau + 0.5 * e.a_h * tau ** 2 if tau <= tk else \
                    e.v_h * tau - (e.v_h - v0) ** 2 / (2 * e.a_h)
                self.assertGreaterEqual(pr.reachable_radius(e, tau, v0) + 1e-12, true)

    def test_cv_predict(self):
        x, Pc = pr.cv_predict([0, 0, 1.0, -0.5], np.eye(4) * 0.01, 2.0)
        np.testing.assert_allclose(x, [2.0, -1.0, 1.0, -0.5])
        self.assertGreater(Pc[0, 0], 0.01 + 4 * 0.01)
        _, P2 = pr.cv_predict([0, 0, 1.0, -0.5], np.eye(4) * 0.01, 2.0, q_scale=3.0)
        self.assertGreater(P2[0, 0], Pc[0, 0])
        means, covs = pr.cv_predict_path([0, 0, 1, 0], None, [0.5, 1.0, 1.5])
        np.testing.assert_allclose(means[:, 0], [0.5, 1.0, 1.5])
        self.assertTrue(np.all(np.diff(covs[:, 0, 0]) > 0))

    def test_params_tagged(self):
        for row in P.table():
            self.assertIn(row.tag, ("[std]", "[paper]", "[spec]", "[est]"), row.name)
            self.assertTrue(row.source, row.name)
        self.assertEqual(P.TRACTOR_A_BRAKE, P["TRACTOR_A_BRAKE"])
        self.assertEqual(P.meta("TRACTOR_A_BRAKE").tag, "[est]")
        self.assertIn("unverified", P.meta("TRACTOR_A_BRAKE").source)


if __name__ == "__main__":
    unittest.main()
