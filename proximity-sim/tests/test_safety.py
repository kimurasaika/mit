"""Tests for proxsim.safety (SSM decision, fail-safe, hysteresis, health monotonicity)."""
import itertools
import math
import unittest

from proxsim import predict as pr
from proxsim.params import P, vehicle_spec_for
from proxsim.params_radio import PARAMS as RADIO
from proxsim.safety import (GoHeartbeat, SafetyController, guaranteed_detect_range,
                            healthy_envelope)
from proxsim.types import HumanEnvelope, PairTrack

SEV = {"GO": 0, "SLOW": 1, "STOP": 2}
DT = 0.05


def robot():
    return vehicle_spec_for("cooling_robot", "robot-01", [(0.0, 0.0), (50.0, 0.0)])


def tractor(**kw):
    return vehicle_spec_for("tractor", "tractor-1", [(0.0, 0.0), (100.0, 0.0)], **kw)


def trk(r, t, w="arm-01", vid="robot-01", rdot=0.0, var_r=0.01, last=None, rel_xy=None,
        rel_cov=None):
    return PairTrack(worker_id=w, vehicle_id=vid, t=t, r=r, rdot=rdot, var_r=var_r,
                     rel_xy=rel_xy, rel_cov=rel_cov, last_meas_t=t if last is None else last)


def env(v_h=1.6, a_h=2.0, extra=0.0, evade=True, k=1.0):
    return HumanEnvelope(v_h=v_h, a_h=a_h, t_react_h=1.0, q_scale=1.0, extra_margin=extra,
                         can_self_evade=evade, k_total=k)


class TestBasicZones(unittest.TestCase):
    def test_go_slow_stop_zones(self):
        c = SafetyController(robot(), P)
        sp, parts = c.protective_distance(c.spec.v_cruise, None, 0.01)
        self.assertAlmostEqual(sp, parts["S_m"] + parts["S_h"] + parts["C"] + parts["Z"])
        self.assertAlmostEqual(parts["S_m"], pr.stopping_distance(0.5, 1.0, c.T_r))
        self.assertAlmostEqual(parts["S_h"], 1.6 * (c.T_r + 0.5 / 1.0))
        d = SafetyController(robot(), P).decide(0.0, [trk(1.5 * sp + 2.0, 0.0)], {}, 0.5)
        self.assertEqual(d.cmd, "GO")
        self.assertTrue(d.heartbeat_ok)
        self.assertTrue(d.reasons)
        d = SafetyController(robot(), P).decide(0.0, [trk(1.2 * sp, 0.0)], {}, 0.5)
        self.assertEqual(d.cmd, "SLOW")
        d = SafetyController(robot(), P).decide(0.0, [trk(0.9 * sp, 0.0)], {}, 0.5)
        self.assertEqual(d.cmd, "STOP")
        self.assertTrue(any("S_p" in s for s in d.reasons))
        self.assertAlmostEqual(d.S_p, sp)

    def test_ttc_stop(self):
        c = SafetyController(tractor(), P, tech="uwb_twr")
        sp, _ = c.protective_distance(c.spec.v_cruise, None, 0.01)
        d = c.decide(0.0, [trk(1.6 * sp, 0.0, vid="tractor-1", rdot=-12.0)], {}, c.spec.v_cruise)
        self.assertEqual(d.cmd, "STOP")
        self.assertTrue(any("TTC" in s for s in d.reasons))
        self.assertLess(d.ttc, max(P.TTC_STOP, c.T_r + c.spec.v_cruise / c.a))

    def test_other_vehicle_tracks_ignored_and_worst_worker(self):
        c = SafetyController(robot(), P)
        sp, _ = c.protective_distance(0.5, None, 0.01)
        tracks = [trk(0.5 * sp, 0.0, w="arm-09", vid="tractor-1"),
                  trk(1.2 * sp, 0.0, w="arm-02"), trk(3 * sp, 0.0, w="arm-03")]
        d = c.decide(0.0, tracks, {}, 0.5)
        self.assertEqual(d.cmd, "SLOW")
        self.assertEqual(d.worst_worker, "arm-02")

    def test_tractor_tech_changes_T_r_and_S_p(self):
        sps = []
        for tech in ("uwb_twr", "wifi_ftm", "ble_rssi"):
            c = SafetyController(tractor(), P, tech=tech)
            # phys-F4: a lost STOP message is only noticed by the GO watchdog -> in T_r
            self.assertAlmostEqual(c.T_r, P.T_R_SENSE_BY_TECH[tech] + P.GO_TIMEOUT
                                   + P.TRACTOR_ACTUATOR_DELAY)
            sps.append(c.protective_distance(c.spec.v_cruise, None, 0.01)[0])
        # same sigma for all three: UWB has the shortest T_r and NLOS margin (FTM's worst
        # multipath bias 3 m is larger than BLE's 1 m margin; BLE's real weakness is sigma and
        # body loss, see the radio model)
        self.assertLess(sps[0], min(sps[1], sps[2]))


class TestFailSafe(unittest.TestCase):
    def test_stop_on_stale_data(self):
        c = SafetyController(robot(), P)
        t = 0.0
        while t <= 0.5 + 1e-9:
            d = c.decide(t, [trk(10.0, t)], {}, 0.5)
            self.assertEqual(d.cmd, "GO")
            t += DT
        t_last = 0.5
        cmds = []
        while t <= 1.3:
            d = c.decide(t, [trk(10.0, t, last=t_last)], {}, 0.5)
            cmds.append((round(t, 2), d.cmd, d.heartbeat_ok))
            t += DT
        for tt, cmd, ok in cmds:
            age = tt - t_last
            if age > P.SOURCE_TIMEOUT_UWB + 1e-6:
                self.assertEqual(cmd, "STOP", (tt, cmd))
                self.assertFalse(ok)
            elif age < P.SOURCE_TIMEOUT_UWB - 1e-6:
                self.assertEqual(cmd, "GO", (tt, cmd))
        self.assertTrue(any("no fresh range" in s for s in d.reasons))
        self.assertEqual(d.worst_worker, "arm-01")

    def test_stop_when_track_disappears(self):
        c = SafetyController(robot(), P)
        for k in range(5):
            c.decide(k * DT, [trk(8.0, k * DT)], {}, 0.5)
        t, d = 4 * DT, None
        while t < 1.0:
            t += DT
            d = c.decide(t, [], {}, 0.5)
        self.assertEqual(d.cmd, "STOP")
        self.assertFalse(d.heartbeat_ok)

    def test_far_worker_lost_is_not_a_stop(self):
        c = SafetyController(robot(), P)
        for k in range(5):
            c.decide(k * DT, [trk(45.0, k * DT)], {}, 0.5)
        t, d = 4 * DT, None
        while t < 1.5:
            t += DT
            d = c.decide(t, [trk(45.0, t, last=4 * DT)], {}, 0.5)
        self.assertEqual(d.cmd, "GO")
        self.assertTrue(d.heartbeat_ok)

    def test_stop_on_lost_go(self):
        c = SafetyController(robot(), P)
        d = c.decide(0.0, [trk(10.0, 0.0)], {}, 0.5)
        self.assertEqual(d.cmd, "GO")
        self.assertEqual(c.actuator_command(0.2), "GO")
        self.assertEqual(c.actuator_command(0.0 + P.GO_TIMEOUT + 0.05), "STOP")
        d = c.decide(1.0, [trk(10.0, 1.0)], {}, 0.5)      # loop stalled for 1 s
        self.assertEqual(d.cmd, "STOP")
        self.assertFalse(d.heartbeat_ok)
        self.assertTrue(any("GO heartbeat lost" in s for s in d.reasons))

    def test_lost_tag_far_reachable_bound_stops(self):
        """phys-F2 regression: a tag lost OUTSIDE the watch radius but still closing is held by
        the reachable bound r_last - (v + v_h) * age, not ignored until contact."""
        c = SafetyController(tractor(), P)
        v = c.spec.v_cruise
        sp0 = c.protective_distance(v, None, 0.01)[0]
        r0 = max(P.WATCH_RADIUS, P.WATCH_SP_FACTOR * sp0) + 3.0     # outside the watch radius
        t = 0.0
        for k in range(6):
            t = k * DT
            d = c.decide(t, [trk(r0 - v * t, t, rdot=-v, vid="tractor-1")], {}, v)
            self.assertEqual(d.cmd, "GO")
        t_last, r_last = t, r0 - v * t
        sp = c.protective_distance(v)[0]
        stops = None
        while t < 10.0:
            t += DT
            d = c.decide(t, [trk(r_last, t, rdot=-v, last=t_last, vid="tractor-1")], {}, v)
            if d.cmd == "STOP":
                stops = t
                break
        self.assertIsNotNone(stops)
        self.assertTrue(any("reachable bound" in s for s in d.reasons), d.reasons)
        r_lb = r_last - (v + healthy_envelope(P).v_h) * (stops - t_last)
        self.assertLess(r_lb, P.SLOW_FACTOR * sp + 0.2)
        self.assertGreater(r_lb, P.SLOW_FACTOR * sp - 0.5)        # not earlier than needed

    def _lost_at(self, r_last, rdot, until=12.0, alive=True):
        """Tractor at cruise; one worker ranged at r_last (closing at rdot) for 0.2 s, then lost
        by this tractor. alive: anchors keep hearing the tag (net_heard fresh), else nobody
        does (a dead tag). Returns the first STOP time (None = never) and its decision."""
        c = SafetyController(tractor(), P)
        v = c.spec.v_cruise
        for k in range(5):
            c.decide(k * DT, [trk(r_last, k * DT, rdot=rdot, vid="tractor-1")], {}, v,
                     net_heard={"arm-01": k * DT})
        t, d = 4 * DT, None
        while t < until:
            t += DT
            d = c.decide(t, [trk(r_last, t, rdot=rdot, last=4 * DT, vid="tractor-1")], {}, v,
                         net_heard={"arm-01": t if alive else 4 * DT})
            if d.cmd == "STOP":
                return t, d
        return None, d

    def test_lost_at_coverage_edge_is_out_of_coverage(self):
        """LOST_EDGE_MARGIN / LOST_EDGE_RDOT: last heard within 1 m of the 40 m detection range,
        not closing fast, and the tag still heard by the anchors = stepped out of this machine's
        coverage (range noise at the edge), no fail-safe STOP."""
        edge = RADIO["uwb_twr.max_range"].value
        t_stop, d = self._lost_at(edge - 0.5 * P.LOST_EDGE_MARGIN, -0.7)
        self.assertIsNone(t_stop)
        self.assertTrue(d.heartbeat_ok)

    def test_dead_tag_at_edge_walking_in_fails_safe(self):
        """A tag that dies at the edge (nobody hears it) while its wearer walks in at 0.9 m/s:
        the edge rule ends after LOST_EDGE_GRACE and the reachable bound stops the machine before
        that bound enters SLOW_FACTOR * S_p."""
        edge = RADIO["uwb_twr.max_range"].value
        r0 = edge - 0.5 * P.LOST_EDGE_MARGIN
        t_stop, d = self._lost_at(r0, -0.9, alive=False, until=30.0)
        self.assertIsNotNone(t_stop)
        self.assertTrue(any("reachable bound" in s for s in d.reasons), d.reasons)
        c = SafetyController(tractor(), P)
        v = c.spec.v_cruise
        sp = c.protective_distance(v)[0]
        r_lb = r0 - (v + healthy_envelope(P).v_h) * (t_stop - 4 * DT)
        self.assertGreaterEqual(r_lb, P.SLOW_FACTOR * sp - 0.5)  # stopped in time
        # the same with no network data at all (net_heard=None): grace only
        c = SafetyController(tractor(), P)
        for k in range(5):
            c.decide(k * DT, [trk(r0, k * DT, rdot=-0.9, vid="tractor-1")], {}, v)
        t, stop = 4 * DT, None
        while t < 30.0 and stop is None:
            t += DT
            if c.decide(t, [trk(r0, t, rdot=-0.9, last=4 * DT, vid="tractor-1")], {}, v).cmd == "STOP":
                stop = t
        self.assertIsNotNone(stop)
        self.assertLess(abs(stop - t_stop), 1e-9)

    def test_lost_at_edge_walking_in_still_stops(self):
        edge = RADIO["uwb_twr.max_range"].value
        t_stop, d = self._lost_at(edge - 0.5 * P.LOST_EDGE_MARGIN, -1.3)   # walking in
        self.assertIsNotNone(t_stop)
        self.assertTrue(any("reachable bound" in s for s in d.reasons), d.reasons)

    def test_lost_inside_edge_still_stops(self):
        edge = RADIO["uwb_twr.max_range"].value
        t_stop, d = self._lost_at(edge - 2.0 * P.LOST_EDGE_MARGIN, 0.0)
        self.assertIsNotNone(t_stop)

    def test_tag_walking_out_of_coverage_is_not_a_stop(self):
        c = SafetyController(tractor(), P)
        r0 = RADIO["uwb_twr.max_range"].value - 0.5
        for k in range(5):
            c.decide(k * DT, [trk(r0 + k * DT, k * DT, rdot=1.0, vid="tractor-1")], {}, 0.0)
        t, d = 4 * DT, None
        while t < 6.0:
            t += DT
            d = c.decide(t, [trk(r0 + 0.2, t, rdot=1.0, last=4 * DT, vid="tractor-1")], {}, 0.0)
        self.assertEqual(d.cmd, "GO")
        self.assertTrue(any("out of radio coverage" in s for s in d.reasons), d.reasons)

    def test_roster_never_heard_ble_stops_uwb_not(self):
        """phys-F1 regression: a worker checked into the zone whose arm tag was never heard.
        BLE RSSI with the body in between is only guaranteed within < 1 m -> STOP; UWB hears it
        out to max_range -> no stop."""
        self.assertLess(guaranteed_detect_range("ble_rssi", P), 2.0)
        self.assertEqual(guaranteed_detect_range("uwb_twr", P), RADIO["uwb_twr.max_range"].value)
        for tech, want in (("ble_rssi", "STOP"), ("uwb_twr", "GO")):
            c = SafetyController(tractor(), P, tech=tech)
            t, d = 0.0, None
            while t < 3.0:
                d = c.decide(t, [], {}, c.spec.v_cruise, roster=["arm-07"])
                t += DT
            self.assertEqual(d.cmd, want, (tech, d.reasons))
            if want == "STOP":
                self.assertTrue(any("never heard" in s for s in d.reasons))
                # checked out of the zone -> may resume (after the hysteresis)
                while t < 8.0:
                    d = c.decide(t, [], {}, 0.0, roster=[])
                    t += DT
                self.assertEqual(d.cmd, "GO")

    def test_removed_band_stops(self):
        """phys-F7 regression: band taken off -> the tag no longer marks the worker -> hold."""
        c = SafetyController(tractor(), P)
        removed = HumanEnvelope(v_h=1.6, a_h=2.0, t_react_h=1.0, q_scale=1.0, extra_margin=0.5,
                                can_self_evade=True, k_total=1.2, tag_on_body=False)
        d = c.decide(0.0, [trk(30.0, 0.0, vid="tractor-1")], {"arm-01": removed},
                     c.spec.v_cruise, roster=["arm-01"])
        self.assertEqual(d.cmd, "STOP")
        self.assertFalse(d.heartbeat_ok)
        self.assertTrue(any("armband removed" in s for s in d.reasons))
        # not on the roster (left the zone) -> ignored
        c2 = SafetyController(tractor(), P)
        d2 = c2.decide(0.0, [], {"arm-01": removed}, c2.spec.v_cruise, roster=[])
        self.assertEqual(d2.cmd, "GO")

    def test_nlos_margin_covers_radio_bias(self):
        """phys-F5 regression: Z_NLOS >= the worst body-block bias of the radio model."""
        self.assertGreaterEqual(P.Z_NLOS_MARGIN_BY_TECH["uwb_twr"],
                                RADIO["uwb_twr.nlos_bias_max"].value)
        self.assertGreaterEqual(P.Z_NLOS_MARGIN_BY_TECH["wifi_ftm"],
                                RADIO["wifi_ftm.nlos_bias_max"].value)

    def test_go_heartbeat_watchdog(self):
        hb = GoHeartbeat(0.4)
        self.assertEqual(hb.command(0.0), "STOP")            # default state is stop
        hb.receive(1.0, "GO")
        self.assertEqual(hb.command(1.3), "GO")
        self.assertEqual(hb.command(1.45), "STOP")           # lost GO > go_timeout
        hb.receive(1.5, "SLOW")
        self.assertEqual(hb.command(1.6), "SLOW")
        hb.receive(1.7, "STOP")
        self.assertEqual(hb.command(1.75), "STOP")


class TestHysteresis(unittest.TestCase):
    def test_resume_only_after_clear_for_2s(self):
        c = SafetyController(robot(), P)
        sp_sl = c.protective_distance(c.spec.v_slow, None, 0.01)[0]
        sp_now = c.protective_distance(0.5, None, 0.01)[0]
        t = 0.0
        d = c.decide(t, [trk(0.8 * sp_now, t)], {}, 0.5)
        self.assertEqual(d.cmd, "STOP")
        # worker steps back to just outside S_p but inside S_p + 1 m: stays STOP for 3 s
        r_mid = sp_sl + 0.5 * P.HYST_DIST
        fresh = SafetyController(robot(), P).decide(0.0, [trk(r_mid, 0.0)], {}, 0.0)
        self.assertNotEqual(fresh.cmd, "STOP")                # without history: would move
        for _ in range(60):
            t += DT
            d = c.decide(t, [trk(r_mid, t)], {}, 0.0)
            self.assertEqual(d.cmd, "STOP")
        self.assertTrue(any("hysteresis" in s for s in d.reasons))
        # now clear by more than 1 m: must hold 2 s, then resume
        r_far = sp_sl + P.HYST_DIST + 0.5
        t_clear = t + DT
        resumed_at = None
        for _ in range(80):
            t += DT
            d = c.decide(t, [trk(r_far, t)], {}, 0.0)
            if d.cmd != "STOP":
                resumed_at = t
                break
        self.assertIsNotNone(resumed_at)
        self.assertAlmostEqual(resumed_at - t_clear, P.HYST_TIME, delta=DT + 1e-9)

    def test_clear_timer_resets_on_reentry(self):
        c = SafetyController(robot(), P)
        sp_sl = c.protective_distance(c.spec.v_slow, None, 0.01)[0]
        t = 0.0
        c.decide(t, [trk(1.0, t)], {}, 0.5)
        r_far, r_mid = sp_sl + 2.0, sp_sl + 0.5
        seq = [r_far] * 30 + [r_mid] + [r_far] * 30          # 1.5 s clear, dip, 1.5 s clear
        for r in seq:
            t += DT
            d = c.decide(t, [trk(r, t)], {}, 0.0)
            self.assertEqual(d.cmd, "STOP")

    def test_failsafe_latches_until_fresh_and_clear(self):
        c = SafetyController(robot(), P)
        t = 0.0
        c.decide(t, [trk(10.0, t)], {}, 0.5)
        for _ in range(20):                                   # 1 s without fresh data
            t += DT
            d = c.decide(t, [trk(10.0, t, last=0.0)], {}, 0.5)
        self.assertEqual(d.cmd, "STOP")
        t += DT
        d = c.decide(t, [trk(10.0, t)], {}, 0.0)              # data back: still latched
        self.assertEqual(d.cmd, "STOP")
        self.assertTrue(d.heartbeat_ok)
        for _ in range(45):
            t += DT
            d = c.decide(t, [trk(10.0, t)], {}, 0.0)
        self.assertEqual(d.cmd, "GO")


class TestHealth(unittest.TestCase):
    def test_cannot_self_evade_stops(self):
        c = SafetyController(robot(), P)
        sp = c.protective_distance(0.5, None, 0.01)[0]
        r = 1.2 * sp
        d_ok = SafetyController(robot(), P).decide(0.0, [trk(r, 0.0)], {"arm-01": env()}, 0.5)
        self.assertEqual(d_ok.cmd, "SLOW")
        d_fall = SafetyController(robot(), P).decide(
            0.0, [trk(r, 0.0)], {"arm-01": env(evade=False, k=1.3)}, 0.5)
        self.assertEqual(d_fall.cmd, "STOP")
        self.assertTrue(any("self-evade" in s for s in d_fall.reasons))
        # a stopped vehicle does not resume next to a fallen worker, even after a long wait
        c2 = SafetyController(robot(), P)
        t = 0.0
        for _ in range(100):
            d = c2.decide(t, [trk(r, t)], {"arm-01": env(evade=False)}, 0.0)
            t += DT
        self.assertEqual(d.cmd, "STOP")

    def test_worse_envelope_never_smaller_Sp(self):
        grid = [env(v_h=vh, a_h=ah, extra=ex, evade=ev)
                for vh, ah, ex, ev in itertools.product((1.6, 2.0, 3.0), (2.0, 4.0),
                                                       (0.0, 0.5, 1.7), (True, False))]

        def worse_or_equal(b, a):
            return (b.v_h >= a.v_h and b.a_h >= a.a_h and b.extra_margin >= a.extra_margin
                    and (not b.can_self_evade or a.can_self_evade))

        for spec_fn, vid in ((robot, "robot-01"), (tractor, "tractor-1")):
            c = SafetyController(spec_fn(), P)
            for a, b in itertools.product(grid, grid):
                if not worse_or_equal(b, a):
                    continue
                for v in (0.0, c.spec.v_slow, c.spec.v_cruise):
                    for var_r in (0.0, 0.01, 0.25):
                        self.assertGreaterEqual(c.protective_distance(v, b, var_r)[0] + 1e-12,
                                                c.protective_distance(v, a, var_r)[0])
            sp0 = c.protective_distance(c.spec.v_cruise, grid[0], 0.01)[0]
            for r in (0.5 * sp0, 0.95 * sp0, 1.2 * sp0, 1.6 * sp0, 2.5 * sp0, 4 * sp0):
                for rel in (None, (r, 0.0)):
                    sev = {}
                    for i, e in enumerate(grid):
                        d = SafetyController(spec_fn(), P).decide(
                            0.0, [trk(r, 0.0, vid=vid, rdot=-0.3, rel_xy=rel)],
                            {"arm-01": e}, c.spec.v_cruise)
                        sev[i] = SEV[d.cmd]
                    for i, j in itertools.product(range(len(grid)), repeat=2):
                        if worse_or_equal(grid[j], grid[i]):
                            self.assertGreaterEqual(sev[j], sev[i], (r, grid[i], grid[j]))

    def test_default_envelope_is_healthy(self):
        e = healthy_envelope(P)
        self.assertEqual(e.v_h, P.V_H_WALK)
        self.assertTrue(e.can_self_evade)
        self.assertEqual(e.extra_margin, 0.0)


class TestGeometryAndLoad(unittest.TestCase):
    def test_2d_overlap_ahead_not_behind(self):
        c = SafetyController(tractor(), P)
        v = c.spec.v_cruise
        ahead = trk(6.0, 0.0, vid="tractor-1", rel_xy=(1.75 + 6.0, 0.0), rel_cov=(0.01, 0, 0.01))
        behind = trk(25.0, 0.0, vid="tractor-1", rel_xy=(-1.75 - 25.0, 0.0))
        side_far = trk(30.0, 0.0, vid="tractor-1", rel_xy=(5.0, 29.0))
        self.assertTrue(c.overlap_2d(ahead, healthy_envelope(P), v)[0])
        self.assertFalse(c.overlap_2d(behind, healthy_envelope(P), v)[0])
        self.assertFalse(c.overlap_2d(side_far, healthy_envelope(P), v)[0])
        d = c.decide(0.0, [ahead], {}, v)
        self.assertEqual(d.cmd, "STOP")
        self.assertTrue(any("2D" in s for s in d.reasons))

    def test_2d_follows_planned_path_with_pose(self):
        spec = vehicle_spec_for("tractor", "tractor-1", [(0, 0), (20, 0), (20, 40)])
        c = SafetyController(spec, P)
        tr = trk(9.0, 0.0, vid="tractor-1", rel_xy=(3.0, 8.5), rel_cov=(0.01, 0, 0.01))
        e = healthy_envelope(P)
        # pose near the corner: the planned path turns left into the worker
        hit_turn = c.overlap_2d(tr, e, spec.v_cruise, pose=(18.0, 0.0, 0.0))[0]
        hit_straight = c.overlap_2d(tr, e, spec.v_cruise, pose=None)[0]
        self.assertTrue(hit_turn)
        self.assertFalse(hit_straight)

    def test_load_swing_grows_C(self):
        plain = SafetyController(tractor(), P)
        loaded = SafetyController(tractor(pendulum_L=2.5, pendulum_x=1.75), P)
        self.assertAlmostEqual(loaded.swing, pr.pendulum_reach(2.5, loaded.a,
                                                               v=loaded.spec.v_cruise,
                                                               theta0=loaded.swing_theta0))
        self.assertGreater(loaded.swing, 1.0)
        self.assertGreaterEqual(loaded.body_reach, plain.body_reach)
        self.assertAlmostEqual(loaded.C_static, plain.C_static + loaded.swing
                               + (loaded.body_reach - plain.body_reach))
        v = plain.spec.v_cruise
        self.assertGreater(loaded.protective_distance(v)[0], plain.protective_distance(v)[0])

    def test_turn_adds_rotation_sweep(self):
        """phys-F6 regression: on a path that turns within the stop, S_m grows by the chord the
        farthest hazard point travels when the heading changes."""
        spec = vehicle_spec_for("tractor", "tractor-1", pr.fillet_path(
            [(0.0, 0.0), (20.0, 0.0), (20.0, 30.0)], P.TRACTOR_TURN_RADIUS, P.TURN_STEP_DEG))
        c = SafetyController(spec, P)
        straight = SafetyController(tractor(), P)
        v = spec.v_cruise
        _, p_far = c.protective_distance(v, pose=(2.0, 0.0, 0.0))          # turn far ahead
        _, p_turn = c.protective_distance(v, pose=(14.0, 0.0, 0.0))        # turn inside S_m
        _, p_str = straight.protective_distance(v)
        self.assertEqual(p_far["S_rot"], 0.0)
        self.assertEqual(p_str["S_rot"], 0.0)
        self.assertGreater(p_turn["S_rot"], 0.3)
        self.assertLessEqual(p_turn["S_rot"], 2.0 * c._R_fp + 1e-9)
        self.assertGreater(c.protective_distance(v)[1]["S_rot"], 0.0)   # pose unknown: worst

    def test_swing_settle_hold_after_slow_down(self):
        """phys-F8 regression: after a slow-down the loaded tractor does not speed up again
        before the modelled swing has decayed (no SLOW / GO / STOP pumping)."""
        spec = tractor(pendulum_L=2.5, pendulum_x=1.75)
        c = SafetyController(spec, P)
        v = spec.v_cruise
        sp = c.protective_distance(v, None, 0.01)[0]
        d = c.decide(0.0, [trk(1.2 * sp, 0.0, vid="tractor-1")], {}, v)
        self.assertEqual(d.cmd, "SLOW")
        left = c.swing_settle_left(0.0)
        self.assertGreater(left, 1.0)
        t, held = 0.0, False
        while t < left + P.HYST_TIME_SLOW + 1.0:
            t += DT
            d = c.decide(t, [trk(5 * sp, t, vid="tractor-1")], {}, spec.v_slow)
            if t < left - DT:
                self.assertEqual(d.cmd, "SLOW", t)
                held = held or any("still swinging" in s for s in d.reasons)
        self.assertTrue(held)
        self.assertEqual(d.cmd, "GO")
        # no load -> no hold
        c0 = SafetyController(tractor(), P)
        c0.decide(0.0, [trk(1.2 * sp, 0.0, vid="tractor-1")], {}, v)
        self.assertEqual(c0.swing_settle_left(0.0), 0.0)

    def test_swing_bound_holds_for_held_sequences(self):
        """The undamped / damped pendulum under SLOW -> (hold) -> GO -> STOP and
        STOP -> (hold) -> GO -> STOP at any phase stays inside the swing in C."""
        spec = tractor(pendulum_L=2.5, pendulum_x=1.75)
        c = SafetyController(spec, P)
        L, a, vc, vs = spec.pendulum_L, c.a, spec.v_cruise, spec.v_slow
        aa, cd, g = P["world.a_accel"], P["world.pendulum_damping"], P.G
        bound = math.asin(min(1.0, c.swing / L))

        def worst(profile, T, dt=2e-3):
            th = om = best = t = 0.0
            vel, k, tgt = profile[0][1], 0, profile[0][1]
            while t < T:
                while k + 1 < len(profile) and profile[k + 1][0] <= t:
                    k += 1
                    tgt = profile[k][1]
                an = (min(aa, (tgt - vel) / dt) if vel < tgt
                      else (-min(a, (vel - tgt) / dt) if vel > tgt else 0.0))
                vel += an * dt
                om += (-(g / L) * math.sin(th) - (an / L) * math.cos(th) - cd * om) * dt
                th += om * dt
                t += dt
                best = max(best, th)
            return best

        for dv0, v_after in ((vc - vs, vs), (vc, 0.0)):
            cc = SafetyController(spec, P)
            cc._note_decel(1.0, dv0)
            tg = 1.0 + cc.swing_settle_left(1.0)
            for t2 in (0.5, 1.3, 2.1, 3.0, 4.2):
                th = worst([(0.0, vc), (1.0, v_after), (tg, vc), (tg + t2, 0.0)], tg + t2 + 5.0)
                self.assertLessEqual(th, bound, (dv0, t2, math.degrees(th)))

    def test_best_brake_policy(self):
        spec = tractor(pendulum_L=2.5, pendulum_x=1.75, a_brake=6.0)
        c = SafetyController(spec, P, brake_policy="best")
        self.assertLessEqual(c.a, c.a_eff)
        self.assertAlmostEqual(c.a_eff, min(6.0, P.TRACTOR_MU * P.G))
        fx = spec.length / 2
        t_best = pr.total_forward_reach(c.a, spec.v_cruise, 2.5, c.T_r, 1.75, fx)
        t_hard = pr.total_forward_reach(c.a_eff, spec.v_cruise, 2.5, c.T_r, 1.75, fx)
        self.assertLessEqual(t_best, t_hard + 1e-9)


if __name__ == "__main__":
    unittest.main()
