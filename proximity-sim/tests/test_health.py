"""Tests for proxsim.health and proxsim.params_health (stdlib unittest)."""
import dataclasses
import itertools
import os
import sys
import unittest

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from proxsim.health import (can_evade_in_time, envelope, healthy_envelope,  # noqa: E402
                            severities, sp_reference)
from proxsim.params_health import H, HEALTH_TABLE, TAGS, health_table_md  # noqa: E402
from proxsim.types import HealthState  # noqa: E402

COMPONENTS = ("v_h", "a_h", "t_react_h", "q_scale", "extra_margin", "k_total")
EPS = 1e-9


def healthy_state(**kw) -> HealthState:
    base = dict(t=0.0, risk="ok", psi=0.5, core=37.0, core_var=0.01, hr=80.0, hr_ok=True,
                act_lvl="light", state="working", fall=False, alertness=None, stale_s=0.0)
    base.update(kw)
    return HealthState(**base)


# Ordered field values, best -> worst. A step to the right is a WORSE state.
ORDERED = {
    "risk": ["ok", "caution", "warning", "danger"],
    "psi": [0.0, 2.0, 3.0, 4.5, 5.0, 7.0, 8.0, 9.0, 9.5, 10.0],
    "core": [36.8, 37.5, 38.0, 38.3, 38.5, 39.0, 39.5, 40.0, 40.4, 40.6],
    "core_var": [0.0, 0.005, 0.01, 0.04, 0.09],
    "hr": [70.0, 120.0, 140.0, 160.0, 175.0, 185.0, 200.0],
    "act_lvl": ["rest", "light", "moderate", "heavy"],
    "state": ["working", "worn", "removed"],
    "fall": [False, True],
    "alertness": [1.0, 0.8, 0.6, 0.4, 0.2, 0.1, 0.0],
    "stale_s": [0.0, 30.0, 60.0, 61.0, 600.0],
}
# Extra base values that are not ordered (unknown / not measured / not trusted).
UNORDERED_EXTRA = {"psi": [None], "core": [None], "core_var": [None], "hr": [None],
                   "act_lvl": [None], "state": ["resting"], "alertness": [None]}


def no_smaller(worse, better) -> list:
    """List of components where `worse` gives a smaller envelope than `better`."""
    bad = [c for c in COMPONENTS if getattr(worse, c) < getattr(better, c) - EPS]
    if worse.can_self_evade and not better.can_self_evade:
        bad.append("can_self_evade")
    return bad


class TestHealthyBaseline(unittest.TestCase):
    def test_baseline_values(self):
        e = envelope(healthy_state())
        self.assertAlmostEqual(e.v_h, 1.6)
        self.assertAlmostEqual(e.extra_margin, 0.0)
        self.assertAlmostEqual(e.q_scale, 1.0)
        self.assertTrue(e.can_self_evade)
        self.assertAlmostEqual(e.k_total, 1.0)
        self.assertAlmostEqual(e.a_h, H["A_H_BASE"])
        self.assertAlmostEqual(e.t_react_h, H["T_REACT_BASE"])
        self.assertEqual(e.reasons, ["healthy baseline"])

    def test_matches_healthy_envelope(self):
        a, b = envelope(healthy_state()), healthy_envelope()
        for c in COMPONENTS:
            self.assertAlmostEqual(getattr(a, c), getattr(b, c))

    def test_sp_reference_by_hand(self):
        # v 3.33, a 2.5, T_r 0.5, C 1.0, Z 0.8, v_h 1.6, margin 0
        v, a, tr = 3.33, 2.5, 0.5
        hand = v * tr + v * v / (2 * a) + 1.6 * (tr + v / a) + 1.0 + 0.8
        self.assertAlmostEqual(sp_reference(healthy_envelope()), hand, places=9)
        self.assertAlmostEqual(hand, 8.61398, places=4)

    def test_default_healthstate_is_not_healthy(self):
        e = envelope(HealthState(t=0.0))   # risk 'unknown' by default
        self.assertGreater(e.k_total, 1.0)
        self.assertTrue(any("unknown" in r for r in e.reasons))

    def test_params_override(self):
        e = envelope(healthy_state(), {"V_H_BASE": 2.0})
        self.assertAlmostEqual(e.v_h, 2.0)
        self.assertAlmostEqual(e.k_total, 1.0)   # healthy reference uses the same P


class TestMonotone(unittest.TestCase):
    """A WORSE state never gives a smaller envelope (component-wise)."""

    def _sample_states(self, n, seed=7):
        rng = np.random.default_rng(seed)
        pools = {k: list(v) + UNORDERED_EXTRA.get(k, []) for k, v in ORDERED.items()}
        out = []
        for _ in range(n):
            kw = {k: pools[k][int(rng.integers(len(pools[k])))] for k in pools}
            kw["hr_ok"] = bool(rng.integers(2))
            out.append(kw)
        return out

    def test_grid_one_step_worse(self):
        fails = []
        for kw in self._sample_states(2500):
            base = HealthState(t=0.0, **kw)
            e0 = envelope(base)
            for field, order in ORDERED.items():
                cur = kw[field]
                if cur not in order or order.index(cur) == len(order) - 1:
                    continue
                worse = dataclasses.replace(base, **{field: order[order.index(cur) + 1]})
                bad = no_smaller(envelope(worse), e0)
                if bad:
                    fails.append((field, cur, bad, kw))
        self.assertEqual(fails[:3], [], f"{len(fails)} monotonicity failures")

    def test_full_grid_heat_alert_fall(self):
        # exhaustive on the main drivers, other fields fixed
        keys = ("risk", "psi", "core", "alertness", "fall", "stale_s")
        envs = {}
        for combo in itertools.product(*(ORDERED[k] for k in keys)):
            kw = dict(zip(keys, combo))
            envs[combo] = envelope(healthy_state(**kw))
        fails = 0
        for combo, e in envs.items():
            for i, k in enumerate(keys):
                order = ORDERED[k]
                j = order.index(combo[i])
                if j + 1 < len(order):
                    nxt = combo[:i] + (order[j + 1],) + combo[i + 1:]
                    fails += bool(no_smaller(envs[nxt], e))
        self.assertEqual(fails, 0)

    def test_unknown_risk_not_better_than_known_low(self):
        for kw in self._sample_states(400, seed=11):
            for r in ("ok", "caution", "warning"):
                kw2 = dict(kw, risk=r)
                a = envelope(HealthState(t=0.0, **kw2))
                b = envelope(HealthState(t=0.0, **dict(kw2, risk="unknown")))
                self.assertEqual(no_smaller(b, a), [])

    def test_resting_equals_working(self):
        a = envelope(healthy_state(state="working"))
        b = envelope(healthy_state(state="resting"))
        for c in COMPONENTS:
            self.assertAlmostEqual(getattr(a, c), getattr(b, c))

    def test_worst_state_is_bounded(self):
        e = envelope(healthy_state(risk="danger", psi=10.0, core=41.0, core_var=0.09, hr=200.0,
                                   act_lvl="heavy", state="removed", fall=True, alertness=0.0,
                                   stale_s=1e9))
        self.assertLessEqual(e.v_h, H["V_H_IMPAIRED_MAX"] + EPS)
        self.assertLessEqual(e.a_h, H["A_H_DART_MAX"] + EPS)
        self.assertFalse(e.can_self_evade)
        self.assertTrue(np.isfinite(e.t_react_h) and np.isfinite(e.k_total))


class TestConditions(unittest.TestCase):
    def test_fallen_cannot_self_evade(self):
        e = envelope(healthy_state(fall=True))
        self.assertFalse(e.can_self_evade)
        self.assertGreaterEqual(e.extra_margin, H["FALL_REACH"] - EPS)
        self.assertGreaterEqual(e.t_react_h, H["T_REACT_UNRESPONSIVE"])
        self.assertGreaterEqual(e.v_h, 1.6 - EPS)      # not lowered (monotone rule)
        self.assertGreater(e.k_total, 1.0)
        self.assertFalse(can_evade_in_time(e, ttc=100.0))

    def test_fall_reach_counted_once(self):
        a = envelope(healthy_state(fall=True))
        b = envelope(healthy_state(fall=True, risk="danger", psi=10.0, core=40.0))
        self.assertAlmostEqual(a.extra_margin, H["FALL_REACH"])
        self.assertAlmostEqual(b.extra_margin, H["FALL_REACH"])   # max, not sum
        self.assertAlmostEqual(envelope(healthy_state(fall=True), height=1.5).extra_margin, 1.5)

    def test_stale_is_conservative(self):
        h0 = envelope(healthy_state(stale_s=59.0))
        h1 = envelope(healthy_state(stale_s=61.0))
        self.assertAlmostEqual(h0.k_total, 1.0)
        self.assertGreater(h1.k_total, 1.05)
        self.assertGreater(h1.v_h, 1.6)
        self.assertTrue(any("stale" in r for r in h1.reasons))

    def test_removed_band_is_conservative(self):
        e = envelope(healthy_state(state="removed", psi=None, hr=None))
        self.assertGreater(e.k_total, 1.05)
        self.assertTrue(any("removed" in r for r in e.reasons))

    def test_danger_heat_grows_radius(self):
        # scenario crossing_heat: danger, psi 8, core 39.2
        e = envelope(healthy_state(risk="danger", psi=8.0, core=39.2, core_var=0.008, hr=160.0,
                                   act_lvl="moderate"))
        self.assertGreater(e.v_h, 2.4)
        self.assertGreater(e.k_total, 1.2)
        self.assertGreater(e.q_scale, 2.0)
        self.assertTrue(e.can_self_evade)

    def test_heat_stroke_core_unresponsive(self):
        e = envelope(healthy_state(core=40.6))
        self.assertFalse(e.can_self_evade)

    def test_low_alertness_slows_reaction(self):
        a = envelope(healthy_state(alertness=0.9))
        b = envelope(healthy_state(alertness=0.3))
        self.assertAlmostEqual(a.t_react_h, H["T_REACT_BASE"])
        self.assertGreater(b.t_react_h, a.t_react_h + 0.5)
        self.assertTrue(b.can_self_evade)
        self.assertFalse(envelope(healthy_state(alertness=0.05)).can_self_evade)

    def test_untrusted_hr_ignored(self):
        a = envelope(healthy_state(hr=190.0, hr_ok=False))
        self.assertAlmostEqual(a.k_total, 1.0)
        self.assertGreater(envelope(healthy_state(hr=190.0, hr_ok=True)).k_total, 1.0)

    def test_evade_in_time(self):
        e = envelope(healthy_state())
        self.assertTrue(can_evade_in_time(e, ttc=5.0, clear_m=1.0))
        self.assertFalse(can_evade_in_time(e, ttc=1.0, clear_m=1.0))

    def test_severities_keys(self):
        s = severities(healthy_state())
        for k in ("s_heat", "s_alert", "unknown", "unresponsive"):
            self.assertIn(k, s)


class TestTable(unittest.TestCase):
    def test_rows_tagged_and_sourced(self):
        keys = set()
        for r in HEALTH_TABLE:
            for f in ("key", "condition", "effect", "value", "unit", "tag", "source"):
                self.assertIn(f, r)
            self.assertIn(r["tag"], TAGS)
            self.assertTrue(r["source"].strip())
            self.assertNotIn(r["key"], keys)
            keys.add(r["key"])

    def test_anchor_tables_monotone(self):
        for k in ("PSI_ANCHORS", "CORE_ANCHORS", "HR_ANCHORS"):
            xs, ys = H[k]
            self.assertEqual(len(xs), len(ys))
            self.assertTrue(all(b > a for a, b in zip(xs, xs[1:])))
            self.assertTrue(all(b >= a for a, b in zip(ys, ys[1:])))
        sev = [v for _, v in H["RISK_SEVERITY"]]
        self.assertEqual(sev, sorted(sev))

    def test_markdown(self):
        md = health_table_md()
        self.assertIn("V_H_BASE", md)
        self.assertEqual(md.count("\n") + 1, len(HEALTH_TABLE) + 2)


if __name__ == "__main__":
    unittest.main()
