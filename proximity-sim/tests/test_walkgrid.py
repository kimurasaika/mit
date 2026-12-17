"""Walk grid of the construction site (proxsim/walkgrid.py): blocked shapes, A* + string pulling, and
the invariant that every planned path passes site_construction.walk_problems()."""
import math
import unittest

import numpy as np

from proxsim import site_construction as SCN
from proxsim.types import WorkerSpec
from proxsim.walkgrid import WalkGrid, default_grid, path_length


def _spec(pts):
    return WorkerSpec("t", [(float(i), float(p[0]), float(p[1])) for i, p in enumerate(pts)])


class TestWalkGrid(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.g = default_grid()

    def test_blocked_shapes(self):
        g = self.g
        self.assertFalse(g.blocked((44.0, 3.0)))            # laydown pick point
        self.assertTrue(g.blocked((55.0, 9.0)))             # pit
        self.assertTrue(g.blocked((79.0, 8.0)))             # spoil heap
        self.assertTrue(g.blocked((30.0, 21.0)))            # south road, off the zebra
        self.assertFalse(g.blocked((43.0, 21.0)))           # zebra crossing
        self.assertTrue(g.blocked((117.0, 40.0)))           # east road
        self.assertTrue(g.blocked((80.0, 66.0)))            # north road
        self.assertTrue(g.blocked((88.0 + 0.95, 42.0)))     # beside an RC column (square pad)
        self.assertFalse(g.blocked((92.0, 45.5)))           # building aisle
        self.assertTrue(g.blocked((60.0, 0.2)))             # at the hoarding (pad)
        self.assertTrue(g.blocked((16.0, 55.0)))            # barracks
        self.assertFalse(g.blocked((16.0, 60.0)))           # camp walkway: walkable
        self.assertTrue(g.in_camp((16.0, 60.0)))

    def test_paths_pass_walk_problems(self):
        g = self.g
        rng = np.random.default_rng(7)
        for _ in range(150):
            a, b = g.random_target(rng), g.random_target(rng)
            pts = g.path(a, b)
            self.assertEqual(pts[0], a)
            self.assertEqual(pts[-1], b)
            self.assertEqual(SCN.walk_problems(_spec(pts)), [], (a, b, pts))
            self.assertGreaterEqual(g.dist(a, b) + 1e-9, math.hypot(b[0] - a[0], b[1] - a[1]))

    def test_story_paths(self):
        g = self.g
        for a, b in [((44.0, 3.0), (42.0, 32.0)), ((27.17, 3.76), (50.59, 3.01)),
                     ((40.68, 2.85), (50.35, 1.23)), ((24.0, 44.0), (100.0, 45.5))]:
            pts = g.path(a, b)
            self.assertEqual(SCN.walk_problems(_spec(pts)), [])
            self.assertAlmostEqual(g.dist(a, b), path_length(pts), places=9)

    def test_road_crossed_on_the_zebra(self):
        pts = self.g.path((44.0, 3.0), (42.0, 32.0))
        zebra = (40.0, 18.0, 46.0, 24.0)
        for (xa, ya), (xb, yb) in zip(pts, pts[1:]):
            for f in np.linspace(0.0, 1.0, 50):
                x, y = xa + f * (xb - xa), ya + f * (yb - ya)
                if 18.0 <= y <= 24.0:
                    self.assertTrue(zebra[0] <= x <= zebra[2], (x, y))

    def test_targets_and_nearest_free(self):
        g = self.g
        rng = np.random.default_rng(3)
        for _ in range(300):
            p = g.random_target(rng)
            self.assertFalse(g.blocked(p))
            self.assertFalse(g.in_camp(p))
        r = (34.0, 30.0, 44.0, 38.0)
        for _ in range(50):
            p = g.random_target(rng, r)
            self.assertTrue(r[0] <= p[0] <= r[2] and r[1] <= p[1] <= r[3])
        q = g.nearest_free((55.0, 9.0))
        self.assertFalse(g.blocked(q))
        self.assertEqual(g.nearest_free((44.0, 3.0)), (44.0, 3.0))

    def test_keep_out(self):
        g = WalkGrid(keep_out=[(62.0, 2.0, 74.0, 18.0)])
        self.assertTrue(g.blocked((66.0, 9.0)))
        self.assertFalse(self.g.blocked((66.0, 9.0)))
        pts = g.path((60.0, 1.0), (80.0, 1.0))
        self.assertTrue(all(not (61.6 <= x <= 74.4 and 1.6 <= y <= 18.4) for x, y in pts))


if __name__ == "__main__":
    unittest.main()
