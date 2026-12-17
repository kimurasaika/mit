"""The construction work must not change the farm exports: re-export four farm keys (one per
kind: plain crossing, anchored map, pendulum load, cooling robot; PROXSIM_GOLDEN_FULL=1: every
non-jos3 farm key) and compare the bytes with the committed proximity-3d/data files.

The export runs in a child process with PYTHONHASHSEED=0: MapBuilder starts workers first heard in
the same tick in Python set order (`tracking.py`, `for wid in {m.tag_id ...}`, older than this
test), so the ORDER of `meta.map_nodes` in three_tractors_map_anchored follows the hash seed (the
numbers do not). Seed 0 reproduces the committed files."""
import os
import shutil
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

from proxsim import export3d as E

HERE = Path(__file__).resolve().parents[1]
DATA = HERE.parent / "proximity-3d" / "data"
KEYS = ["crossing", "three_tractors_map_anchored", "pendulum_load", "cooling_robot_approach"]
# PROXSIM_GOLDEN_FULL=1: every non-jos3 farm key (about a minute more; run it before a release,
# and after any change to safety.py, radio.py, tracking.py or sim.py)
FULL = os.environ.get("PROXSIM_GOLDEN_FULL") == "1"


def _farm_keys() -> list:
    if not FULL:
        return KEYS
    return [s["key"] for s in E.RUN_KEYS
            if s["group"] not in ("construction", "jos3") and s.get("index", True) is not False]


class TestGoldenFarm(unittest.TestCase):
    def test_farm_files_byte_identical(self):
        keys = _farm_keys()
        if not all((DATA / f"{k}.js").exists() for k in keys + ["params"]):
            self.skipTest("committed farm data not present")
        tmp = Path(tempfile.mkdtemp(prefix="px_golden_"))
        try:
            # params.js is kept by --only (it gains the new constants only with --all / --params);
            # every committed file is copied so the merged index.js can be compared too
            for f in DATA.glob("*.js"):
                shutil.copyfile(f, tmp / f.name)
            env = dict(os.environ, PYTHONHASHSEED="0", PYTHONDONTWRITEBYTECODE="1")
            res = subprocess.run([sys.executable, "-B", "-m", "proxsim.export3d", "--only",
                                  ",".join(keys), "--out", str(tmp), "--no-check"],
                                 cwd=str(HERE), env=env, capture_output=True, text=True,
                                 timeout=600)
            self.assertEqual(res.returncode, 0, res.stdout[-2000:] + res.stderr[-2000:])
            for name in [f"{k}.js" for k in keys] + ["params.js", "index.js"]:
                self.assertEqual((tmp / name).read_bytes(), (DATA / name).read_bytes(), name)
        finally:
            shutil.rmtree(tmp, ignore_errors=True)

    def test_construction_not_in_index(self):
        # index.js stays the farm index (byte-identical); the app lists construction_site from
        # its own meta (proximity-3d main.js, runs outside the index)
        no_index = [s["key"] for s in E.RUN_KEYS if s.get("index") is False]
        self.assertEqual(no_index, ["construction_site"])
        if (DATA / "index.js").exists():
            self.assertNotIn("construction_site", [e["key"] for e in E.read_index(DATA)])

    def test_farm_options_off(self):
        for spec in E.RUN_KEYS:
            if spec["group"] != "construction":
                self.assertNotIn("options", spec, spec["key"])
        self.assertEqual(len(E.COLS["v"]), 13)


if __name__ == "__main__":
    unittest.main()
