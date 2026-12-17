"""export_working.py - the establishing-shot run for the presentation: three tractors working
their own lanes while four workers tend the crop between them, one of whom walks toward
tractor-1's lane. Only that machine slows; the other two keep GO.

Every motion and decision comes from the real simulator (proxsim.sim.run on a Scenario built here,
exported with proxsim.export3d.run_export, the same path as the sandbox server). Nothing in
proximity-sim is edited. The layout is a 3D-presentation variant of `three_tractors_map`
(same machines, same speeds), so it is NOT a row of out/summary.md and its numbers are never quoted
as results.

    cd proximity-3d
    python tools/export_working.py [--out data] [--check]

Writes data/three_tractors_working.js (window.PX_DATA["three_tractors_working"]).
Simulation only. Not safety-certified.
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
SIM = ROOT.parent / "proximity-sim"
sys.path.insert(0, str(SIM))

from proxsim.export3d import run_export, write_key  # noqa: E402
from proxsim.params import P  # noqa: E402
from proxsim.predict import fillet_path  # noqa: E402
from proxsim.scenarios import tractor  # noqa: E402
from proxsim.types import Scenario, WorkerSpec  # noqa: E402

KEY = "three_tractors_working"


def scenario() -> Scenario:
    rnd = lambda pts: fillet_path(pts, P.TRACTOR_TURN_RADIUS, P.TURN_STEP_DEG)  # noqa: E731
    vehs = [
        # long rows at the south and north edges of the field, a slow row on the east side
        tractor("tractor-1", rnd([(12.0, 6.0), (98.0, 6.0)])),
        tractor("tractor-2", rnd([(98.0, 56.0), (2.0, 56.0)]), v_cruise=2.5),
        tractor("tractor-3", rnd([(93.0, 18.0), (93.0, 46.0)]), v_cruise=1.5),
    ]
    wks = [
        # crop work in the middle of the field, well outside every machine's slow-down zone
        WorkerSpec("arm-01", [(0.0, 38.0, 33.0), (36.0, 44.0, 36.0)]),
        WorkerSpec("arm-02", [(0.0, 52.0, 37.0), (36.0, 57.0, 33.0)], tag_side="right"),
        WorkerSpec("arm-03", [(0.0, 45.0, 31.0), (36.0, 41.0, 33.0)]),
        # walks south toward tractor-1's row, waits at the edge of the crop, then walks back
        WorkerSpec("arm-04", [(0.0, 63.0, 30.0), (1.0, 63.0, 30.0), (9.0, 61.5, 18.0),
                              (15.0, 61.5, 18.0), (23.0, 63.0, 29.0), (36.0, 63.5, 29.5)]),
    ]
    return Scenario("three_tractors_working", 36.0, wks, vehs, [], tech="uwb_twr", map_mode=None,
                    note="presentation layout: three tractors on their own rows, four workers "
                         "in the crop; one walks toward tractor-1",
                    meta=dict(label="three tractors working"))


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--out", default=str(ROOT / "data"))
    ap.add_argument("--check", action="store_true", help="print the decision events and exit")
    a = ap.parse_args(argv)
    d = run_export(scenario(), key=KEY, baseline=False)
    m = d["meta"]
    m["key"] = KEY
    m["title"] = "Three tractors working, four workers ranging"
    m["group"] = "map"
    m["note"] = ("Three tractors on their own rows, four workers in the crop. One walks toward "
                 "tractor-1: only that machine slows down.")
    for e in d["events"]:
        print(f"{e[0]:6.2f}  {e[1]:10s} {e[2]:5s} {e[3][:90]}")
    pct = {}
    for i, v in enumerate(m["vehicles"]):
        go = sum(1 for f in d["frames"] if f["v"][i][4] == 0)
        pct[v["id"]] = round(100.0 * go / len(d["frames"]))
    print("GO share per machine (%):", pct)
    if a.check:
        return 0
    p = write_key(Path(a.out), KEY, d)
    print(p)
    return 0


if __name__ == "__main__":
    sys.exit(main())
