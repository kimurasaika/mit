"""Scenario construction_site: a Thai construction site mapped by its crew's UWB armbands.

    from proxsim.sim import run
    log = run("construction_site", seed=0)                 # 60 s, 16 workers, 2 machines
    python -m proxsim.site_construction --check            # encounters, landmarks, map growth

Site 120 x 72 m (proxsim frame: x east, y north, origin = SW corner of the hoarding): workers'
camp (2-storey barracks, toilets; a privacy zone that is never mapped), site office and store
containers, laydown, rebar yard, an excavation pit with a spoil heap, and a 2-storey RC frame with
a scaffold on its south face. All geometry is defined once in SITE and exported to the 3D app
unchanged as meta.scenario_meta.site (DATA-SCHEMA.md).

Machines (forward motion only, params.py classes):
    backhoe-1  backhoe_loader: digs behind itself at the pit's east edge for DIG_DWELL = 16 s
               (2 dig cycles of params.DIG_CYCLE_S, scheduled stop at s = 0, tool pose from
               params.TASK_TOOL), then drives east, north to the south haul road, east along it
               and north on the east road (BACKHOE_ROUTE).
    crane-1    wrecking_crane: carries a 4 m hanging wrecking ball east on the south road, passes
               the zebra crossing and parks at its path end (52, 21) (CRANE_ROUTE, no turn).
Crew: 16 proxsim workers (WorkerSpec, every one with an armband) on scripted walks
(stops = (x, y, dwell_after_arrival)); 3 walks are planned close encounters (ENCOUNTERS).
UWB anchors where a crew would mount them (ANCHORS):
    - the site border, surveyed (known to the estimator): one corner floodlight mast at each of the
      4 hoarding corners (D1-D4, the border outline SITE["border_anchors"]) and 10 extended
      hoarding posts along the hoarding (D5-D14, every 24-36 m on real post positions). With
      uwb_twr.max_range 40 m the 4 corners alone cannot cover a 120 x 72 m site (centre to corner
      70 m), so the perimeter posts are there for coverage: every walked cell has >= 3 anchors in
      range (test_construction.TestLayout.test_anchor_coverage).
    - the centre of each work area, clipped on with no survey (known=False: only the radio uses
      their true mounts; tracking.MapBuilder locates them from the crew's ranges): building (RC
      column face), excavation (pit barrier post), laydown (light pole), rebar yard (shed eave),
      office yard (floodlight mast). None inside a blocking feature; none in the camp (privacy).
    crowd_anchors=False is the documented fallback: all 19 anchors surveyed.
Tag -> anchor ranging runs at 2 Hz (uwb_twr.anchor_rate_hz via scenario.meta["overrides"]); tag ->
machine receivers stay at 10 Hz (the safety core is unchanged). The worker track integrity check
(map.wk_check_hz 1 Hz, tracking.MapBuilder._wk_check) restarts a worker track that no longer fits
its own ranges: near the hoarding the surveyed anchors are almost collinear and a biased 10 Hz
machine-receiver range could pull a track off for good (seen with seed 6 before the check).

Simulation only. Not safety-certified. Walks are scripted: nobody avoids a machine.
"""
from __future__ import annotations

import argparse
import math
import sys
from typing import Optional

from .jos3_bridge import StaticHealth
from .params import P, vehicle_spec_for
from .predict import fillet_path
from .types import AnchorSpec, HealthState, Scenario, VehicleSpec, WorkerSpec

NAME = "construction_site"
DURATION = 60.0
SURVEYOR_SPEED = 1.4          # m/s, scenario script choice (brisk walk; WALK_SPEED 1.3 otherwise)
HURRY_SPEED = 1.6             # m/s, scenario script choice: the E1 labourer hurries over the zebra
DIG_DWELL = 16.0              # s, 2 dig cycles of params.DIG_CYCLE_S at the pit before driving off
                              # (3 cycles = 24 s left the backhoe < 40 m of travel; SPEC 4.1 tuning)

# ---------------------------------------------------------------- site geometry (metres)
_COLS_X = [72.0, 80.0, 88.0, 96.0, 104.0, 112.0]
_COLS_Y = [28.0, 35.0, 42.0, 49.0, 56.0]

SITE: dict = {
    "v": 1,
    "bounds": [0, 0, 120, 72],
    "hoarding": {"rect": [0, 0, 120, 72], "gaps": [[24, 0, 32, 0]], "h": 2.4,
                 "style": "green_white"},
    "roads": [
        {"id": "south_road", "rect": [20, 18, 118, 24], "surface": "laterite"},
        {"id": "east_road", "rect": [114, 18, 120, 69], "surface": "laterite"},
        {"id": "north_road", "rect": [40, 63, 120, 69], "surface": "laterite"},
    ],
    "paths": [
        {"id": "zebra", "kind": "zebra", "rect": [40, 18, 46, 24]},
        {"id": "footpath", "kind": "footpath", "rect": [36, 57, 112, 59]},
        {"id": "scaffold_walk", "kind": "scaffold_walk", "rect": [72, 26, 112, 28]},
    ],
    "zones": [
        {"id": "camp", "rect": [2, 50, 34, 70], "label": "Workers' camp", "label_th": "แคมป์คนงาน"},
        {"id": "office", "rect": [4, 18, 40, 50], "label": "Site office",
         "label_th": "สำนักงานสนาม"},
        {"id": "laydown", "rect": [30, 2, 47, 16], "label": "Laydown", "label_th": "ลานกองวัสดุ"},
        {"id": "earthworks", "rect": [47, 2, 86, 16], "label": "Excavation", "label_th": "บ่อขุด"},
        {"id": "rebar_yard", "rect": [34, 30, 44, 38], "label": "Rebar yard",
         "label_th": "ลานดัดเหล็ก"},
        {"id": "building", "rect": [72, 26, 112, 56], "label": "Building (RC frame)",
         "label_th": "อาคารกำลังก่อสร้าง"},
    ],
    "features": [
        {"id": "gate", "kind": "gate", "rect": [24, 0, 32, 0], "h": 2.2, "block": False,
         "style": "sliding_mesh", "open": True},
        {"id": "booth", "kind": "guard_booth", "rect": [20, 1, 22, 3], "h": 2.6, "block": True},
        {"id": "barracks_1", "kind": "barracks", "rect": [4, 62, 28, 68], "h": 5.6, "block": True,
         "storeys": 2, "walls": "blue_corrugated", "walkway": True, "laundry": True},
        {"id": "barracks_2", "kind": "barracks", "rect": [4, 52, 28, 58], "h": 5.6, "block": True,
         "storeys": 2, "walls": "blue_corrugated", "walkway": True, "laundry": True},
        {"id": "toilets", "kind": "container20", "variant": "toilet",
         "rect": [30, 62, 32.44, 68.06], "h": 2.59, "block": True},
        {"id": "canteen", "kind": "open_shed", "rect": [16, 42, 26, 48], "h": 3.2, "block": False,
         "use": "canteen"},
        {"id": "office", "kind": "container_office", "rect": [6, 30, 12.06, 37.32], "h": 5.2,
         "block": True, "units": 3, "stack": 2, "ac_units": True, "stair": True},
        {"id": "store", "kind": "container40", "rect": [6, 20, 18.19, 22.44], "h": 2.59,
         "block": True},
        {"id": "rebar_yard", "kind": "open_shed", "rect": [34, 30, 44, 38], "h": 4.0,
         "block": False, "use": "rebar_bending"},
        {"id": "sand", "kind": "sand_pile", "rect": [35.5, 6.5, 40.5, 11.5], "h": 1.8,
         "block": True},
        {"id": "rebar_bundles", "kind": "rebar_bundles", "rect": [40.5, 11, 46, 14], "h": 0.8,
         "block": True, "bar_length": 12.0},
        {"id": "pipes", "kind": "pipe_stack", "rect": [34, 12, 38, 14.5], "h": 1.2, "block": True},
        {"id": "pit", "kind": "pit", "rect": [48, 4, 62, 14], "h": -2.5, "depth": 2.5,
         "block": True, "barriers": ["N"], "tape": ["W", "S"], "dig_edge": "E"},
        {"id": "spoil", "kind": "spoil_heap", "rect": [74, 4, 84, 12], "h": 3.0, "block": True},
        {"id": "building", "kind": "rc_frame", "rect": [72, 28, 112, 56], "h": 7.2,
         "block": "columns", "cols_x": _COLS_X, "cols_y": _COLS_Y, "col_size": 0.6,
         "storey_h": 3.6, "levels": 2, "beams_l2": True, "slab_l2": [104, 28, 112, 56],
         "shoring": True, "starters": True, "infill_west_bays": [[28, 35], [35, 42]],
         "infill_openings": True},
        {"id": "core", "kind": "stair_core", "rect": [104, 48, 110, 54], "h": 7.2, "block": True},
        {"id": "scaffold", "kind": "scaffold", "rect": [72, 26, 112, 28], "h": 7.2,
         "block": False, "lifts": 3, "net": "green", "walk_boards": True},
    ],
    "signs": [
        {"at": [33.5, 1.0], "yaw_deg": 90, "text": "ระวังรถเข้า-ออก / VEHICLES CROSSING"},
        {"at": [13.0, 38.5], "yaw_deg": 0, "text": "สำนักงานสนาม / SITE OFFICE"},
        {"at": [74.0, 59.8], "yaw_deg": 270, "text": "โปรดสวมหมวกนิรภัย / HARD HAT AREA"},
        {"at": [36.5, 56.0], "yaw_deg": 135, "text": "ทางเดินเท้า / WALKWAY"},
        {"at": [55.0, 14.6], "yaw_deg": 90, "text": "เขตขุดดิน ห้ามเข้า / EXCAVATION KEEP OUT"},
        {"at": [50.0, 30.0], "yaw_deg": 270, "text": "ระวังเครนทำงาน / CRANE WORKING"},
    ],
    # 3D mount of every anchor (ANCHORS holds the 2D positions): mast = floodlight mast, hoarding =
    # extended hoarding post just inside the panels, column = RC column face, post = barrier post,
    # pole = light pole, shed = under the open shed's eave beam
    "anchor_hosts": {
        "D1": {"host": "mast", "h": 4.0}, "D2": {"host": "mast", "h": 4.0},
        "D3": {"host": "mast", "h": 4.0}, "D4": {"host": "mast", "h": 4.0},
        **{f"D{k}": {"host": "hoarding", "h": 3.0} for k in range(5, 15)},
        "U1": {"host": "column", "h": 3.0}, "U2": {"host": "post", "h": 2.5},
        "U3": {"host": "pole", "h": 3.0}, "U4": {"host": "shed", "h": 3.7},
        "U5": {"host": "mast", "h": 4.0},
    },
    # surveyed corner anchors in order around the site: the map panel draws the site border through
    # their surveyed positions
    "border_anchors": ["D1", "D2", "D3", "D4"],
    "privacy": [[2, 50, 34, 70]],
    "notes": ("yaw_deg = direction the sign face points, degrees CCW from +x (east); "
              "infill_west_bays = [y0, y1] bay spans on the west face (x = rect x0)"),
}

# (id, x, y, known to the estimator). Border anchors sit 0.5 m (corners) / 0.3 m (posts) inside
# the hoarding line; perimeter posts are on hoarding post positions (2.4 m panel pitch).
ANCHORS = [
    # site border, surveyed: 4 corners (counter-clockwise from the SW gate corner)
    ("D1", 0.5, 0.5, True), ("D2", 119.5, 0.5, True), ("D3", 119.5, 71.5, True),
    ("D4", 0.5, 71.5, True),
    # hoarding posts, surveyed: south W->E, east S->N, north E->W, west N->S
    ("D5", 36.0, 0.3, True), ("D6", 60.0, 0.3, True), ("D7", 84.0, 0.3, True),
    ("D8", 119.7, 24.0, True), ("D9", 119.7, 48.0, True),
    ("D10", 84.0, 71.7, True), ("D11", 60.0, 71.7, True), ("D12", 36.0, 71.7, True),
    ("D13", 0.3, 48.0, True), ("D14", 0.3, 24.0, True),
    # centres of the work areas, clipped on with no survey (located by the crew)
    ("U1", 88.3, 42.0, False),     # building: east face of column C(88, 42), centre aisle x = 92
    ("U2", 57.0, 14.9, False),     # excavation: post behind the pit's north barriers (pit centre x 55)
    ("U3", 42.5, 9.0, False),      # laydown: light pole between the sand, rebar and pipe stacks
    ("U4", 39.0, 30.0, False),     # rebar yard: under the shed's south eave, centre bay
    ("U5", 22.0, 34.0, False),     # office yard: floodlight mast in the middle of the yard
]
BORDER_ANCHORS = SITE["border_anchors"]
WORK_AREA_ANCHORS = {"building": "U1", "earthworks": "U2", "laydown": "U3", "rebar_yard": "U4",
                     "office": "U5"}                 # zone id -> crowd anchor at its centre

# ---------------------------------------------------------------- crew
# id: (role, look "hat/vest", crew, speed, stops [(x, y, dwell_after_arrival)]; last dwell = to end)
END = None
CREW: dict = {
    "arm-01": ("Rebar fixer", "yellow/orange", "rebar", None,
               [(20, 38, 4), (37, 40, 12), (30, 45, 8), (37, 40, END)]),
    "arm-02": ("Rebar fixer", "yellow/orange", "rebar", None,
               [(24, 44, 6), (36, 58, 0), (84, 58, 0), (84, 52.5, 0), (100, 52.5, 10),
                (100, 45.5, END)]),
    "arm-03": ("Rebar fixer", "yellow/orange", "rebar", None,
               [(100, 38.5, 30), (100, 32.5, END)]),
    "arm-04": ("Rebar fixer", "yellow/orange", "rebar", None,
               [(108, 45.5, 12), (108, 38.5, 0), (92, 38.5, 10), (92, 45.5, END)]),
    "arm-05": ("Carpenter (formwork)", "yellow/lime", "formwork", None,
               [(30, 60, 1), (34, 60, 0), (36, 58, 0), (76, 58, 0), (76, 45.5, 10),
                (76, 38.5, END)]),
    "arm-06": ("Carpenter", "yellow/lime", "formwork", None,
               [(26, 60, 3), (34, 60, 0), (36, 58, 0), (84, 58, 0), (84, 45.5, END)]),
    "arm-07": ("Carpenter", "yellow/lime", "formwork", None,
               [(22, 60, 5), (34, 60, 0), (36, 58, 0), (92, 58, 0), (92, 52.5, END)]),
    "arm-08": ("Carpenter", "yellow/lime", "formwork", None,
               [(33, 60.5, 8), (36, 58, 0), (56, 58, 6), (76, 58, 0), (76, 52.5, END)]),
    "arm-09": ("Labourer", "yellow/orange", "ground", HURRY_SPEED,
               [(47, 1, 2), (47, 15.5, 0), (45.5, 17, 0), (45.5, 25, 0), (44, 35, 0), (30, 41, END)]),
    "arm-10": ("Labourer", "yellow/orange", "ground", None,
               [(44, 3, 1.5), (61, 1.5, 0), (44, 3, 0), (36, 4.5, END)]),
    "arm-11": ("Labourer", "yellow/orange", "ground", None,
               [(33, 2.5, 10), (44, 3.0, 10), (34, 3.0, 10), (28, 2.5, END)]),
    "arm-12": ("Surveyor / site engineer", "blue/none", "survey", SURVEYOR_SPEED,
               [(38, 52, 2), (40, 58, 0), (56, 58, 3), (108, 58, END)]),
    "arm-13": ("Safety officer", "white/orange", "safety", None,
               [(34, 62, 4), (36, 58, 0), (70, 58, 8), (70, 50, 8), (70, 58, 0), (60, 58, END)]),
    "arm-14": ("Storekeeper", "yellow/orange", "store", None,
               [(12, 40, 6), (26, 42, 10), (12, 40, 10), (20, 46, END)]),
    "arm-15": ("Cook / cleaner", "white/none", "camp", None,
               [(5, 60, 8), (9, 60, 10), (5, 60, END)]),
    "arm-16": ("Security guard", "blue/none", "security", None,
               [(24, 3.5, 12), (30, 4, 6), (24, 3.5, END)]),
}
CREW_SUBSETS = {
    4: ["arm-01", "arm-05", "arm-09", "arm-12"],
    8: ["arm-01", "arm-05", "arm-09", "arm-12", "arm-02", "arm-06", "arm-10", "arm-14"],
}

# planned close encounters (outcomes come from proxsim; checked by --check and tests)
ENCOUNTERS = [
    dict(id="E1", vehicle="crane-1", worker="arm-09", window=(5.0, 30.0), cmds=("STOP",),
         task=None, swing_rad=0.05, swing_after_s=6.0,
         what="crane brakes for a labourer on the zebra crossing; the ball swings forward"),
    dict(id="E2", vehicle="backhoe-1", worker="arm-10", window=(8.0, 32.0), cmds=("STOP",),
         task="dig", what="backhoe stops digging while a labourer walks behind it"),
    dict(id="E3", vehicle="backhoe-1", worker="arm-03", window=(30.0, 60.0),
         cmds=("SLOW", "STOP"), task="drive",
         what="backhoe slows / stops for a fixer who walks to the building's south bay"),
]


def _walk(stops: list, speed: float, duration: float) -> list:
    """(x, y, dwell) stops -> (t, x, y) waypoints; first dwell at t = 0, a dwell is the same point
    at two times, dwell None = stay to the end; cut at `duration` by linear interpolation."""
    x0, y0, d0 = stops[0]
    pts = [(0.0, float(x0), float(y0))]
    t = 0.0
    if d0:
        t += float(d0)
        pts.append((t, float(x0), float(y0)))
    for (xa, ya, _), (xb, yb, d) in zip(stops, stops[1:]):
        t += math.hypot(xb - xa, yb - ya) / speed
        pts.append((t, float(xb), float(yb)))
        if d:
            t += float(d)
            pts.append((t, float(xb), float(yb)))
    out = [pts[0]]
    for (ta, xa, ya), (tb, xb, yb) in zip(pts, pts[1:]):
        if tb <= duration + 1e-9:
            out.append((tb, xb, yb))
            continue
        if ta < duration:
            f = (duration - ta) / (tb - ta)
            out.append((duration, xa + f * (xb - xa), ya + f * (yb - ya)))
        break
    return out


def _receivers(length: float, width: float) -> list:
    """Front-left, front-right corners and rear centre, TRACTOR_RX_INSET inside the footprint."""
    i = P.TRACTOR_RX_INSET
    return [(length / 2 - i, width / 2 - i), (length / 2 - i, -(width / 2 - i)),
            (-length / 2 + i, 0.0)]


# machine routes (before fillet_path); the backhoe starts with its rear at the pit's east edge
BACKHOE_ROUTE = [(65.8, 9.0), (70.0, 9.0), (70.0, 21.0), (117.0, 21.0), (117.0, 66.0)]
CRANE_ROUTE = [(25.0, 21.0), (52.0, 21.0)]    # east on the south road, parks past the zebra


def backhoe() -> VehicleSpec:
    path = fillet_path(BACKHOE_ROUTE, P.BACKHOE_TURN_RADIUS, P.TURN_STEP_DEG)
    v = vehicle_spec_for("backhoe_loader", "backhoe-1", path,
                         receivers=_receivers(P.BACKHOE_LENGTH, P.BACKHOE_WIDTH),
                         stops=[(0.0, DIG_DWELL, "dig", None)])
    v.kind = "backhoe_loader"
    return v


def crane() -> VehicleSpec:
    path = (fillet_path(CRANE_ROUTE, P.CRANE_TURN_RADIUS, P.TURN_STEP_DEG)
            if len(CRANE_ROUTE) > 2 else [tuple(map(float, q)) for q in CRANE_ROUTE])
    v = vehicle_spec_for("wrecking_crane", "crane-1", path,
                         receivers=_receivers(P.CRANE_LENGTH, P.CRANE_WIDTH),
                         pendulum_L=P.CRANE_PENDULUM_L, pendulum_x=P.CRANE_PENDULUM_PIVOT_X)
    v.kind = "wrecking_crane"
    return v


def crew_ids(crew: int = 16) -> list:
    if crew in CREW_SUBSETS:
        return list(CREW_SUBSETS[crew])
    if crew == len(CREW):
        return list(CREW)
    raise ValueError(f"crew must be one of {sorted(CREW_SUBSETS) + [len(CREW)]}, got {crew}")


def workers(crew: int = 16, duration: float = DURATION) -> list:
    out = []
    order = list(CREW)
    for wid in crew_ids(crew):
        role, look, _crew, speed, stops = CREW[wid]
        j = order.index(wid)
        out.append(WorkerSpec(wid, _walk(stops, speed or P.WALK_SPEED, duration),
                              tag_side=("left", "right")[j % 2], role=role, look=look))
    return out


def healthy() -> HealthState:
    return HealthState(t=0.0, risk="ok", psi=1.0, core=37.2, core_var=0.04, hr=90.0, hr_ok=True,
                       act_lvl="light", state="working")


def construction_site(mode: str = "anchored", crew: int = 16, crowd_anchors: bool = True,
                      duration: float = DURATION, seed_tech: Optional[str] = None,
                      tech: Optional[str] = None, **_) -> tuple:
    """12. Construction site: 16 armbands map the site as they walk (UWB, no GPS).

    mode 'anchored' (default): 14 surveyed border anchors (4 corners + 10 hoarding posts) + 5
    crowd-located ones at the work-area centres (crowd_anchors=False: all 19 surveyed, the
    fallback). crew 4 / 8 / 16 = same routes, same seed, fewer walkers."""
    if mode not in ("anchored", "relative"):
        raise ValueError(f"bad map mode {mode!r}")
    anchors = []
    if mode == "anchored":
        anchors = [AnchorSpec(a, x, y, known=(k or not crowd_anchors)) for a, x, y, k in ANCHORS]
    wks = workers(crew, duration)
    n_known = sum(1 for a in ANCHORS if a[3])
    n_crowd = len(ANCHORS) - n_known
    meta = dict(
        label=f"construction site, {crew} armbands" + ("" if crowd_anchors else ", all anchors surveyed"),
        theme="construction", site=SITE, obstacles=[],
        crews={w.id: CREW[w.id][2] for w in wks},
        overrides={"uwb_twr.anchor_rate_hz": 2.0, "map.wk_check_hz": 1.0},
        sitemap=dict(bounds=[-2.0, -2.0, 122.0, 74.0], privacy=SITE["privacy"]),
        crowd_anchors=bool(crowd_anchors and mode == "anchored"), crew=int(crew),
        encounters=[{k: v for k, v in e.items()} for e in ENCOUNTERS],
    )
    scen = Scenario(NAME, float(duration), wks, [backhoe(), crane()], anchors,
                    tech=tech or seed_tech or "uwb_twr", map_mode=mode, field_size=(120.0, 72.0),
                    note=(f"construction site: crew armbands map the site; {n_known} surveyed "
                          f"anchors on the border, {n_crowd} at the work-area centres located by "
                          "the crew" if crowd_anchors else
                          f"construction site: crew armbands map the site; {len(ANCHORS)} "
                          "surveyed anchors"),
                    meta=meta)
    return scen, StaticHealth(healthy())


# ---------------------------------------------------------------- layout checks (no sim)
def blocking_rects(pad: float = 0.0) -> list:
    """(id, rect) of every blocking feature (column grid handled separately), inflated by pad."""
    out = []
    for f in SITE["features"]:
        if f.get("block") is True:
            x0, y0, x1, y1 = f["rect"]
            out.append((f["id"], (x0 - pad, y0 - pad, x1 + pad, y1 + pad)))
    return out


def column_centres() -> list:
    return [(x, y) for x in _COLS_X for y in _COLS_Y]


def _inside(p, r) -> bool:
    return r[0] <= p[0] <= r[2] and r[1] <= p[1] <= r[3]


def walk_problems(wk: WorkerSpec, pad: float = 0.3, col_pad: float = 0.6) -> list:
    """Layout rule breaks of one scripted walk (blocking features + pad, columns + col_pad, south
    road outside the zebra, east / north road)."""
    probs = []
    rects = blocking_rects(pad)
    half = 0.3 + col_pad                        # column half-size 0.3 m + pad
    roads = {r["id"]: r["rect"] for r in SITE["roads"]}
    zebra = next(p["rect"] for p in SITE["paths"] if p["id"] == "zebra")
    for (ta, xa, ya), (tb, xb, yb) in zip(wk.path, wk.path[1:]):
        n = max(1, int(math.hypot(xb - xa, yb - ya) / 0.2))
        for i in range(n + 1):
            p = (xa + (xb - xa) * i / n, ya + (yb - ya) * i / n)
            for fid, r in rects:
                if _inside(p, r):
                    probs.append(f"{wk.id} enters {fid} at ({p[0]:.1f}, {p[1]:.1f})")
            for cx, cy in column_centres():
                if abs(p[0] - cx) < half and abs(p[1] - cy) < half:
                    probs.append(f"{wk.id} hits column ({cx:g}, {cy:g})")
            if _inside(p, roads["south_road"]) and not _inside(p, zebra):
                probs.append(f"{wk.id} on the south road off the zebra at ({p[0]:.1f}, {p[1]:.1f})")
            if _inside(p, roads["east_road"]) or _inside(p, roads["north_road"]):
                probs.append(f"{wk.id} on the east / north road at ({p[0]:.1f}, {p[1]:.1f})")
    return sorted(set(probs))


def walked_cells(scen=None, dt: float = 0.1) -> dict:
    """{(ix, iy): set of worker ids}: 1 m cells the scripted walks pass through (sampled every dt)."""
    scen = scen or construction_site()[0]
    cells: dict = {}
    for w in scen.workers:
        pts = w.path
        n = int(round(scen.duration / dt))
        for k in range(n + 1):
            t = k * dt
            x, y = pts[-1][1], pts[-1][2]
            for (ta, xa, ya), (tb, xb, yb) in zip(pts, pts[1:]):
                if ta <= t <= tb:
                    f = 0.0 if tb == ta else (t - ta) / (tb - ta)
                    x, y = xa + f * (xb - xa), ya + f * (yb - ya)
                    break
            cells.setdefault((int(math.floor(x)), int(math.floor(y))), set()).add(w.id)
    return cells


def anchor_coverage(max_range: Optional[float] = None) -> dict:
    """Anchors within uwb_twr.max_range of the centre of every walked cell (no run): min / mean
    over the cells for all anchors and for the surveyed ones, plus the worst cells."""
    from . import params_radio as PR
    rmax = float(max_range if max_range is not None else PR.v("uwb_twr.max_range"))
    cells = walked_cells()
    rows = []
    for (ix, iy) in sorted(cells):
        cx, cy = ix + 0.5, iy + 0.5
        near = [a for a in ANCHORS if math.hypot(a[1] - cx, a[2] - cy) <= rmax]
        rows.append((cx, cy, len(near), sum(1 for a in near if a[3])))
    n_all = [r[2] for r in rows]
    n_sur = [r[3] for r in rows]
    return dict(max_range=rmax, cells=len(rows), min_all=min(n_all), min_surveyed=min(n_sur),
                mean_all=round(sum(n_all) / len(rows), 2),
                mean_surveyed=round(sum(n_sur) / len(rows), 2),
                below3_surveyed=sum(1 for n in n_sur if n < 3),
                worst=[(r[0], r[1]) for r in rows if r[2] == min(n_all)][:5])


# ---------------------------------------------------------------- --check (needs a run)
def analyse(log) -> dict:
    """Encounter verdicts and acceptance numbers of one construction_site Log (SPEC 4.1)."""
    import numpy as np
    from .metrics import CMD_CODE
    vids, wids = log.vehicle_ids, log.worker_ids
    dt = float(log.scenario.dt)
    STOP, SLOW = CMD_CODE["STOP"], CMD_CODE["SLOW"]
    tool = log.extra.get("vtool")                       # (N, V, 4): task_idx, a, b, c
    names = list(P.TASK_NAMES)
    res: dict = dict(encounters={}, ok=True, problems=[])
    planned = {}
    for e in ENCOUNTERS:
        planned.setdefault(e["vehicle"], set()).add(wids.index(e["worker"]) if e["worker"] in wids
                                                    else -2)
    for e in ENCOUNTERS:
        if e["vehicle"] not in vids or e["worker"] not in wids:
            res["encounters"][e["id"]] = dict(ok=None, note="vehicle or worker not in this run")
            continue
        i, j = vids.index(e["vehicle"]), wids.index(e["worker"])
        t0, t1 = e["window"]
        want = [CMD_CODE[c] for c in e["cmds"]]
        sel = (log.t >= t0) & (log.t <= t1) & (log.worst[:, i] == j)
        hit = np.nonzero(sel & np.isin(log.cmd[:, i], want))[0]
        d = dict(ok=False, t=None, cmd=None, r=None, note="")
        if len(hit):
            k = int(hit[0])
            d.update(t=round(float(log.t[k]), 2), cmd=("GO", "SLOW", "STOP")[int(log.cmd[k, i])],
                     r=round(float(log.r_dec[k, i]), 2), S_p=round(float(log.S_p[k, i]), 2))
            d["ok"] = True
            if e.get("task") and tool is not None:
                tk = names[int(tool[k, i, 0])]
                d["task"] = tk
                if tk != e["task"]:
                    d["ok"] = False
                    d["note"] += f"task {tk} at the event, expected {e['task']}; "
            if e["id"] == "E1":
                ks = np.nonzero((log.t >= log.t[k]) & (log.t <= log.t[k] + e["swing_after_s"]))[0]
                sw = float(np.max(np.abs(log.vswing[ks, i]))) if len(ks) else 0.0
                d["max_swing_rad"] = round(sw, 3)
                if sw <= e["swing_rad"]:
                    d["ok"] = False
                    d["note"] += f"max swing {sw:.3f} rad <= {e['swing_rad']}; "
            if e["id"] == "E2" and tool is not None:
                vact = log.extra.get("vact")
                acting = vact[:, i] if vact is not None else log.act[:, i]
                act_stop = np.nonzero((acting == STOP) & (tool[:, i, 0] == names.index("dig")))[0]
                if len(act_stop) > 1:
                    # tools frozen: no change between consecutive STOP ticks
                    runs = np.split(act_stop, np.nonzero(np.diff(act_stop) > 1)[0] + 1)
                    moved = max(float(np.max(np.abs(np.diff(tool[r_, i, 1:3], axis=0))))
                                if len(r_) > 1 else 0.0 for r_ in runs)
                    d["tool_change_during_stop"] = round(moved, 6)
                    if moved > 1e-9:
                        d["ok"] = False
                        d["note"] += "tools moved during STOP; "
                resumed = bool(np.any(tool[:, i, 0] == names.index("drive")) and
                               np.any((tool[:, i, 0] == names.index("dig")) & (log.t > log.t[k])))
                d["dig_resumed"] = resumed
                if not resumed:
                    d["ok"] = False
                    d["note"] += "digging did not resume after the STOP; "
        else:
            d["note"] = "no matching decision in the window"
        res["encounters"][e["id"]] = d
        if not d["ok"]:
            res["ok"] = False
            res["problems"].append(f"{e['id']}: {d['note'] or 'failed'}")
    # contact, unplanned STOP time, travel
    m = log.metrics()
    res["min_clearance"] = round(float(m.min_clearance), 3)
    res["collision"] = bool(m.collision)
    if m.collision:
        res["ok"] = False
        res["problems"].append("contact")
    res["unplanned_stop_s"], res["travel_m"], res["pairs_below_12m"] = {}, {}, []
    for i, vid in enumerate(vids):
        stop = log.cmd[:, i] == STOP
        plan = np.isin(log.worst[:, i], sorted(planned.get(vid, set())))
        un = float(np.sum(stop & ~plan) * dt)
        res["unplanned_stop_s"][vid] = round(un, 2)
        if un > 3.0:
            res["ok"] = False
            res["problems"].append(f"{vid}: unplanned STOP {un:.1f} s > 3 s")
        res["travel_m"][vid] = round(float(log.vs[-1, i]), 1)
    if "backhoe-1" in vids and res["travel_m"]["backhoe-1"] < 40.0:
        res["ok"] = False
        res["problems"].append("backhoe travelled < 40 m")
    if "crane-1" in vids:
        i = vids.index("crane-1")
        if res["travel_m"]["crane-1"] < min(30.0, log.vpath_len[i] - 0.5):
            res["ok"] = False
            res["problems"].append("crane travelled < 30 m and did not reach its path end")
    for i, vid in enumerate(vids):
        for j, wid in enumerate(wids):
            c = float(np.nanmin(log.clear[:, i, j]))
            if c < 12.0:
                k = int(np.nanargmin(log.clear[:, i, j]))
                res["pairs_below_12m"].append((vid, wid, round(c, 2), round(float(log.t[k]), 2)))
    res["n_slow_events"] = sum(1 for e in log.events() if e[2] == "SLOW")
    res["n_stop_events"] = sum(1 for e in log.events() if e[2] == "STOP")
    return res


def _sp_table() -> list:
    from .health import envelope
    from .safety import SafetyController
    rows = []
    for v in (backhoe(), crane()):
        c = SafetyController(v, P, tech="uwb_twr")
        sp = c.protective_distance(v.v_cruise, envelope(healthy()))[0]
        rows.append((v.id, v.kind, v.v_cruise, sp, P.SLOW_FACTOR * sp, c.swing))
    return rows


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="construction_site scenario check")
    ap.add_argument("--check", action="store_true", help="run seed 0 and print the acceptance report")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--fallback", action="store_true", help="crowd_anchors=False (all surveyed)")
    ap.add_argument("--layout", action="store_true", help="layout rules only (no run)")
    args = ap.parse_args(argv)
    scen, _ = construction_site(crowd_anchors=not args.fallback)
    probs = [p for w in scen.workers for p in walk_problems(w)]
    print("layout:", "OK" if not probs else "; ".join(probs))
    cov = anchor_coverage()
    print(f"anchors: {sum(1 for a in ANCHORS if a[3])} surveyed (border: {', '.join(BORDER_ANCHORS)} "
          f"corners + hoarding posts), {sum(1 for a in ANCHORS if not a[3])} at the work-area "
          f"centres (crowd: {', '.join(a[0] for a in ANCHORS if not a[3])})")
    print(f"coverage (anchors within {cov['max_range']:g} m of a walked cell, {cov['cells']} cells): "
          f"min {cov['min_all']} all / {cov['min_surveyed']} surveyed, mean {cov['mean_all']} / "
          f"{cov['mean_surveyed']}; cells with < 3 surveyed: {cov['below3_surveyed']} (the crowd "
          f"anchors fill them)")
    if cov["min_all"] < 3:
        probs.append(f"coverage: a walked cell sees only {cov['min_all']} anchors")
    for vid, kind, v, sp, slow, sw in _sp_table():
        print(f"{vid} ({kind}): v_cruise {v:g} m/s, S_p at cruise {sp:.2f} m, SLOW below "
              f"{slow:.2f} m, swing bound {sw:.2f} m")
    if args.layout or not args.check:
        return 0 if not probs else 1
    from .sim import run
    log = run(NAME, seed=args.seed, lean=True, crowd_anchors=not args.fallback)
    print(f"run: {log.runtime_s:.1f} s wall, {len(log.t)} ticks")
    print("events:")
    for t, vid, cmd, rs in log.events():
        if cmd == "GO" and t <= log.t[0] + 1e-9:
            continue
        k = int(round((t - log.t[0]) / log.scenario.dt))
        i = log.vehicle_ids.index(vid)
        w = int(log.worst[k, i])
        print(f"  {t:6.2f} s  {vid:9s} {cmd:4s}  worst {log.worker_ids[w] if w >= 0 else '-':6s} "
              f"r {log.r_dec[k, i]:.2f} m  S_p {log.S_p[k, i]:.2f} m")
    a = analyse(log)
    for eid, d in a["encounters"].items():
        print(f"{eid}: {'PASS' if d['ok'] else 'FAIL'} {d}")
    print(f"min clearance {a['min_clearance']} m, contact {a['collision']}")
    print(f"unplanned STOP s {a['unplanned_stop_s']}, travel m {a['travel_m']}")
    print("pairs below 12 m (clearance, t):", a["pairs_below_12m"])
    sm = log.extra.get("sitemap")
    if sm:
        cols = sm["landmarks_cols"]
        print(f"surveyed anchors: {sum(1 for row in sm['landmarks'] if row[1])}; crowd anchors "
              f"[{', '.join(c for c in cols if c != 'known')}] (n_* = observations used up to "
              "'located' by teacher: armband walking / standing / machine receiver):")
        for row in sm["landmarks"]:
            if row[1]:
                continue
            print("  ", [v for c, v in zip(cols, row) if c != "known"])
            if row[3] is not None and row[5] is not None and (row[5] > 3.0 * row[4] or
                                                               row[5] > 1.0):
                a["ok"] = False
                a["problems"].append(f"{row[0]}: error {row[5]} m vs 2-sigma {row[4]} m "
                                     "(not consistent: > 3 x 2-sigma or > 1 m)")
        ser = {int(round(r[0])): r for r in sm["series"]}
        for tt in (15, 30, 45, 60):
            r = ser.get(tt) or sm["series"][-1]
            print(f"  t {r[0]:5.1f} s: walk {r[1]} m2, drive {r[2]} m2, shared {r[3]} m2, located "
                  f"{r[4]}, on map {r[5]}, precision {r[6]}, recall {r[7]}, rmse_w {r[8]}, "
                  f"rmse_lm {r[9]}")
        n_unk = sum(1 for row in sm["landmarks"] if not row[1])
        n_loc = sum(1 for row in sm["landmarks"] if not row[1] and row[3] is not None)
        print(f"landmarks located {n_loc}/{n_unk}; radio_load {sm.get('radio_load')} exchanges/s")
    rm = log.extra.get("map_rmse_lm")
    if rm is not None:
        import numpy as np
        sel = log.t > 5.0
        w_ = log.map_rmse_w[sel]
        print(f"worker map RMSE mean after 5 s {np.nanmean(w_):.3f} m; landmark RMSE at end "
              f"{rm[-1]:.3f} m")
    print("ACCEPTANCE:", "PASS" if a["ok"] else "FAIL " + "; ".join(a["problems"]))
    return 0 if a["ok"] else 1


if __name__ == "__main__":
    sys.exit(main())
