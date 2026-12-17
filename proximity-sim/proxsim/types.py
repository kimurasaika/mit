"""Shared data types for proxsim. This file is the contract between modules.

Do not rename fields. Add new optional fields at the end only.
Units: metres, seconds, m/s, m/s^2, radians. World frame: x east, y north.
World-frame truth is used ONLY by world.py, radio.py (to make measurements)
and metrics. Estimators never read truth.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Literal, Optional, Protocol

Cmd = Literal["GO", "SLOW", "STOP"]
Risk = Literal["ok", "caution", "warning", "danger", "unknown"]
Tech = Literal["uwb_twr", "wifi_ftm", "ble_rssi"]


# ---------------------------------------------------------------- scenario specs
@dataclass
class WorkerSpec:
    id: str                      # e.g. "arm-02" (same id as the armband `dev`)
    path: list[tuple[float, float, float]]  # (t, x, y) waypoints, linear interp
    tag_side: Literal["left", "right"] = "left"   # armband on upper arm
    body_radius: float = 0.3     # m, person as a disc
    height: float = 1.70         # m, used for fall reach
    fall_at: Optional[float] = None   # s, scripted fall (lies down, stops)
    sprint: Optional[tuple[float, float, float, float]] = None  # (t0, t1, vx, vy) override
    fall_dir: Optional[float] = None  # rad, world direction of the fall (None = random draw)
    sprint_trigger: Optional[tuple[str, float]] = None  # (vehicle_id, d): the sprint starts when
    # that vehicle's centre comes closer than d m; `sprint` then gives (0, duration, vx, vy)
    role: Optional[str] = None   # crew role text for display (e.g. "Rebar fixer"); no effect on motion
    look: Optional[str] = None   # "hat/vest" colours for display (e.g. "yellow/orange")


@dataclass
class VehicleSpec:
    id: str                      # e.g. "tractor-1", "robot-01"
    path: list[tuple[float, float]]  # (x, y) polyline it drives along
    v_cruise: float              # m/s planned speed (GO)
    v_slow: float                # m/s speed in SLOW
    a_brake: float               # m/s^2 max braking decel (momentum limited, see predict.py)
    length: float = 3.5          # m footprint (rectangle)
    width: float = 2.0
    receivers: list[tuple[float, float]] = field(default_factory=lambda: [(1.75, 0.0)])
    # receiver mounts in VEHICLE frame (x forward, y left), metres
    mass: float = 3000.0         # kg (for momentum / energy reporting)
    pendulum_L: float = 0.0      # m, hanging/swinging load length (0 = none)
    pendulum_x: float = 0.0      # m, pivot position along vehicle x (front +)
    kind: Optional[str] = None   # vehicle class key in params.VEHICLE_CLASSES (None = guessed from id)
    stops: list = field(default_factory=list)
    # scheduled dwell stops along the path: (s, dwell, task, extra) with s = arc length (m) where
    # the vehicle stops, dwell = s it stays (clock frozen while the safety STOP acts), task = name
    # in params.TASK_TOOL ("dig") or None; extra unused (None). Empty = no stops (farm behaviour).


@dataclass
class AnchorSpec:
    id: str                      # fixed receiver (pole, shed, mast)
    x: float                     # true mount position (the radio uses it; the map reads it only
    y: float                     # when known=True)
    known: bool = True           # False = position NOT given to the estimator (crowd-located)


# ---------------------------------------------------------------- measurements
@dataclass
class RangeMeas:
    t: float
    tag_id: str                  # worker id, or receiver id for receiver-receiver
    rx_id: str                   # "<vehicle_id>/<k>" or anchor id
    r: float                     # measured range, m (NaN if lost)
    sigma: float                 # 1-sigma the ESTIMATOR should assume
    tech: Tech
    nlos_flag: bool              # what the radio itself can tell (first-path power test)
    ok: bool = True              # False = packet lost


# ---------------------------------------------------------------- health input
@dataclass
class HealthState:
    t: float                     # sim seconds
    risk: Risk = "unknown"       # armband `risk`
    psi: Optional[float] = None  # 0..10
    core: Optional[float] = None # C, armband estimate
    core_var: Optional[float] = None
    hr: Optional[float] = None
    hr_ok: bool = False
    act_lvl: Optional[str] = None
    state: str = "working"       # worn / working / resting / removed
    fall: bool = False           # fall event in the last `fall_hold_s`
    alertness: Optional[float] = None  # 0..1, HYPOTHETICAL input (no sensor yet)
    stale_s: float = 0.0         # seconds since the last health message
    truth_core: Optional[float] = None  # `_truth.core` when present (sim only)


class HealthSource(Protocol):
    """Plug-in point. jos3_bridge.Jos3JsonlHealth implements this."""

    def get(self, t: float, worker_id: str) -> HealthState: ...


@dataclass
class HumanEnvelope:
    """How far / how unpredictably a worker may move. Output of health.py."""
    v_h: float                   # m/s worst-case approach speed for S_h
    a_h: float                   # m/s^2 worst-case accel (sudden dart)
    t_react_h: float             # s, time for the worker to react to the arm vibration
    q_scale: float               # multiplier on tracker process noise
    extra_margin: float          # m, added to C (fall reach, stagger)
    can_self_evade: bool         # False = fallen / unresponsive / removed
    k_total: float               # S_p(this) / S_p(healthy), for reporting
    reasons: list[str] = field(default_factory=list)
    tag_on_body: bool = True     # False = band removed: the tag no longer marks the worker


# ---------------------------------------------------------------- estimates
@dataclass
class PairTrack:
    """Range-only filter per (worker, vehicle). Safety core: no map needed."""
    worker_id: str
    vehicle_id: str
    t: float
    r: float                     # m, closest receiver range estimate
    rdot: float                  # m/s (negative = closing)
    var_r: float
    rel_xy: Optional[tuple[float, float]] = None   # vehicle frame, if >=2-3 receivers
    rel_cov: Optional[tuple[float, float, float]] = None  # (sxx, sxy, syy)
    last_meas_t: float = -1e9


@dataclass
class NodeEstimate:
    id: str
    x: float
    y: float
    cov: tuple[float, float, float]  # (sxx, sxy, syy)


@dataclass
class MapEstimate:
    t: float
    mode: Literal["anchored", "relative"]
    nodes: dict[str, NodeEstimate]
    note: str = ""               # e.g. "relative: rotation/reflection free"


@dataclass
class Decision:
    t: float
    vehicle_id: str
    cmd: Cmd
    worst_worker: Optional[str]
    r: float                     # m, estimate used
    rdot: float
    S_p: float                   # m, protective distance used
    ttc: float                   # s (inf if opening)
    reasons: list[str] = field(default_factory=list)
    heartbeat_ok: bool = True    # False = fail-safe stop (stale data / lost GO)


@dataclass
class Scenario:
    name: str
    duration: float              # s
    workers: list[WorkerSpec]
    vehicles: list[VehicleSpec]
    anchors: list[AnchorSpec] = field(default_factory=list)
    tech: Tech = "uwb_twr"
    map_mode: Optional[Literal["anchored", "relative"]] = None  # None = no map
    dt: float = 0.05             # s, sim tick
    field_size: tuple[float, float] = (100.0, 60.0)
    note: str = ""
    # optional extras (added at the end, see sim.py)
    dropouts: list = field(default_factory=list)   # (t0, t1, worker|None, vehicle|None): ranges lost
    go_drops: list = field(default_factory=list)   # (t0, t1, vehicle|None): GO link to actuator lost
    meta: dict = field(default_factory=dict)       # scenario-specific settings (brake_policy, ...)
