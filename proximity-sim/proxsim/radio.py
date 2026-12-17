"""Range measurements between the arm tag and machine receivers (no GPS).

Radio(tech, rng, overrides=None, dropouts=None).measure(truth, t) -> list[RangeMeas]

- Each worker tag runs one ranging round per 1/rate_hz with every receiver (vehicle receivers
  "<vehicle_id>/<k>" and fixed anchors) inside max_range. All ranges of one round share `t`.
- Optional `anchor_rate_hz` (uwb_twr; None = rate_hz): a tag ranges the fixed anchors only on
  every k-th round (k = round(rate_hz / anchor_rate_hz), phase = tag index mod k), while the
  machine receivers stay at rate_hz (safety). None keeps every existing run unchanged.
- Receiver-receiver ranges (vehicle receivers to other vehicles' receivers and to anchors) at
  rr_rate_hz, for the map. tag_id = one receiver id, rx_id = the other. Always LOS.
- Body blocking: the tag is on the left/right upper arm. If the receiver lies within
  `body_shadow_half_angle` of the direction opposite to the tag arm (torso in between), the link is
  NLOS. A fallen worker with the tag arm under the body is NLOS on every link.
    uwb_twr / wifi_ftm: r = d + bias + noise, bias ~ U(nlos_bias_min, nlos_bias_max) > 0, held while
                        the link stays NLOS (re-drawn on each LOS -> NLOS change).
    ble_rssi: RSSI = P0 - 10 n log10(d) - shadow(AR(1)) - body_loss(NLOS, U(19, 30) dB), inverted
              with the same P0, n. Not heard below sensitivity.
  nlos_flag = what the radio itself can tell: true NLOS flagged with nlos_detect_prob, LOS falsely
  flagged with nlos_false_alarm.
- Packet loss (Bernoulli) and forced dropout windows give RangeMeas(ok=False, r=NaN).
- Latency: a measurement taken at t is delivered at t + latency + U(0, jitter). `RangeMeas.t` is
  the measurement time; measure(truth, t) returns everything delivered by t.
- `sigma` in RangeMeas is the nominal LOS 1-sigma (BLE: propagated from shadow_sigma_db). The
  estimator inflates it itself when nlos_flag is set (see tracking.py).

Height differences between tag and receiver are ignored (2D). Metal vehicle bodies do not block.
Design study only, not safety-certified.
"""
from __future__ import annotations

import heapq
import math
from typing import Iterable, Mapping, Optional

import numpy as np

from . import params_radio as PR
from .types import RangeMeas, Tech

TECHS = ("uwb_twr", "wifi_ftm", "ble_rssi")


def body_blocks(facing: float, tag_side: str, wx: float, wy: float, rx: float, ry: float,
                half_angle_deg: float) -> bool:
    """True if the torso is between the arm tag and the receiver.

    facing: worker heading (rad). The tag arm points to the worker's left (CCW from facing) for
    tag_side == "left". NLOS when the angle between (receiver - body centre) and the direction
    opposite the tag arm is below half_angle_deg.
    """
    dx, dy = rx - wx, ry - wy
    d = math.hypot(dx, dy)
    if d < 1e-9:
        return False
    side = 1.0 if tag_side == "left" else -1.0
    ax, ay = -math.sin(facing) * side, math.cos(facing) * side      # tag-arm direction
    cos_to_far = -(dx * ax + dy * ay) / d                            # cos(angle to far side)
    return cos_to_far > math.cos(math.radians(half_angle_deg))


def _norm_dropout(d) -> tuple:
    if isinstance(d, Mapping):
        return (float(d["t0"]), float(d["t1"]), d.get("worker"), d.get("vehicle"))
    d = tuple(d)
    t0, t1 = float(d[0]), float(d[1])
    w = d[2] if len(d) > 2 else None
    vh = d[3] if len(d) > 3 else None
    return (t0, t1, w, vh)


class Radio:
    """Simulated ranging radio for one technology."""

    def __init__(self, tech: Tech, rng: np.random.Generator,
                 overrides: Optional[Mapping] = None, dropouts: Optional[Iterable] = None):
        if tech not in TECHS:
            raise ValueError(f"unknown tech {tech!r}")
        self.tech = tech
        self.rng = rng
        self.p = PR.tech_params(tech, overrides)
        # sigma reported on a lost packet (BLE has no fixed range sigma: NaN)
        self._lost_sigma = float(self.p.get("sigma_los", float("nan")))
        self.period = 1.0 / self.p["rate_hz"]
        self.rr_period = 1.0 / self.p["rr_rate_hz"] if self.p["rr_rate_hz"] > 0 else math.inf
        self._next_round: dict[str, float] = {}
        self._next_rr: Optional[float] = None
        self._queue: list = []          # heap (deliver_t, seq, RangeMeas)
        self._seq = 0
        self._link: dict = {}           # (tag, rx) -> state dict
        self.dropouts = [_norm_dropout(d) for d in (dropouts or [])]
        self.n_sent = 0
        self.n_lost = 0
        ar = self.p.get("anchor_rate_hz")
        self.anchor_every = (max(1, int(round(self.p["rate_hz"] / float(ar))))
                             if ar is not None and float(ar) > 0 else 1)
        self._round_n: dict[str, int] = {}     # tag -> rounds done (anchor decimation)
        self._tag_phase: dict[str, int] = {}   # tag -> phase (tag index mod anchor_every)

    @classmethod
    def from_scenario(cls, scenario, rng: np.random.Generator, overrides: Optional[Mapping] = None):
        """Uses scenario.tech and an optional `scenario.dropouts` list (t0, t1, worker, vehicle)."""
        return cls(scenario.tech, rng, overrides, getattr(scenario, "dropouts", None))

    def add_dropout(self, t0: float, t1: float, worker_id: Optional[str] = None,
                    vehicle_id: Optional[str] = None) -> None:
        """Force every worker-tag link matching (worker, vehicle) to be lost in [t0, t1).
        None = all. vehicle_id may also be an anchor id."""
        self.dropouts.append((float(t0), float(t1), worker_id, vehicle_id))

    def _in_dropout(self, t: float, worker_id: str, owner: Optional[str], rx_id: str) -> bool:
        for t0, t1, w, vh in self.dropouts:
            if t0 <= t < t1 and (w is None or w == worker_id) and \
                    (vh is None or vh == owner or vh == rx_id):
                return True
        return False

    # ------------------------------------------------------------------ measurement models
    def _state(self, key) -> dict:
        st = self._link.get(key)
        if st is None:
            st = {"nlos": False, "bias": 0.0, "shadow": 0.0, "t": None}
            self._link[key] = st
        return st

    def _range_meas(self, key, d: float, nlos: bool, t: float) -> Optional[tuple[float, float, bool]]:
        """Returns (r, sigma, nlos_flag) or None if not heard."""
        p, rng = self.p, self.rng
        st = self._state(key)
        if self.tech == "ble_rssi":
            tau = p["shadow_tau"]
            if st["t"] is None:
                st["shadow"] = float(rng.normal(0.0, p["shadow_sigma_db"]))
            else:
                rho = math.exp(-max(0.0, t - st["t"]) / tau) if tau > 0 else 0.0
                st["shadow"] = rho * st["shadow"] + math.sqrt(max(0.0, 1 - rho * rho)) * \
                    float(rng.normal(0.0, p["shadow_sigma_db"]))
            st["t"] = t
            if nlos and not st["nlos"]:
                st["bias"] = float(rng.uniform(p["body_loss_min"], p["body_loss_max"]))
            st["nlos"] = nlos
            loss = st["bias"] if nlos else 0.0
            n = p["path_loss_n"]
            rssi = p["p0_dbm"] - 10.0 * n * math.log10(max(d, p["min_range"])) - st["shadow"] - loss
            if rssi < p["sensitivity_dbm"]:
                return None
            r = 10.0 ** ((p["p0_dbm"] - rssi) / (10.0 * n))
            sigma = r * math.log(10.0) / (10.0 * n) * p["shadow_sigma_db"]
        else:
            if nlos and not st["nlos"]:
                st["bias"] = float(rng.uniform(p["nlos_bias_min"], p["nlos_bias_max"]))
            st["nlos"] = nlos
            st["t"] = t
            r = d + p["los_bias"] + float(rng.normal(0.0, p["sigma_los"]))
            if nlos:
                r += st["bias"] + float(rng.normal(0.0, p["nlos_sigma_extra"]))
            r = max(r, 0.0)
            sigma = p["sigma_los"]
        if nlos:
            flag = bool(rng.random() < p["nlos_detect_prob"])
        else:
            flag = bool(rng.random() < p["nlos_false_alarm"])
        return r, sigma, flag

    def _emit(self, m: RangeMeas) -> None:
        delay = self.p["latency"] + float(self.rng.uniform(0.0, self.p["latency_jitter"]))
        self._seq += 1
        heapq.heappush(self._queue, (m.t + delay, self._seq, m))
        self.n_sent += 1
        if not m.ok:
            self.n_lost += 1

    def _round(self, w, rxs: dict, t: float) -> None:
        p = self.p
        skip_anchors = False
        if self.anchor_every > 1:
            n = self._round_n.get(w.id, 0)
            self._round_n[w.id] = n + 1
            skip_anchors = (n % self.anchor_every) != self._tag_phase.get(w.id, 0)
        for rx_id, (x, y, owner) in rxs.items():
            if skip_anchors and owner is None:
                continue
            d = math.hypot(w.tag_x - x, w.tag_y - y)
            if d > p["max_range"]:
                continue
            lost = bool(self.rng.random() < p["packet_loss"]) or self._in_dropout(t, w.id, owner, rx_id)
            if lost:
                self._emit(RangeMeas(t, w.id, rx_id, float("nan"), self._lost_sigma, self.tech,
                                     False, False))
                continue
            nlos = w.tag_down or body_blocks(w.facing, w.tag_side, w.x, w.y, x, y,
                                             p["body_shadow_half_angle"])
            res = self._range_meas((w.id, rx_id), d, nlos, t)
            if res is None:          # BLE below sensitivity: not heard at all
                continue
            r, sigma, flag = res
            self._emit(RangeMeas(t, w.id, rx_id, r, sigma, self.tech, flag, True))

    def _rr_round(self, rxs: dict, t: float) -> None:
        p = self.p
        ids = sorted(rxs)
        for i, a in enumerate(ids):
            xa, ya, oa = rxs[a]
            for b in ids[i + 1:]:
                xb, yb, ob = rxs[b]
                if oa is None and ob is None:
                    continue                 # anchor-anchor: positions known
                if oa is not None and oa == ob:
                    continue                 # same vehicle: rigid mount, known
                d = math.hypot(xa - xb, ya - yb)
                if d > p["max_range"]:
                    continue
                if self.rng.random() < p["packet_loss"]:
                    self._emit(RangeMeas(t, a, b, float("nan"), self._lost_sigma, self.tech,
                                         False, False))
                    continue
                res = self._range_meas((a, b), d, False, t)
                if res is None:
                    continue
                r, sigma, flag = res
                self._emit(RangeMeas(t, a, b, r, sigma, self.tech, flag, True))

    # ------------------------------------------------------------------ public
    def measure(self, truth, t: Optional[float] = None) -> list[RangeMeas]:
        """Run the rounds due at time t (default truth.t) and return all measurements delivered
        by t, sorted by measurement time."""
        if t is None:
            t = truth.t
        rxs = truth.receivers()
        if self.anchor_every > 1:                 # tag index (scenario order) mod k
            for w in truth.workers.values():
                if w.id not in self._tag_phase:
                    self._tag_phase[w.id] = len(self._tag_phase) % self.anchor_every
        for w in truth.workers.values():
            nt = self._next_round.get(w.id)
            if nt is None:
                nt = t + float(self.rng.uniform(0.0, self.period))   # random TDMA phase
            if t + 1e-9 >= nt:
                self._round(w, rxs, t)
                nt += self.period
                if nt <= t:
                    nt = t + self.period
            self._next_round[w.id] = nt
        if self._next_rr is None:
            self._next_rr = t + float(self.rng.uniform(0.0, min(self.rr_period, 1e6)))
        if t + 1e-9 >= self._next_rr:
            self._rr_round(rxs, t)
            self._next_rr += self.rr_period
            if self._next_rr <= t:
                self._next_rr = t + self.rr_period
        out = []
        while self._queue and self._queue[0][0] <= t + 1e-9:
            out.append(heapq.heappop(self._queue)[2])
        out.sort(key=lambda m: m.t)
        return out
