"""Plug-in to the JOS-3 armband simulator (armband-system/firmware, run read-only).

The armband simulator prints JSONL on stdout (data contract v1,
armband-system/docs/DATA-CONTRACT.md). Lines that start with '#' are human logs.
This module turns that stream into `types.HealthState` for proxsim.

    from proxsim.jos3_bridge import Jos3JsonlHealth
    src = Jos3JsonlHealth("tests/fixtures/jos3_full_shift_1min.jsonl", t0_min=140)
    h = src.get(t=12.0, worker_id="arm-02")          # -> HealthState

Time mapping: sim time t (s) -> armband ts (ms) = ts0 + t0_min*60000 + t*1000, where
ts0 = the first armband telemetry `ts` in the stream. The state returned is the latest
telemetry at or before that time; `stale_s` = how old it is. `fall` is True when a
`fall` event of the same device happened within `fall_hold_s` before that time.
Missing numbers (psi, core, core_var, trusted hr) in that row are carried forward from the
latest earlier row that has them, within STALE_MAX_S: a gap in the data must not look healthier
than the last known strain (the armband sends psi null when it has no trusted HR). The same for
a risk 'unknown' / null after a known level more severe than S_UNKNOWN (warning, danger).

Nothing here writes into armband-system/. run_program() runs the built exe and writes
its stdout into the system temp dir.
"""
from __future__ import annotations

import bisect
import dataclasses
import hashlib
import json
import os
import shlex
import shutil
import subprocess
import tempfile
import time
from pathlib import Path
from typing import Any, Iterable, Optional, Sequence, Union

from .params_health import H
from .types import HealthState

RISKS = ("ok", "caution", "warning", "danger", "unknown")
NO_DATA_STALE_S = 1.0e9   # stale_s when there is no telemetry yet (finite: JSON-safe)

DEFAULT_EXE = (Path(__file__).resolve().parents[2] / "armband-system" / "firmware" / ".pio" / "build"
               / "native" / "program.exe")
DEFAULT_ARGS = ["--role", "armband", "--scenario", "full_shift", "--speed", "0",
                "--duration-min", "240", "--truth"]


def parse_line(line: str) -> Optional[dict]:
    """One JSONL line -> dict, or None for '#' logs, blank lines and anything that is not a JSON object."""
    s = line.strip()
    if not s or s.startswith("#"):
        return None
    try:
        d = json.loads(s)
    except (ValueError, TypeError):
        return None
    return d if isinstance(d, dict) else None


_KNOWN_RISKS = ("ok", "caution", "warning", "danger")


def _num(x: Any) -> Optional[float]:
    if isinstance(x, bool) or x is None:
        return None
    try:
        v = float(x)
    except (TypeError, ValueError):
        return None
    return v if v == v else None   # NaN -> None


def _lines_of(path_or_lines: Union[str, os.PathLike, Iterable[str]]) -> Iterable[str]:
    if isinstance(path_or_lines, (str, os.PathLike)):
        s = os.fspath(path_or_lines)
        if "\n" in s or s.lstrip().startswith("{"):
            return s.splitlines()              # raw JSONL text
        with open(s, "r", encoding="utf-8", errors="replace") as f:
            return f.read().splitlines()
    return path_or_lines                       # any iterable of lines (e.g. a stdout pipe)


class Jos3JsonlHealth:
    """types.HealthSource backed by JOS-3 armband JSONL (file, text, list of lines, or live feed())."""

    def __init__(self, path_or_lines: Union[str, os.PathLike, Iterable[str], None] = None,
                 dev: Optional[str] = None, t0_min: float = 0.0,
                 fall_hold_s: float = H["FALL_HOLD_S"], dev_map: Optional[dict] = None):
        self.dev = dev
        self.t0_min = float(t0_min)
        self.fall_hold_s = float(fall_hold_s)
        self.dev_map = dict(dev_map or {})
        self.ts0_ms: Optional[int] = None
        self._tel_ts: dict[str, list[int]] = {}
        self._tel: dict[str, list[dict]] = {}
        self._ev: dict[str, list[tuple[int, str, dict]]] = {}
        self._fall_ts: dict[str, list[int]] = {}
        self.n_lines = 0
        self.n_skipped = 0
        if path_or_lines is not None:
            for line in _lines_of(path_or_lines):
                self.feed(line)

    # ------------------------------------------------------------ ingest
    def feed(self, line: str) -> None:
        """Add one JSONL line (live pipe use). '#' lines and bad lines are counted and skipped."""
        self.n_lines += 1
        d = parse_line(line)
        if d is None:
            self.n_skipped += 1
            return
        self.add(d)

    def add(self, d: dict) -> None:
        """Add one parsed message (dict). Used by feed() and by hub_bridge.HubHealth (live)."""
        if "dev" not in d or "ts" not in d:
            self.n_skipped += 1
            return
        dev, ts = str(d["dev"]), d.get("ts")
        if not isinstance(ts, (int, float)) or isinstance(ts, bool):
            self.n_skipped += 1
            return
        ts = int(ts)
        typ = d.get("type")
        if typ == "telemetry" and d.get("role", "armband") == "armband":
            tl, rows = self._tel_ts.setdefault(dev, []), self._tel.setdefault(dev, [])
            i = bisect.bisect_right(tl, ts)
            tl.insert(i, ts)
            rows.insert(i, d)
            if self.ts0_ms is None or ts < self.ts0_ms:
                self.ts0_ms = ts
        elif typ == "event":
            name = str(d.get("ev", ""))
            ev = self._ev.setdefault(dev, [])
            ev.append((ts, name, d))
            if len(ev) > 1 and ev[-2][0] > ts:
                ev.sort(key=lambda e: e[0])
            if name == "fall":
                bisect.insort(self._fall_ts.setdefault(dev, []), ts)
        else:
            self.n_skipped += 1   # status / env / robot telemetry: not health

    # ------------------------------------------------------------ info
    @property
    def devs(self) -> list[str]:
        return sorted(self._tel)

    def n_telemetry(self, dev: Optional[str] = None) -> int:
        d = self._resolve(dev or "")
        return len(self._tel_ts.get(d, [])) if d else 0

    def events(self, dev: Optional[str] = None, kind: Optional[str] = None) -> list[tuple[float, str]]:
        """[(sim_time_s, ev)] for a device (sim time uses the same mapping as get())."""
        d = self._resolve(dev or "")
        out = []
        for ts, ev, _ in self._ev.get(d, []):
            if kind is None or ev == kind:
                out.append((self.sim_time(ts), ev))
        return out

    def duration_s(self) -> float:
        """Sim seconds from t = 0 to the last telemetry (any device)."""
        if self.ts0_ms is None:
            return 0.0
        last = max(tl[-1] for tl in self._tel_ts.values())
        return self.sim_time(last)

    def ts_of(self, t: float) -> float:
        """Sim time (s) -> armband ts (ms)."""
        base = self.ts0_ms if self.ts0_ms is not None else 0
        return base + self.t0_min * 60000.0 + float(t) * 1000.0

    def sim_time(self, ts_ms: float) -> float:
        """Armband ts (ms) -> sim time (s)."""
        base = self.ts0_ms if self.ts0_ms is not None else 0
        return (ts_ms - base - self.t0_min * 60000.0) / 1000.0

    def _resolve(self, worker_id: str) -> Optional[str]:
        if worker_id in self._tel:
            return worker_id
        if worker_id in self.dev_map:
            return self.dev_map[worker_id]
        if self.dev is not None:
            return self.dev
        if len(self._tel) == 1:
            return next(iter(self._tel))
        return None

    # ------------------------------------------------------------ HealthSource API
    def get(self, t: float, worker_id: str = "") -> HealthState:
        dev = self._resolve(worker_id)
        tl = self._tel_ts.get(dev, []) if dev else []
        q = self.ts_of(t)
        i = bisect.bisect_right(tl, q) - 1
        if i < 0:
            return HealthState(t=float(t), risk="unknown", stale_s=NO_DATA_STALE_S,
                               fall=self._fall(dev, q))
        return self.state_at_row(dev, i, t, q)

    def state_at_row(self, dev: str, i: int, t: float, q: float) -> HealthState:
        """HealthState from telemetry row i of `dev` (carry rules applied), queried at armband time
        q (ms): stale_s = (q - ts_i) / 1000, fall from the events before q. get() uses this;
        hub_bridge.HubHealth calls it with the latest row and then sets its own wall-clock stale/fall."""
        tl = self._tel_ts[dev]
        d = self._tel[dev][i]
        risk = d.get("risk")
        if risk not in _KNOWN_RISKS:
            # a gap ('unknown', null) must not rank below the last known worse level
            sev = dict(H["RISK_SEVERITY"])
            j = self._carry_row(dev, i, lambda r: r.get("risk") in _KNOWN_RISKS)
            if j is not None:
                last = self._tel[dev][j]["risk"]
                if float(sev[last]) > float(H["S_UNKNOWN"]):
                    risk = last
        truth = d.get("_truth") if isinstance(d.get("_truth"), dict) else {}
        psi, core, core_var = (self._carry(dev, i, k) for k in ("psi", "core", "core_var"))
        hr, hr_ok = _num(d.get("hr")), bool(d.get("hr_ok", False))
        if not (hr_ok and hr is not None):
            j = self._carry_row(dev, i, lambda r: bool(r.get("hr_ok")) and _num(r.get("hr")) is not None)
            if j is not None:
                hr, hr_ok = _num(self._tel[dev][j].get("hr")), True
        return HealthState(
            t=float(t),
            risk=risk if risk in RISKS else "unknown",
            psi=psi,
            core=core,
            core_var=core_var,
            hr=hr,
            hr_ok=hr_ok,
            act_lvl=d.get("act_lvl") if isinstance(d.get("act_lvl"), str) else None,
            state=str(d.get("state") or "working"),
            fall=self._fall(dev, q),
            alertness=None,                       # no sensor on the armband
            stale_s=(q - tl[i]) / 1000.0,
            truth_core=_num(truth.get("core")),
        )

    def _carry_row(self, dev: str, i: int, ok) -> Optional[int]:
        """Index of the latest row <= i (within STALE_MAX_S of row i) for which ok(row)."""
        tl, rows = self._tel_ts[dev], self._tel[dev]
        lim = tl[i] - float(H["STALE_MAX_S"]) * 1000.0
        j = i
        while j >= 0 and tl[j] >= lim:
            if ok(rows[j]):
                return j
            j -= 1
        return None

    def _carry(self, dev: str, i: int, key: str) -> Optional[float]:
        """Row i's number `key`, or the last known one within STALE_MAX_S (None if none)."""
        j = self._carry_row(dev, i, lambda r: _num(r.get(key)) is not None)
        return None if j is None else _num(self._tel[dev][j].get(key))

    def _fall(self, dev: Optional[str], q_ms: float) -> bool:
        if not dev:
            return False
        ft = self._fall_ts.get(dev, [])
        i = bisect.bisect_right(ft, q_ms) - 1          # last fall at or before q
        return i >= 0 and ft[i] >= q_ms - self.fall_hold_s * 1000.0

    def drop_before(self, dev: str, ts_ms: float) -> int:
        """Forget telemetry rows of `dev` older than ts_ms (live use keeps memory bounded). -> rows dropped."""
        tl = self._tel_ts.get(dev)
        if not tl:
            return 0
        i = bisect.bisect_left(tl, ts_ms)
        if i > 0:
            del tl[:i]
            del self._tel[dev][:i]
        return i

    def forget(self, dev: str) -> int:
        """Forget every telemetry row and event of `dev` (live use: the device clock was reset, e.g. a hub
        restart or a board reboot, so its old rows are on another clock). -> telemetry rows dropped."""
        n = len(self._tel_ts.pop(dev, []))
        self._tel.pop(dev, None)
        self._ev.pop(dev, None)
        self._fall_ts.pop(dev, None)
        return n

    # ------------------------------------------------------------ convenience
    @classmethod
    def from_program(cls, args: Union[str, Sequence[str], None] = None, exe: Union[str, os.PathLike, None] = None,
                     out_path: Union[str, os.PathLike, None] = None, **kw) -> "Jos3JsonlHealth":
        """Run a temp copy of the JOS-3 exe and load its output. Without out_path the JSONL goes
        to a temp file that is deleted after parsing (nothing is left in the temp dir)."""
        path = run_program(exe, args, out_path)
        try:
            return cls(path, **kw)
        finally:
            if out_path is None:
                try:
                    os.remove(path)
                except OSError:
                    pass


class StaticHealth:
    """The same HealthState at every time (t is updated)."""

    def __init__(self, h: HealthState):
        self.h = h

    def get(self, t: float, worker_id: str = "") -> HealthState:
        return dataclasses.replace(self.h, t=float(t))


class ScriptedHealth:
    """Piecewise-constant script: [(t_i, HealthState), ...] -> the state of the last t_i <= t.

    Before the first t_i the first state is used. Pass a dict {worker_id: script} for
    different workers; a plain list applies to every worker.
    """

    def __init__(self, script: Union[Sequence[tuple[float, HealthState]], dict]):
        if isinstance(script, dict):
            self._scripts = {k: self._prep(v) for k, v in script.items()}
            self._default = None
        else:
            self._scripts = {}
            self._default = self._prep(script)

    @staticmethod
    def _prep(script) -> tuple[list[float], list[HealthState]]:
        items = sorted(((float(t), h) for t, h in script), key=lambda x: x[0])
        if not items:
            raise ValueError("ScriptedHealth needs at least one (t, HealthState)")
        return [t for t, _ in items], [h for _, h in items]

    def get(self, t: float, worker_id: str = "") -> HealthState:
        ts, hs = self._scripts.get(worker_id) or self._default or (None, None)
        if ts is None:
            return HealthState(t=float(t), risk="unknown", stale_s=NO_DATA_STALE_S)
        i = max(0, bisect.bisect_right(ts, float(t)) - 1)
        return dataclasses.replace(hs[i], t=float(t))


def run_program(exe: Union[str, os.PathLike, None] = None, args: Union[str, Sequence[str], None] = None,
                out_path: Union[str, os.PathLike, None] = None, timeout: float = 600.0,
                copy_retries: int = 5, copy_retry_s: float = 3.0) -> str:
    """Run a temp COPY of the JOS-3 armband exe; write its stdout (JSONL) to the system temp dir.

    exe: default DEFAULT_EXE. args: list or a string (split like a shell), default DEFAULT_ARGS.
    Returns the output path. Raises FileNotFoundError / RuntimeError on failure.
    """
    exe = Path(exe) if exe is not None else DEFAULT_EXE
    if not exe.exists():
        raise FileNotFoundError(f"JOS-3 exe not found: {exe}")
    if args is None:
        argv = list(DEFAULT_ARGS)
    elif isinstance(args, str):
        argv = shlex.split(args)
    else:
        argv = [str(a) for a in args]
    if out_path is None:
        tag = hashlib.sha1(" ".join(argv).encode()).hexdigest()[:10]
        out_path = Path(tempfile.gettempdir()) / f"proxsim_jos3_{tag}.jsonl"
    out_path = Path(out_path)
    # Never run the exe in place: Windows locks a running exe, so the armband session's
    # `pio run -e native` / `pio test` relink would fail (and a relink could break our run).
    # Copy it to our own temp dir, run the copy, delete it. Retry the copy while a relink runs.
    copy_dir = Path(tempfile.mkdtemp(prefix="proxsim_exe_"))
    exe_copy = copy_dir / "program-copy.exe"
    try:
        for attempt in range(copy_retries + 1):
            try:
                shutil.copy2(exe, exe_copy)
                break
            except OSError:
                if attempt == copy_retries:
                    raise
                time.sleep(copy_retry_s)
        with open(out_path, "w", encoding="utf-8", newline="\n") as f:
            proc = subprocess.run([str(exe_copy), *argv], stdout=f, stderr=subprocess.PIPE,
                                  timeout=timeout, cwd=str(copy_dir))
    finally:
        shutil.rmtree(copy_dir, ignore_errors=True)
    if proc.returncode != 0:
        err = proc.stderr.decode("utf-8", "replace")[-500:]
        raise RuntimeError(f"JOS-3 exe exit {proc.returncode}: {err}")
    return str(out_path)


def shift_series(source: Any, minutes: Union[int, float, Iterable[float]],
                 worker_id: Optional[str] = None,
                 window_s: float = 60.0) -> list[tuple[float, HealthState]]:
    """[(minute, HealthState)] for minute = 0, 1, ..., minutes (or for the given minutes).

    Uses source.get(minute * 60, worker_id). worker_id defaults to source.dev or the
    first device in the stream. A per-minute sample would miss a short event: `fall` is set
    when the source has a fall event in (minute*60 - window_s, minute*60] (the worst state in
    that minute), even if the fall hold has already run out at the sample time.
    """
    if isinstance(minutes, (int, float)):
        mins = [float(m) for m in range(int(minutes) + 1)]
    else:
        mins = [float(m) for m in minutes]
    if worker_id is None:
        worker_id = getattr(source, "dev", None) or (getattr(source, "devs", None) or [""])[0]
    falls: list[float] = []
    if hasattr(source, "events"):
        try:
            falls = [ts for ts, _ in source.events(worker_id or None, "fall")]
        except TypeError:
            falls = []
    out = []
    for m in mins:
        h = source.get(m * 60.0, worker_id)
        t1 = m * 60.0
        if not h.fall and any(t1 - window_s < tf <= t1 for tf in falls):
            h = dataclasses.replace(h, fall=True)
        out.append((m, h))
    return out
