"""Integration test: proxsim.hub_bridge against the REAL SafeDor hub (armband-system/hub/hub.py, read only).

The hub runs as a subprocess (never imported: that would write __pycache__ into armband-system), with
PYTHONDONTWRITEBYTECODE=1, a temp --db, a free port on 127.0.0.1, and the Python fake devices
(hub/tools/fake_device.py) as --sim-exe. The whole process tree is stopped in tearDown (CTRL_BREAK, then
taskkill /T /F). Skipped when hub.py is missing or env PROXSIM_SKIP_HUB=1.

PROXSIM_HUB_REAL=1 adds a run with a temp COPY of the C++ JOS-3 simulator (program.exe is never run in
place: Windows locks a running exe and the armband session's relink would fail).
"""
import json
import os
import shutil
import signal
import socket
import subprocess
import sys
import tempfile
import time
import unittest
import urllib.request

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from proxsim import hub_bridge as hb  # noqa: E402
from proxsim.jos3_bridge import Jos3JsonlHealth  # noqa: E402
from proxsim.params_health import H  # noqa: E402

AS_DIR = os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))),
                      "armband-system")
HUB_PY = os.path.join(AS_DIR, "hub", "hub.py")
FAKE_DEVICE = os.path.join(AS_DIR, "hub", "tools", "fake_device.py")
PROGRAM_EXE = os.path.join(AS_DIR, "firmware", ".pio", "build", "native", "program.exe")
SKIP = (not os.path.isfile(HUB_PY)) or os.environ.get("PROXSIM_SKIP_HUB") == "1"


def free_port() -> int:
    s = socket.socket()
    s.bind(("127.0.0.1", 0))
    p = s.getsockname()[1]
    s.close()
    return p


def copy_exe(src: str, dst_dir: str, retries: int = 5, wait_s: float = 3.0) -> str:
    """Temp copy of program.exe (retry while the armband session relinks it)."""
    dst = os.path.join(dst_dir, "program-copy.exe")
    for attempt in range(retries + 1):
        try:
            shutil.copy2(src, dst)
            return dst
        except OSError:
            if attempt == retries:
                raise
            time.sleep(wait_s)
    return dst


def process_tree_alive(pid: int) -> list:
    """PIDs still running that are `pid` or were started by it (Windows CIM query)."""
    if os.name != "nt":
        return []
    ps = ("Get-CimInstance Win32_Process | Where-Object { $_.ProcessId -eq %d -or $_.ParentProcessId -eq %d } "
          "| ForEach-Object { $_.ProcessId }" % (pid, pid))
    try:
        out = subprocess.run(["powershell", "-NoProfile", "-Command", ps], capture_output=True, text=True,
                             timeout=30).stdout
    except (OSError, subprocess.SubprocessError):
        return []
    return [int(x) for x in out.split() if x.strip().isdigit()]


class HubProcess:
    """hub.py --sim as a subprocess with a temp db, a free port and a clean tree stop."""

    def __init__(self, sim_exe: str, tmp: str, speed: float = 60, duration_min: float = 30):
        self.port = free_port()
        self.url = "http://127.0.0.1:%d" % self.port
        self.db = os.path.join(tmp, "hub-test.db")
        self.log_path = os.path.join(tmp, "hub-stdout.log")
        env = dict(os.environ, PYTHONDONTWRITEBYTECODE="1")
        cmd = [sys.executable, HUB_PY, "--sim", "--sim-exe", sim_exe, "--speed", str(speed),
               "--duration-min", str(duration_min), "--db", self.db, "--port", str(self.port),
               "--bind", "127.0.0.1"]
        self._log = open(self.log_path, "w", encoding="utf-8", errors="replace")
        flags = subprocess.CREATE_NEW_PROCESS_GROUP if os.name == "nt" else 0
        self.proc = subprocess.Popen(cmd, stdout=self._log, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
                                     cwd=tmp, env=env, creationflags=flags)
        self.children: list = []

    def state(self) -> dict:
        with urllib.request.urlopen(self.url + "/api/state", timeout=2) as r:
            return json.loads(r.read().decode("utf-8"))

    def wait_device(self, dev: str = "arm-02", timeout: float = 30.0) -> dict:
        t_end = time.monotonic() + timeout
        last = None
        while time.monotonic() < t_end:
            if self.proc.poll() is not None:
                raise RuntimeError("hub exited with code %s: %s" % (self.proc.returncode, self.log_tail()))
            try:
                st = self.state()
                d = st.get("devices", {}).get(dev)
                if d and d.get("telemetry"):
                    if os.name == "nt" and not self.children:
                        self.children = [p for p in process_tree_alive(self.proc.pid) if p != self.proc.pid]
                    return st
            except OSError as e:
                last = e
            time.sleep(0.3)
        raise TimeoutError("hub never listed %s (%s): %s" % (dev, last, self.log_tail()))

    def log_tail(self, n: int = 15) -> str:
        try:
            self._log.flush()
            with open(self.log_path, encoding="utf-8", errors="replace") as f:
                return "".join(f.readlines()[-n:])
        except OSError:
            return ""

    def stop(self) -> list:
        """Graceful CTRL_BREAK (hub handles SIGBREAK and stops its sims), wait 5 s, then taskkill the tree.
        Returns PIDs of the tree that are still alive afterwards (should be empty)."""
        pid = self.proc.pid
        if self.proc.poll() is None:
            try:
                if os.name == "nt":
                    self.proc.send_signal(signal.CTRL_BREAK_EVENT)
                else:
                    self.proc.send_signal(signal.SIGINT)
                self.proc.wait(5)
            except (subprocess.TimeoutExpired, OSError, ValueError):
                pass
        if os.name == "nt":
            subprocess.run(["taskkill", "/T", "/F", "/PID", str(pid)], capture_output=True)
            for c in self.children:       # children whose parent already exited
                subprocess.run(["taskkill", "/T", "/F", "/PID", str(c)], capture_output=True)
        elif self.proc.poll() is None:
            self.proc.kill()
        try:
            self.proc.wait(5)
        except subprocess.TimeoutExpired:
            pass
        self._log.close()
        return process_tree_alive(pid)


@unittest.skipIf(SKIP, "armband-system hub.py missing or PROXSIM_SKIP_HUB=1")
class TestHubLive(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.mkdtemp(prefix="proxsim_hublive_")
        self.hub = None

    def tearDown(self):
        alive = self.hub.stop() if self.hub is not None else []
        shutil.rmtree(self.tmp, ignore_errors=True)
        for _ in range(5):                     # an exe copy may stay locked for a moment after the kill
            if not os.path.exists(self.tmp):
                break
            time.sleep(1.0)
            shutil.rmtree(self.tmp, ignore_errors=True)
        self.assertEqual(alive, [], "hub process tree still running")

    def _live(self, sim_exe: str, label: str, warner_kw=None):
        self.hub = HubProcess(sim_exe, self.tmp)
        self.hub.wait_device("arm-02")
        rec = os.path.join(self.tmp, "live.jsonl")
        t0 = time.perf_counter()
        log, st = hb.run_live("crossing", hub=self.hub.url, warn=True, realtime=4.0, seed=0, lean=True,
                              record=rec, linger_s=3.0, warner_kw=warner_kw)
        wall = time.perf_counter() - t0
        h = st["live"]["health"]["arm-02"]
        w = st["warner"]
        print("\n[test_hub_live %s] wall %.1f s, feed msgs %d (bad %d, reconnects %d), arm-02 fresh %d/%d, "
              "max stale %.2f s, last %s" % (label, wall, st["feed"]["n_msgs"], st["feed"]["n_bad"],
                                             st["feed"]["n_reconnects"], h["fresh"], h["n"], h["max_stale_s"],
                                             h["last"]))
        print("[test_hub_live %s] warnings sent %d failed %d codes %s, hub relayed %d of ours, armband answered "
              "%d of ours (all vibrate events %d), first STOP %s s, min margin %s m" % (
                  label, w["n_sent"], w["n_failed"], w["codes"], w["n_relayed"], w["n_acked"],
                  w["n_vibrate_events"], st["live"]["first_stop_t"], st["live"]["min_margin_m"]))
        # health arrived and was fresh
        self.assertEqual(len(log.t), 640)
        self.assertGreater(h["fresh"], 0.9 * h["n"])
        self.assertLess(h["max_stale_s"], H["STALE_MAX_S"])
        self.assertIsNotNone(h["last"]["psi"])
        self.assertNotEqual(h["last"]["risk"], "unknown")
        # at least one vibrate accepted (HTTP 200), relayed by the hub (cmd sent true), answered by the armband.
        # n_relayed / n_acked count only hub relays / armband vibrate events matched to OUR sends (time window,
        # same dev + pattern), not dashboard clicks or the armband's own heat-alert buzzes.
        self.assertGreaterEqual(w["codes"].get("200", 0), 1)
        self.assertGreaterEqual(w["n_sent"], 1)
        self.assertGreaterEqual(w["n_relayed"], 1)
        self.assertGreaterEqual(w["n_acked"], 1)
        self.assertEqual(w["n_relay_failed"], 0)
        self.assertTrue(st["feed_thread_ended"])
        self.assertIsNotNone(st["live"]["first_stop_t"])
        # the recording replays offline
        self.assertGreater(Jos3JsonlHealth(rec).n_telemetry("arm-02"), 10)
        state = self.hub.state()
        self.assertEqual(state["counts"].get("cmd_rejected", 0), 0)
        self.assertLess(wall, 40.0)
        return st

    def test_live_fake_devices(self):
        # patterns the fake armband never plays for its own heat alerts (it buzzes 'warning' / 'danger' on a
        # risk rise), so every matched answer is provably an answer to our command
        st = self._live(FAKE_DEVICE, "fake_device.py", warner_kw={"pattern_map": {"SLOW": "caution", "STOP": "test"}})
        hist = st["warner"]["history"]
        self.assertTrue(hist and all(h["pattern"] in ("caution", "test") for h in hist))

    @unittest.skipUnless(os.environ.get("PROXSIM_HUB_REAL") == "1" and os.path.isfile(PROGRAM_EXE),
                         "set PROXSIM_HUB_REAL=1 (and build program.exe) for the real JOS-3 armband run")
    def test_live_program_copy(self):
        exe = copy_exe(PROGRAM_EXE, self.tmp)
        self._live(exe, "program.exe copy")


if __name__ == "__main__":
    unittest.main()
