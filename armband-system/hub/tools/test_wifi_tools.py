#!/usr/bin/env python3
"""Tests for the Wi-Fi band PC tools: hub_beacon.py, band_netcfg.py, run-wifi.ps1.

  C:\\Users\\User\\.venvs\\safedor-hub\\Scripts\\python.exe -B tools\\test_wifi_tools.py

No hardware: band_netcfg.py talks to a stub band over pyserial socket:// and loop:// (never a COM
port). Every network test uses free random ports (never 1883 / 8080 / 8081 / 8765 / 8766). No test
sends to or listens on the real beacon port 47883 (run-wifi.ps1 gets -BeaconPort <random>), so a real
band on the same network never takes a test broker for the hub.
run-wifi.ps1 tests need Windows PowerShell; the full start/Ctrl+C test needs Windows.
"""
import contextlib
import io
import json
import os
import shutil
import socket
import subprocess
import sys
import tempfile
import threading
import time
import unittest
import urllib.request
from unittest import mock

HERE = os.path.dirname(os.path.abspath(__file__))
HUB = os.path.dirname(HERE)
sys.path.insert(0, HERE)
import band_netcfg  # noqa: E402
import hub_beacon  # noqa: E402

PY = sys.executable
BEACON = os.path.join(HERE, "hub_beacon.py")
NETCFG = os.path.join(HERE, "band_netcfg.py")
RUN_WIFI = os.path.join(HUB, "run-wifi.ps1")
FORBIDDEN_PORTS = {1883, 8080, 8081, 8765, 8766, 47883}
SECRET = "s3cret-Pa55 word!"  # spaces and punctuation on purpose


def free_tcp_ports(n):
    socks, ports = [], []
    while len(ports) < n:
        s = socket.socket()
        s.bind(("127.0.0.1", 0))
        p = s.getsockname()[1]
        if p in FORBIDDEN_PORTS:
            s.close()
            continue
        socks.append(s)
        ports.append(p)
    for s in socks:
        s.close()
    return ports


def free_udp_port():
    while True:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.bind(("", 0))
        p = s.getsockname()[1]
        s.close()
        if p not in FORBIDDEN_PORTS:
            return p


def powershells():
    found = []
    for exe in ("powershell.exe", "pwsh.exe", r"C:\Program Files\PowerShell\7\pwsh.exe"):
        path = shutil.which(exe) or (exe if os.path.isfile(exe) else None)
        if path and os.path.normcase(path) not in [os.path.normcase(p) for p in found]:
            found.append(path)
    return found


def listening(port):
    s = socket.socket()
    s.settimeout(0.5)
    try:
        return s.connect_ex(("127.0.0.1", port)) == 0
    finally:
        s.close()


# ------------------------------------------------------------------------------- stub band
class StubBand:
    """A fake armband on a TCP socket (pyserial socket://). Speaks the netcfg spec, mixes in
    telemetry and other '#' log lines, keeps up to 3 networks, never prints a password.
    mode: 'normal' | 'silent' (never answers) | 'echo' (a buggy firmware that echoes the raw line)."""

    def __init__(self, mode="normal"):
        self.mode = mode
        self.srv = socket.socket()
        self.srv.bind(("127.0.0.1", 0))
        self.srv.listen(4)
        self.port = self.srv.getsockname()[1]
        self.url = "socket://127.0.0.1:%d" % self.port
        self.received = []        # raw command lines (bytes)
        self.wifi = []            # [(ssid, pass)] newest first
        self.mqtt = ("auto", 1883)
        self.stop = threading.Event()
        self.t = threading.Thread(target=self._serve, daemon=True)
        self.t.start()

    def close(self):
        self.stop.set()
        self.srv.close()
        self.t.join(2)

    def _serve(self):
        self.srv.settimeout(0.2)
        while not self.stop.is_set():
            try:
                c, _ = self.srv.accept()
            except OSError:
                continue
            threading.Thread(target=self._client, args=(c,), daemon=True).start()

    @staticmethod
    def _send(c, text):
        c.sendall((text + "\r\n").encode("utf-8"))

    def _noise(self, c):
        self._send(c, '{"v":1,"dev":"arm-fab0","type":"telemetry","t":1234,"hr":88}')
        self._send(c, "# wifi: trying saved networks")

    def _client(self, c):
        buf = b""
        c.settimeout(0.2)
        try:
            self._noise(c)
            self._send(c, "# netcfg ok wifi_del slot=0")   # stale answer to another command
            while not self.stop.is_set():
                try:
                    chunk = c.recv(4096)
                except socket.timeout:
                    continue
                if not chunk:
                    return
                buf += chunk
                while b"\n" in buf:
                    line, buf = buf.split(b"\n", 1)
                    self.received.append(line)
                    if self._handle(c, line) == "restart":
                        return
        except OSError:
            pass
        finally:
            c.close()

    def _handle(self, c, line):
        if self.mode == "silent":
            self._noise(c)
            return None
        if self.mode == "echo":
            self._send(c, "# rx " + line.decode("utf-8", "replace"))
        try:
            m = json.loads(line.decode("utf-8"))
            cmd = m["cmd"]
        except Exception:
            self._send(c, "# netcfg err json bad_json")
            return None
        self._noise(c)
        if cmd == "wifi_add":
            self._send(c, "# netcfg ok mqtt_set host=decoy")  # answer to another command: must be skipped
            ssid, pw = m.get("ssid", ""), m.get("pass")
            if not ssid or len(ssid.encode()) > 32 or not isinstance(pw, str) or len(pw) > 64:
                self._send(c, "# netcfg err wifi_add bad_args")
                return None
            self.wifi = [w for w in self.wifi if w[0] != ssid]
            if len(self.wifi) >= 3:
                self.wifi.pop()
            self.wifi.insert(0, (ssid, pw))
            self._send(c, '# netcfg ok wifi_add slot=%d ssid="%s"' % (len(self.wifi) - 1, ssid))
        elif cmd == "wifi_del":
            names = [w[0] for w in self.wifi]
            if m.get("ssid") not in names:
                self._send(c, "# netcfg err wifi_del not_found")
            else:
                self.wifi = [w for w in self.wifi if w[0] != m["ssid"]]
                self._send(c, '# netcfg ok wifi_del ssid="%s"' % m["ssid"])
        elif cmd == "wifi_clear":
            self.wifi = []
            self._send(c, "# netcfg ok wifi_clear")
        elif cmd == "mqtt_set":
            self.mqtt = (m["host"], m.get("port", 1883))
            self._send(c, "# netcfg ok mqtt_set host=%s port=%d" % self.mqtt)
        elif cmd == "net_show":
            slots = ['wifi%d="%s" (pass set)' % (i, w[0]) if i < len(self.wifi) else "wifi%d=-" % i
                     for i, w in enumerate((self.wifi + [None] * 3)[:3])]
            self._send(c, "# netcfg show %s build=\"Tart\" mqtt=%s port=%d now=- wifi=up mqtt=down ip=172.20.10.2"
                       % (" ".join(slots), self.mqtt[0], self.mqtt[1]))
        elif cmd == "net_reset":
            self._send(c, "# netcfg ok net_reset restarting")
            time.sleep(0.1)
            return "restart"
        else:
            self._send(c, "# netcfg err %s unknown_cmd" % cmd)
        return None


def run_cli(args, env_extra=None, timeout=30):
    env = dict(os.environ)
    env.update(env_extra or {})
    r = subprocess.run([PY, "-B", NETCFG] + args, capture_output=True, text=True, timeout=timeout, env=env)
    return r.returncode, r.stdout, r.stderr


# ------------------------------------------------------------------------------- beacon
class BeaconFormat(unittest.TestCase):
    def test_payload_exact(self):
        self.assertEqual(hub_beacon.beacon_payload(1883), b"SAFEFLOW-HUB 1 mqtt=1883 root=safedor/v1")
        self.assertEqual(hub_beacon.beacon_payload(18830), b"SAFEFLOW-HUB 1 mqtt=18830 root=safedor/v1")
        self.assertNotIn(b"\n", hub_beacon.beacon_payload(1))
        for bad in (0, 65536, -1):
            with self.assertRaises(ValueError):
                hub_beacon.beacon_payload(bad)

    def test_parse(self):
        ok = {b"SAFEFLOW-HUB 1 mqtt=1883 root=safedor/v1": 1883,
              b"SAFEFLOW-HUB 1 mqtt=1884 root=safedor/v1\n": 1884,
              b"SAFEFLOW-HUB 1 root=safedor/v1 mqtt=2000": 2000,
              b"SAFEFLOW-HUB 1 mqtt=1883 root=safedor/v1 extra=x": 1883}
        for data, port in ok.items():
            self.assertEqual(hub_beacon.parse_beacon(data), port, data)
        for data in (b"", b"HELLO", b"SAFEFLOW-HUB 2 mqtt=1883 root=safedor/v1",
                     b"SAFEFLOW-HUB 1 mqtt=1883 root=other/v1", b"SAFEFLOW-HUB 1 mqtt=1883",
                     b"SAFEFLOW-HUB 1 mqtt=abc root=safedor/v1", b"SAFEFLOW-HUB 1 mqtt=0 root=safedor/v1",
                     b"SAFEFLOW-HUB 1 mqtt=70000 root=safedor/v1", b"safeflow-hub 1 mqtt=1883 root=safedor/v1",
                     b"\xff\xfe"):
            self.assertIsNone(hub_beacon.parse_beacon(data), data)
        self.assertEqual(hub_beacon.parse_beacon(hub_beacon.beacon_payload(4242)), 4242)

    def test_address_filter(self):
        for a in ("172.20.10.2", "192.168.1.10", "10.0.0.5", "100.100.26.12"):
            self.assertTrue(hub_beacon.usable_ipv4(a), a)
        for a in ("127.0.0.1", "127.1.2.3", "169.254.10.20", "0.0.0.0", "224.0.0.1", "nonsense", "::1"):
            self.assertFalse(hub_beacon.usable_ipv4(a), a)
        for a in hub_beacon.local_ipv4():
            self.assertFalse(a.startswith(("127.", "169.254.")), a)

    def test_args(self):
        for bad in (["--interval", "0"], ["--mqtt-port", "0"], ["--mqtt-port", "70000"]):
            with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                hub_beacon.main(bad)


class BeaconOnTheWire(unittest.TestCase):
    def start_listener(self, port, count, timeout):
        p = subprocess.Popen([PY, "-B", "-u", BEACON, "--listen", "--beacon-port", str(port), "--count", str(count),
                              "--timeout", str(timeout)], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        self.addCleanup(lambda: p.poll() is None and p.kill())
        first = p.stdout.readline()
        self.assertIn("listening on UDP %d" % port, first)
        return p

    def test_loopback_repeated(self):
        port = free_udp_port()
        lis = self.start_listener(port, 3, 20)
        b = subprocess.Popen([PY, "-B", "-u", BEACON, "--mqtt-port", "18830", "--interval", "0.2", "--beacon-port",
                              str(port), "--iface", "127.0.0.1", "--dest", "127.0.0.1", "--verbose"],
                             stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        try:
            out, _ = lis.communicate(timeout=25)
        finally:
            b.kill()
            b.communicate()
        self.assertEqual(lis.returncode, 0, out)
        heard = [l for l in out.splitlines() if l.startswith("heard from 127.0.0.1:")]
        self.assertEqual(len(heard), 3, out)
        self.assertIn("SAFEFLOW-HUB 1 mqtt=18830 root=safedor/v1 -> broker 127.0.0.1:18830", heard[0])

    def test_listener_ignores_bad_packets(self):
        port = free_udp_port()
        lis = self.start_listener(port, 1, 10)
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        for data in (b"HELLO", b"SAFEFLOW-HUB 1 mqtt=1883 root=other/v1", b"SAFEFLOW-HUB 1 mqtt=1999 root=safedor/v1"):
            s.sendto(data, ("127.0.0.1", port))
            time.sleep(0.05)
        s.close()
        out, _ = lis.communicate(timeout=15)
        self.assertEqual(lis.returncode, 0, out)
        self.assertEqual(out.count("ignored from"), 2, out)
        self.assertIn("-> broker 127.0.0.1:1999", out)

    def test_listener_timeout_exit_1(self):
        lis = self.start_listener(free_udp_port(), 1, 1)
        out, _ = lis.communicate(timeout=10)
        self.assertEqual(lis.returncode, 1, out)

    def test_broadcast_from_every_interface(self):
        ips = hub_beacon.local_ipv4()
        if not ips:
            self.skipTest("no usable IPv4 address (offline)")
        port = free_udp_port()
        lis = self.start_listener(port, 1, 8)
        r = subprocess.run([PY, "-B", BEACON, "--once", "--beacon-port", str(port), "--mqtt-port", "4242"],
                           capture_output=True, text=True, timeout=15)
        self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
        for ip in ips:
            self.assertIn(ip, r.stdout)          # one socket per interface address
        self.assertNotIn("127.0.0.1", r.stdout)
        out, _ = lis.communicate(timeout=15)
        self.assertEqual(lis.returncode, 0, "broadcast not heard on this PC: " + out)
        src = out.split("heard from ", 1)[1].split(":", 1)[0]
        self.assertIn(src, ips)
        self.assertIn("-> broker %s:4242" % src, out)


# ------------------------------------------------------------------------------- band_netcfg
class NetcfgUnit(unittest.TestCase):
    def test_build_command(self):
        self.assertEqual(band_netcfg.build_command("net_show"), b'{"cmd":"net_show"}\n')
        self.assertEqual(band_netcfg.build_command("wifi_add", ssid="Tart", **{"pass": "x y"}),
                         b'{"cmd":"wifi_add","ssid":"Tart","pass":"x y"}\n')
        thai = band_netcfg.build_command("wifi_del", ssid="บ้าน")
        self.assertEqual(json.loads(thai.decode("utf-8"))["ssid"], "บ้าน")
        self.assertIn("บ้าน".encode("utf-8"), thai)   # raw UTF-8, not \\u escapes

    def test_match_reply(self):
        m = band_netcfg.match_reply
        self.assertEqual(m('# netcfg ok wifi_add slot=1 ssid="Tart"', "wifi_add")[0], "ok")
        self.assertIsNone(m("# netcfg ok wifi_del slot=0", "wifi_add"))
        self.assertIsNone(m("# netcfg ok wifi_addx", "wifi_add"))
        self.assertEqual(m("# netcfg err wifi_add bad_args\r", "wifi_add"), ("err", "wifi_add bad_args"))
        self.assertEqual(m("# netcfg err json bad_json", "wifi_add")[0], "err")       # generic error
        self.assertIsNone(m("# netcfg err mqtt_set bad_host", "wifi_add"))            # another command's
        self.assertEqual(m("# netcfg show wifi0=- mqtt=auto", "net_show")[0], "show")
        self.assertIsNone(m("# netcfg show wifi0=-", "wifi_clear"))
        self.assertIsNone(m('{"type":"telemetry"}', "net_show"))
        self.assertIsNone(m("# wifi up", "net_show"))

    def test_checks_match_firmware(self):
        ok_pw = ["12345678", "x" * 63, "a1B2" * 16, "รหัสผ่าน"]   # 64 hex digits = raw key; Thai = 24 bytes
        bad_pw = ["1234567", "x" * 64, "g" + "0" * 63, "x" * 65, "pass\tword", "รหัส" + "x" * 53]
        for pw in ok_pw:
            band_netcfg.check_password(pw)
        for pw in bad_pw:
            with self.assertRaises(band_netcfg.NetcfgError, msg=pw) as cm:
                band_netcfg.check_password(pw)
            self.assertNotIn(pw, str(cm.exception))
        band_netcfg.check_password("")   # open network
        for s in ("Tart", "x" * 32, "บ้าน 2.4G"):
            band_netcfg.check_ssid(s)
        for s in ("", "x" * 33, "a\nb", "บ" * 11):
            with self.assertRaises(band_netcfg.NetcfgError, msg=s):
                band_netcfg.check_ssid(s)
        for h in ("172.20.10.11", "hub-pc.local", "my_pc", "x" * 63):
            band_netcfg.check_host(h)
        for h in ("", "bad host", "-x", "x-", ".x", "x.", "x" * 64, "a:1883", "a/b"):
            with self.assertRaises(band_netcfg.NetcfgError, msg=h):
                band_netcfg.check_host(h)

    def test_redact(self):
        self.assertEqual(band_netcfg.redact('x "a\\"b" y', 'a"b'), "x \"(hidden)\" y")
        self.assertEqual(band_netcfg.redact("abc", ""), "abc")


class NetcfgAgainstStub(unittest.TestCase):
    def setUp(self):
        self.band = StubBand()
        self.addCleanup(self.band.close)

    def no_secret(self, *texts):
        for t in texts:
            self.assertNotIn(SECRET, t)
            self.assertNotIn(json.dumps(SECRET)[1:-1], t)

    def test_add_wifi_pass_env_and_show(self):
        code, out, err = run_cli(["--port", self.band.url, "add-wifi", "--ssid", "Tart iPhone", "--pass-env",
                                  "SF_TEST_PASS"], {"SF_TEST_PASS": SECRET})
        self.assertEqual(code, 0, out + err)
        self.assertIn('ok: wifi_add slot=0 ssid="Tart iPhone"', out)
        self.assertNotIn("decoy", out)
        self.no_secret(out, err)
        sent = [json.loads(l) for l in self.band.received]
        self.assertEqual(sent, [{"cmd": "wifi_add", "ssid": "Tart iPhone", "pass": SECRET}])
        self.assertEqual(self.band.received[0], json.dumps(sent[0], separators=(",", ":")).encode())
        code, out, err = run_cli(["--port", self.band.url, "show"])
        self.assertEqual(code, 0, out + err)
        self.assertTrue(out.startswith('band: wifi0="Tart iPhone" (pass set) wifi1=- wifi2=-'), out)
        self.no_secret(out, err)

    def test_verbose_never_shows_password(self):
        code, out, err = run_cli(["--port", self.band.url, "--verbose", "add-wifi", "--ssid", "Venue",
                                  "--pass-env", "SF_TEST_PASS"], {"SF_TEST_PASS": SECRET})
        self.assertEqual(code, 0, out + err)
        self.assertIn('> {"cmd":"wifi_add","ssid":"Venue","pass":"(hidden)"}', out)
        self.assertIn("telemetry", out)   # other lines are shown in --verbose, and skipped
        self.no_secret(out, err)

    def test_echoing_firmware_is_redacted(self):
        band = StubBand("echo")
        self.addCleanup(band.close)
        code, out, err = run_cli(["--port", band.url, "--verbose", "add-wifi", "--ssid", "Venue", "--pass-env",
                                  "SF_TEST_PASS"], {"SF_TEST_PASS": SECRET})
        self.assertEqual(code, 0, out + err)
        self.assertIn("# rx ", out)
        self.no_secret(out, err)

    def test_getpass_path(self):
        buf_out, buf_err = io.StringIO(), io.StringIO()
        with mock.patch.object(band_netcfg.getpass, "getpass", return_value=SECRET) as gp, \
                contextlib.redirect_stdout(buf_out), contextlib.redirect_stderr(buf_err):
            code = band_netcfg.main(["--port", self.band.url, "add-wifi", "--ssid", "Home"])
        self.assertEqual(code, 0, buf_out.getvalue() + buf_err.getvalue())
        gp.assert_called_once()
        self.assertNotIn(SECRET, gp.call_args[0][0])
        self.no_secret(buf_out.getvalue(), buf_err.getvalue())
        self.assertEqual(self.band.wifi, [("Home", SECRET)])

    def test_password_checks(self):
        for pw, why in (("", "empty password"), ("short7!", "too short"), ("x" * 65, "too long")):
            buf_out, buf_err = io.StringIO(), io.StringIO()
            with mock.patch.object(band_netcfg.getpass, "getpass", return_value=pw), \
                    contextlib.redirect_stdout(buf_out), contextlib.redirect_stderr(buf_err):
                code = band_netcfg.main(["--port", self.band.url, "add-wifi", "--ssid", "Home"])
            self.assertEqual(code, 1)
            self.assertIn(why, buf_err.getvalue())
            if pw:
                self.assertNotIn(pw, buf_out.getvalue() + buf_err.getvalue())
        self.assertEqual(self.band.received, [])   # nothing was sent
        code, out, err = run_cli(["--port", self.band.url, "add-wifi", "--ssid", "X", "--pass-env", "SF_UNSET_VAR_42"],
                                 {})
        self.assertEqual(code, 1)
        self.assertIn(band_netcfg.PASS_ENV_HELP, err)
        self.assertNotIn("SF_UNSET_VAR_42", out + err)   # the value is never echoed (it may be the password)
        code, out, err = run_cli(["--port", self.band.url, "add-wifi", "--ssid", "x" * 33, "--open"])
        self.assertEqual(code, 1)
        self.assertIn("SSID must be", err)

    def test_stray_password_never_echoed(self):
        # a password typed where a variable NAME / an option belongs (PowerShell expands --pass-env $env:WIFI_PASS;
        # --pass <pw> was taken as --pass-env <pw> by argparse prefix matching) is never printed back
        dummy = "DUMMYpw-9f3Q"
        cases = (["add-wifi", "--ssid", "Venue", "--pass-env", dummy],
                 ["add-wifi", "--ssid", "Venue", "--pass-env", "Has Space " + dummy],
                 ["add-wifi", "--ssid", "Venue", "--pass", dummy],
                 ["add-wifi", "--ssid", "Venue", "--pass=" + dummy],
                 ["add-wifi", "--ssid", "Venue", "--pass-e", dummy],
                 ["add-wifi", "--ssid", "Venue", dummy],
                 ["add-wifi", "--ssid", "Venue", "--open", dummy],
                 [dummy],
                 ["--timeout", dummy, "show"])
        for args in cases:
            code, out, err = run_cli(["--port", self.band.url] + args, {"SF_TEST_PASS": SECRET})
            self.assertIn(code, (1, 2), args)
            self.assertNotIn(dummy, out + err, args)
            self.no_secret(out, err)
            self.assertTrue("not shown" in err or band_netcfg.PASS_ENV_HELP in err, (args, err))
        self.assertEqual(self.band.received, [])   # nothing was sent

    def test_open_network(self):
        code, out, err = run_cli(["--port", self.band.url, "add-wifi", "--ssid", "Guest", "--open"])
        self.assertEqual(code, 0, out + err)
        self.assertEqual(json.loads(self.band.received[0]), {"cmd": "wifi_add", "ssid": "Guest", "pass": ""})

    def test_del_clear_mqtt_restart(self):
        self.band.wifi = [("A", "aaaaaaaa"), ("B", "bbbbbbbb")]
        code, out, err = run_cli(["--port", self.band.url, "del-wifi", "--ssid", "A"])
        self.assertEqual((code, out.splitlines()[0]), (0, 'ok: wifi_del ssid="A"'), err)
        code, out, err = run_cli(["--port", self.band.url, "del-wifi", "--ssid", "nope"])
        self.assertEqual(code, 1)
        self.assertIn("band refused: wifi_del not_found", err)
        code, out, err = run_cli(["--port", self.band.url, "clear-wifi"])
        self.assertEqual(code, 0, err)
        self.assertEqual(self.band.wifi, [])
        code, out, err = run_cli(["--port", self.band.url, "set-mqtt", "172.20.10.11", "--port", "18830"])
        self.assertEqual(code, 0, err)
        code, out, err = run_cli(["--port", self.band.url, "set-mqtt", "auto"])
        self.assertEqual(code, 0, err)
        code, out, err = run_cli(["--port", self.band.url, "set-mqtt", "10.0.0.9"])
        self.assertEqual(code, 0, err)
        code, out, err = run_cli(["--port", self.band.url, "restart"])
        self.assertEqual(code, 0, err)
        self.assertIn("restarts now", out)
        sent = [json.loads(l) for l in self.band.received]
        self.assertEqual(sent, [
            {"cmd": "wifi_del", "ssid": "A"}, {"cmd": "wifi_del", "ssid": "nope"}, {"cmd": "wifi_clear"},
            {"cmd": "mqtt_set", "host": "172.20.10.11", "port": 18830}, {"cmd": "mqtt_set", "host": "auto"},
            {"cmd": "mqtt_set", "host": "10.0.0.9", "port": 1883}, {"cmd": "net_reset"}])
        code, out, err = run_cli(["--port", self.band.url, "set-mqtt", "bad host"])
        self.assertEqual(code, 1)
        code, out, err = run_cli(["--port", self.band.url, "set-mqtt", "auto", "--port", "0"])
        self.assertEqual(code, 1)

    def test_silent_band_times_out(self):
        band = StubBand("silent")
        self.addCleanup(band.close)
        t = time.monotonic()
        code, out, err = run_cli(["--port", band.url, "--timeout", "1.5", "show"])
        self.assertEqual(code, 1)
        self.assertIn("no '# netcfg' answer to net_show", err)
        self.assertLess(time.monotonic() - t, 10)

    def test_loop_url_echo_is_ignored_and_hidden(self):
        # pyserial loop:// sends our own command line straight back: it is not an answer, and the
        # password in it is never shown, also with --verbose
        code, out, err = run_cli(["--port", "loop://", "--timeout", "1", "--verbose", "add-wifi", "--ssid", "Loop",
                                  "--pass-env", "SF_TEST_PASS"], {"SF_TEST_PASS": SECRET})
        self.assertEqual(code, 1)
        self.assertIn('"pass":"(hidden)"', out)
        self.no_secret(out, err)

    def test_port_required_and_bad_port(self):
        with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
            band_netcfg.main(["show"])
        port = free_tcp_ports(1)[0]
        code, out, err = run_cli(["--port", "socket://127.0.0.1:%d" % port, "show"])
        self.assertEqual(code, 1)
        self.assertIn("cannot open", err)


# ------------------------------------------------------------------------------- run-wifi.ps1
@unittest.skipUnless(powershells(), "no PowerShell")
class RunWifiScript(unittest.TestCase):
    def ps(self, *args, timeout=120):
        r = subprocess.run(["powershell.exe", "-NoProfile", "-ExecutionPolicy", "Bypass", "-File", RUN_WIFI] +
                           list(args), capture_output=True, text=True, timeout=timeout)
        return r.returncode, r.stdout + r.stderr

    def test_parses(self):
        check = ("$e = $null; [void][System.Management.Automation.Language.Parser]::ParseFile('%s', [ref]$null, "
                 "[ref]$e); if ($e.Count) { $e | ForEach-Object { $_.ToString() }; exit 1 }; 'parsed OK'"
                 % RUN_WIFI.replace("'", "''"))
        for ps in powershells():
            r = subprocess.run([ps, "-NoProfile", "-Command", check], capture_output=True, text=True, timeout=60)
            self.assertEqual(r.returncode, 0, ps + ": " + r.stdout + r.stderr)
            self.assertIn("parsed OK", r.stdout)

    def test_refuses_busy_ports(self):
        busy = socket.socket()
        busy.bind(("127.0.0.1", 0))
        busy.listen(1)
        self.addCleanup(busy.close)
        b = busy.getsockname()[1]
        free = free_tcp_ports(2)
        for args, name in ((["-BrokerPort", str(b), "-HubPort", str(free[0])], "broker"),
                           (["-BrokerPort", str(free[0]), "-HubPort", str(b)], "hub"),
                           (["-BrokerPort", str(free[0]), "-HubPort", str(free[1]), "-Sandbox", "-SandboxPort", str(b)],
                            "sandbox")):
            code, out = self.ps(*(args + ["-NoOpen", "-NoBeacon"]))
            self.assertEqual(code, 1, out)
            self.assertIn("Not starting: a port is already in use.", out)
            self.assertIn("port %d (%s) is already in use" % (b, name), out)
            self.assertNotIn("started ", out)
            for p in free:
                self.assertFalse(listening(p), out)

    def test_same_port_twice(self):
        p = free_tcp_ports(1)[0]
        code, out = self.ps("-BrokerPort", str(p), "-HubPort", str(p), "-CheckOnly")
        self.assertEqual(code, 1, out)
        self.assertIn("Ports must differ", out)

    def test_reuses_running_sandbox(self):
        server = os.path.join(os.path.dirname(os.path.dirname(HUB)), "proximity-3d", "tools", "server.py")
        sys_py = shutil.which("python")
        if not (os.path.isfile(server) and sys_py):
            self.skipTest("no proximity-3d server / python on PATH")
        a, b, sb = free_tcp_ports(3)
        srv = subprocess.Popen([sys_py, "-B", server, "--port", str(sb), "--quiet"], stdout=subprocess.DEVNULL,
                               stderr=subprocess.DEVNULL, cwd=os.path.dirname(os.path.dirname(server)))
        self.addCleanup(lambda: (srv.kill(), srv.wait()))
        for _ in range(80):
            if listening(sb):
                break
            time.sleep(0.25)
        ping = {}
        for _ in range(40):
            try:
                ping = json.loads(urllib.request.urlopen("http://127.0.0.1:%d/api/ping" % sb, timeout=3).read())
                break
            except OSError:
                time.sleep(0.25)
        code, out = self.ps("-BrokerPort", str(a), "-HubPort", str(b), "-Sandbox", "-SandboxPort", str(sb), "-CheckOnly")
        if (ping.get("proxsim") or {}).get("ok"):
            self.assertEqual(code, 0, out)
            self.assertIn("The Sandbox server already runs on %d and would be reused." % sb, out)
        else:   # a server that cannot do LIVE DATA is not reused
            self.assertEqual(code, 1, out)
            self.assertIn("cannot do LIVE DATA (proxsim not importable)", out)

    def test_sandbox_python_without_proxsim(self):
        # an explicit -SandboxPython that cannot import proxsim (no numpy) is refused: LIVE DATA would answer 503
        r = subprocess.run([PY, "-c", "import numpy"], capture_output=True)
        if r.returncode == 0:
            self.skipTest("this python has numpy")
        a, b, sb = free_tcp_ports(3)
        code, out = self.ps("-BrokerPort", str(a), "-HubPort", str(b), "-Sandbox", "-SandboxPort", str(sb),
                            "-SandboxPython", PY, "-CheckOnly")
        self.assertEqual(code, 1, out)
        self.assertIn("cannot import proxsim", out)
        self.assertNotIn("Nothing started.", out)

    def test_firewall_ignores_virtual_adapters(self):
        a, b = free_tcp_ports(2)
        code, out = self.ps("-BrokerPort", str(a), "-HubPort", str(b), "-CheckOnly")
        self.assertEqual(code, 0, out)
        for line in out.splitlines():   # a VPN / virtual adapter is never checked, nor named in the admin command
            if line.startswith("Firewall (") and any(k in line for k in ("Tailscale", "vEthernet", "VirtualBox",
                                                                          "VMware", "OpenVPN", "ZeroTier")):
                self.assertIn("ignored (VPN / virtual adapter)", line)

    def test_check_only(self):
        a, b = free_tcp_ports(2)
        code, out = self.ps("-BrokerPort", str(a), "-HubPort", str(b), "-CheckOnly")
        self.assertEqual(code, 0, out)
        self.assertIn("This PC's IPv4 addresses", out)
        self.assertIn("Firewall", out)
        self.assertIn("Nothing started.", out)
        self.assertNotIn("127.0.0.1 ", out.split("IPv4 addresses", 1)[1].split("Firewall", 1)[0])
        self.assertFalse(listening(a) or listening(b))


@unittest.skipUnless(sys.platform == "win32" and shutil.which("powershell.exe"), "Windows only")
class RunWifiEndToEnd(unittest.TestCase):
    """Start everything on random ports, check broker + hub (+ Sandbox) answer, press Ctrl+C
    (a real CTRL_C_EVENT on the script's own hidden console) and check every child is gone."""

    @staticmethod
    def hear_beacon(mqtt_port, beacon_port, seconds=6):
        """True/False = the beacon for mqtt_port was / was not heard on UDP beacon_port; None = cannot bind."""
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            s.bind(("", beacon_port))
        except OSError:
            s.close()
            return None
        s.settimeout(0.5)
        end = time.monotonic() + seconds
        try:
            while time.monotonic() < end:
                try:
                    data, _ = s.recvfrom(2048)
                except (socket.timeout, ConnectionResetError):
                    continue
                if hub_beacon.parse_beacon(data) == mqtt_port:
                    return True
            return False
        finally:
            s.close()

    def test_start_and_ctrl_c(self):
        broker, hubp, sbp = free_tcp_ports(3)
        bport = free_udp_port()   # never the real 47883: a real band must not take this test broker for the hub
        tmp = tempfile.mkdtemp(prefix="wifi-e2e-")
        self.addCleanup(shutil.rmtree, tmp, True)
        log = os.path.join(tmp, "run.log")
        db = os.path.join(tmp, "e2e.db")
        si = subprocess.STARTUPINFO()
        si.dwFlags |= subprocess.STARTF_USESHOWWINDOW
        si.wShowWindow = 0  # SW_HIDE
        # The test runner may have Ctrl+C disabled (inherited "ignore Ctrl+C" flag, e.g. a new process group):
        # a small wrapper on the new console turns it back on for PowerShell and its children, like a terminal.
        wrapper = ("import ctypes, signal, subprocess, sys\n"
                   "ctypes.windll.kernel32.SetConsoleCtrlHandler(None, False)\n"
                   "p = subprocess.Popen(sys.argv[1:])\n"
                   "signal.signal(signal.SIGINT, signal.SIG_IGN)\n"
                   "sys.exit(p.wait())\n")
        base = getattr(sys, "_base_executable", sys.executable)
        with open(log, "w") as lf:
            ps = subprocess.Popen([base, "-c", wrapper, "powershell.exe", "-NoProfile", "-ExecutionPolicy", "Bypass",
                                   "-File", RUN_WIFI,
                                   "-BrokerPort", str(broker), "-HubPort", str(hubp), "-SandboxPort", str(sbp),
                                   "-BeaconPort", str(bport), "-Sandbox", "-NoOpen", "-Db", db],
                                  stdout=lf, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
                                  creationflags=subprocess.CREATE_NEW_CONSOLE, startupinfo=si)
        self.addCleanup(lambda: ps.poll() is None and subprocess.run(
            ["taskkill", "/PID", str(ps.pid), "/T", "/F"], capture_output=True))

        def read_log():
            with open(log, encoding="utf-8", errors="replace") as f:
                return f.read()

        deadline = time.monotonic() + 90
        while time.monotonic() < deadline and "Ctrl+C stops everything" not in read_log():
            self.assertIsNone(ps.poll(), read_log())
            time.sleep(0.5)
        out = read_log()
        self.assertIn("Ctrl+C stops everything", out)
        self.assertIn("Dashboard   : http://127.0.0.1:%d/" % hubp, out)
        self.assertIn("Sandbox     : http://127.0.0.1:%d/dist/proxsim-3d.html?hub=http://127.0.0.1:%d" % (sbp, hubp),
                      out)
        pids = [int(l.split("(pid ")[1].rstrip(")")) for l in out.splitlines() if l.startswith("started ")]
        self.assertEqual(len(pids), 4, out)   # broker, beacon, hub, sandbox
        self.assertIn("Beacon      : 'SAFEFLOW-HUB 1 mqtt=%d root=safedor/v1' every 2 s on UDP %d" % (broker, bport),
                      out)
        # offline (no usable IPv4 address) the beacon has nothing to send from: not checked then
        heard = self.hear_beacon(broker, bport) if hub_beacon.local_ipv4() else None
        if heard is not None:
            self.assertTrue(heard, "no beacon with mqtt=%d heard on UDP %d" % (broker, bport))

        # the hub is connected to the broker
        state = None
        for _ in range(40):
            state = json.loads(urllib.request.urlopen("http://127.0.0.1:%d/api/state" % hubp, timeout=3).read())
            src = [s for s in state.get("sources", []) if s.get("name") == "mqtt:127.0.0.1:%d" % broker]
            if src and src[0].get("connected"):
                break
            time.sleep(0.5)
        self.assertTrue(src and src[0]["connected"], state.get("sources"))
        ping = json.loads(urllib.request.urlopen("http://127.0.0.1:%d/api/ping" % sbp, timeout=3).read())
        self.assertIn("proximity-3d", str(ping.get("server")))

        # Ctrl+C on the script's console (a helper attaches to it; the base interpreter, not the venv launcher)
        helper = ("import ctypes, sys, time\n"
                  "k = ctypes.windll.kernel32\n"
                  "k.FreeConsole()\n"
                  "if not k.AttachConsole(int(sys.argv[1])): sys.exit(2)\n"
                  "k.SetConsoleCtrlHandler(None, True)\n"
                  "ok = k.GenerateConsoleCtrlEvent(0, 0)\n"
                  "time.sleep(0.5)\n"
                  "sys.exit(0 if ok else 3)\n")
        r = subprocess.run([base, "-c", helper, str(ps.pid)], capture_output=True, timeout=30,
                           creationflags=subprocess.DETACHED_PROCESS)
        self.assertEqual(r.returncode, 0, r)
        ps.wait(timeout=60)
        out = read_log()
        for name in ("broker", "beacon", "hub", "sandbox"):
            self.assertTrue("stopped %s (pid" % name in out or "%s ended (pid" % name in out, out)
        time.sleep(1.0)
        for p in (broker, hubp, sbp):
            self.assertFalse(listening(p), "port %d still open\n%s" % (p, out))
        q = subprocess.run(["powershell.exe", "-NoProfile", "-Command",
                            "Get-CimInstance Win32_Process | Where-Object { $_.ProcessId -ne $PID -and ("
                            "$_.CommandLine -like '*--port %d*' -or $_.CommandLine -like '*--port %d*' -or "
                            "$_.CommandLine -like '*--port %d*') } | "
                            "ForEach-Object { $_.ProcessId }" % (broker, hubp, sbp)],
                           capture_output=True, text=True, timeout=60)
        self.assertEqual(q.stdout.strip(), "", "child processes left: " + q.stdout)
        for pid in pids:
            q = subprocess.run(["tasklist", "/FI", "PID eq %d" % pid, "/NH"], capture_output=True, text=True)
            self.assertNotIn(" %d " % pid, q.stdout)


if __name__ == "__main__":
    unittest.main(verbosity=2)
