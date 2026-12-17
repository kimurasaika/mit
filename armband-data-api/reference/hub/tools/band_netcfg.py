#!/usr/bin/env python3
"""Set the SafeFlow armband's Wi-Fi and MQTT host over USB, once per venue (no reflash).

Needs pyserial (hub venv). The band must be plugged in by USB and no other program may hold
its COM port (close the hub's --serial, the PlatformIO monitor, Arduino IDE). Settings are kept
in the band's flash (NVS) and apply after `restart`.

  python tools/band_netcfg.py --port COM8 show
  python tools/band_netcfg.py --port COM8 add-wifi --ssid "Tart iPhone"      # asks the password (hidden)
  python tools/band_netcfg.py --port COM8 add-wifi --ssid Venue --pass-env WIFI_PASS
  python tools/band_netcfg.py --port COM8 add-wifi --ssid OpenNet --open     # network without password
  python tools/band_netcfg.py --port COM8 del-wifi --ssid Venue
  python tools/band_netcfg.py --port COM8 clear-wifi
  python tools/band_netcfg.py --port COM8 set-mqtt auto                      # find the PC by its beacon
  python tools/band_netcfg.py --port COM8 set-mqtt 172.20.10.11 --port 1883
  python tools/band_netcfg.py --port COM8 restart                            # apply now

Each command sends one JSON line (the band accepts these on USB serial only, never over MQTT)
and waits for the band's matching `# netcfg ok|err ...` / `# netcfg show ...` line; every other
line (telemetry, logs) is ignored. Exit code 0 = ok, 1 = error / no answer.

The Wi-Fi password is never printed, logged or put on the command line: it is read with getpass
or from an environment variable named by --pass-env.
"""
import argparse
import getpass
import json
import os
import re
import sys
import time

SSID_MAX = 32   # bytes, 802.11
PASS_MAX = 64   # firmware limit (WPA2: 8..63 characters, or 64 hex digits)
PASS_MIN = 8
HOST_MAX = 63
SETTLE_S = 0.4  # lines that arrive this soon after opening the port are dropped before the command is sent
KNOWN_CMDS = ("net_show", "wifi_add", "wifi_del", "wifi_clear", "mqtt_set", "net_reset")
REPLY_RE = re.compile(r"(?:^|\s)# netcfg (ok|err|show)\b ?(.*)$")
HIDDEN = "(hidden)"
ENV_NAME_RE = re.compile(r"[A-Za-z_][A-Za-z0-9_]*")
PASS_ENV_HELP = ("--pass-env takes the NAME of an environment variable that is set (e.g. WIFI_PASS), not the "
                 "password itself (the value given is not shown)")


class NetcfgError(Exception):
    pass


class _Parser(argparse.ArgumentParser):
    """argparse that never echoes a stray value in its error message: a value typed in the wrong place
    (`--pass <pw>`, a bare `<pw>`, `--pass-env $env:WIFI_PASS` expanded by the shell) may be the password.
    add_subparsers() builds the sub-command parsers with this class too."""
    _ECHO = re.compile(r"(unrecognized arguments|invalid choice|unknown parser|invalid \S+ value):.*", re.S)

    def error(self, message):
        message = self._ECHO.sub(lambda m: m.group(1) + " (not shown: one may be a password; use --pass-env VAR "
                                 "or let it ask)", message)
        super().error(message)


def build_command(name, **fields):
    """The exact JSON line sent to the band (UTF-8, compact, newline-terminated)."""
    obj = {"cmd": name}
    obj.update(fields)
    return (json.dumps(obj, ensure_ascii=False, separators=(",", ":")) + "\n").encode("utf-8")


def redact(text, secret):
    if secret:
        text = text.replace(secret, HIDDEN)
        # also the JSON-escaped form, in case a line echoes the command back
        esc = json.dumps(secret, ensure_ascii=False)[1:-1]
        if esc != secret:
            text = text.replace(esc, HIDDEN)
    return text


def match_reply(line, cmd):
    """('ok'|'err'|'show', rest) when `line` answers `cmd`, else None."""
    m = REPLY_RE.search(line.rstrip("\r\n"))
    if not m:
        return None
    kind, rest = m.group(1), m.group(2).strip()
    if kind == "show":
        return (kind, rest) if cmd == "net_show" else None
    first = rest.split(" ", 1)[0] if rest else ""
    if kind == "ok":
        return (kind, rest) if first == cmd else None
    # err: ours, or a generic one that names no known command (e.g. a JSON parse error)
    if first == cmd or first not in KNOWN_CMDS:
        return (kind, rest)
    return None


def open_port(port, baud, timeout):
    try:
        import serial
    except ImportError:
        raise NetcfgError("needs pyserial: pip install -r requirements.txt (or use the hub venv python)")
    try:
        s = serial.serial_for_url(port, do_not_open=True)
        s.baudrate, s.timeout, s.write_timeout = baud, 0.2, timeout
        if not port.startswith(("socket://", "rfc2217://", "loop://")):
            s.dtr = False  # do not hold the ESP32 in reset / boot mode (same as hub.py --serial)
            s.rts = False
        s.open()
    except Exception as e:  # serial.SerialException, ValueError, OSError
        raise NetcfgError("cannot open %s: %s (is another program using it? close the hub / serial monitor)"
                          % (port, e))
    return s


def transact(ser, line, cmd, timeout, secret="", verbose=False, out=None):
    """Send one command line, return (kind, rest) of the band's reply. Raises NetcfgError on timeout."""
    out = out or sys.stdout
    # old telemetry / logs (and anything printed right after the port opened) must not be taken as the answer
    quiet_end = time.monotonic() + SETTLE_S
    while time.monotonic() < quiet_end:
        ser.read(ser.in_waiting or 1)
    try:
        ser.reset_input_buffer()
    except Exception:
        pass
    if verbose:
        print("> " + redact(line.decode("utf-8").rstrip("\n"), secret), file=out, flush=True)
    ser.write(line)
    ser.flush()
    buf = b""
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        chunk = ser.read(ser.in_waiting or 1)
        if not chunk:
            continue
        buf += chunk
        while b"\n" in buf:
            raw, buf = buf.split(b"\n", 1)
            text = raw.decode("utf-8", "replace").rstrip("\r")
            reply = match_reply(text, cmd)
            if reply:
                return reply
            if verbose and text.strip():
                print("  " + redact(text, secret)[:200], file=out, flush=True)
        if len(buf) > 65536:
            buf = b""
    raise NetcfgError("no '# netcfg' answer to %s within %g s (is the firmware new enough? right port?)"
                      % (cmd, timeout))


def read_password(a):
    if a.open:
        return ""
    if a.pass_env is not None:
        # never echo a.pass_env: when the shell expanded $env:WIFI_PASS it IS the password
        if not ENV_NAME_RE.fullmatch(a.pass_env) or a.pass_env not in os.environ:
            raise NetcfgError(PASS_ENV_HELP)
        pw = os.environ[a.pass_env]
    else:
        pw = getpass.getpass("Wi-Fi password for %s (hidden): " % a.ssid)
    if pw == "":
        raise NetcfgError("empty password: use --open for a network without a password")
    return pw


# Same rules as the firmware (lib/netcfg checkSsid / checkPass / checkHost), so a bad value fails here
# before anything is sent. Lengths are UTF-8 bytes.
def _has_ctl(s):
    return any(ord(ch) < 32 or ord(ch) == 127 for ch in s)


def check_ssid(ssid):
    n = len(ssid.encode("utf-8"))
    if n == 0 or n > SSID_MAX:
        raise NetcfgError("SSID must be 1..%d bytes (got %d)" % (SSID_MAX, n))
    if _has_ctl(ssid):
        raise NetcfgError("SSID has a control character")


def check_password(pw):
    if pw == "":
        return
    n = len(pw.encode("utf-8"))
    if n > PASS_MAX:
        raise NetcfgError("password too long (max %d bytes)" % PASS_MAX)
    if n < PASS_MIN:
        raise NetcfgError("password too short: WPA2 needs at least %d characters" % PASS_MIN)
    if _has_ctl(pw):
        raise NetcfgError("password has a control character")
    if n == PASS_MAX and not all(ch in "0123456789abcdefABCDEF" for ch in pw):
        raise NetcfgError("a %d-character password must be a raw key in hex digits" % PASS_MAX)


def check_host(host):
    ok = re.fullmatch(r"[A-Za-z0-9._-]{1,%d}" % HOST_MAX, host)
    if not ok or host[0] in ".-" or host[-1] in ".-":
        raise NetcfgError("bad MQTT host %r (an IP like 172.20.10.11 or a name: letters, digits, . - _)" % host)


def make_request(a):
    """(cmd name, JSON line bytes, secret) for the chosen sub-command."""
    if a.action == "show":
        return "net_show", build_command("net_show"), ""
    if a.action == "add-wifi":
        check_ssid(a.ssid)
        pw = read_password(a)
        check_password(pw)
        return "wifi_add", build_command("wifi_add", ssid=a.ssid, **{"pass": pw}), pw
    if a.action == "del-wifi":
        check_ssid(a.ssid)
        return "wifi_del", build_command("wifi_del", ssid=a.ssid), ""
    if a.action == "clear-wifi":
        return "wifi_clear", build_command("wifi_clear"), ""
    if a.action == "set-mqtt":
        host = a.host.strip()
        if host.lower() == "auto":
            fields = {"host": "auto"}
            if a.port_mqtt is not None:
                fields["port"] = a.port_mqtt
        else:
            check_host(host)
            fields = {"host": host, "port": 1883 if a.port_mqtt is None else a.port_mqtt}
        if "port" in fields and not 1 <= fields["port"] <= 65535:
            raise NetcfgError("MQTT port must be 1..65535")
        return "mqtt_set", build_command("mqtt_set", **fields), ""
    if a.action == "restart":
        return "net_reset", build_command("net_reset"), ""
    raise NetcfgError("unknown action %r" % a.action)


def parse_args(argv):
    # allow_abbrev=False everywhere: else `--pass <pw>` is taken as `--pass-env <pw>`
    p = _Parser(
        description="Set the SafeFlow armband's Wi-Fi / MQTT host over USB serial.",
        epilog="The password is never printed. Settings apply after 'restart'.", allow_abbrev=False)
    p.add_argument("--port", required=True, metavar="COMx", help="the band's USB serial port, e.g. COM8")
    p.add_argument("--baud", type=int, default=115200)
    p.add_argument("--timeout", type=float, default=5.0, help="seconds to wait for the answer (default 5)")
    p.add_argument("--verbose", action="store_true", help="show the line sent (password hidden) and other lines")
    sub = p.add_subparsers(dest="action", required=True)
    sub.add_parser("show", help="print the saved networks and the MQTT setting", allow_abbrev=False)
    s = sub.add_parser("add-wifi", help="add or replace a Wi-Fi network (up to 3, newest tried first)",
                       allow_abbrev=False)
    s.add_argument("--ssid", required=True)
    g = s.add_mutually_exclusive_group()
    g.add_argument("--pass-env", metavar="VAR",
                   help="NAME of the environment variable that holds the password (e.g. WIFI_PASS), not the password")
    g.add_argument("--open", action="store_true", help="network without a password")
    s = sub.add_parser("del-wifi", help="forget one saved network", allow_abbrev=False)
    s.add_argument("--ssid", required=True)
    sub.add_parser("clear-wifi", help="forget every saved network (the compiled one stays)", allow_abbrev=False)
    s = sub.add_parser("set-mqtt", help="MQTT host: auto (beacon) or a fixed IP / name", allow_abbrev=False)
    s.add_argument("host", help="auto, or e.g. 172.20.10.11")
    s.add_argument("--port", "--mqtt-port", dest="port_mqtt", type=int, default=None,
                   help="MQTT port (default 1883); after the host, so it is not the COM port")
    sub.add_parser("restart", help="restart the band so new settings apply", allow_abbrev=False)
    return p.parse_args(argv)


def main(argv=None):
    a = parse_args(argv)
    secret = ""
    try:
        cmd, line, secret = make_request(a)
        ser = open_port(a.port, a.baud, a.timeout)
        try:
            kind, rest = transact(ser, line, cmd, a.timeout, secret, a.verbose)
        finally:
            ser.close()
    except NetcfgError as e:
        print("error: " + redact(str(e), secret), file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        return 1
    text = redact(rest, secret)
    if kind == "show":
        print("band: " + text)
        return 0
    if kind == "ok":
        print("ok: " + text)
        if cmd == "net_reset":
            print("the band restarts now; unplug USB when it is back on Wi-Fi")
        elif cmd in ("wifi_add", "wifi_del", "wifi_clear", "mqtt_set"):
            print("saved; it applies after: band_netcfg.py --port %s restart" % a.port)
        return 0
    print("band refused: " + text, file=sys.stderr)
    return 1


if __name__ == "__main__":
    sys.exit(main())
