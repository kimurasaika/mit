#!/usr/bin/env python3
"""SafeFlow hub discovery beacon (UDP broadcast). Standard library only.

The armband listens on UDP 47883 while MQTT is not connected. This tool tells it where the
MQTT broker is: every 2 s it broadcasts one ASCII line to 255.255.255.255:47883

    SAFEFLOW-HUB 1 mqtt=1883 root=safedor/v1

from every local IPv4 address (one socket bound per address, so Windows sends it on every
network: Wi-Fi, phone hotspot, Ethernet). The band takes the packet's SOURCE IP as the broker
host and mqtt=<port> as the broker port. 127.x and 169.254.x addresses are skipped; the address
list is scanned again every 10 s, so a hotspot joined later works without a restart.

  python tools/hub_beacon.py                       # broadcast for mqtt=1883 until Ctrl+C
  python tools/hub_beacon.py --mqtt-port 18830 --verbose
  python tools/hub_beacon.py --once                # one round, then exit (0 = sent on >= 1 address)
  python tools/hub_beacon.py --listen              # print beacons heard on UDP 47883 (testing)
  python tools/hub_beacon.py --listen --count 1 --timeout 10

Test-only options: --beacon-port (default 47883), --iface IP (only these addresses, no skip
rule), --dest (default 255.255.255.255).

The beacon carries no secret and stores nothing on the band: it is only a hint used while the
band's MQTT host is "auto". A fixed MQTT host set over USB (band_netcfg.py set-mqtt <ip>) always
wins over it.
"""
import argparse
import ipaddress
import socket
import sys
import time

BEACON_PORT = 47883
MAGIC = "SAFEFLOW-HUB 1 "
TOPIC_ROOT = "safedor/v1"
BROADCAST = "255.255.255.255"


def beacon_payload(mqtt_port, root=TOPIC_ROOT):
    """The exact beacon bytes: one ASCII line, no line ending."""
    port = int(mqtt_port)
    if not 1 <= port <= 65535:
        raise ValueError("mqtt port out of range: %r" % mqtt_port)
    return ("%smqtt=%d root=%s" % (MAGIC, port, root)).encode("ascii")


def parse_beacon(data, root=TOPIC_ROOT):
    """Return the MQTT port of a valid beacon, else None (same rules as the band:
    must start with 'SAFEFLOW-HUB 1 ', root must equal TOPIC_ROOT, mqtt=<1..65535>)."""
    try:
        text = data.decode("ascii") if isinstance(data, (bytes, bytearray)) else str(data)
    except UnicodeDecodeError:
        return None
    text = text.strip("\r\n")
    if not text.startswith(MAGIC):
        return None
    fields = {}
    for tok in text[len(MAGIC):].split():
        k, sep, v = tok.partition("=")
        if sep:
            fields[k] = v
    if fields.get("root") != root:
        return None
    port = fields.get("mqtt", "")
    if not port.isdigit():
        return None
    port = int(port)
    return port if 1 <= port <= 65535 else None


def usable_ipv4(addr):
    """True for an address the beacon should be sent from (not loopback / link-local / any)."""
    try:
        ip = ipaddress.IPv4Address(addr)
    except ValueError:
        return False
    return not (ip.is_loopback or ip.is_link_local or ip.is_unspecified or ip.is_multicast)


def local_ipv4():
    """Every local IPv4 address we can find with the standard library (sorted, filtered)."""
    found = set()
    host = socket.gethostname()
    try:
        for info in socket.getaddrinfo(host, None, socket.AF_INET):
            found.add(info[4][0])
    except OSError:
        pass
    try:
        found.update(socket.gethostbyname_ex(host)[2])
    except OSError:
        pass
    # the address of the default route (connect() on UDP sends nothing)
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.connect(("192.0.2.1", 9))
        found.add(s.getsockname()[0])
    except OSError:
        pass
    finally:
        s.close()
    return sorted((a for a in found if usable_ipv4(a)), key=lambda a: tuple(int(x) for x in a.split(".")))


def log(msg):
    print("[beacon] " + msg, flush=True)


class Beacon:
    def __init__(self, mqtt_port, beacon_port=BEACON_PORT, dest=BROADCAST, ifaces=None, verbose=False):
        self.payload = beacon_payload(mqtt_port)
        self.addr = (dest, beacon_port)
        self.fixed = list(ifaces) if ifaces else None
        self.verbose = verbose
        self.socks = {}  # local ip -> socket

    def scan(self):
        want = self.fixed if self.fixed is not None else local_ipv4()
        changed = False
        for ip in list(self.socks):
            if ip not in want:
                self.socks.pop(ip).close()
                changed = True
        for ip in want:
            if ip in self.socks:
                continue
            s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            try:
                s.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
                s.bind((ip, 0))
            except OSError as e:
                s.close()
                if self.verbose:
                    log("cannot use %s: %s" % (ip, e))
                continue
            self.socks[ip] = s
            changed = True
        if changed:
            log("sending from: %s" % (", ".join(sorted(self.socks)) or "(no usable IPv4 address yet)"))
        return sorted(self.socks)

    def send(self):
        sent = []
        for ip, s in list(self.socks.items()):
            try:
                s.sendto(self.payload, self.addr)
                sent.append(ip)
            except OSError as e:  # adapter went away: drop it, the next scan adds it back if it returns
                log("send from %s failed (%s): dropped until the next scan" % (ip, e))
                self.socks.pop(ip).close()
        if self.verbose:
            log("%s -> %s:%d via %s" % (self.payload.decode(), self.addr[0], self.addr[1],
                                         ", ".join(sent) or "-"))
        return sent

    def close(self):
        for s in self.socks.values():
            s.close()
        self.socks.clear()


def run_beacon(a):
    b = Beacon(a.mqtt_port, a.beacon_port, a.dest, a.iface, a.verbose)
    try:
        b.scan()
        if a.once:
            sent = b.send()
            log("sent once from %d address(es): %s" % (len(sent), ", ".join(sent) or "-"))
            return 0 if sent else 1
        log("'%s' every %g s to %s:%d (Ctrl+C to stop)"
            % (b.payload.decode(), a.interval, a.dest, a.beacon_port))
        next_scan = time.monotonic() + a.rescan
        while True:
            b.send()
            time.sleep(a.interval)
            if time.monotonic() >= next_scan:
                b.scan()
                next_scan = time.monotonic() + a.rescan
    except KeyboardInterrupt:
        return 0
    finally:
        b.close()


def run_listen(a):
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    try:
        s.bind(("", a.beacon_port))
    except OSError as e:
        print("cannot listen on UDP %d: %s" % (a.beacon_port, e), file=sys.stderr)
        return 1
    s.settimeout(0.5)
    print("listening on UDP %d (Ctrl+C to stop)" % a.beacon_port, flush=True)
    good = 0
    end = time.monotonic() + a.timeout if a.timeout else None
    try:
        while end is None or time.monotonic() < end:
            try:
                data, (src, sport) = s.recvfrom(2048)
            except socket.timeout:
                continue
            except ConnectionResetError:  # Windows: ICMP port unreachable from an earlier send
                continue
            port = parse_beacon(data)
            if port is None:
                print("ignored from %s:%d: %r" % (src, sport, data[:120]), flush=True)
                continue
            good += 1
            print("heard from %s:%d: %s -> broker %s:%d"
                  % (src, sport, data.decode("ascii").strip(), src, port), flush=True)
            if a.count and good >= a.count:
                return 0
    except KeyboardInterrupt:
        return 0
    finally:
        s.close()
    return 0 if good else 1


def main(argv=None):
    p = argparse.ArgumentParser(description="SafeFlow hub discovery beacon (UDP broadcast)")
    p.add_argument("--mqtt-port", type=int, default=1883, help="MQTT broker port to announce (default 1883)")
    p.add_argument("--interval", type=float, default=2.0, help="seconds between beacons (default 2)")
    p.add_argument("--rescan", type=float, default=10.0, help="seconds between address scans (default 10)")
    p.add_argument("--once", action="store_true", help="send one round, then exit")
    p.add_argument("--verbose", action="store_true", help="print every beacon sent")
    p.add_argument("--listen", action="store_true", help="print beacons heard instead of sending")
    p.add_argument("--count", type=int, default=0, help="listen: exit 0 after N valid beacons")
    p.add_argument("--timeout", type=float, default=0, help="listen: give up after N s (exit 1 if none heard)")
    p.add_argument("--beacon-port", type=int, default=BEACON_PORT, help=argparse.SUPPRESS)
    p.add_argument("--iface", action="append", metavar="IP", help=argparse.SUPPRESS)
    p.add_argument("--dest", default=BROADCAST, help=argparse.SUPPRESS)
    a = p.parse_args(argv)
    if a.interval <= 0 or a.rescan <= 0:
        p.error("--interval and --rescan must be > 0")
    if not 1 <= a.mqtt_port <= 65535:
        p.error("--mqtt-port must be 1..65535")
    return run_listen(a) if a.listen else run_beacon(a)


if __name__ == "__main__":
    sys.exit(main())
