"""Double-click SafeFlow pole console. Run directly with Python + bleak.
Only the host accepts LAN traffic, using the existing token-protected map server.
"""
import asyncio
import http.client
import ipaddress
import json
import math
from pathlib import Path
import queue
import secrets
import socket
import sys
import threading
import time
from urllib.parse import parse_qs, quote, urlsplit
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import ble_map as bm
import ble_range as br

HERE = Path(__file__).resolve().parent
JUDGE = HERE if (HERE / "live-map.html").exists() else HERE.parents[2] / "judge-view"
DEV = "arm-fab0"
IDS = {1:"main", 2:"pc-2", 3:"phone-1"}
PORT = 8098
HOME = Path.home() / ".safeflow" / "pole"
NETWORKS = tuple(map(ipaddress.ip_network, ("10.0.0.0/8","172.16.0.0/12","192.168.0.0/16","127.0.0.0/8")))


def on_local_subnet(ip):
    """Some venue routers use non-RFC1918 addresses. Require a directly attached LAN."""
    if not ip.is_global or ip.is_multicast:
        return False
    try:
        import ifaddr
        for adapter in ifaddr.get_adapters():
            for local in adapter.ips:
                if not local.is_IPv4 or not 16 <= local.network_prefix <= 30:
                    continue
                network = ipaddress.ip_network((local.ip, local.network_prefix), strict=False)
                if ip in network and ip not in (network.network_address, network.broadcast_address):
                    return True
    except (ImportError, OSError, ValueError):
        pass
    return False


def lan_ip(value):
    ip = ipaddress.IPv4Address(value)
    if not any(ip in net for net in NETWORKS) and not on_local_subnet(ip):
        raise ValueError("Use the private Wi-Fi address from Pole 1.")
    return str(ip)


def addresses():
    candidates = []
    # UDP connect selects an interface without sending packets.
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            s.connect(("192.0.2.1", 80))
            candidates.append(s.getsockname()[0])
    except OSError:
        pass
    try:
        candidates.extend(socket.gethostbyname_ex(socket.gethostname())[2])
    except OSError:
        pass
    found = []
    for value in candidates:
        try:
            if not value.startswith("127.") and value not in found:
                found.append(lan_ip(value))
        except ValueError:
            pass
    return found


def parse_link(value):
    url = urlsplit(value.strip())
    if (url.scheme != "http" or url.username is not None or url.password is not None or
            url.path != "/pole" or url.port != PORT or not url.hostname):
        raise ValueError("Paste the complete phone link from Pole 1.")
    token = parse_qs(url.query).get("token", [""])[0]
    if not token or len(token) > 256:
        raise ValueError("Missing token. Copy a fresh link from Pole 1.")
    return lan_ip(url.hostname), token


def transmit(host, token, pole, rows):
    """Local IPv4 only. Do not follow redirects or use the system proxy."""
    try:
        host = lan_ip(host)  # Stop reporting if the user leaves the venue network.
    except ValueError:
        return "retry"
    conn = http.client.HTTPConnection(host, PORT, timeout=1.6)
    packet = dict(v=1, kind="pc", pole=IDS[pole], label=f"Pole {pole}", token=token, readings=rows)
    try:
        conn.request("POST", "/api/report", json.dumps(packet), {"Content-Type":"application/json"})
        result = conn.getresponse()
        if result.status == 403:
            return "denied"
        if result.status != 200:
            return "refused"
        reply = json.loads(result.read(2048))
        return "online" if reply["placed"] else "unplaced"
    except (OSError, ValueError, TypeError, KeyError, http.client.HTTPException):
        return "retry"
    finally:
        conn.close()


def room():
    path = HOME / "room.json"
    template = path if path.exists() else HERE / "room.workshop.example.json"
    data = bm.decode(template.read_bytes())
    if not path.exists():
        for n, key in IDS.items():
            data["poles"][key]["label"] = f"Pole {n}"
    return bm.Map(data, path, dev=DEV)


class Console:
    def __init__(self):
        self.commands = queue.Queue()
        self.key = secrets.token_urlsafe(24)
        self.state = dict(status="idle")
        self.last = time.monotonic()
        self.seen = False
        self.map = None
        self.token = None

    async def session(self, number, preview, target, scanner_cls=br.Scanner):
        scanner = server = None
        state = None
        self.state = dict(status="starting", number=number)
        try:
            if not preview and number == 1:
                state = room()
                self.token = secrets.token_urlsafe(12)
                try:
                    server = bm.start_web(state, self.token, "0.0.0.0", PORT)
                except OSError:
                    self.state = dict(status="error", message="Port 8098 is busy. Use the existing host link on other poles, or close the old map before hosting.")
                    return
                self.map = state

            shared = not preview and await asyncio.to_thread(bm.existing_rows, {}) is not None
            cal = br.load_cal(HOME / "ble_cal.json")
            c = cal.get(DEV, {})
            ranger = br.Ranger(c.get("A", br.DEFAULT_A), c.get("n", br.DEFAULT_N))

            def on_adv(dev, rssi, tx, name):
                if dev == DEV:
                    ranger.add(time.monotonic(), rssi)

            if not preview and not shared:
                scanner = scanner_cls(on_adv)
                try:
                    await scanner.start()
                except Exception:
                    self.state = dict(status="error", message="Bluetooth unavailable. Turn it on and allow Bluetooth access for this app or Terminal. Then try again.")
                    return
            started = time.monotonic()
            ips = addresses() if state else []
            sent = 0
            while True:
                now = time.monotonic()
                elapsed = now-started
                if preview:
                    rssi = round(-68 + 6*math.sin(elapsed*.65) + math.cos(elapsed*2))
                    rows = [dict(d=br.distance(rssi), rssi=rssi, n=6, calibrated=False)]
                    status = "preview"
                elif shared:
                    rows = await asyncio.to_thread(bm.existing_rows, cal)
                    if rows is None:
                        self.state = dict(status="error", message="The shared scanner stopped. Start this pole again to use Bluetooth directly.")
                        return
                    rows = [r for r in rows if r["dev"] == DEV]
                else:
                    rows = br.report_rows({DEV:ranger}, cal, now)
                extra = {}
                if state:
                    state.report(dict(v=1, pole="main", label="Pole 1", kind="pc", readings=rows), local=True)
                    acts = await asyncio.to_thread(bm.activity, "http://127.0.0.1:8081")
                    snap = await asyncio.to_thread(state.tick, acts)
                    if not ips or int(elapsed) % 10 == 0:
                        ips = addresses()
                    extra = dict(addresses=ips, peers=[IDS[n] in [p["id"] for p in snap["poles"] if p["online"]]
                                                      for n in IDS])
                    status = "hosting"
                elif not preview:
                    status = await asyncio.to_thread(transmit, *target, number, rows)
                if status in ("online", "unplaced", "hosting"):
                    sent += 1
                self.state = dict(status=status, number=number, source="Preview" if preview else
                                  "Shared BLE" if shared else "Bluetooth", sent=sent, elapsed=int(elapsed),
                                  reading=rows[0] if rows else None, **extra)
                await asyncio.sleep(max(.05, 1-(time.monotonic()-now)))
        except asyncio.CancelledError:
            raise
        except Exception:
            self.state = dict(status="error", message="The receiver stopped. Check Bluetooth and the network, then start again.")
        finally:
            self.map = self.token = None
            if server:
                await asyncio.to_thread(server.shutdown)
                server.server_close()
            if scanner:
                try:
                    await scanner.stop()
                except Exception:
                    pass

    async def run(self):
        task = None
        try:
            while time.monotonic()-self.last < (150 if self.seen else 90):
                await asyncio.sleep(.12)
                if self.commands.empty():
                    continue
                command = self.commands.get_nowait()
                if task:
                    task.cancel()
                    await asyncio.gather(task, return_exceptions=True)
                    task = None
                self.state = dict(status="idle")
                if command == "quit":
                    break
                if command != "stop":
                    task = asyncio.create_task(self.session(*command))
        finally:
            if task:
                task.cancel()
                await asyncio.gather(task, return_exceptions=True)


def dashboard(console):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def send(self, obj, code=200, mime="application/json"):
            data = obj if isinstance(obj, bytes) else json.dumps(obj).encode()
            self.send_response(code)
            self.send_header("Content-Type", mime)
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control","no-store")
            self.send_header("Referrer-Policy","no-referrer")
            self.send_header("X-Frame-Options","DENY")
            self.end_headers()
            self.wfile.write(data)

        def valid(self):
            return self.headers.get("Host") == f"127.0.0.1:{self.server.server_port}"

        def do_GET(self):
            if not self.valid():
                return self.send({},403)
            path = self.path.split("?",1)[0]
            if path == "/":
                return self.send((HERE / "pole.html").read_bytes(), 200, "text/html; charset=utf-8")
            if path == "/theme.css":
                return self.send((JUDGE/"theme.css").read_bytes(),200,"text/css")
            if path == "/map.html":
                folder = JUDGE if JUDGE == HERE else JUDGE / "views"
                return self.send((folder/"live-map.html").read_bytes(),200,"text/html; charset=utf-8")
            if path == "/api/map" and console.map:
                return self.send(console.map.snapshot)
            self.send({},404)

        def do_POST(self):
            edit = self.path == "/api/room"
            if not self.valid() or (not edit and self.headers.get("X-Session") != console.key):
                return self.send({},403)
            try:
                size = int(self.headers.get("Content-Length","0"))
                if not 1 <= size <= 4096:
                    raise ValueError
                data = bm.decode(self.rfile.read(size))
                if edit:
                    state = console.map
                    if not state or data.pop("token", None) != console.key:
                        return self.send({},403)
                    return self.send(state.edit(data))
                console.last = time.monotonic()
                console.seen = True
                if self.path == "/status":
                    return self.send(console.state)
                if self.path == "/link" and console.token:
                    ip = lan_ip(data.get("host",""))
                    if ip not in console.state.get("addresses",[]):
                        raise ValueError
                    return self.send(dict(link=f"http://{ip}:{PORT}/pole?id=phone-1&token="+quote(console.token)))
                if self.path == "/start":
                    n = data.get("number")
                    if type(n) != int or n not in IDS:
                        raise ValueError
                    preview = data.get("preview") is True
                    target = None if n == 1 or preview else parse_link(data["link"])
                    console.commands.put((n, preview, target))
                elif self.path in ("/stop","/quit"):
                    console.commands.put(self.path[1:])
                else:
                    return self.send({},404)
                self.send({"ok":True})
            except (TypeError, AttributeError, KeyError, ValueError, RecursionError):
                self.send({"error":"Check the join link from Pole 1."},400)

    server = ThreadingHTTPServer(("127.0.0.1",0),Handler)
    threading.Thread(target=server.serve_forever,daemon=True).start()
    return server


def check_package():
    """Smoke test the frozen app without opening a browser or using Bluetooth."""
    import bleak
    import ifaddr
    assert ifaddr.get_adapters
    if sys.platform == "win32":
        from bleak.backends.winrt.scanner import BleakScannerWinRT
        assert BleakScannerWinRT
    assert bleak.BleakScanner
    for asset in (HERE / "pole.html", HERE / "ble_map_pole.html", HERE / "room.workshop.example.json",
                  JUDGE / "theme.css", JUDGE / "live-map.html" if JUDGE == HERE else JUDGE / "views/live-map.html"):
        assert asset.is_file() and asset.stat().st_size > 0

    async def preview():
        c = Console()
        job = asyncio.create_task(c.session(2, True, None))
        await asyncio.sleep(.2)
        assert c.state["status"] == "preview" and c.state["reading"]["rssi"] < 0
        job.cancel()
        await asyncio.gather(job, return_exceptions=True)
    asyncio.run(preview())


def main():
    if "--self-test" in sys.argv:
        try:
            check_package()
        except Exception:
            if sys.stderr:
                raise
            sys.exit(2)
        return
    console = Console()
    server = dashboard(console)
    url = f"http://127.0.0.1:{server.server_port}/#{console.key}"
    try:
        if not webbrowser.open(url):
            if sys.platform == "win32":
                import ctypes
                ctypes.windll.user32.MessageBoxW(None, "Open this local address in a browser:\n"+url, "SafeFlow", 0)
            else:
                print("Open in a browser:", url)
        asyncio.run(console.run())
    except KeyboardInterrupt:
        pass
    finally:
        server.shutdown()
        server.server_close()


if __name__ == "__main__":
    main()
