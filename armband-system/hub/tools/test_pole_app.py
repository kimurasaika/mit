"""Local receiver tests without a radio. Run python -I -B tools/test_pole_app.py."""
import asyncio
import json
from pathlib import Path
import sys
import unittest
from unittest.mock import patch
from urllib.error import HTTPError
from urllib.request import Request, urlopen

sys.path.insert(0, str(Path(__file__).resolve().parent))
import pole_app as app


class PoleTests(unittest.TestCase):
    def test_link(self):
        self.assertEqual(app.parse_link("http://192.168.1.12:8098/pole?id=phone-1&token=test"),
                         ("192.168.1.12","test"))
        for url in ("", "http://192.168.1.1:8098/pole", "http://example.org:8098/pole?token=test",
                    "http://user@192.168.0.1:8098/pole?token=test",
                    "http://192.168.1.2:8081/pole?token=test"):
            with self.assertRaises(ValueError):
                app.parse_link(url)

    def test_venue_subnet(self):
        from types import SimpleNamespace
        import ipaddress
        local = SimpleNamespace(is_IPv4=True, ip="192.0.2.7", network_prefix=24)
        fake = SimpleNamespace(get_adapters=lambda: [SimpleNamespace(ips=[local])])
        with patch.dict(sys.modules, {"ifaddr":fake}), patch.object(
                ipaddress.IPv4Address, "is_global", new=True):
            self.assertEqual(app.lan_ip("192.0.2.21"), "192.0.2.21")
            for ip in ("192.0.2.255", "192.0.2.0", "192.0.3.7"):
                with self.assertRaises(ValueError):
                    app.lan_ip(ip)

    def test_local_ui(self):
        c = app.Console()
        server = app.dashboard(c)
        self.addCleanup(server.server_close)
        self.addCleanup(server.shutdown)
        base = "http://127.0.0.1:%d" % server.server_port
        with urlopen(base, timeout=3) as response:
            self.assertNotIn(c.key.encode(), response.read())
        with self.assertRaises(HTTPError) as err:
            urlopen(base+"/start", b"{}", timeout=3)
        self.assertEqual(err.exception.code,403)
        req = Request(base+"/start", json.dumps(dict(number=3,preview=True)).encode(),
                      {"X-Session":c.key})
        with urlopen(req,timeout=3) as response:
            self.assertTrue(json.load(response)["ok"])
        self.assertEqual(c.commands.get_nowait(),(3,True,None))

    def test_preview(self):
        async def exercise():
            c = app.Console()
            job = asyncio.create_task(c.session(2,True,None))
            await asyncio.sleep(.02)
            self.assertEqual(c.state["status"],"preview")
            self.assertEqual(c.state["number"],2)
            self.assertEqual(c.state["sent"],0)
            self.assertIsNone(c.map)
            job.cancel()
            await asyncio.gather(job,return_exceptions=True)
        asyncio.run(exercise())

    def test_three_receivers(self):
        data = app.bm.decode((app.HERE/"room.workshop.example.json").read_bytes())
        state = app.bm.Map(data,None,dev=app.DEV)
        server = app.bm.start_web(state,"test-only",port=0)
        self.addCleanup(server.server_close)
        self.addCleanup(server.shutdown)
        row = dict(dev=app.DEV,d=2.1,rssi=-66,n=5,nexp=2.2,A=-59,calibrated=False)
        with patch.object(app,"PORT",server.server_port):
            self.assertEqual(app.transmit("127.0.0.1","bad",2,[row]),"denied")
            for number in (1,2,3):
                self.assertEqual(app.transmit("127.0.0.1","test-only",number,[row]),"online")
                band = state.tick({})["bands"][0]
                self.assertEqual(len(band["rings"]),number)
                self.assertEqual(band["mode"],"ring" if number == 1 else "2d")
        self.assertNotIn("test-only",json.dumps(state.snapshot))


if __name__ == "__main__":
    unittest.main()
