"""Exercise a private loopback hub with synthetic samples. No board or MQTT connection."""
import json
import sys
import tempfile
import threading
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "armband-system/hub"))
import hub


def run(server, live):
    basic = live.subscribe()
    fast = live.subscribe(motion=True)
    dev = "arm-test"
    report = dict(v=1, type="telemetry", dev=dev, role="armband", seq=10, ts=2000, tsync=False,
                  arm_motion="still", pose="stand", state="worn", hr=72, risk="ok",
                  fall_st="none", sensors={"imu": True, "globe": False}, check=[],
                  amb=24.4, rh=54.3, hi=24.3, wbgt=None, sun=False, core=36.5)
    motion = dict(v=1, type="motion", dev=dev, base_seq=10, seq=1, ts=2250, tsync=False,
                  arm_motion="walking", state="worn", acc=[0.15, 0, 1], fall_st="none")

    def send(packet):
        live.ingest(json.dumps(packet), None, dev, packet["type"])

    send(motion)
    assert not live.devices
    send(report)
    first = live.devices[dev].copy()
    assert basic.get_nowait() == fast.get_nowait()
    send(motion)
    assert json.loads(fast.get_nowait())["arm_motion"] == "walking"
    send(motion)
    send(dict(motion, base_seq=9, seq=2))
    assert fast.empty() and basic.empty()
    for key in ("last_rx", "data_rx", "seq", "lost", "telemetry", "msgs"):
        assert first[key] == live.devices[dev][key], key
    live.unsubscribe(fast)
    live.unsubscribe(basic)
    assert not live.motion_subs
    print("PASS opt-in SSE, duplicate, stale base, telemetry age, counters and storage isolation")
    if "--browser" not in sys.argv:
        return
    from playwright.sync_api import sync_playwright
    with sync_playwright() as pw:
        opts = {"executable_path": sys.argv[2]} if len(sys.argv) > 2 else {}
        browser = pw.chromium.launch(**opts)
        page = browser.new_page()
        errors = []
        page.on("pageerror", lambda err: errors.append(str(err)))
        look = "skeleton" if "--skeleton" in sys.argv else "3d"
        page.goto(f"http://127.0.0.1:{server.server_port}/judge/views/live-band.html?mode=activity&look={look}")
        def expect(text):
            page.wait_for_function("s => document.querySelector('#nowMove').textContent === s",
                                   arg=text, timeout=4000)
        send(dict(report, seq=11))
        expect("Still")
        assert live.motion_subs
        assert "WBGT" not in page.locator("body").inner_text()
        assert "WBGT" not in page.locator("#p-est").inner_text()
        assert page.locator("#mRh").is_visible() and page.locator("#mRh").inner_text() == "54.3%"
        assert not page.locator("#mSkin").is_visible()
        assert page.locator("#mSun").inner_text() == "shade"
        assert "--" not in page.locator("#readings").inner_text()
        if look == "3d":
            page.wait_for_selector("#v3d canvas", timeout=6000)
        page.wait_for_timeout(1200)  # let initial shaders compile before timing
        page.evaluate("""() => {
            window.stamps = [];
            const el = document.querySelector('#nowMove');
            let last = el.textContent;
            new MutationObserver(() => {
              if (last !== el.textContent) {
                last = el.textContent;
                stamps.push([last, Date.now()]);
              }
            }).observe(el, {childList:true, subtree:true});
        }""")
        delays = []
        for n in range(2, 10):
            label = "Walking" if n % 2 == 0 else "Still"
            t = time.time_ns() // 1000000
            send(dict(motion, seq=n, base_seq=11, arm_motion=label.lower()))
            expect(label)
            name, at = page.evaluate("stamps.at(-1)")
            assert "250 ms" in page.locator("#imuAxes").get_attribute("title")
            assert name == label
            delays.append(at - t)
            page.wait_for_timeout(100)
        # Delay idle time explicitly. An incoming pose must update immediately,
        # and the intermediate pulse/skin packet must not advance the full report.
        page.evaluate("""() => {
          window.keepIdle = window.requestIdleCallback;
          window.requestIdleCallback = cb => { window.flushCards = cb; return 1; };
        }""")
        send(dict(motion, seq=10, base_seq=11, vitals=dict(hr=88, hr_ok=True, hr_q=.9, skin=35.2)))
        expect("Walking")
        page.wait_for_function("typeof window.flushCards === 'function'", timeout=2000)
        assert page.locator("#mHr").text_content() == "72"
        assert "full report" not in page.locator("#sub").text_content()
        page.evaluate("() => { window.requestIdleCallback=window.keepIdle; window.flushCards(); }")
        assert page.locator("#mHr").text_content() == "88"
        assert page.locator("#mSkin").is_visible()
        assert live.devices[dev]["telemetry"]["hr"] == 72
        # Refresh the normal report as hardware does every 2 s. A slow software
        # renderer can otherwise cross the 6 s offline boundary during this test.
        send(dict(report, seq=12))
        expect("Still")
        send(dict(motion, seq=11, base_seq=12))
        expect("Walking")
        expect("Still")  # missing fast stream falls back to the last full report
        assert not page.locator("#imuAxes svg").count()
        assert page.locator("#mHr").text_content() == "72"
        assert "motion delayed" in page.locator("#sub").text_content()
        send(dict(report, seq=13, arm_motion=None, state="removed", hr=None, core=None, rh=None))
        expect("Unknown")
        assert not page.locator("#mRh").is_visible()
        assert not page.locator("#mHr").is_visible()
        assert not page.locator("#p-est").is_visible()
        assert not errors, errors
        assert live.devices[dev]["lost"] == 0
        print("PASS live movement, fallback and off-arm, packet to DOM (ms)", look, delays)
        browser.close()


if __name__ == "__main__":
    with tempfile.TemporaryDirectory() as tmp:
        store = hub.Store(str(Path(tmp) / "hub.db"))
        live = hub.Hub(hub.parse_args(["--mqtt", "localhost:1883"]), store)
        with hub.ThreadingHTTPServer(("127.0.0.1", 0), hub.make_handler(live)) as server:
            threading.Thread(target=server.serve_forever, daemon=True).start()
            try:
                run(server, live)
            finally:
                live.stopping.set()
                server.shutdown()
                store.close()
