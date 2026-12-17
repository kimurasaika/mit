#!/usr/bin/env python3
"""End-to-end test of the SafeFlow "band over Wi-Fi" path WITHOUT the real board.

  fake band (MQTT, firmware message shapes) -> local MQTT broker (tools/local_broker.py)
  -> hub.py --mqtt -> proximity-3d Sandbox server (tools/server.py: live hub feed + "Drive with band")

Everything runs on free random 127.0.0.1 ports (never 1883 / 8080 / 8081 / 8765 / 8766), the hub uses
a temporary --db, no COM port is opened, and every process started here is stopped at the end.

Run it with the hub venv (paho-mqtt + amqtt), about 3 minutes:

  C:/Users/User/.venvs/safedor-hub/Scripts/python.exe tools/test_wifi_e2e.py
  ... --quick                skip the 25 s silent power-loss Last Will check (6b)
  ... --tmp DIR              parent folder for the run's temp files (hub db, logs); default: system temp
  ... --keep                 keep the run's temp folder even when everything passed
  ... --server-python PATH   Python that has numpy, for proximity-3d/tools/server.py (default: the
                             first 'python' / 'py' on PATH that imports numpy; without one the
                             Sandbox checks are skipped)

Checks: 1 band online / not sim / act+task updating + publish->hub latency; 2 fall events + fall_st in
the hub and the Sandbox band feed; 3 Sandbox drive speed from the band (walking > 0, still 0);
4 POST /api/cmd vibrate -> safedor/v1/<dev>/cmd at the band (round trip); 4b echo-ack: the broker sends the
band's own events back, every event is confirmed, and no echo (not even a command-shaped payload a peer puts
on the band's event topic) reaches the app as a command; 5 broker down 10 s -> hub and band reconnect by
themselves; 5b hub-only outage (a second hub behind a cuttable TCP proxy): a command the hub answers "not sent"
must not reach the band later; 6 Last Will (6a socket dropped, 6b silent power loss) -> hub offline; 7 band
Wi-Fi down 10 s: events held by the band arrive late (older ts, seq order) -> hub stores them, no crash (the
band notices the loss at once: a hotspot switched off sends a deauth); 7b band out of range, no deauth: the
band notices only after 6 s (ESP32 beacon timeout); what it published meanwhile got no echo, goes back to the
held ring at the loss and reaches the hub after the reconnect (duplicates allowed, counted: hub.py has no event
dedupe); 7c a second band on a network without internet (no NTP, tsync false): its held events are stored with
the hub's arrival time as t (INFO).

The fake band copies the firmware (src/drivers/net_link.cpp, lib/core/json_io.cpp,
lib/core/armband_app.cpp, lib/core/fall_flow.h): client id = device id, clean session, keepalive 15 s,
Last Will = retained {"v":1,"type":"status","dev":"<dev>","online":false} (QoS 1), every publish QoS 0
(PubSubClient), status retained, reconnect backoff 1 s doubling to 60 s, a fresh status after every
connect, subscribes <root>/<dev>/cmd and <root>/site/env, strict command parsing, ts = ms since boot with
tsync false until NTP syncs a few seconds after the first connect (the boot event is always tsync false). Events made while
MQTT is down are held (up to 8, oldest dropped, none older than 600 s, kept in stamp order like
lib/netcfg/netcfg.h HeldRing::insert) and published in order right after the next connect, before the new
status (net_link.cpp stashTx / publishHeld). Echo-ack (net_link.cpp trackSent / onMessage / requeueUnacked):
the band also subscribes to its own <root>/<dev>/event (QoS 0); each event it publishes waits in an
unconfirmed ring (8, full: the oldest is taken as delivered) until its exact bytes come back (ackThrough: that
entry and every older one are done); at a detected MQTT loss the unconfirmed events go back to the held ring
with their original stamps and are sent again after the reconnect; no echo for ECHO_WAIT (4 x keepalive)
while connected: tracking stops until the next connect. Echoes never reach the app (no command parsing). Its activity model is a stand-in (1 Hz ENMO samples: act = 10 s mean,
act_lvl = 60 s mean with the firmware cut points, task from the last 4 s); the message shapes are the
firmware's. Prints one PASS / FAIL / SKIP / INFO line per check; exit code 0 = no FAIL.
"""
import argparse
import collections
import json
import os
import queue
import shutil
import signal
import socket
import statistics
import struct
import subprocess
import sys
import tempfile
import threading
import time
import urllib.error
import urllib.request

HERE = os.path.dirname(os.path.abspath(__file__))
HUB_DIR = os.path.dirname(HERE)
PROJECT = os.path.dirname(os.path.dirname(HUB_DIR))       # 2026-12-MIT-BBL-AI-Robotics/
HUB_PY = os.path.join(HUB_DIR, "hub.py")
BROKER_PY = os.path.join(HERE, "local_broker.py")
SERVER_PY = os.path.join(PROJECT, "proximity-3d", "tools", "server.py")

ROOT = "safedor/v1"
DEV = "arm-e2e0"
RESERVED_PORTS = {1883, 8080, 8081, 8765, 8766}        # the owner's broker / hubs / sandbox servers
OPENER = urllib.request.build_opener(urllib.request.ProxyHandler({}))   # never a system proxy
STILL_G, WALK_G = 0.003, 0.12                          # ENMO (g) the fake IMU sees: standing, walking
WALK_S, STILL_S = 14.0, 14.0                           # phase lengths (s)
OUTAGE_S = 10.0                                        # broker down this long (check 5)
DETECT_S = 6.0                                         # 7b: band notices a Wi-Fi loss without deauth after this
DEV_NTP = "arm-e2e1"                                   # 7c: a second band that never gets NTP (tsync false)


def now_ms():
    return time.time() * 1000.0


def free_port():
    while True:
        s = socket.socket()
        s.bind(("127.0.0.1", 0))
        p = s.getsockname()[1]
        s.close()
        if p not in RESERVED_PORTS:
            return p


def port_open(port, timeout=0.3):
    try:
        with socket.create_connection(("127.0.0.1", port), timeout=timeout):
            return True
    except OSError:
        return False


def http(method, url, body=None, timeout=5.0):
    """-> (status or None, parsed JSON body or error text)."""
    data = None if body is None else json.dumps(body).encode("utf-8")
    req = urllib.request.Request(url, data=data, method=method,
                                 headers={"Content-Type": "application/json"} if data is not None else {})
    try:
        with OPENER.open(req, timeout=timeout) as r:
            return r.status, json.loads(r.read() or b"null")
    except urllib.error.HTTPError as e:
        try:
            return e.code, json.loads(e.read() or b"null")
        except ValueError:
            return e.code, None
    except (OSError, ValueError) as e:
        return None, "%s: %s" % (type(e).__name__, e)


def wait_for(fn, timeout, step=0.05):
    """Poll fn() until it returns a truthy value -> (value, seconds waited); (None, timeout) if never."""
    t0 = time.monotonic()
    while True:
        v = fn()
        if v:
            return v, time.monotonic() - t0
        if time.monotonic() - t0 >= timeout:
            return None, time.monotonic() - t0
        time.sleep(step)


def med_max(xs):
    if not xs:
        return "n=0"
    return "median %.0f ms, max %.0f ms (n=%d)" % (statistics.median(xs), max(xs), len(xs))


# ---------------------------------------------------------------------------------------------- processes
class Proc:
    """A child process in its own process group, output to a log file. stop() = Ctrl+Break (the hub and
    the Sandbox server shut down cleanly on it), then kill."""

    def __init__(self, name, cmd, log_path, env=None, cwd=None):
        self.name, self.cmd, self.log_path, self.env, self.cwd = name, cmd, log_path, env, cwd
        self.p = None
        self.log = None

    def start(self):
        self.log = open(self.log_path, "ab")
        kw = {}
        if os.name == "nt":
            kw["creationflags"] = subprocess.CREATE_NEW_PROCESS_GROUP
        else:
            kw["start_new_session"] = True
        self.p = subprocess.Popen(self.cmd, stdin=subprocess.DEVNULL, stdout=self.log, stderr=subprocess.STDOUT,
                                  env=self.env, cwd=self.cwd, **kw)
        return self

    def alive(self):
        return self.p is not None and self.p.poll() is None

    def kill(self):
        if self.alive():
            self.p.kill()
        if self.p is not None:
            try:
                self.p.wait(5)
            except subprocess.TimeoutExpired:
                pass

    def stop(self, grace=8.0):
        if self.alive():
            try:
                self.p.send_signal(signal.CTRL_BREAK_EVENT if os.name == "nt" else signal.SIGINT)
                self.p.wait(grace)
            except (OSError, ValueError, subprocess.TimeoutExpired):
                pass
        self.kill()
        if self.log is not None:
            self.log.close()
            self.log = None


# ---------------------------------------------------------------------------------------------- fake band
Pub = collections.namedtuple("Pub", "seq typ t obj")
# A message the app made: text = the exact JSON bytes sent, at = when it was made (band clock, monotonic s;
# net_link.cpp TxItem.at / the HeldRing stamp).
Item = collections.namedtuple("Item", "seq typ text retain obj at")


class HeldRing:
    """lib/netcfg/netcfg.h HeldRing (Cap entries, each with its stamp `at`); the caller locks."""

    def __init__(self, cap):
        self.cap = cap
        self.items = []
        self.dropped = 0

    def __len__(self):
        return len(self.items)

    def __iter__(self):
        return iter(list(self.items))

    def push(self, item):
        """Append; full: the oldest entry is dropped first."""
        if len(self.items) == self.cap:
            self.items.pop(0)
            self.dropped += 1
        self.items.append(item)

    def insert(self, item):
        """Stamp order, after every entry with the same or an older stamp. Full: the oldest entry is dropped
        (the new one, when it is the oldest: then False)."""
        k = len(self.items)
        while k > 0 and self.items[k - 1].at > item.at:
            k -= 1
        if len(self.items) == self.cap:
            self.dropped += 1
            if k == 0:
                return False
            self.items.pop(0)
            k -= 1
        self.items.insert(k, item)
        return True

    def _drop_stale(self, now, max_age):
        while self.items and now - self.items[0].at > max_age:
            self.items.pop(0)
            self.dropped += 1

    def front_at(self, now, max_age):
        """Entries older than max_age dropped (counted), then the oldest stamp; None = empty."""
        self._drop_stale(now, max_age)
        return self.items[0].at if self.items else None

    def pop(self, now, max_age):
        """Entries older than max_age dropped (counted), then the oldest entry; None = empty."""
        self._drop_stale(now, max_age)
        return self.items.pop(0) if self.items else None

    def ack_through(self, payload):
        """Delivery receipt: the first entry whose bytes equal payload and every entry older than it are removed.
        -> number removed (0 = no entry matches, nothing removed)."""
        for k, it in enumerate(self.items):
            if it.text.encode("utf-8") == payload:
                del self.items[:k + 1]
                return k + 1
        return 0

    def clear(self):
        self.items = []


class FakeBand:
    """A real-board armband on MQTT, as the firmware does it (see the module doc)."""
    KEEPALIVE_S = 15                    # config.h MQTT_KEEPALIVE_S
    CONNACK_TIMEOUT_S = 5.0             # config.h MQTT_SOCKET_TIMEOUT_S
    RETRY_MIN_S, RETRY_MAX_S = 1.0, 60.0   # config.h MQTT_RETRY_MIN_MS / MQTT_RETRY_MAX_MS
    TELEMETRY_S = 2.0                   # TELEMETRY_PERIOD_MS
    STATUS_S = 30.0                     # STATUS_PERIOD_MS
    HELD_MAX = 8                        # lib/netcfg/netcfg.h NET_HOLD_EVENTS (wifi-band SPEC section 4)
    HELD_MAX_AGE_S = 600                # NET_HOLD_MAX_MS (aged by the band's own clock, never by ts)
    ECHO_WAIT_S = 4 * KEEPALIVE_S       # net_link.cpp ECHO_WAIT_MS: no echo this long while connected -> stop tracking
    NTP_SYNC_S = 2.0                   # NTP synced this long after the first connect (SNTP starts at Wi-Fi up)
    FW = "0.1.0"
    FALL_DEMO_S = (5.0, 10.0)           # fall_flow.h FALL_FLOW_CHECK_DEMO_MS, FALL_FLOW_COUNTDOWN_DEMO_MS
    FALL_FIELD_S = (15.0, 30.0)         # FALL_FLOW_CHECK_MS, FALL_FLOW_COUNTDOWN_MS
    VIB_PATTERNS = ("caution", "warning", "danger", "test")
    # a XIAO S3 band like arm-fab0: LIS3DH + DHT20, no PPG / skin / globe, buzzer + button, no motor / OLED
    SENSORS = {"ppg": False, "skin": False, "imu": True, "amb": True, "globe": False}
    IO = {"vib": False, "buzzer": True, "button": True, "oled": False}

    def __init__(self, dev, host, port, hold_events=True, tsync=None):
        """tsync None = like the board with internet: ts = ms since boot and tsync false until NTP syncs
        NTP_SYNC_S after the first connect (the boot event is always false); True = synced from the start;
        False = never synced (a network without internet: the hub stamps every message with its receive time)."""
        import paho.mqtt.client as mqtt
        self.mqtt = mqtt
        self.dev, self.host, self.port, self.hold_events = dev, host, port, hold_events
        self.tsync_mode = tsync
        self.lock = threading.RLock()
        self.t_boot = time.monotonic()
        self.ntp_at = self.t_boot if tsync is True else None   # monotonic time NTP is synced (None = not yet)
        self.seq = 0
        self.level = STILL_G
        self.samples = collections.deque([STILL_G] * 60, maxlen=60)   # 1 Hz ENMO samples
        self.txq = collections.deque()
        self.held = HeldRing(self.HELD_MAX)       # net_link.cpp g_held
        self.unacked = HeldRing(self.HELD_MAX)    # g_unacked: events sent on this session, no echo yet
        self.ev_topic = "%s/%s/event" % (ROOT, dev)
        self.echo_sub = False                     # echoSub_: subscribed to ev_topic on this session
        self.echo_wait_from = 0.0                 # echoWaitFrom_ (monotonic s)
        self.echoes = 0                           # messages that came back on ev_topic
        self.echo_nomatch = 0                     # ... that matched no unconfirmed event (nothing removed)
        self.acked = 0                            # events confirmed by an echo (ackThrough)
        self.echo_gaveup = 0                      # ECHO_WAIT expired: tracking stopped until the next connect
        self.requeues = []                        # (wall ms, [seq, ...]) unconfirmed events held again at a loss
        self.inbound = queue.Queue()
        self.connected = False
        self.connect_flag = False
        self.pubs = []                  # Pub, in publish order
        self.cmds = []                  # (receive wall ms, topic, parsed JSON or raw text)
        self.links = []                 # (wall ms, "up" | "down" | "fail")
        self.dropped = 0                # telemetry / status built while MQTT was down (not sent, like the board)
        self.bad_cmds = 0
        self.fall_st, self.fall_src, self.fall_at = "none", None, None
        self.demo_until = None
        self.wifi_until = None
        self.detect_at = None           # 7b: the band notices the Wi-Fi loss at this monotonic time
        self.wifi_abort = False
        self.void = []                  # Pub handed to publish() on a link already dead, not noticed yet: never
                                        # arrive (events among them are re-sent once the loss is noticed)
        self.stop_ev = threading.Event()
        self.frozen = threading.Event()     # link dropped / power lost: nothing runs any more
        self.net_parked = threading.Event()
        self._connack = None
        self.c = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id=dev, clean_session=True,
                             protocol=mqtt.MQTTv311)
        will = json.dumps({"v": 1, "type": "status", "dev": dev, "online": False}, separators=(",", ":"))
        self.c.will_set("%s/%s/status" % (ROOT, dev), will, qos=1, retain=True)
        self.c.on_connect = self._on_connect
        self.c.on_message = self._on_message
        self.threads = [threading.Thread(target=self._net, name="band-net", daemon=True),
                        threading.Thread(target=self._app, name="band-app", daemon=True)]

    # ---- life cycle
    def start(self):
        for t in self.threads:
            t.start()
        return self

    def close(self):
        """Clean end of the test: DISCONNECT if still connected, then close the socket."""
        self.stop_ev.set()
        for t in self.threads:
            t.join(3)
        try:
            if self.connected and not self.frozen.is_set():
                self.c.disconnect()
        except Exception:  # noqa: BLE001
            pass
        self._close_socket()

    def _close_socket(self, abort=False):
        """Close the MQTT socket: FIN (abort=False) or RST (abort=True, SO_LINGER 0: no FIN)."""
        s = self.c.socket()
        if s is not None:
            try:
                if abort:
                    s.setsockopt(socket.SOL_SOCKET, socket.SO_LINGER,
                                 struct.pack("HH" if os.name == "nt" else "ii", 1, 0))
                else:
                    s.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            try:
                s.close()
            except OSError:
                pass

    def drop_link(self):
        """The TCP link dies without an MQTT DISCONNECT (board reset, Wi-Fi drop with a FIN): the broker
        sees the socket close at once and must publish the Last Will."""
        self.frozen.set()
        self.net_parked.wait(2)
        self._close_socket()

    def power_loss(self):
        """Battery dies / out of Wi-Fi range: nothing is sent any more and the socket is never closed. The
        broker only notices after 1.5 x keepalive and then publishes the Last Will."""
        self.frozen.set()

    # ---- MQTT (the firmware's network task)
    def _on_connect(self, client, userdata, flags, reason_code, properties=None):
        self._connack = not getattr(reason_code, "is_failure", False)

    def _on_message(self, client, userdata, msg):
        """net_link.cpp onMessage (runs in the network task, inside loop()): a message on our own event topic is
        the delivery receipt for the unconfirmed ring and never goes to the app; the rest goes to the app."""
        if msg.topic == self.ev_topic:
            with self.lock:
                self.echoes += 1
                n = self.unacked.ack_through(bytes(msg.payload))
                if n:
                    self.acked += n
                    self.echo_wait_from = time.monotonic()   # progress: restart the wait
                else:
                    self.echo_nomatch += 1
            return
        self.inbound.put((now_ms(), msg.topic, bytes(msg.payload)))

    def _echo_watch(self):
        """net_link.cpp run(), MQTT up: no echo for ECHO_WAIT while events wait for one -> the broker does not
        send a client's own messages back: they are taken as sent, no tracking until the next connect."""
        with self.lock:
            if self.echo_sub and len(self.unacked) and time.monotonic() - self.echo_wait_from > self.ECHO_WAIT_S:
                self.unacked.clear()
                self.echo_sub = False
                self.echo_gaveup += 1

    def _net(self):
        backoff, next_at = self.RETRY_MIN_S, time.monotonic()
        while not self.stop_ev.is_set():
            if self.frozen.is_set():
                self.net_parked.set()
                time.sleep(0.02)
                continue
            if self.wifi_until is not None:
                now = time.monotonic()
                if now < self.wifi_until:   # Wi-Fi gone: the TCP link dies, no DISCONNECT
                    if self.connected:
                        if now < self.detect_at:
                            # not noticed yet (no deauth): WiFi.status() is still WL_CONNECTED and PubSubClient
                            # publish() returns true once lwIP has the bytes: they go nowhere, no MQTT traffic, no
                            # echo; events wait in the unconfirmed ring
                            self._drain(void=True)
                            self._echo_watch()
                        else:
                            self._link_lost()
                            self._close_socket(abort=self.wifi_abort)
                    time.sleep(0.01)
                    continue
                self.wifi_until = None                   # Wi-Fi back: net_link.cpp tries MQTT at once
                backoff, next_at = self.RETRY_MIN_S, time.monotonic()
            if not self.connected:
                if time.monotonic() < next_at:
                    time.sleep(0.01)
                    continue
                if self._try_connect():
                    backoff = self.RETRY_MIN_S
                    if not self.connected:   # a held publish failed right after the connect (linkBroken)
                        next_at = time.monotonic() + backoff
                else:  # net_link.cpp tryMqtt: retry after the backoff, which doubles up to 60 s
                    next_at = time.monotonic() + backoff
                    backoff = min(backoff * 2, self.RETRY_MAX_S)
                continue
            rc = self.c.loop(timeout=0.01)
            if self.frozen.is_set():
                continue
            if rc != self.mqtt.MQTT_ERR_SUCCESS:
                self._link_lost()
                next_at = time.monotonic() + backoff
                continue
            self._drain()
            if not self.connected:           # a publish failed: linkBroken closed the session
                next_at = time.monotonic() + backoff
                continue
            self._echo_watch()

    def _link_lost(self):
        """net_link.cpp setLinkState(down): stashTx (queued events held, other queued messages dropped), then
        requeueUnacked: events sent on this session that the broker never echoed back go to the held ring with
        their own stamps (sent again after the next connect; a copy may then reach the hub twice)."""
        with self.lock:
            if not self.connected:
                return
            self.connected = False
            for item in self.txq:
                if item.typ == "event":
                    self.held.insert(item)
            self.txq.clear()
            now, back = time.monotonic(), []
            while True:
                it = self.unacked.pop(now, self.HELD_MAX_AGE_S)
                if it is None:
                    break
                self.held.insert(it)
                back.append(it.seq)
            self.unacked.clear()
            self.echo_sub = False
            if back:
                self.requeues.append((now_ms(), back))
        self.links.append((now_ms(), "down"))

    def _link_broken(self):
        """net_link.cpp linkBroken: a publish failed -> close the session; the loss is handled as above."""
        self._link_lost()
        self._close_socket()

    def wifi_down(self, seconds, detect_s=0.0):
        """The band's Wi-Fi drops for `seconds` (broker and hub stay up), then comes back.
        detect_s 0: the band notices at once (a hotspot switched off sends a deauth): link down, socket closed
        (FIN), events from then on held. detect_s > 0: out of range, no deauth: for detect_s the band still
        thinks MQTT is up (ESP32 beacon timeout ~6 s; a PC-side drop: PubSubClient keepalive, 15-30 s), so what
        it publishes then goes nowhere (self.void) and gets no echo; then the link is marked down (the
        unconfirmed events are held again) and the socket reset (RST, no FIN: a deterministic stand-in for a
        link whose packets just stop)."""
        now = time.monotonic()
        self.detect_at = now + min(max(0.0, detect_s), seconds)
        self.wifi_abort = detect_s > 0
        self.wifi_until = now + seconds

    def _try_connect(self):
        self._connack = None
        try:
            self.c.connect(self.host, self.port, keepalive=self.KEEPALIVE_S)
        except OSError:
            self.links.append((now_ms(), "fail"))
            return False
        t_end = time.monotonic() + self.CONNACK_TIMEOUT_S
        while self._connack is None and time.monotonic() < t_end and not self.frozen.is_set():
            if self.c.loop(timeout=0.05) != self.mqtt.MQTT_ERR_SUCCESS:
                break
        if not self._connack:
            self._close_socket()
            self.links.append((now_ms(), "fail"))
            return False
        # CONNACK time = the "up" stamp. Taken before publishHeld so held / re-sent events always have
        # publish time >= up (checks 7 / 7b keep only publishes after "up"; time.time() ticks are coarse on Windows).
        t_up = now_ms()
        self.c.subscribe([("%s/%s/cmd" % (ROOT, self.dev), 1), (ROOT + "/site/env", 1)])
        # our own events come back on this topic: each echo confirms delivery (echoSub_ = subscribe() result)
        rc_ev = self.c.subscribe(self.ev_topic, 0)[0]
        with self.lock:
            self.echo_sub = rc_ev == self.mqtt.MQTT_ERR_SUCCESS
            # stashTx: a message queued in the race with the loss: events held, the rest dropped
            for item in self.txq:
                if item.typ == "event":
                    self.held.insert(item)
            self.txq.clear()
        # tryMqtt -> publishHeld(all): the held events go out first, in stamp order (none older than
        # NET_HOLD_MAX_MS), right after the connect; then setLinkState(up) and the app answers takeConnected()
        # with a fresh retained status (armband_main.cpp loop()).
        _, failed = self._publish_held()
        with self.lock:
            self.connected = True
            self.connect_flag = True
        if self.ntp_at is None and self.tsync_mode is None:
            self.ntp_at = time.monotonic() + self.NTP_SYNC_S
        self.links.append((t_up, "up"))
        if failed:
            self._link_broken()
        else:
            self._drain()
        return True

    def _send(self, item, void=False):
        """PubSubClient publish() at QoS 0: True once the bytes are handed over. void: on a dead link nobody
        noticed yet (wifi_down detect_s > 0): also True, but the message never arrives."""
        t = now_ms()
        if void:
            with self.lock:
                self.void.append(Pub(item.seq, item.typ, t, item.obj))
            return True
        info = self.c.publish("%s/%s/%s" % (ROOT, self.dev, item.typ), item.text, qos=0, retain=item.retain)
        if info.rc != self.mqtt.MQTT_ERR_SUCCESS:
            return False
        with self.lock:
            self.pubs.append(Pub(item.seq, item.typ, t, item.obj))
        return True

    def _track_sent(self, item):
        """net_link.cpp trackSent: a published event waits in the unconfirmed ring for its echo (full: the
        oldest is taken as delivered)."""
        with self.lock:
            if not self.echo_sub:
                return
            if not len(self.unacked):
                self.echo_wait_from = time.monotonic()
            self.unacked.push(item)

    def _publish_held(self, before=None, void=False):
        """net_link.cpp publishHeld: held events in stamp order (all, or only those made before `before`),
        none older than NET_HOLD_MAX_MS; each sent one is tracked. A failed publish: the event is held again
        and nothing more is sent. -> (sent, failed)."""
        sent = 0
        for _ in range(self.HELD_MAX + 4):   # bounded: the app may add while we send
            with self.lock:
                now = time.monotonic()
                if before is None:
                    it = self.held.pop(now, self.HELD_MAX_AGE_S)
                else:
                    at = self.held.front_at(now, self.HELD_MAX_AGE_S)
                    it = self.held.pop(now, self.HELD_MAX_AGE_S) if at is not None and at < before else None
            if it is None:
                break
            if not self._send(it, void):
                with self.lock:
                    self.held.insert(it)   # kept for the next connect
                return sent, True
            self._track_sent(it)
            sent += 1
        return sent, False

    def _drain(self, void=False):
        """net_link.cpp drainTx: txQ in order; a held event made before a queued message goes before it; a sent
        event is tracked. The first failed publish closes the session (linkBroken): an event is held again,
        anything else dropped."""
        failed = False
        while not failed:
            with self.lock:
                if not self.txq or not self.connected:
                    break
                item = self.txq.popleft()
            _, failed = self._publish_held(item.at, void)
            if not failed:
                failed = not self._send(item, void)
                if not failed and item.typ == "event":
                    self._track_sent(item)
            if failed:
                with self.lock:
                    if item.typ == "event":
                        self.held.insert(item)
                    else:
                        self.dropped += 1
        if not failed:
            with self.lock:
                rest = self.connected and not self.txq
            if rest:   # the rest of the held events once nothing older waits in txQ
                _, failed = self._publish_held(None, void)
        if failed:
            self._link_broken()

    # ---- the app (the firmware's loop())
    def _publish(self, typ, obj):
        text = json.dumps(obj, separators=(",", ":"))
        item = Item(obj["seq"], typ, text, typ == "status", obj, time.monotonic())   # at = made (held stamp)
        with self.lock:
            if self.connected:
                self.txq.append(item)
            elif typ == "event" and self.hold_events:
                self.held.insert(item)   # net_link.cpp enqueue -> holdEvent(json, len, millis())
            else:
                self.dropped += 1

    def _next_seq(self):
        with self.lock:
            self.seq += 1
            return self.seq

    def _stamp(self):
        """json_io.cpp putSeqTs (ts, tsync): epoch ms once NTP has synced (esp_clock.cpp epochValid()), else ms
        since boot with tsync false (armband_app.cpp); the hub then stamps its own receive time."""
        if self.ntp_at is not None and time.monotonic() >= self.ntp_at:
            return int(now_ms()), True
        return int((time.monotonic() - self.t_boot) * 1000), False

    def _head(self, typ):
        # json_io.cpp putHeader + putSeqTs order: v, type, dev, [role], seq, ts, tsync
        return {"v": 1, "type": typ, "dev": self.dev}

    def _event(self, ev, detail=None, **extra):
        with self.lock:
            o = self._head("event")
            ts, tsync = self._stamp()
            o.update(seq=self._next_seq(), ts=ts, tsync=tsync, ev=ev)
            o.update(extra)
            if detail is not None:
                o["detail"] = detail
            self._publish("event", o)

    def _status(self):
        with self.lock:
            o = self._head("status")
            ts, tsync = self._stamp()
            o.update(role="armband", seq=self._next_seq(), ts=ts, tsync=tsync, fw=self.FW, online=True,
                     uptime_s=int(time.monotonic() - self.t_boot), sensors=dict(self.SENSORS), bat_v=None,
                     rssi=-58, ip="127.0.0.1", sim=False, io=dict(self.IO))
            self._publish("status", o)

    def _telemetry(self, now):
        with self.lock:
            s = list(self.samples)
            act = sum(s[-10:]) / 10.0
            m60 = sum(s) / len(s)
            lvl = "rest" if m60 < 0.02 else "light" if m60 < 0.07 else "moderate" if m60 < 0.20 else "heavy"
            m4 = sum(s[-4:]) / 4.0
            task = None if now - self.t_boot < 4.0 else ("still" if m4 < 0.02 else "walking" if m4 < 0.25 else "fast")
            demo = self.demo_until is not None
            st, left = self.fall_st, self._fall_left(now)
            walking = s[-1] >= 0.02
            o = self._head("telemetry")
            ts, tsync = self._stamp()
            o.update(role="armband", seq=self._next_seq(), ts=ts, tsync=tsync)
            if demo:  # virtual worker fills hr / skin / core (no PPG, no skin sensor on this band)
                o.update(hr=96.0, hr_q=1.0, hr_ok=True, skin=34.9, core=37.42, core_var=0.01, psi=1.3)
            else:
                o.update(hr=None, hr_q=None, hr_ok=False, skin=None, core=None, core_var=None, psi=None)
            o.update(act=round(act, 3), act_lvl=lvl, task=task, check=[],
                     acc=[-0.081, 0.142, 0.951] if walking else [-0.012, 0.031, 0.998],
                     amb=28.4, rh=55.0, hi=29.1, globe=None, wbgt=None, wbgt_src="none",
                     wbgt_lim={"rest": 34.0, "light": 34.0, "moderate": 32.0, "heavy": 30.0}[lvl],
                     risk="ok", why=[], state="working", cooling=False, bat_v=None, rssi=-58,
                     sensors=dict(self.SENSORS),
                     demo={"left_s": max(0, int(self.demo_until - now)), "sim": ["hr", "skin", "core"], "scn": []}
                     if demo else None,
                     fall_st=st, fall_left_s=left)
            self._publish("telemetry", o)

    def _app(self):
        self._event("boot", "fw %s sensors imu amb" % self.FW)   # armband_app.cpp begin(): boot event + status
        self._status()
        t = time.monotonic()
        next_tel, next_status, next_sample = t + self.TELEMETRY_S, t + self.STATUS_S, t + 1.0
        while not self.stop_ev.is_set():
            if self.frozen.is_set():
                time.sleep(0.02)
                continue
            now = time.monotonic()
            while True:
                try:
                    self._command(*self.inbound.get_nowait())
                except queue.Empty:
                    break
            with self.lock:
                ping, self.connect_flag = self.connect_flag, False
            if ping:
                self._status()
            if now >= next_sample:
                next_sample += 1.0
                with self.lock:
                    self.samples.append(self.level)
            self._fall_tick(now)
            with self.lock:
                if self.demo_until is not None and now >= self.demo_until:
                    self.demo_until = None
                    self._event("demo", "off timeout")
            if now >= next_tel:
                next_tel += self.TELEMETRY_S
                self._telemetry(now)
            if now >= next_status:
                next_status += self.STATUS_S
                self._status()
            time.sleep(0.005)

    def _command(self, rx, topic, payload):
        text = payload.decode("utf-8", "replace")
        try:
            m = json.loads(text)
        except ValueError:
            m = None
        with self.lock:
            self.cmds.append((rx, topic, m if m is not None else text))
        if topic == ROOT + "/site/env":
            return  # site env: only for fields the band has no sensor for; not used in this test
        v = m.get("v") if isinstance(m, dict) else None
        if v != 1 or isinstance(v, bool) or m.get("type") != "cmd":
            self.bad_cmds += 1
            return
        name = m.get("cmd")
        if name == "vibrate":
            if m.get("pattern") in self.VIB_PATTERNS:
                self._event("vibrate", m["pattern"])   # playPattern: event when a motor or buzzer is fitted
            else:
                self.bad_cmds += 1
        elif name == "demo":
            on, ttl = m.get("on"), m.get("ttl_s", 900)
            if not isinstance(on, bool) or isinstance(ttl, bool) or not isinstance(ttl, int) or not 60 <= ttl <= 7200:
                self.bad_cmds += 1
            elif on:
                with self.lock:
                    self.demo_until = time.monotonic() + ttl
                    self._event("demo", "on %d s" % ttl)
            else:
                with self.lock:
                    if self.demo_until is not None:
                        self.demo_until = None
                        self._event("demo", "off hub")
        elif name == "fall":
            if m.get("action") == "test":
                self.fall_candidate("demo")
            elif m.get("action") == "cancel":
                self.hub_cancel()
            else:
                self.bad_cmds += 1
        elif name == "ping":
            self._status()

    # ---- fall flow (fall_flow.h: none -> check -> countdown -> help)
    def _stage_s(self):
        d = self.FALL_DEMO_S if self.demo_until is not None else self.FALL_FIELD_S
        return d[0] if self.fall_st == "check" else d[1]

    def _fall_left(self, now):
        if self.fall_st not in ("check", "countdown"):
            return None
        el_ms = int((now - self.fall_at) * 1000)
        ln_ms = int(self._stage_s() * 1000)
        return 0 if el_ms >= ln_ms else (ln_ms - el_ms + 999) // 1000

    def _fall_tick(self, now):
        with self.lock:
            if self.fall_st in ("check", "countdown") and now - self.fall_at >= self._stage_s():
                if self.fall_st == "check":
                    self.fall_st, self.fall_at = "countdown", now
                else:
                    self.fall_st, self.fall_at = "help", now
                    self._event("help", self.fall_src)

    def fall_candidate(self, src):
        """IMU fall candidate (tree / rule / tree+rule) or the hub's fall test (demo): event fall, check."""
        with self.lock:
            if self.fall_st != "none":
                return False
            self.fall_st, self.fall_src, self.fall_at = "check", src, time.monotonic()
            self._event("fall", src)
            return True

    def button_short(self):
        with self.lock:
            if self.fall_st in ("check", "countdown"):
                self.fall_st = "none"
                self._event("fall_cancel", "button")

    def moved(self):
        with self.lock:
            if self.fall_st == "check":
                self.fall_st = "none"
                self._event("fall_cancel", "moved")

    def hub_cancel(self):
        with self.lock:
            if self.fall_st in ("check", "countdown"):
                self.fall_st = "none"
                self._event("fall_cancel", "hub")
            elif self.fall_st == "help":
                self.fall_st = "none"
                self._event("help_clear", "hub")

    def set_level(self, g):
        with self.lock:
            self.level = g

    # ---- queries
    def first_pub(self, typ, after=0.0, pred=None):
        with self.lock:
            for p in self.pubs:
                if p.typ == typ and p.t >= after and (pred is None or pred(p.obj)):
                    return p
        return None

    def pubs_of(self, typ, after=0.0, before=float("inf")):
        with self.lock:
            return [p for p in self.pubs if p.typ == typ and after <= p.t <= before]

    def cmds_named(self, name, after=0.0):
        with self.lock:
            return [c for c in self.cmds if c[0] >= after and isinstance(c[2], dict) and c[2].get("cmd") == name]


# ---------------------------------------------------------------------------------------------- watchers
class SSEReader(threading.Thread):
    """GET <hub>/api/stream: every message the hub ingests, with our receive time."""

    def __init__(self, url):
        super().__init__(name="hub-sse", daemon=True)
        self.url = url
        self.lock = threading.Lock()
        self.msgs = []
        self.stop_ev = threading.Event()

    def run(self):
        while not self.stop_ev.is_set():
            try:
                with OPENER.open(self.url + "/api/stream", timeout=30) as r:
                    for raw in r:
                        if self.stop_ev.is_set():
                            return
                        line = raw.decode("utf-8", "replace").rstrip("\r\n")
                        if line.startswith("data: "):
                            try:
                                m = json.loads(line[6:])
                            except ValueError:
                                continue
                            with self.lock:
                                self.msgs.append((now_ms(), m))
            except (OSError, ValueError):
                self.stop_ev.wait(0.5)

    def find(self, pred):
        with self.lock:
            for t, m in self.msgs:
                if pred(m):
                    return t, m
        return None


class Poller(threading.Thread):
    """Calls fn() every `period` s; keeps (wall ms after the reply, value) rows."""

    def __init__(self, name, fn, period):
        super().__init__(name=name, daemon=True)
        self.fn, self.period = fn, period
        self.lock = threading.Lock()
        self.rows = []
        self.stop_ev = threading.Event()

    def run(self):
        while not self.stop_ev.is_set():
            try:
                v = self.fn()
            except Exception:  # noqa: BLE001  a watcher never stops the test
                v = None
            if v is not None:
                with self.lock:
                    self.rows.append((now_ms(), v))
            self.stop_ev.wait(self.period)

    def since(self, after=0.0, before=float("inf")):
        with self.lock:
            return [r for r in self.rows if after <= r[0] <= before]

    def first(self, pred, after=0.0):
        for t, v in self.since(after):
            if pred(v):
                return t, v
        return None

    def last(self):
        with self.lock:
            return self.rows[-1] if self.rows else None


class CutProxy(threading.Thread):
    """TCP proxy 127.0.0.1:<port> -> the broker, for a hub-only outage: cut() closes every link through it
    and refuses new ones until restore(); the band, connected straight to the broker, stays up."""

    def __init__(self, target_port):
        super().__init__(name="cut-proxy", daemon=True)
        self.target = target_port
        while True:
            self.ls = socket.socket()
            self.ls.bind(("127.0.0.1", 0))
            self.port = self.ls.getsockname()[1]
            if self.port not in RESERVED_PORTS:
                break
            self.ls.close()
        self.ls.listen(8)
        self.ls.settimeout(0.2)
        self.cut_ev = threading.Event()
        self.stop_ev = threading.Event()
        self.lock = threading.Lock()
        self.links = []

    def run(self):
        while not self.stop_ev.is_set():
            try:
                c, _ = self.ls.accept()
            except socket.timeout:
                continue
            except OSError:
                return
            if self.cut_ev.is_set():
                c.close()
                continue
            try:
                u = socket.create_connection(("127.0.0.1", self.target), timeout=3)
            except OSError:
                c.close()
                continue
            with self.lock:
                self.links.append((c, u))
            for a, b in ((c, u), (u, c)):
                threading.Thread(target=self._pipe, args=(a, b), daemon=True).start()

    @staticmethod
    def _shut(*socks):
        for s in socks:
            try:
                s.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            try:
                s.close()
            except OSError:
                pass

    def _pipe(self, a, b):
        try:
            while True:
                d = a.recv(65536)
                if not d:
                    break
                b.sendall(d)
        except OSError:
            pass
        finally:
            self._shut(a, b)

    def cut(self):
        self.cut_ev.set()
        with self.lock:
            links, self.links = self.links, []
        for c, u in links:
            self._shut(c, u)

    def restore(self):
        self.cut_ev.clear()

    def close(self):
        self.stop_ev.set()
        self.cut()
        try:
            self.ls.close()
        except OSError:
            pass


class Results:
    def __init__(self):
        self.rows = []

    def check(self, name, ok, detail):
        st = "PASS" if ok else "FAIL"
        print("%s %s: %s" % (st, name, detail), flush=True)
        self.rows.append((st, name))
        return ok

    def skip(self, name, detail):
        print("SKIP %s: %s" % (name, detail), flush=True)
        self.rows.append(("SKIP", name))

    @staticmethod
    def info(name, detail):
        print("INFO %s: %s" % (name, detail), flush=True)

    def count(self, st):
        return sum(1 for s, _ in self.rows if s == st)


def server_python(arg):
    """A Python that imports numpy (proximity-sim needs it), or None."""
    cands = [arg, os.environ.get("SAFEFLOW_SERVER_PYTHON")]
    cands += [shutil.which(n) for n in ("python", "py", "python3")] + [sys.executable]
    for c in cands:
        if not c:
            continue
        try:
            r = subprocess.run([c, "-c", "import numpy"], capture_output=True, timeout=30,
                               stdin=subprocess.DEVNULL)
        except (OSError, subprocess.SubprocessError):
            continue
        if r.returncode == 0:
            return c
    return None


def hub_view(st):
    """The parts of hub /api/state this test looks at."""
    if not isinstance(st, dict):
        return None
    d = (st.get("devices") or {}).get(DEV)
    v = {"conn": any(s.get("connected") for s in st.get("sources") or [] if s.get("kind") == "mqtt"),
         "bad": (st.get("counts") or {}).get("bad"), "ok": (st.get("counts") or {}).get("ok"),
         "alerts": [a.get("alert") for a in st.get("alerts") or [] if a.get("dev") == DEV], "dev": None}
    if d:
        tel, sts = d.get("telemetry") or {}, d.get("status") or {}
        v["dev"] = {"online": d.get("online"), "role": d.get("role"), "lost": d.get("lost"), "msgs": d.get("msgs"),
                    "seq": tel.get("seq"), "act": tel.get("act"), "task": tel.get("task"),
                    "fall_st": tel.get("fall_st"), "demo": tel.get("demo") is not None,
                    "st_online": sts.get("online"), "sim": sts.get("sim"), "route": d.get("route")}
    return v


def recording_events(rec_dir):
    """Device events the Sandbox server's hub feed recorded (its HubRecording JSONL in rec_dir)."""
    out = []
    if not os.path.isdir(rec_dir):
        return out
    for name in sorted(os.listdir(rec_dir)):
        if not name.endswith(".jsonl"):
            continue
        try:
            with open(os.path.join(rec_dir, name), encoding="utf-8") as f:
                for line in f:
                    try:
                        m = json.loads(line)
                    except ValueError:
                        continue
                    if m.get("type") == "event" and m.get("dev") == DEV:
                        out.append(m)
        except OSError:
            pass
    return out


# ---------------------------------------------------------------------------------------------- the test
def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--quick", action="store_true", help="skip the silent power-loss Last Will check (6b, ~25 s)")
    ap.add_argument("--keep", action="store_true", help="keep the temp folder even when all passed")
    ap.add_argument("--tmp", default=os.environ.get("SAFEFLOW_E2E_TMP") or tempfile.gettempdir(),
                    help="parent folder for this run's temp folder")
    ap.add_argument("--server-python", default=None, help="Python with numpy for proximity-3d/tools/server.py")
    a = ap.parse_args(argv)
    try:
        sys.stdout.reconfigure(line_buffering=True)
    except AttributeError:
        pass
    try:
        import paho.mqtt.client  # noqa: F401
        import amqtt  # noqa: F401
    except ImportError:
        print("needs paho-mqtt>=2 and amqtt: run with the hub venv (pip install -r requirements.txt)")
        return 2

    os.makedirs(a.tmp, exist_ok=True)
    run_dir = tempfile.mkdtemp(prefix="e2e-%s-" % time.strftime("%H%M%S"), dir=a.tmp)
    rec_dir = os.path.join(run_dir, "px3d-hub")       # the Sandbox server's recordings (TEMP = run_dir)
    bport, hport, sport = free_port(), free_port(), free_port()
    while len({bport, hport, sport}) < 3:
        hport, sport = free_port(), free_port()
    hub_url, sb_url = "http://127.0.0.1:%d" % hport, "http://127.0.0.1:%d" % sport
    env = dict(os.environ, PYTHONDONTWRITEBYTECODE="1", PYTHONIOENCODING="utf-8", PYTHONUNBUFFERED="1",
               TEMP=run_dir, TMP=run_dir, TMPDIR=run_dir)
    print("run dir %s | broker 127.0.0.1:%d, hub %s, sandbox %s, band %s" % (run_dir, bport, hub_url, sb_url, DEV))

    R = Results()
    procs = []
    bands = []
    watchers = []
    extra = {"proxy": None, "ports": []}       # 5b: CutProxy, hub2 port + proxy port
    poster = {"ctrl": None, "stop": threading.Event(), "rows": [], "lock": threading.Lock()}

    def broker_proc():
        return Proc("broker", [sys.executable, "-u", BROKER_PY, "--bind", "127.0.0.1", "--port", str(bport)],
                    os.path.join(run_dir, "broker.log"), env=env, cwd=HUB_DIR)

    def start_broker(timeout=10.0):
        """Start the broker; on Windows the port may need a moment after a kill: retry."""
        t_end = time.monotonic() + timeout
        while time.monotonic() < t_end:
            b = broker_proc().start()
            procs.append(b)
            ok, _ = wait_for(lambda: port_open(bport) or not b.alive(), 5.0)
            if b.alive() and port_open(bport):
                return b
            b.kill()
            time.sleep(0.3)
        return None

    def hub_state():
        code, st = http("GET", hub_url + "/api/state", timeout=3)
        return hub_view(st) if code == 200 else None

    def hub_dev(pred):
        def f():
            v = hub_state()
            return v if v and v["dev"] and pred(v) else None
        return f

    def sb_view():
        code, st = http("GET", sb_url + "/api/hub/status", timeout=3)
        if code != 200 or not isinstance(st, dict):
            return None
        arm = (st.get("armbands") or {}).get(DEV)
        v = {"connected": st.get("connected"), "arm": None}
        if arm:
            band = arm.get("band") or {}
            v["arm"] = {"fall": arm.get("fall"), "stale": arm.get("stale"), "sim": arm.get("sim"),
                        "fall_st": band.get("fall_st"), "task": band.get("task"), "risk": arm.get("risk")}
        return v

    def mqtt_inject(topic, payload):
        """A peer on the network publishes one message (QoS 1, waits for the broker's PUBACK) -> True if sent."""
        import paho.mqtt.client as mqtt
        c = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id="e2e-peer-%d" % os.getpid(),
                        protocol=mqtt.MQTTv311)
        up = threading.Event()
        c.on_connect = lambda *args: up.set()
        try:
            c.connect("127.0.0.1", bport, keepalive=15)
            c.loop_start()
            if not up.wait(5):
                return False
            info = c.publish(topic, payload, qos=1)
            info.wait_for_publish(5)
            return info.is_published()
        except Exception:  # noqa: BLE001  any failure = not sent
            return False
        finally:
            try:
                c.disconnect()
                c.loop_stop()
            except Exception:  # noqa: BLE001
                pass

    def hub_events(dev=DEV):
        code, d = http("GET", hub_url + "/api/events?dev=%s&limit=500" % dev, timeout=3)
        return d.get("events", []) if code == 200 and isinstance(d, dict) else []

    def post_poster():
        far = 10 ** 6
        while not poster["stop"].is_set():
            c = poster["ctrl"]
            if c is not None:
                code, d = http("POST", sb_url + "/api/hub/live_frames",
                               {"since": far, "events_from": far, "reasons_from": far, "health_from": far, "ctrl": c},
                               timeout=3)
                if code == 200 and isinstance(d, dict) and isinstance(d.get("drive"), dict):
                    dr = d["drive"]
                    row = {k: dr.get(k) for k in ("speed", "target", "source", "act_est", "fallen", "band_fallen",
                                                  "fall_st", "task", "act", "band_age_s")}
                    with poster["lock"]:
                        poster["rows"].append((now_ms(), row))
            poster["stop"].wait(0.1)

    def drive_rows(after=0.0, before=float("inf")):
        with poster["lock"]:
            return [r for r in poster["rows"] if after <= r[0] <= before]

    sandbox = False
    try:
        # ---------------------------------------------------------------- start everything
        if start_broker() is None:
            R.check("setup broker", False, "local_broker.py did not listen on %d (see broker.log)" % bport)
            return 1
        hub = Proc("hub", [sys.executable, "-u", HUB_PY, "--mqtt", "127.0.0.1:%d" % bport, "--db",
                           os.path.join(run_dir, "hub.db"), "--port", str(hport), "--bind", "127.0.0.1"],
                   os.path.join(run_dir, "hub.log"), env=env, cwd=HUB_DIR).start()
        procs.append(hub)
        v, _ = wait_for(lambda: (lambda s: s and s["conn"])(hub_state()), 20, 0.2)
        if not v:
            R.check("setup hub", False, "hub.py --mqtt did not come up / connect to the broker (see hub.log)")
            return 1
        spy = server_python(a.server_python)
        if spy is None:
            R.skip("setup sandbox", "no Python with numpy found for proximity-3d/tools/server.py: checks 2-3 "
                                    "(Sandbox parts) skipped")
        else:
            srv = Proc("sandbox", [spy, "-B", "-u", SERVER_PY, "--port", str(sport), "--quiet"],
                       os.path.join(run_dir, "sandbox.log"), env=env, cwd=os.path.dirname(SERVER_PY)).start()
            procs.append(srv)
            ok, _ = wait_for(lambda: http("GET", sb_url + "/api/ping", timeout=2)[0] == 200, 40, 0.3)
            if not ok:
                R.skip("setup sandbox", "server.py did not answer /api/ping on %d (see sandbox.log)" % sport)
            else:
                sandbox = True
        sse = SSEReader(hub_url)
        sse.start()
        hub_poll = Poller("hub-poll", hub_state, 0.1)
        hub_poll.start()
        watchers += [sse, hub_poll]
        time.sleep(0.5)

        band = FakeBand(DEV, "127.0.0.1", bport).start()
        bands.append(band)
        v, w = wait_for(hub_dev(lambda v: v["dev"]["online"] and v["dev"]["st_online"] and v["dev"]["seq"]), 15)
        boot = sse.find(lambda m: m.get("dev") == DEV and m.get("ev") == "boot")
        R.check("1a band online, not sim", bool(v) and v["dev"]["sim"] is False and v["dev"]["role"] == "armband",
                "hub /api/state %s: online=%s status.online=%s status.sim=%s role=%s route=%s (%.1f s after band "
                "start); boot event held during connect and delivered: %s"
                % (DEV, v and v["dev"]["online"], v and v["dev"]["st_online"], v and v["dev"]["sim"],
                   v and v["dev"]["role"], v and v["dev"]["route"], w, bool(boot)))
        if not v:
            return 1

        sb_poll = None
        if sandbox:
            code, d = http("POST", sb_url + "/api/hub/connect", {"url": hub_url}, timeout=10)
            got, w = wait_for(lambda: (lambda s: s and s["arm"] and s["arm"]["sim"] is not None and s)(sb_view()), 15, 0.2)
            R.check("1b sandbox sees the band as real", code == 200 and bool(got) and got["arm"]["sim"] is False,
                    "POST /api/hub/connect -> %s; /api/hub/status armbands[%s].sim=%s (False = real board)"
                    % (code, DEV, got and got["arm"]["sim"]))
            sb_poll = Poller("sb-poll", sb_view, 0.2)
            sb_poll.start()
            watchers.append(sb_poll)
            body = {"settings": {"base": "crossing", "duration": 150}, "dev": DEV, "warn": False, "realtime": 1,
                    "drive": {"mode": "keys"}}
            code, d = http("POST", sb_url + "/api/hub/live_run", body, timeout=20)
            if code != 200:
                R.check("3 sandbox drive run", False, "POST /api/hub/live_run -> %s %s" % (code, d))
            else:
                poster["ctrl"] = {"dir": [1, 0]}     # "Keys / pad": walk east; speed from the band
                th = threading.Thread(target=post_poster, name="drive-ctrl", daemon=True)
                th.start()
                wait_for(lambda: drive_rows(), 5)

        # ---------------------------------------------------------------- 1 + 3: still -> walking -> still
        time.sleep(4.5)
        t_walk0 = now_ms()
        band.set_level(WALK_G)
        time.sleep(WALK_S)
        t_still0 = now_ms()
        band.set_level(STILL_G)
        time.sleep(STILL_S)
        t_still_end = now_ms()

        tel = band.pubs_of("telemetry", t_walk0 - 4000, t_still_end)
        ingest, sse_out, state_vis = [], [], []
        for p in tel:
            f = sse.find(lambda m, s=p.seq: m.get("type") == "telemetry" and m.get("dev") == DEV and m.get("seq") == s)
            if f:
                ingest.append(f[1]["_rx"] - p.t)
                sse_out.append(f[0] - p.t)
            g = hub_poll.first(lambda v, s=p.seq: v["dev"] and (v["dev"]["seq"] or 0) >= s, p.t)
            if g:
                state_vis.append(g[0] - p.t)
        rows = [v["dev"] for _, v in hub_poll.since(t_walk0, t_still_end) if v["dev"]]
        tasks = []
        for r in rows:
            if not tasks or tasks[-1] != r["task"]:
                tasks.append(r["task"])
        acts_walk = [r["act"] for _, v in hub_poll.since(t_walk0, t_still0 + 2000) if v["dev"] for r in [v["dev"]]
                     if r["act"] is not None]
        last_row = rows[-1] if rows else {}
        all_online = rows and all(r["online"] and r["sim"] is False for r in rows)
        ok = (len(ingest) == len(tel) and len(tel) >= 12 and all_online and "walking" in tasks
              and tasks[-1] == "still" and max(acts_walk or [0]) >= 0.05 and (last_row.get("act") or 1) < 0.02)
        R.check("1c act/task updating in hub", ok,
                "%d telemetry rows, all online & sim false=%s, task %s, act max %.3f while walking, %.3f at the end"
                % (len(tel), bool(all_online), "->".join(str(t) for t in tasks), max(acts_walk or [0]),
                   last_row.get("act") or -1))
        R.check("1d latency publish->hub", bool(ingest) and max(ingest) < 1000,
                "publish->hub ingest %s; ->hub SSE out %s; ->visible in GET /api/state (10 Hz poll) %s; hub lost=%s "
                "(0 or 1: a boot status built before MQTT is up is dropped, not held, like the board)"
                % (med_max(ingest), med_max(sse_out), med_max(state_vis), last_row.get("lost")))

        if sandbox and drive_rows():
            # reference rows: the first telemetry whose act moved after the change of motion
            last_walk = [p for p in tel if p.t < t_still0]
            p_walk = band.first_pub("telemetry", t_walk0, lambda o: o["act"] > STILL_G + 0.001)
            p_still = band.first_pub("telemetry", t_still0, lambda o, a=(last_walk[-1].obj["act"] if last_walk else 1):
                                     o["act"] < a - 0.001)
            walk = drive_rows(t_walk0, t_still0)
            first_move = next(((t, r) for t, r in walk if (r["speed"] or 0) > 0), None)
            vmax = max([(r["speed"] or 0) for _, r in walk] or [0])
            v_end = walk[-1][1]["speed"] if walk else None
            srcs = sorted({r["source"] for _, r in walk if (r["speed"] or 0) > 0})
            still = drive_rows(t_still0, t_still_end)
            first_t0 = next(((t, r) for t, r in still if r["target"] == 0), None)
            first_v0 = next(((t, r) for t, r in still if r["speed"] == 0), None)
            tail = drive_rows(t_still_end - 3000, t_still_end)
            tail_ok = bool(tail) and all(r["speed"] == 0 and r["target"] == 0 and r["source"] == "band" for _, r in tail)
            ok = first_move is not None and srcs == ["band"] and tail_ok
            R.check("3 sandbox drive speed from band", ok,
                    "walking: speed > 0 after %s from the start of the walk / %s from the first row with a higher act, "
                    "max %.2f m/s, %s m/s at the end of the walk (act %.3f), source %s; still: target 0 after %s / %s "
                    "from the first row with a lower act, speed 0 after %s; last 3 s speed 0, target 0, source band: %s"
                    % ("%.1f s" % ((first_move[0] - t_walk0) / 1000) if first_move else "never",
                       "%.1f s" % ((first_move[0] - p_walk.t) / 1000) if first_move and p_walk else "-", vmax,
                       v_end, last_walk[-1].obj["act"] if last_walk else -1, srcs,
                       "%.1f s" % ((first_t0[0] - t_still0) / 1000) if first_t0 else "never",
                       "%.1f s" % ((first_t0[0] - p_still.t) / 1000) if first_t0 and p_still else "-",
                       "%.1f s" % ((first_v0[0] - t_still0) / 1000) if first_v0 else "never", tail_ok))
        elif sandbox:
            R.check("3 sandbox drive speed from band", False, "no drive readout from POST /api/hub/live_frames")
        else:
            R.skip("3 sandbox drive speed from band", "Sandbox server not running")

        # ---------------------------------------------------------------- 2a: real fall, field timers, button cancel
        t_f = now_ms()
        band.fall_candidate("tree+rule")
        ok_cd, _ = wait_for(lambda: band.fall_st == "countdown", FakeBand.FALL_FIELD_S[0] + 3)
        t_cd = now_ms()
        p_fall = band.first_pub("event", t_f, lambda o: o["ev"] == "fall")
        h_fall = p_fall and sse.find(lambda m: m.get("dev") == DEV and m.get("ev") == "fall" and m.get("seq") == p_fall.seq)
        sb_check = sb_cd = sb_up = None
        if sandbox:
            sb_check = sb_poll.first(lambda v: v["arm"] and v["arm"]["fall_st"] == "check", t_f)
            sb_cd, _ = wait_for(lambda: sb_poll.first(lambda v: v["arm"] and v["arm"]["fall"]
                                                      and v["arm"]["fall_st"] == "countdown", t_cd), 5)
        time.sleep(2.0)
        t_c = now_ms()
        band.button_short()
        p_cancel, _ = wait_for(lambda: band.first_pub("event", t_c, lambda o: o["ev"] == "fall_cancel"), 3)
        if sandbox:
            sb_up, _ = wait_for(lambda: sb_poll.first(lambda v: v["arm"] and v["arm"]["fall"] is False, t_c), 5)
        evs, _ = wait_for(lambda: (lambda e: e if {"fall", "fall_cancel"} <= {x["ev"] for x in e} else None)(
            [x for x in hub_events() if x["ts"] and x["ts"] >= t_f - 1000]), 5)
        hub_ok = bool(h_fall) and bool(evs) and any(x["ev"] == "fall" and x["detail"] == "tree+rule" for x in evs or [])
        R.check("2a fall event -> hub", hub_ok and bool(ok_cd),
                "ev fall (tree+rule) ingest %s ms after publish; stored in hub db: %s; band fall_st check -> "
                "countdown after %.0f s; fall_cancel (button) stored: %s"
                % ("%.0f" % (h_fall[1]["_rx"] - p_fall.t) if h_fall else "-",
                   sorted({x["ev"] for x in evs or []}), (t_cd - t_f) / 1000.0,
                   any(x["ev"] == "fall_cancel" and x["detail"] == "button" for x in evs or [])))
        if sandbox:
            rec = recording_events(rec_dir)
            rec_ok = any(m.get("ev") == "fall" and m.get("seq") == (p_fall and p_fall.seq) for m in rec)
            dr_cd = drive_rows(t_cd, t_c)
            dr_fallen = any(r["fallen"] and r["band_fallen"] for _, r in dr_cd)
            sbc_ok = bool(sb_check) and sb_check[1]["arm"]["fall"] is False
            ok = rec_ok and sbc_ok and bool(sb_cd) and bool(sb_up) and dr_fallen
            R.check("2a fall -> sandbox band feed", ok,
                    "ev fall in the Sandbox hub feed (recording): %s; fall_st check shown %s with fall=false; "
                    "countdown -> fall=true %s after the band's countdown began; drive worker fallen: %s; "
                    "fall_cancel -> fall=false %s after the cancel publish"
                    % (rec_ok, "%.1f s after fall" % ((sb_check[0] - t_f) / 1000) if sb_check else "never",
                       "%.1f s" % ((sb_cd[0] - t_cd) / 1000) if sb_cd else "never", dr_fallen,
                       "%.2f s" % ((sb_up[0] - p_cancel.t) / 1000) if sb_up and p_cancel else "never"))

        # ---------------------------------------------------------------- 2b: help via hub commands (demo timers)
        time.sleep(1.0)
        c1, _ = http("POST", hub_url + "/api/cmd", {"dev": DEV, "cmd": "demo", "on": True, "ttl_s": 300})
        okd, _ = wait_for(lambda: band.demo_until is not None, 3)
        t_ft = now_ms()
        c2, _ = http("POST", hub_url + "/api/cmd", {"dev": DEV, "cmd": "fall", "action": "test"})
        ok_help, _ = wait_for(lambda: band.fall_st == "help", sum(FakeBand.FALL_DEMO_S) + 4)
        p_help, _ = wait_for(lambda: band.first_pub("event", t_ft, lambda o: o["ev"] == "help"), 2, 0.005)
        al, _ = wait_for(lambda: hub_poll.first(lambda v: "fall_help" in v["alerts"], t_ft), 3)
        sb_help = None
        if sandbox:
            sb_help, _ = wait_for(lambda: sb_poll.first(lambda v: v["arm"] and v["arm"]["fall"] and v["arm"]["fall_st"] == "help", t_ft), 4)
        t_hc = now_ms()
        c3, _ = http("POST", hub_url + "/api/cmd", {"dev": DEV, "cmd": "fall", "action": "cancel"})
        clr, _ = wait_for(lambda: hub_poll.first(lambda v: "fall_help" not in v["alerts"], t_hc), 4)
        sb_clr = None
        if sandbox:
            sb_clr, _ = wait_for(lambda: sb_poll.first(lambda v: v["arm"] and v["arm"]["fall"] is False, t_hc), 4)
        c4, _ = http("POST", hub_url + "/api/cmd", {"dev": DEV, "cmd": "demo", "on": False})
        p_fd = band.first_pub("event", t_ft, lambda o: o["ev"] == "fall")
        p_clear = band.first_pub("event", t_hc, lambda o: o["ev"] == "help_clear")
        ok = (c1 == c2 == c3 == c4 == 200 and okd and ok_help and bool(al) and bool(clr) and p_fd is not None
              and p_fd.obj.get("detail") == "demo" and p_clear is not None and p_clear.obj.get("detail") == "hub")
        R.check("2b help -> hub alert", ok,
                "cmds demo on / fall test / fall cancel / demo off -> HTTP %s/%s/%s/%s; band: fall (demo) -> help "
                "after %.1f s; hub alert fall_help %s after the help publish, cleared %s after POST fall cancel "
                "(band help_clear detail %s)"
                % (c1, c2, c3, c4, ((p_help.t - t_ft) / 1000) if p_help else -1,
                   "%.0f ms" % (al[0] - p_help.t) if al and p_help else "never",
                   "%.0f ms" % (clr[0] - t_hc) if clr else "never", p_clear and p_clear.obj.get("detail")))
        if sandbox:
            R.check("2b help -> sandbox band feed", bool(sb_help) and bool(sb_clr),
                    "fall=true fall_st=help shown %s after the help publish; fall=false %s after POST fall cancel"
                    % ("%.0f ms" % (sb_help[0] - p_help.t) if sb_help and p_help else "never",
                       "%.0f ms" % (sb_clr[0] - t_hc) if sb_clr else "never"))
            poster["ctrl"] = None
            http("POST", sb_url + "/api/hub/live_cancel", {})
            done, _ = wait_for(lambda: (lambda c: c[0] == 200 and c[1].get("done"))(
                http("GET", sb_url + "/api/hub/live_status")), 15, 0.2)
            st = http("GET", sb_url + "/api/hub/live_status")[1]
            R.info("sandbox drive run", "cancelled cleanly: %s, error: %s, wall %s s"
                   % (bool(done), st.get("error") if isinstance(st, dict) else st,
                      st.get("wall_s") if isinstance(st, dict) else "-"))

        # ---------------------------------------------------------------- 4: command back (vibrate)
        rts, acks, codes = [], [], []
        for i in range(5):
            t0 = now_ms()
            code, _ = http("POST", hub_url + "/api/cmd", {"dev": DEV, "cmd": "vibrate", "pattern": "test"})
            codes.append(code)
            got, _ = wait_for(lambda: band.cmds_named("vibrate", t0), 3, 0.005)
            if got:
                c = got[0]
                if c[1] == "%s/%s/cmd" % (ROOT, DEV) and c[2] == {"v": 1, "type": "cmd", "cmd": "vibrate", "pattern": "test"}:
                    rts.append(c[0] - t0)
            pv, _ = wait_for(lambda: band.first_pub("event", t0, lambda o: o["ev"] == "vibrate"), 3, 0.005)
            if pv:
                f, _ = wait_for(lambda: sse.find(lambda m: m.get("dev") == DEV and m.get("seq") == pv.seq), 3, 0.005)
                if f:
                    acks.append(f[0] - t0)
            time.sleep(0.3)
        R.check("4 cmd vibrate -> band", len(rts) == 5 and codes == [200] * 5,
                "POST /api/cmd HTTP %s; arrived on %s/%s/cmd as {v:1,type:cmd,cmd:vibrate,pattern:test}: POST->band "
                "%s; full loop POST->band->event vibrate back in the hub %s; band bad cmds %d"
                % (codes, ROOT, DEV, med_max(rts), med_max(acks), band.bad_cmds))

        # ---------------------------------------------------------------- 4b: echoes are receipts, never commands
        # The broker sends the band's own events back on <root>/<dev>/event (amqtt / Mosquitto, MQTT 3.1.1): each
        # one confirms delivery and must never reach the app. Then a peer on the network puts a command-shaped
        # payload on that topic: the band must take it as an (unmatched) receipt only, never as a command.
        wait_for(lambda: not len(band.unacked), 2)
        with band.lock:
            sub4, e0, a0, nm0, un0 = band.echo_sub, band.echoes, band.acked, band.echo_nomatch, len(band.unacked)
            n_ev = sum(1 for p in band.pubs if p.typ == "event")
            cmds0, badc0 = len(band.cmds), band.bad_cmds
            on_ev0 = sum(1 for c in band.cmds if c[1] == band.ev_topic)
        hb0 = (hub_state() or {}).get("bad")
        forged = {"v": 1, "type": "cmd", "cmd": "vibrate", "pattern": "danger"}
        t_inj = now_ms()
        inj = mqtt_inject(band.ev_topic, json.dumps(forged, separators=(",", ":")))
        got_inj, _ = wait_for(lambda: band.echoes > e0, 3, 0.01)
        time.sleep(1.0)
        with band.lock:
            new_cmds = band.cmds[cmds0:]
            acted = [p for p in band.pubs if p.typ == "event" and p.t >= t_inj and p.obj.get("ev") == "vibrate"]
            nm1, un1, badc1 = band.echo_nomatch, len(band.unacked), band.bad_cmds
        hb1, _ = wait_for(lambda: (lambda b: b if b is not None and b != hb0 else None)((hub_state() or {}).get("bad")), 2)
        ok = (sub4 and e0 > 0 and a0 > 0 and un0 == 0 and on_ev0 == 0 and badc0 == 0 and inj and bool(got_inj)
              and nm1 == nm0 + 1 and un1 == un0 and not new_cmds and not acted and badc1 == badc0)
        R.check("4b echoes are receipts, not commands", ok,
                "band subscribed to %s: %s; %d echoes back for %d events published, %d confirmed, unconfirmed now %d; "
                "echo payloads passed to the app: %d, band bad cmds %d; a peer's %s on that topic (published: %s): "
                "came back as an echo %s, matched none (nothing removed): %s, passed to the app: %s, executed "
                "(vibrate event): %s, band bad cmds %d (the hub counts it as a bad message: %s -> %s)"
                % (band.ev_topic, sub4, e0, n_ev, a0, un0, on_ev0, badc0, json.dumps(forged, separators=(",", ":")),
                   inj, bool(got_inj), nm1 == nm0 + 1 and un1 == un0, bool(new_cmds), bool(acted), badc1, hb0,
                   hb1 if hb1 is not None else hb0))

        # ---------------------------------------------------------------- 5: broker outage
        seq0 = band.seq
        t_kill = now_ms()
        for p in [p for p in procs if p.name == "broker" and p.alive()]:
            p.kill()
        hub_down, _ = wait_for(lambda: hub_poll.first(lambda v: not v["conn"], t_kill), 5)
        band_down, _ = wait_for(lambda: next((t for t, k in band.links if k == "down" and t >= t_kill), None), 5)
        time.sleep(max(0.0, (t_kill + 2000 - now_ms()) / 1000))
        band.fall_candidate("rule")                 # events while the broker is down: held by the band
        time.sleep(max(0.0, (t_kill + 4000 - now_ms()) / 1000))
        band.moved()
        with band.lock:
            held5 = [it[0] for it in band.held]
        time.sleep(max(0.0, (t_kill + OUTAGE_S * 1000 - now_ms()) / 1000))
        t_restart = now_ms()
        b2 = start_broker()
        t_up = now_ms()
        hub_up, _ = wait_for(lambda: hub_poll.first(lambda v: v["conn"], t_up), 30)
        band_up, _ = wait_for(lambda: band.connected, 40)
        t_band = next((t for t, k in band.links if k == "up" and t >= t_up), None)
        online, _ = wait_for(lambda: hub_poll.first(lambda v: v["dev"] and v["dev"]["online"] and v["dev"]["st_online"]
                                                    and (v["dev"]["seq"] or 0) > seq0, t_up), 40)
        R.check("5 broker outage -> reconnect", b2 is not None and bool(hub_up) and bool(band_up) and bool(online),
                "broker killed for %.1f s (restart took %.1f s); hub saw MQTT down after %s, band after %s; after the "
                "restart: hub reconnected in %s, band in %s, band online in hub /api/state again in %s (%.1f s after "
                "the kill)"
                % ((t_restart - t_kill) / 1000, (t_up - t_restart) / 1000,
                   "%.0f ms" % (hub_down[0] - t_kill) if hub_down else "never",
                   "%.0f ms" % (band_down - t_kill) if band_down else "never",
                   "%.1f s" % ((hub_up[0] - t_up) / 1000) if hub_up else "never",
                   "%.1f s" % ((t_band - t_up) / 1000) if t_band else "never",
                   "%.1f s" % ((online[0] - t_up) / 1000) if online else "never",
                   ((online[0] - t_kill) / 1000) if online else -1))
        got5, _ = wait_for(lambda: (lambda s: s if all(x in s for x in held5) else None)(
            {x["seq"] for x in hub_events() if x["seq"] in held5}), 3)
        order = ("band first" if t_band and hub_up and t_band < hub_up[0] else "hub first")
        R.info("5 events held during the BROKER outage",
               "%d held (%s); reconnect order %s (band %s, hub %s after the restart); stored by the hub: %s. Held "
               "events are QoS 0: when the band reconnects before the hub has re-subscribed they are lost (no error "
               "anywhere); see check 7 for a band-only outage"
               % (len(held5), held5, order, "%.1f s" % ((t_band - t_up) / 1000) if t_band else "-",
                  "%.1f s" % ((hub_up[0] - t_up) / 1000) if hub_up else "-", bool(got5)))

        # ---------------------------------------------------------------- 5b: hub-only outage, command meanwhile
        # A second hub (own db / port) reaches the broker through CutProxy; the band stays connected. While the
        # proxy is cut, POST /api/cmd to that hub: it must not answer "not sent" and deliver it later anyway.
        proxy = CutProxy(bport)
        proxy.start()
        extra["proxy"] = proxy
        h2port = free_port()
        extra["ports"] += [h2port, proxy.port]
        hub2_url = "http://127.0.0.1:%d" % h2port
        hub2 = Proc("hub2", [sys.executable, "-u", HUB_PY, "--mqtt", "127.0.0.1:%d" % proxy.port, "--db",
                             os.path.join(run_dir, "hub2.db"), "--port", str(h2port), "--bind", "127.0.0.1"],
                    os.path.join(run_dir, "hub2.log"), env=env, cwd=HUB_DIR).start()
        procs.append(hub2)

        def hub2_conn():
            code, st = http("GET", hub2_url + "/api/state", timeout=3)
            return hub_view(st)["conn"] if code == 200 else None
        up2, _ = wait_for(hub2_conn, 20, 0.1)
        time.sleep(0.5)
        proxy.cut()
        t_cut = now_ms()
        down2, _ = wait_for(lambda: hub2_conn() is False, 5, 0.05)
        t_post = now_ms()
        code_out, d_out = http("POST", hub2_url + "/api/cmd", {"dev": DEV, "cmd": "vibrate", "pattern": "warning"})
        time.sleep(max(0.0, (t_cut + OUTAGE_S * 1000 - now_ms()) / 1000))
        proxy.restore()
        t_rest = now_ms()
        up2b, _ = wait_for(hub2_conn, 25, 0.1)
        t_up2 = now_ms()
        late, _ = wait_for(lambda: [c for c in band.cmds_named("vibrate", t_post)
                                    if isinstance(c[2], dict) and c[2].get("pattern") == "warning"], 4)
        msg = (d_out.get("error") if isinstance(d_out, dict) else d_out) or ""
        R.check("5b cmd during a hub outage", bool(up2) and bool(down2) and bool(up2b) and not (code_out != 200 and late),
                "hub link cut %.1f s (hub reconnected %.1f s after the restore); POST /api/cmd vibrate during the cut "
                "-> HTTP %s %r; the band %s"
                % ((t_rest - t_cut) / 1000, (t_up2 - t_rest) / 1000, code_out, msg,
                   "got it anyway %.1f s after the POST, after the hub's reconnect: paho kept the QoS 1 publish queued "
                   "although the hub reported it as not sent (hub.py MqttLink.send_cmd)"
                   % ((late[0][0] - t_post) / 1000) if late else "never got it (consistent with the hub's answer)"))
        hub2.stop()
        proxy.close()

        # ---------------------------------------------------------------- 7: band Wi-Fi outage, held events
        time.sleep(1.0)
        bad0 = (hub_state() or {}).get("bad")
        t_w = now_ms()
        band.wifi_down(OUTAGE_S)
        off7, _ = wait_for(lambda: hub_poll.first(lambda v: v["dev"] and v["dev"]["st_online"] is False, t_w), 5)
        time.sleep(max(0.0, (t_w + 2000 - now_ms()) / 1000))
        band.fall_candidate("rule")
        time.sleep(max(0.0, (t_w + 4000 - now_ms()) / 1000))
        band.moved()
        with band.lock:
            held = [(it[0], it[4]["ev"], it[4]["ts"]) for it in band.held]
            req7 = [s for t, seqs in band.requeues if t >= t_w for s in seqs]   # sent, unconfirmed at the loss
        back, _ = wait_for(lambda: next((t for t, k in band.links if k == "up" and t >= t_w), None), OUTAGE_S + 10)
        on7, _ = wait_for(lambda: hub_poll.first(lambda v: v["dev"] and v["dev"]["online"] and v["dev"]["st_online"],
                                                 back or t_w), 10)
        held_seqs = [s for s, _, _ in held]
        t_b = back or t_w   # a re-sent (unconfirmed) event was published before too: only its copy after the reconnect
        wait_for(lambda: all(any(p.seq == s and p.t >= t_b for p in band.pubs) for s in held_seqs), 3)
        pubs = {p.seq: p for p in band.pubs if p.seq in held_seqs and p.t >= t_b}
        st_after = band.first_pub("status", back or t_w)
        order_ok = (len(pubs) == len(held) and [s for s in sorted(pubs, key=lambda s: pubs[s].t)] == held_seqs
                    and (st_after is None or all(pubs[s].t <= st_after.t for s in pubs)))
        stored, _ = wait_for(lambda: (lambda e: e if all(s in e for s in held_seqs) else None)(
            {x["seq"]: x for x in hub_events() if x["seq"] in held_seqs}), 5)
        ts_ok = bool(stored) and all(stored[s]["ts"] == ts and stored[s]["ev"] == ev and ts < (back or 0)
                                     for s, ev, ts in held)
        hv = hub_state() or {}
        alive = hub.alive() and hv.get("bad") == bad0
        late_by = [(pubs[s].t - ts) / 1000.0 for s, _, ts in held if s in pubs]
        sb_txt = ""
        if sandbox:
            rec = recording_events(rec_dir)
            rec_ok = all(any(m.get("seq") == s for m in rec) for s in held_seqs)
            last_sb = sb_poll.last()
            sb_txt = "; in the Sandbox hub feed: %s, Sandbox fall now %s" % (
                rec_ok, last_sb and last_sb[1]["arm"] and last_sb[1]["arm"]["fall"])
        made7 = [ev for s, ev, _ in held if s not in req7]
        R.check("7 held events after a band Wi-Fi outage",
                made7 == ["fall", "fall_cancel"] and len(held) == 2 + len(req7) and order_ok and ts_ok and alive
                and bool(on7),
                "Wi-Fi down %.0f s (Last Will -> hub status offline after %s); held %s (sent but unconfirmed at the "
                "loss, held again: %s); after the reconnect published first, in seq order, before the new status: %s, "
                "%s s late; hub stored them with the original ts and seq: %s; band online again: %s; hub alive, bad "
                "count unchanged (%s -> %s): %s%s"
                % (OUTAGE_S, "%.0f ms" % (off7[0] - t_w) if off7 else "never",
                   ["%d %s" % (s, ev) for s, ev, _ in held], req7 or "none", order_ok,
                   "/".join("%.1f" % x for x in late_by), ts_ok, bool(on7), bad0, hv.get("bad"), alive, sb_txt))

        # ---------------------------------------------------------------- 7b + 7c: loss noticed late; no NTP
        # 7b: the band walks out of range (no deauth): it notices only after DETECT_S, and what it publishes until
        #     then goes nowhere (net_link.cpp: mqttUp_ stays true until WiFi.status() leaves WL_CONNECTED; publish()
        #     returns true once lwIP has the bytes). Those events get no echo, so at the loss requeueUnacked puts
        #     them back in the held ring (original stamps) and they go out after the reconnect. Same fall timeline
        #     as check 7. A copy can reach the hub twice (allowed, counted).
        # 7c: then a second band (DEV_NTP) on a network without internet (never NTP-synced, tsync false) has an
        #     outage it notices at once: its held events arrive, the hub stamps them with t = arrival.
        # One after the other, never two reconnects at once: amqtt 0.12.2 (local_broker.py) can kill a session
        # that connects while another client subscribes ("dictionary changed size during iteration").
        def dev_up(dev):
            code, st = http("GET", hub_url + "/api/state", timeout=3)
            d = ((st.get("devices") or {}).get(dev) if code == 200 and isinstance(st, dict) else None) or {}
            return bool(d.get("online") and (d.get("status") or {}).get("online"))

        def outage(b, detect_s):
            """Wi-Fi down OUTAGE_S; fall at +2 s, fall_cancel (moved) at +4 s -> (t0, {ev: wall ms made})."""
            t0 = now_ms()
            b.wifi_down(OUTAGE_S, detect_s=detect_s)
            time.sleep(max(0.0, (t0 + 2000 - now_ms()) / 1000))
            made = {"fall": now_ms()}
            b.fall_candidate("rule")
            time.sleep(max(0.0, (t0 + 4000 - now_ms()) / 1000))
            made["fall_cancel"] = now_ms()
            b.moved()
            return t0, made

        time.sleep(1.0)
        bad0 = (hub_state() or {}).get("bad")
        t_w2, _ = outage(band, DETECT_S)
        off7b, _ = wait_for(lambda: hub_poll.first(lambda v: v["dev"] and v["dev"]["st_online"] is False, t_w2),
                            DETECT_S + 5)
        with band.lock:   # the band noticed the loss by now (Last Will seen, or DETECT_S + 5 s)
            void_ev = [(p.seq, p.obj["ev"], p.obj["ts"]) for p in band.void if p.typ == "event" and p.t >= t_w2]
            req7b = [s for t, seqs in band.requeues if t >= t_w2 for s in seqs]
            held7b = [it.seq for it in band.held]
        back7b, _ = wait_for(lambda: next((t for t, k in band.links if k == "up" and t >= t_w2), None), OUTAGE_S + 10)
        on7b, _ = wait_for(lambda: hub_poll.first(lambda v: v["dev"] and v["dev"]["online"] and v["dev"]["st_online"],
                                                  back7b or t_w2), 10)
        void_seqs = [s for s, _, _ in void_ev]
        t_b7 = back7b or t_w2
        wait_for(lambda: all(band.first_pub("event", t_b7, lambda o, s=s: o["seq"] == s) for s in void_seqs), 3)
        with band.lock:
            pubs7b = {p.seq: p for p in band.pubs if p.seq in void_seqs and p.t >= t_b7}
        st7b = band.first_pub("status", t_b7)
        order7b = (len(pubs7b) == len(void_seqs) and sorted(pubs7b, key=lambda s: pubs7b[s].t) == void_seqs
                   and (st7b is None or all(p.t <= st7b.t for p in pubs7b.values())))
        stored7b, _ = wait_for(lambda: (lambda e: e if all(s in e for s in void_seqs) else None)(
            {x["seq"] for x in hub_events() if x["seq"] in void_seqs}), 5)
        time.sleep(1.0)   # a second copy of anything would show up by now
        rows = hub_events()
        rows7b = [x for x in rows if x["seq"] in void_seqs]
        dup7b = len(rows7b) - len({x["seq"] for x in rows7b})
        dup_all = len(rows) - len({x["seq"] for x in rows})
        ts7b = bool(stored7b) and all(any(x["seq"] == s and x["ts"] == ts and x["ev"] == ev for x in rows7b)
                                      and ts < t_b7 for s, ev, ts in void_ev)
        late7b = [(pubs7b[s].t - ts) / 1000.0 for s, _, ts in void_ev if s in pubs7b]
        hv = hub_state() or {}
        alive = hub.alive() and hv.get("bad") == bad0
        ok = (bool(on7b) and alive and len(void_ev) == 2 and set(void_seqs) <= set(req7b) and order7b and ts7b)
        R.check("7b events made before the band noticed a Wi-Fi loss", ok,
                "Wi-Fi down %.0f s, noticed by the band after %.0f s (Last Will -> hub status offline after %s); made "
                "in that gap: %s, handed to publish() on the dead link, no echo; at the loss the unconfirmed events "
                "went back to the held ring: %s (held then %s); band back on MQTT after %s, they were published "
                "first, in seq order, before the new status: %s, %s s late; stored by the hub with the original ts and "
                "seq: %s; duplicate rows at the hub: %d; band online again: %s; hub alive, bad count unchanged "
                "(%s -> %s): %s"
                % (OUTAGE_S, DETECT_S, "%.1f s" % ((off7b[0] - t_w2) / 1000) if off7b else "never",
                   ["%d %s" % (s, ev) for s, ev, _ in void_ev], req7b, held7b,
                   "%.1f s" % ((back7b - t_w2) / 1000) if back7b else "never", order7b,
                   "/".join("%.1f" % x for x in late7b), ts7b, dup7b, bool(on7b), bad0, hv.get("bad"), alive))
        R.info("7b duplicate events at the hub",
               "%d hub rows for the %d re-sent events (%d duplicate); all %s events this run: %d rows, %d duplicate. "
               "hub.py has no event dedupe: a re-sent event whose first copy did reach the broker (only the echo "
               "died with the link) is stored twice"
               % (len(rows7b), len(void_seqs), dup7b, DEV, len(rows), dup_all))

        band3 = FakeBand(DEV_NTP, "127.0.0.1", bport, tsync=False).start()
        bands.append(band3)
        up3, _ = wait_for(lambda: dev_up(DEV_NTP), 15, 0.1)
        time.sleep(1.0)
        t_w3, made = outage(band3, 0.0)
        with band3.lock:
            held3 = [(it[0], it[4]["ev"], it[4]["ts"], it[4]["tsync"]) for it in band3.held]
            req3 = [s for t, seqs in band3.requeues if t >= t_w3 for s in seqs]   # sent, unconfirmed at the loss
        back3, _ = wait_for(lambda: next((t for t, k in band3.links if k == "up" and t >= t_w3), None), OUTAGE_S + 10)
        seqs3 = [s for s, _, _, _ in held3]
        ev3, _ = wait_for(lambda: (lambda e: e if all(s in e for s in seqs3) else None)(
            {x["seq"]: x for x in hub_events(DEV_NTP) if x["seq"] in seqs3}), 5)
        ok3 = (bool(up3) and [ev for s, ev, _, _ in held3 if s not in req3] == ["fall", "fall_cancel"]
               and len(held3) == 2 + len(req3) and all(not ts for _, _, _, ts in held3) and bool(ev3)
               and all(ev3[s]["ev"] == ev and ev3[s]["ts"] == ts for s, ev, ts, _ in held3))
        t_txt = ", ".join(
            "%s t = arrival %+.1f s, %.1f s after it was made" % (
                ev, (ev3[s]["t"] - ev3[s]["ts_rx"]) / 1000, (ev3[s]["t"] - made.get(ev, ev3[s]["t"])) / 1000)
            for s, ev, _, _ in held3 if ev3 and s in ev3)
        R.check("7c held events from a band without NTP", ok3,
                "%s online %s; held %s (tsync false, ts = ms since boot; sent but unconfirmed at the loss, held "
                "again: %s); back after %s; stored by the hub: %s"
                % (DEV_NTP, bool(up3), ["%d %s" % (s, ev) for s, ev, _, _ in held3], req3 or "none",
                   "%.1f s" % ((back3 - t_w3) / 1000) if back3 else "never", bool(ev3)))
        R.info("7c without NTP the hub stamps held events at arrival",
               "%s: shown late on the dashboard / Sandbox (by the outage length)" % (t_txt or "-"))
        band3.close()
        time.sleep(0.5)

        # ---------------------------------------------------------------- 6a: Last Will, socket dropped
        time.sleep(1.0)
        t_d = now_ms()
        band.drop_link()
        off, _ = wait_for(lambda: hub_poll.first(lambda v: v["dev"] and v["dev"]["st_online"] is False
                                                 and v["dev"]["online"] is False, t_d), 30)
        sb_off = None
        if sandbox:
            sb_off, _ = wait_for(lambda: sb_poll.first(lambda v: v["arm"] and v["arm"]["stale"], t_d), 10)
        R.check("6a last will, link dropped", bool(off),
                "TCP closed without DISCONNECT -> hub status online:false and online=false after %s%s"
                % ("%.0f ms" % (off[0] - t_d) if off else "never (30 s)",
                   "; Sandbox marks the band stale after %s" % ("%.0f ms" % (sb_off[0] - t_d) if sb_off else "never")
                   if sandbox else ""))

        # ---------------------------------------------------------------- 6b: Last Will, silent power loss
        if a.quick:
            R.skip("6b last will, silent power loss", "--quick")
        else:
            band2 = FakeBand(DEV, "127.0.0.1", bport).start()
            bands.append(band2)
            t_b2 = now_ms()
            on2, _ = wait_for(lambda: hub_poll.first(lambda v: v["dev"] and v["dev"]["online"] and v["dev"]["st_online"], t_b2), 20)
            time.sleep(3.0)
            t_p = now_ms()
            band2.power_loss()
            age_off, _ = wait_for(lambda: hub_poll.first(lambda v: v["dev"] and v["dev"]["online"] is False, t_p), 20)
            lwt, _ = wait_for(lambda: hub_poll.first(lambda v: v["dev"] and v["dev"]["st_online"] is False, t_p), 45)
            R.check("6b last will, silent power loss", bool(on2) and bool(age_off) and bool(lwt),
                    "band back online in %s; after the band went silent (socket left open): hub online=false after %s "
                    "(no data > 10 s), retained status online:false (Last Will after 1.5 x keepalive 15 s) after %s"
                    % ("%.1f s" % ((on2[0] - t_b2) / 1000) if on2 else "never",
                       "%.1f s" % ((age_off[0] - t_p) / 1000) if age_off else "never",
                       "%.1f s" % ((lwt[0] - t_p) / 1000) if lwt else "never (45 s)"))
        hv = hub_state() or {}
        R.info("hub totals", "msgs ok %s, bad %s, hub process alive %s" % (hv.get("ok"), hv.get("bad"), hub.alive()))
    finally:
        poster["stop"].set()
        for w in watchers:
            w.stop_ev.set()
        for b in bands:
            try:
                b.close()
            except Exception:  # noqa: BLE001
                pass
        for name in ("sandbox", "hub2", "hub", "broker"):
            for p in procs:
                if p.name == name:
                    p.stop()
        if extra["proxy"] is not None:
            extra["proxy"].close()
        ports = [bport, hport, sport] + extra["ports"]
        busy, _ = wait_for(lambda: not any(port_open(p) for p in ports), 5)
        left = [p.name for p in procs if p.alive()]
        R.check("cleanup", bool(busy) and not left,
                "all processes stopped: %s; ports %s free: %s" % (not left, ports, bool(busy)))
        fails = R.count("FAIL")
        print("SUMMARY: %d PASS, %d FAIL, %d SKIP" % (R.count("PASS"), fails, R.count("SKIP")))
        if fails or a.keep:
            print("temp files kept in %s (hub.log, hub2.log, broker.log, sandbox.log, hub.db, hub2.db)" % run_dir)
        else:
            shutil.rmtree(run_dir, ignore_errors=True)
    return 1 if R.count("FAIL") else 0


if __name__ == "__main__":
    sys.exit(main())
