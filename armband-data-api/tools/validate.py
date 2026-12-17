#!/usr/bin/env python3
"""validate.py - check SafeFlow armband messages against the contract v1 JSON Schemas.

Standard library only (pyserial is needed only for --serial). Python 3.9+.

examples:
  python tools/validate.py capture.jsonl examples/from-board/telemetry-warning.json
  python tools/validate.py "examples/from-board/*.json"            # quoted patterns are expanded here
  python tools/validate.py --serial COM5 --seconds 120              # a board on USB Serial
  python tools/validate.py --serial COM5 --seconds 40 --send ping --send vibrate-test --send ping-without-v
  python tools/validate.py --serial COM5 --seconds 90 --send demo-on --send scn-fever --send fall-test --send fall-cancel --send demo-off
  host_port.exe | python tools/validate.py -                        # stdin, one JSON object per line
  python tools/validate.py --schema cmd "examples/to-board/*.json"  # hub -> board commands

What fails (exit 1): a MUST rule is broken (FAIL lines, including no telemetry or event for more than 5 s by ts),
no message at all, a live source (--serial, stdin) that sent no telemetry or no status (see --require), or a
--serial board silent for more than 10 s (the hub's offline time). SHOULD rules (what the reference firmware
also does) and stream checks (seq gaps, why / check order, ts going back) print WARN lines; --strict makes them
fail too. Telemetry without task, check, demo, fall_st, fall_left_s (added 2026-12-16) and a live status without io
fail: such a capture comes from an older firmware build. light, sun, sun_min, sun_lim and sensors.light (also
2026-12-16) are optional: telemetry with sun_min but no sun_lim gets a note (an older build), never a failure.
Stream checks for the light sensor and the alarm OK (WARN, only between messages with no seq gap): one sun_break per
sun streak, sun_min only grows or goes back to 0 with a sun_reset, the sun_break / sun_reset minutes match the
telemetry next to them (after a sun_break the same or + 1: a mid-minute edge), and an alarm_ack names the last
vibrate pattern and comes within its click window.
Events seen twice (same dev, seq, ev, ts: the band re-sends an event whose MQTT delivery it could not confirm) and
late events (an older seq and ts after newer messages: such a re-sent event whose first copy did not arrive; events
held while MQTT was down come before anything newer, net_link.h:19-28) are counted as notes, like the hub does
(hub.py:966-997), and do not move the seq / ts checks back.
The summary counts events by ev, telemetry by fall_st (other than none) and telemetry in demo mode: demo values come
from the band's virtual worker and are not measurements (a note, never a failure).
Lines that start with '#' are device logs: counted, not checked (--show-logs prints them).
Exit codes: 0 = pass, 1 = failure, 2 = usage or I/O error (file missing, pyserial missing, port missing or busy).
"""
import argparse
import glob
import io
import json
import math
import re
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
SCHEMA_DIR = HERE.parent / "schema"
SCHEMA_FILES = {
    "message": "armband-message.schema.json",
    "telemetry": "armband-telemetry.schema.json",
    "event": "armband-event.schema.json",
    "status": "armband-status.schema.json",
    "cmd": "armband-cmd.schema.json",
}
TYPE_FILES = {"telemetry": SCHEMA_FILES["telemetry"], "event": SCHEMA_FILES["event"], "status": SCHEMA_FILES["status"]}
# Firmware limits (reference/ = the pinned copy of armband-system). Output: JSON_OUT_BUF 1024 (config.h); json_io.cpp
# finish() drops a message of 1023+ chars, so the longest line is 1022 bytes + '\n'. Input: CMD_LINE_MAX 512
# (config.h); serial_lines.h keeps 511 bytes and drops longer lines; MQTT payloads of 512+ bytes are dropped
# (net_link.cpp NetLink::onMessage).
MAX_OUT_BYTES = 1022
MAX_CMD_BYTES = 511
# hub.py MAX_JSON_DEPTH = 8: _clean() rejects a line with a value deeper than 8 levels (top object = level 0).
MAX_DEVICE_DEPTH = 8
# ArduinoJson 7 default nesting limit 10 (platformio.ini pins 7.4.3): a command with more than 10 nested objects /
# arrays (the top object counts) fails to parse -> "# bad cmd: not a JSON command" (checked on the simulator).
MAX_CMD_NESTING = 10
SERIAL_BUF_MAX = 65536  # like the hub (hub.py SerialLink._run): a "line" longer than this without '\n' is dropped
WHY_ORDER = ("psi", "core", "hr", "wbgt", "hi", "skin", "sun")  # firmware lib/core/core_types.cpp:58-59 whyName()
# firmware lib/core/sensor_check.h checkName(): json_io.cpp buildArmTelemetry adds the "check" names in bit order
CHECK_ORDER = ("hr_range", "hr_spike", "hr_stuck", "skin_range", "skin_spike", "skin_stuck", "air_range", "air_spike",
               "imu_stuck")
ORDERED_LISTS = (("why", WHY_ORDER), ("check", CHECK_ORDER))
MAX_REASONS = 4
MAX_PRINTED_WARNINGS = 20
URL_PREFIXES = ("socket://", "rfc2217://", "loop://")
SEND_WAIT_S = 3.0       # --send: first command after the first message, or after this many seconds
SEND_GAP_S = 1.0        # --send: between commands
REOPEN_EVERY_S = 0.5
DATA_GAP_MAX_MS = 5000  # MUST: telemetry or an event at least every 5 s (the firmware sends telemetry every 2 s)
HUB_OFFLINE_MS = 10000  # hub.py OFFLINE_MS: no telemetry/event for 10 s -> offline; status does not count
# Alarm OK (alarm_ack.cpp:25-30, 48-50): a click OKs the last pattern played while it sounds (n x (on + 250 ms gap),
# config.h:689-723) or up to ACK_CLICK_WINDOW_MS 3000 after (config.h:736-737). ACK_SLACK_MS covers the loop pass,
# the 30 ms debounce and the press itself (the board times it on millis(), the event carries ts).
ACK_PATTERN_MS = {"caution": 450, "warning": 1100, "danger": 2550, "test": 750}
ACK_CLICK_WINDOW_MS = 3000
ACK_SLACK_MS = 1000
EVENT_SEEN_MAX = 256    # like hub.py ev_seen: the last 256 (seq, ev, ts) per device
SUN_BREAK_RE = re.compile(r"^sun ([0-9]+) min ")
SUN_RESET_RE = re.compile(r" after sun ([0-9]+) min$")
# --send shortcuts (quoting JSON on a Windows command line is error prone)
SEND_SHORTCUTS = {
    "ping": '{"v":1,"type":"cmd","cmd":"ping"}',
    "vibrate-test": '{"v":1,"type":"cmd","cmd":"vibrate","pattern":"test"}',
    "cooling-on": '{"v":1,"type":"cmd","cmd":"cooling","on":true}',
    "cooling-off": '{"v":1,"type":"cmd","cmd":"cooling","on":false}',
    "ping-without-v": '{"type":"cmd","cmd":"ping"}',  # must be refused: "# bad cmd ping: v must be 1"
    # demo mode and fall flow (DATA-CONTRACT.md "Commands"): demo-on = 120 s, so a forgotten demo ends soon
    "demo-on": '{"v":1,"type":"cmd","cmd":"demo","on":true,"ttl_s":120}',
    "demo-off": '{"v":1,"type":"cmd","cmd":"demo","on":false}',
    "scn-fever": '{"v":1,"type":"cmd","cmd":"scn","name":"fever"}',
    "scn-clear": '{"v":1,"type":"cmd","cmd":"scn","name":"clear"}',
    "fall-test": '{"v":1,"type":"cmd","cmd":"fall","action":"test"}',
    "fall-cancel": '{"v":1,"type":"cmd","cmd":"fall","action":"cancel"}',
}
BOM_UTF8 = b"\xef\xbb\xbf"
BOM_UTF16 = (b"\xff\xfe", b"\xfe\xff")


class UsageError(Exception):
    pass


# ----------------------------------------------------------------------------------------------- JSON Schema subset ---
# Supported: type (incl. lists), enum, const, required, properties, additionalProperties, items, contains, minItems,
# maxItems, uniqueItems, minimum, maximum, exclusiveMinimum, exclusiveMaximum, minLength, maxLength, pattern, allOf, anyOf,
# oneOf, not, if/then/else, $ref (same file "#/..." or another file in the schema folder), boolean schemas.
# "integer" means an integer JSON token: 1.0 is NOT an integer here (stricter than the JSON Schema spec), because the
# firmware command parser refuses "v":1.0 (json_io.cpp parseCommand) and the hub ignores a float seq (hub.py _ingest).
# Extra keyword "x-should": a list of sub-schemas that the reference firmware also follows but the hub does not need
# (SHOULD rules). Generic validators ignore unknown keywords; this tool reports them as WARN (FAIL with --strict).

def _is_int(x):
    return isinstance(x, int) and not isinstance(x, bool)


def _is_num(x):
    return isinstance(x, (int, float)) and not isinstance(x, bool)


_TYPES = {
    "null": lambda x: x is None,
    "boolean": lambda x: isinstance(x, bool),
    "integer": _is_int,
    "number": _is_num,
    "string": lambda x: isinstance(x, str),
    "array": lambda x: isinstance(x, list),
    "object": lambda x: isinstance(x, dict),
}


def _jtype(x):
    if x is None:
        return "null"
    if isinstance(x, bool):
        return "boolean"
    if _is_int(x):
        return "integer"
    if isinstance(x, float):
        return "number"
    if isinstance(x, str):
        return "string"
    if isinstance(x, list):
        return "array"
    return "object"


def _show(x, limit=40):
    s = json.dumps(x, ensure_ascii=True, separators=(",", ":"))
    return s if len(s) <= limit else s[: limit - 3] + "..."


def _json_equal(a, b):
    if isinstance(a, bool) or isinstance(b, bool):
        return isinstance(a, bool) and isinstance(b, bool) and a == b
    if _is_num(a) and _is_num(b):
        return a == b
    if type(a) is not type(b):
        return False
    if isinstance(a, list):
        return len(a) == len(b) and all(_json_equal(x, y) for x, y in zip(a, b))
    if isinstance(a, dict):
        return a.keys() == b.keys() and all(_json_equal(a[k], b[k]) for k in a)
    return a == b


class SchemaSet:
    """Loads the schema files from one folder and validates instances against them."""

    def __init__(self, schema_dir=SCHEMA_DIR):
        self.dir = Path(schema_dir)
        self.docs = {}
        self._re = {}
        self._soft = None  # list collecting x-should errors during validate(); None inside anyOf/if probes

    def load(self, name):
        if name not in self.docs:
            path = self.dir / name
            try:
                with open(path, encoding="utf-8") as f:
                    self.docs[name] = json.load(f)
            except OSError as e:
                raise UsageError("cannot read schema %s: %s" % (path, e))
        return self.docs[name]

    def resolve(self, ref, base):
        file_part, _, frag = ref.partition("#")
        name = file_part or base
        node = self.load(name)
        for tok in [t for t in frag.split("/") if t]:
            node = node[tok.replace("~1", "/").replace("~0", "~")]
        return node, name

    def validate(self, inst, schema_name):
        """Returns (must_errors, should_errors), each a list of (path, message)."""
        errs, self._soft = [], []
        try:
            self._v(inst, self.load(schema_name), schema_name, "$", errs)
            return errs, self._soft
        finally:
            self._soft = None

    def _ok(self, x, s, base, path):
        errs, saved = [], self._soft
        self._soft = None  # a probe (anyOf / oneOf / not / if) must not record SHOULD findings
        try:
            self._v(x, s, base, path, errs)
        finally:
            self._soft = saved
        return not errs

    def _pattern(self, p):
        if p not in self._re:
            self._re[p] = re.compile(p)
        return self._re[p]

    @staticmethod
    def _tag(sub, sub_errs, out):
        rule = sub.get("description") if isinstance(sub, dict) else None
        for p, m in sub_errs:
            out.append((p, m if not rule or "[rule:" in m else "%s [rule: %s]" % (m, rule)))

    def _v(self, x, s, base, path, errs):  # noqa: C901  (one keyword per branch, kept flat on purpose)
        if s is True:
            return
        if s is False:
            errs.append((path, "not allowed here"))
            return
        if "$ref" in s:
            target, nbase = self.resolve(s["$ref"], base)
            self._v(x, target, nbase, path, errs)
        t = s.get("type")
        if t is not None:
            types = t if isinstance(t, list) else [t]
            if not any(_TYPES[k](x) for k in types):
                errs.append((path, "expected %s, got %s %s" % ("|".join(types), _jtype(x), _show(x))))
                return
        if "const" in s and not _json_equal(x, s["const"]):
            errs.append((path, "must be %s, got %s" % (_show(s["const"]), _show(x))))
        if "enum" in s and not any(_json_equal(x, e) for e in s["enum"]):
            errs.append((path, "must be one of %s, got %s" % ("|".join(_show(e) for e in s["enum"]), _show(x))))
        if _is_num(x):
            if "minimum" in s and x < s["minimum"]:
                errs.append((path, "%s is below the minimum %s" % (_show(x), _show(s["minimum"]))))
            if "maximum" in s and x > s["maximum"]:
                errs.append((path, "%s is above the maximum %s" % (_show(x), _show(s["maximum"]))))
            if "exclusiveMinimum" in s and x <= s["exclusiveMinimum"]:
                errs.append((path, "%s must be > %s" % (_show(x), _show(s["exclusiveMinimum"]))))
            if "exclusiveMaximum" in s and x >= s["exclusiveMaximum"]:
                errs.append((path, "%s must be < %s" % (_show(x), _show(s["exclusiveMaximum"]))))
        if isinstance(x, str):
            if "minLength" in s and len(x) < s["minLength"]:
                errs.append((path, "string shorter than %d chars" % s["minLength"]))
            if "maxLength" in s and len(x) > s["maxLength"]:
                errs.append((path, "string longer than %d chars (%d)" % (s["maxLength"], len(x))))
            if "pattern" in s and not self._pattern(s["pattern"]).search(x):
                errs.append((path, "%s does not match %s" % (_show(x), s["pattern"])))
        if isinstance(x, list):
            if "minItems" in s and len(x) < s["minItems"]:
                errs.append((path, "needs at least %d items, has %d" % (s["minItems"], len(x))))
            if "maxItems" in s and len(x) > s["maxItems"]:
                errs.append((path, "allows at most %d items, has %d" % (s["maxItems"], len(x))))
            if s.get("uniqueItems"):
                for i in range(len(x)):
                    if any(_json_equal(x[i], x[j]) for j in range(i)):
                        errs.append((path, "item %s is repeated" % _show(x[i])))
                        break
            if "items" in s:
                for i, item in enumerate(x):
                    self._v(item, s["items"], base, "%s[%d]" % (path, i), errs)
            if "contains" in s and not any(self._ok(item, s["contains"], base, "%s[%d]" % (path, i))
                                           for i, item in enumerate(x)):
                c = s["contains"]
                want = _show(c["const"]) if isinstance(c, dict) and "const" in c else "an item matching 'contains'"
                errs.append((path, "%s does not contain %s" % (_show(x), want)))
        if isinstance(x, dict):
            for k in s.get("required", ()):
                if k not in x:
                    errs.append((path, "missing required key %s" % _show(k)))
            props = s.get("properties", {})
            for k, sub in props.items():
                if k in x:
                    self._v(x[k], sub, base, "%s.%s" % (path, k), errs)
            ap = s.get("additionalProperties", True)
            if ap is not True:
                for k in x:
                    if k not in props:
                        self._v(x[k], ap, base, "%s.%s" % (path, k), errs)
        for sub in s.get("allOf", ()):
            sub_errs = []
            self._v(x, sub, base, path, sub_errs)
            self._tag(sub, sub_errs, errs)
        if self._soft is not None:
            for sub in s.get("x-should", ()):
                sub_errs, saved = [], self._soft
                self._v(x, sub, base, path, sub_errs)
                self._soft = saved
                self._tag(sub, sub_errs, self._soft)
        if "anyOf" in s and not any(self._ok(x, sub, base, path) for sub in s["anyOf"]):
            errs.append((path, "matches none of the anyOf choices"))
        if "oneOf" in s:
            n = sum(1 for sub in s["oneOf"] if self._ok(x, sub, base, path))
            if n != 1:
                errs.append((path, "matches %d of the oneOf choices, needs exactly 1" % n))
        if "not" in s and self._ok(x, s["not"], base, path):
            errs.append((path, "matches a 'not' schema"))
        if "if" in s:
            branch = s.get("then") if self._ok(x, s["if"], base, path) else s.get("else")
            if branch is not None:
                self._v(x, branch, base, path, errs)

    def known_props(self, name):
        """Top-level property schemas a schema file names (properties, allOf/x-should/then/else branches, $ref)."""
        out = {}

        def walk(s, base, depth):
            if not isinstance(s, dict) or depth > 6:
                return
            if "$ref" in s:
                target, nbase = self.resolve(s["$ref"], base)
                walk(target, nbase, depth + 1)
            for k, sub in s.get("properties", {}).items():
                out.setdefault(k, sub)
            for sub in list(s.get("allOf", ())) + list(s.get("x-should", ())):
                walk(sub, base, depth + 1)
            for key in ("then", "else"):
                walk(s.get(key), base, depth + 1)

        walk(self.load(name), name, 0)
        return out


# ------------------------------------------------------------------------------------------------------- checking ---
def parse_line(text):
    """json.loads that also reports NaN/Infinity tokens and duplicate keys. Returns (value, problems) or raises
    ValueError when the text is not JSON."""
    problems = []

    def on_const(tok):  # NaN, Infinity, -Infinity
        problems.append("non-finite number %s (JSON has no NaN/Infinity: send null)" % tok)
        return None

    def on_float(tok):
        f = float(tok)
        if not math.isfinite(f):
            problems.append("number %s overflows to infinity (send null)" % tok)
            return None
        return f

    def on_pairs(pairs):
        d = {}
        for k, v in pairs:
            if k in d:
                problems.append("duplicate key %s" % _show(k))
            d[k] = v
        return d

    try:
        value = json.loads(text, parse_constant=on_const, parse_float=on_float, object_pairs_hook=on_pairs)
    except RecursionError:
        raise ValueError("nested too deep")
    return value, problems


def value_depth(v):
    """Level of the deepest value (the top object is level 0), counted like hub.py _clean()."""
    best, stack = 0, [(v, 0)]
    while stack:
        x, d = stack.pop()
        best = max(best, d)
        if isinstance(x, dict):
            stack.extend((y, d + 1) for y in x.values())
        elif isinstance(x, list):
            stack.extend((y, d + 1) for y in x)
    return best


def container_nesting(v):
    """Objects / arrays on the deepest path (the top object counts), as ArduinoJson's nesting limit counts them."""
    best, stack = 0, [(v, 1)]
    while stack:
        x, n = stack.pop()
        if isinstance(x, (dict, list)):
            best = max(best, n)
            stack.extend((y, n + 1) for y in (x.values() if isinstance(x, dict) else x))
    return best


_MISSING = re.compile(r'^missing required key "(.*)"( \[rule: .*\])?$')


def merge_missing(errs):
    """One 'missing keys: a, b, c' reason per path (and rule) instead of one reason per key."""
    out, groups = [], {}
    for p, m in errs:
        mm = _MISSING.match(m)
        if not mm:
            out.append([p, m])
            continue
        key = (p, mm.group(2) or "")
        if key in groups:
            groups[key].append(mm.group(1))
        else:
            groups[key] = [mm.group(1)]
            out.append([p, key])
    res = []
    for p, m in out:
        if isinstance(m, tuple):
            keys = groups[m]
            word = "missing required key" if len(keys) == 1 else "missing required keys"
            m = "%s %s%s" % (word, ", ".join('"%s"' % k for k in keys), m[1])
        res.append((p, m))
    return res


def decode_capture(data, where, infos):
    """Bytes of a capture file -> UTF-8 bytes. Windows PowerShell 5.1 '>' writes UTF-16LE, some editors add a BOM."""
    if data.startswith(BOM_UTF16):
        infos.append("%s is UTF-16 (Windows PowerShell 5.1 '>' writes that); read it as UTF-16. The board itself "
                     "sends UTF-8. To save UTF-8 in PowerShell 5.1 use '| Set-Content -Encoding ascii file.jsonl'."
                     % where)
        return data.decode("utf-16", "replace").encode("utf-8")
    if data.startswith(BOM_UTF8):
        infos.append("%s starts with a UTF-8 BOM; skipped it (the board never sends one)" % where)
        return data[len(BOM_UTF8):]
    return data


class Checker:
    """Feeds lines or documents, keeps counts, failures and warnings for one run (any number of sources)."""

    def __init__(self, schema="message", schema_dir=SCHEMA_DIR, out=None, quiet=False, show_logs=False):
        if schema not in SCHEMA_FILES:
            raise UsageError("unknown schema %r (choose %s)" % (schema, ", ".join(SCHEMA_FILES)))
        self.schema = schema
        self.schemas = SchemaSet(schema_dir)
        self.schemas.load(SCHEMA_FILES[schema])
        self.max_bytes = MAX_CMD_BYTES if schema == "cmd" else MAX_OUT_BYTES
        self.out = out
        self.quiet = quiet
        self.show_logs = show_logs
        self.lines = self.messages = self.logs = self.blank = self.skipped = 0
        self.by_type = {}
        self.by_ev = {}          # event ev -> count
        self.demo = 0            # telemetry with demo not null: demo.sim fields come from the virtual worker
        self.by_fall_st = {}     # telemetry fall_st other than none -> count
        self.failures = []
        self.warnings = []
        self.should = 0          # warnings that come from SHOULD rules
        self.infos = []          # notes about the input itself (encoding); never fail
        self.sent = []           # --send: commands written to the port
        self.unknown_keys = {}   # key -> [count, first place]
        self.decimals = {}       # field -> [count, first place, allowed]
        self.last = {}           # (source, dev) -> (seq, ts, tsync)
        self.last_data = {}      # (source, dev) -> (seq, ts, tsync) of the last telemetry or event
        self.ev_seen = {}        # (source, dev) -> recent (seq, ev, ts) of events, to spot re-sent copies
        self.dup_events = [0, None]   # [count, first place]: an event seen twice (hub.py:966-978)
        self.late_events = [0, None]  # [count, first place]: an event older than what came before (hub.py:990-997)
        self.no_sun_lim = [0, None]   # [count, first place]: telemetry with sun_min but no sun_lim (older build)
        self.flow = {}           # (source, dev) -> light sensor / alarm OK stream state (_flow_checks)
        self._props = {}

    # -- per-type helpers
    def _props_for(self, msg):
        name = SCHEMA_FILES[self.schema]
        if self.schema == "message":
            t = msg.get("type") if isinstance(msg, dict) else None
            name = TYPE_FILES.get(t) if isinstance(t, str) else None  # a list / object "type" is just unknown
            if name is None:
                return None
        if name not in self._props:
            self._props[name] = self.schemas.known_props(name)
        return self._props[name]

    def _emit(self, text):
        if self.out is not None and not self.quiet:
            print(text, file=self.out, flush=True)

    @staticmethod
    def _label(where, lineno, msg):
        typ = msg.get("type") if isinstance(msg, dict) else None
        seq = msg.get("seq") if isinstance(msg, dict) else None
        typ = typ if isinstance(typ, str) else None
        seq = seq if _is_int(seq) else None
        label = "%s:%d" % (where, lineno)
        if typ:
            label += " %s" % typ
        if seq is not None:
            label += " seq=%d" % seq
        return label, typ, seq

    def _fail(self, where, lineno, msg, reasons):
        label, typ, seq = self._label(where, lineno, msg)
        self.failures.append({"where": where, "line": lineno, "type": typ, "seq": seq, "reasons": reasons})
        shown = reasons[:MAX_REASONS]
        more = " (+%d more)" % (len(reasons) - MAX_REASONS) if len(reasons) > MAX_REASONS else ""
        self._emit("FAIL %s: %s%s" % (label, "; ".join(shown), more))

    def fail_run(self, reason):
        """A failure of the whole run (no messages, a required type missing, the port lost)."""
        self.failures.append({"where": "run", "line": 0, "type": None, "seq": None, "reasons": [reason]})
        self._emit("FAIL run: %s" % reason)

    def _warn(self, where, lineno, text):
        self.warnings.append({"where": where, "line": lineno, "warning": text})
        if len(self.warnings) <= MAX_PRINTED_WARNINGS:
            self._emit("WARN %s:%d: %s" % (where, lineno, text))
        elif len(self.warnings) == MAX_PRINTED_WARNINGS + 1:
            self._emit("WARN (more warnings not printed; see the summary or use --json)")

    def warn_run(self, text):
        self._warn("run", 0, text)

    def info(self, text):
        self.infos.append(text)

    # -- entry points
    def feed_line(self, raw, where, lineno, allow_partial=False):
        """raw: one line as bytes (with or without the trailing newline)."""
        line = raw.rstrip(b"\r\n")
        text = line.decode("utf-8", "replace")
        if not text.strip():
            self.blank += 1
            return
        if text.lstrip().startswith("#"):
            self.lines += 1
            self.logs += 1
            if self.show_logs:
                self._emit("LOG %s:%d: %s" % (where, lineno, text.strip()[:200]))
            if text.strip() == "# json overflow":  # ArmbandApp::publish: a message did not fit and was dropped
                self._warn(where, lineno, "the board logged '# json overflow': it dropped a message that did not fit")
            return
        if allow_partial:
            try:
                parse_line(text)
            except ValueError:
                self.skipped += 1  # the tail of a line that was already in flight when the port was opened
                return
        self.lines += 1
        self._check(text, len(line), where, lineno)

    def feed_document(self, text, where):
        """A whole .json file: one message, may be pretty-printed."""
        stripped = text.strip()
        if not stripped:
            self.blank += 1
            return
        self.lines += 1
        nbytes = len(stripped.encode("utf-8"))
        if "\n" in stripped:  # pretty-printed: measure the compact wire form instead
            try:
                obj, _ = parse_line(stripped)
                nbytes = len(json.dumps(obj, ensure_ascii=False, separators=(",", ":")).encode("utf-8"))
            except ValueError:
                pass
        self._check(stripped, nbytes, where, 1)

    def overlong(self, nbytes, where, lineno):
        self.lines += 1
        self._fail(where, lineno, None, ["line longer than %d bytes with no newline (%d bytes)" % (SERIAL_BUF_MAX, nbytes)])

    def _check(self, text, nbytes, where, lineno):
        reasons = []
        if nbytes > self.max_bytes:
            reasons.append("line is %d bytes, max %d" % (nbytes, self.max_bytes))
        try:
            msg, problems = parse_line(text)
        except ValueError as e:
            reasons.append("not JSON (%s)" % str(e).split(":")[0])
            self._fail(where, lineno, None, reasons)
            return
        reasons += problems
        if self.schema == "cmd":
            n = container_nesting(msg)
            if n > MAX_CMD_NESTING:
                reasons.append("nests %d objects/arrays; the firmware parser allows %d and answers '# bad cmd: not a "
                               "JSON command'" % (n, MAX_CMD_NESTING))
        else:
            d = value_depth(msg)
            if d > MAX_DEVICE_DEPTH:
                reasons.append("a value is nested %d levels deep; the hub drops lines deeper than %d as bad"
                               % (d, MAX_DEVICE_DEPTH))
            typ = msg.get("type") if isinstance(msg, dict) else None
            if self.schema == "message" and typ in ("cmd", "env"):
                reasons.append("type %s is a hub -> board command, not a board message: check it with --schema cmd"
                               % _show(typ))
        must, should = self.schemas.validate(msg, SCHEMA_FILES[self.schema])
        reasons += ["%s: %s" % (p, m) for p, m in merge_missing(must)]
        if isinstance(msg, dict):
            self.messages += 1
            typ = msg.get("type")
            key = typ if isinstance(typ, str) else "?"
            self.by_type[key] = self.by_type.get(key, 0) + 1
            ev = msg.get("ev")
            if typ == "event" and isinstance(ev, str):
                self.by_ev[ev] = self.by_ev.get(ev, 0) + 1
            if typ == "telemetry":
                if isinstance(msg.get("demo"), dict):
                    self.demo += 1
                st = msg.get("fall_st")
                if isinstance(st, str) and st != "none":
                    self.by_fall_st[st] = self.by_fall_st.get(st, 0) + 1
        if reasons:
            self._fail(where, lineno, msg, reasons)
        elif should:
            label, _, _ = self._label(where, lineno, msg)
            self.should += 1
            self._warn(where, lineno, "%s: should: %s" % (label.split(" ", 1)[1] if " " in label else "message",
                                                          "; ".join("%s: %s" % pm for pm in merge_missing(should))))
        if isinstance(msg, dict):
            self._soft_checks(msg, where, lineno)

    def _soft_checks(self, msg, where, lineno):
        place = "%s:%d" % (where, lineno)
        props = self._props_for(msg)
        if props is not None:
            for k, v in msg.items():
                if k not in props:
                    rec = self.unknown_keys.setdefault(k, [0, place])
                    rec[0] += 1
                    continue
                dec = props[k].get("x-decimals") if isinstance(props[k], dict) else None
                if dec is not None and _is_num(v) and math.isfinite(v) and abs(round(v, dec) - v) > 1e-9 * max(1.0, abs(v)):
                    rec = self.decimals.setdefault(k, [0, place, dec])
                    rec[0] += 1
        if self.schema == "cmd":
            return
        for key, order in ORDERED_LISTS:  # the firmware writes these lists in a fixed order
            lst = msg.get(key)
            if isinstance(lst, list) and all(isinstance(w, str) and w in order for w in lst):
                if list(lst) != sorted(lst, key=order.index):
                    self._warn(where, lineno, "%s %s is not in the order %s" % (key, _show(lst, 80), ",".join(order)))
        if msg.get("type") == "telemetry" and "sun_min" in msg and "sun_lim" not in msg:
            self.no_sun_lim[0] += 1
            self.no_sun_lim[1] = self.no_sun_lim[1] or place
        dev, seq, ts, tsync = msg.get("dev"), msg.get("seq"), msg.get("ts"), msg.get("tsync")
        if not isinstance(dev, str) or not _is_int(seq):
            return
        typ, ev = msg.get("type"), msg.get("ev")
        if typ == "event":
            # hub.py:966-978: the band re-sends an event whose MQTT delivery it could not confirm (WIFI-RUN.md:96-102);
            # the same dev + seq + ev + ts is the same event: counted once, not a seq problem.
            key = (seq, ev if isinstance(ev, str) else None, ts if _is_int(ts) else None)
            seen = self.ev_seen.setdefault((where, dev), [])
            if key in seen:
                self.dup_events[0] += 1
                self.dup_events[1] = self.dup_events[1] or place
                return
            seen.append(key)
            del seen[:-EVENT_SEEN_MAX]
        prev = self.last.get((where, dev))
        if prev is not None:
            pseq, pts, ptsync = prev
            if (typ == "event" and ev != "boot" and seq < pseq and isinstance(tsync, bool) and tsync is ptsync
                    and _is_int(ts) and _is_int(pts) and ts <= pts):
                # An event the band sent again after a reconnect (no broker echo before the link died) arrives after
                # newer messages with its own old seq and ts (net_link.h:25-28; WIFI-RUN.md:96); the hub does not move
                # the device's seq back for it (hub.py:990-997).
                self.late_events[0] += 1
                self.late_events[1] = self.late_events[1] or place
                return
            if seq <= pseq:
                self._warn(where, lineno, "%s seq went from %d to %d (reboot or duplicate?)" % (dev, pseq, seq))
            elif seq != pseq + 1:
                self._warn(where, lineno, "%s seq gap %d -> %d (%d messages missing)" % (dev, pseq, seq, seq - pseq - 1))
            if _is_int(ts) and _is_int(pts) and tsync is ptsync and ts < pts and seq > pseq:
                self._warn(where, lineno, "%s ts went back %d ms" % (dev, pts - ts))
        self.last[(where, dev)] = (seq, ts if _is_int(ts) else None, tsync if isinstance(tsync, bool) else None)
        self._flow_checks(msg, (where, dev), where, lineno, prev is not None and seq == prev[0] + 1,
                          prev is not None and seq <= prev[0])
        if msg.get("type") in ("telemetry", "event") and _is_int(ts) and isinstance(tsync, bool):
            pd = self.last_data.get((where, dev))
            if pd is not None and seq > pd[0] and tsync is pd[2] and ts - pd[1] > DATA_GAP_MAX_MS:
                self._fail(where, lineno, msg, ["no telemetry or event from %s for %.1f s before this one (by ts); it "
                                                "must come at least every %d s, and the hub shows a board offline "
                                                "after %d s" % (dev, (ts - pd[1]) / 1000.0, DATA_GAP_MAX_MS // 1000,
                                                                HUB_OFFLINE_MS // 1000)])
            self.last_data[(where, dev)] = (seq, ts, tsync)

    def _flow_checks(self, msg, src, where, lineno, next_seq, seq_back):
        """Light sensor (sun_exposure.cpp) and alarm OK (alarm_ack.cpp) checks across messages of one device.
        next_seq: this message is the previous seq + 1. seq_back: the seq went back (reboot): start over."""
        st = self.flow.get(src)
        if st is None or seq_back:
            # vib: None = unknown (the capture may start after the vibrate), False = cleared, else
            # [pattern, ts, tsync, ok'd]; gap / gap_ev: a seq gap since the last telemetry / the last sun event
            st = self.flow[src] = {"vib": None, "sun_min": None, "gap": False, "gap_ev": False, "streak": False,
                                   "break_m": None, "reset": False}
        if not next_seq:
            st["gap"] = st["gap_ev"] = True
            # A message in the gap may have been a vibrate, an alarm_ack, a removed / worn or a sun_reset: the alarm
            # OK and one-sun_break-per-streak checks start over (unknown) instead of guessing.
            st["vib"] = None
            st["streak"] = False
        typ, ev, detail, ts, tsync = msg.get("type"), msg.get("ev"), msg.get("detail"), msg.get("ts"), msg.get("tsync")
        if typ == "event":
            if ev == "boot":
                st.update(vib=False, sun_min=None, streak=False, break_m=None, reset=False)
            elif ev in ("removed", "worn") or (ev == "demo" and isinstance(detail, str) and detail.startswith("off")):
                st["vib"] = False  # ack_.reset(): no OK for an alarm from before (armband_app.cpp:442, 446, 942)
            elif ev == "vibrate" and isinstance(detail, str) and detail in ACK_PATTERN_MS:
                st["vib"] = [detail, ts, tsync, False]  # every vibrate event = a pattern that can be OK'd (:798-805)
            elif ev == "alarm_ack":
                v = st["vib"]
                if v is False:
                    self._warn(where, lineno, "alarm_ack with no vibrate since the last boot, removed, worn or demo "
                                              "off: the band OKs only a pattern it played (alarm_ack.cpp:41-57; "
                                              "armband_app.cpp:442, 446, 942)")
                elif v is not None:
                    if v[3]:
                        self._warn(where, lineno, "a second alarm_ack for one vibrate: the first OK ends it "
                                                  "(alarm_ack.cpp:69)")
                    elif detail != v[0]:
                        self._warn(where, lineno, "alarm_ack %s but the last vibrate was %s: the OK names the pattern "
                                                  "played last (alarm_ack.cpp:41-46, 57)" % (_show(detail), v[0]))
                    elif (_is_int(ts) and _is_int(v[1]) and tsync is v[2]
                          and ts - v[1] > ACK_PATTERN_MS[v[0]] + ACK_CLICK_WINDOW_MS + ACK_SLACK_MS):
                        self._warn(where, lineno, "alarm_ack %d ms after the %s vibrate: the band takes a click only "
                                                  "while the pattern plays (%d ms) or up to %d ms after "
                                                  "(alarm_ack.cpp:48-50)" % (ts - v[1], v[0], ACK_PATTERN_MS[v[0]],
                                                                             ACK_CLICK_WINDOW_MS))
                    v[3] = True
            elif ev == "sun_break":
                if st["streak"]:
                    self._warn(where, lineno, "a second sun_break with no sun_reset (or boot) in between: the band "
                                              "sends one per sun streak (sun_exposure.cpp:113-118)")
                st["streak"] = True
                m = SUN_BREAK_RE.match(detail) if isinstance(detail, str) else None
                st["break_m"] = int(m.group(1)) if m else None
                st["gap_ev"] = False
            elif ev == "sun_reset":
                st["streak"] = False
                m = SUN_RESET_RE.search(detail) if isinstance(detail, str) else None
                if m and _is_int(st["sun_min"]) and not st["gap"] and int(m.group(1)) != st["sun_min"]:
                    self._warn(where, lineno, "sun_reset says after sun %s min but the telemetry before had sun_min %d "
                                              "(sun_exposure.cpp:98-101)" % (m.group(1), st["sun_min"]))
                st["reset"] = True
                st["gap_ev"] = False
        elif typ == "telemetry":
            sm, pm = msg.get("sun_min"), st["sun_min"]
            if _is_int(sm) and not st["gap_ev"]:
                # The break edge can come mid-minute (work level or heat index moved the limit, sun_exposure.cpp:
                # 25-34, 109-116); the next telemetry may then be after the next minute boundary: +1 is fine.
                if st["break_m"] is not None and sm not in (st["break_m"], st["break_m"] + 1):
                    self._warn(where, lineno, "sun_min %d right after sun_break 'sun %d min' (sun_exposure.cpp:"
                                              "114-116)" % (sm, st["break_m"]))
                if st["reset"] and sm != 0:
                    self._warn(where, lineno, "sun_min %d right after sun_reset: a break sets it to 0 "
                                              "(sun_exposure.cpp:98-101)" % sm)
            if _is_int(sm) and _is_int(pm) and not st["gap"] and not st["reset"]:
                if sm < pm and sm != 0:
                    self._warn(where, lineno, "sun_min went down from %d to %d: it only grows by 1 a minute or goes "
                                              "back to 0 at a break (sun_exposure.cpp:89-103)" % (pm, sm))
                elif sm == 0 < pm:
                    self._warn(where, lineno, "sun_min went from %d to 0 with no sun_reset event (sun_exposure.cpp:"
                                              "98-101; armband_app.cpp:791-795)" % pm)
            st.update(sun_min=sm if _is_int(sm) else None, gap=False, gap_ev=False, break_m=None, reset=False)

    def require(self, min_messages, types, hint=""):
        """Run-level checks: at least min_messages messages, and at least one message of each type in `types`."""
        if self.messages < min_messages:
            self.fail_run("%d messages checked, need at least %d%s" % (self.messages, min_messages, hint))
        for t in types:
            if not self.by_type.get(t):
                extra = ""
                if t == "status":
                    extra = (" (status comes at boot and every 30 s: read for 35 s or more, or add --send "
                             "'{\"v\":1,\"type\":\"cmd\",\"cmd\":\"ping\"}')")
                elif t == "telemetry":
                    extra = " (telemetry comes every 2 s)"
                self.fail_run("no %s message%s%s" % (t, extra, hint))

    # -- results
    def passed(self, strict=False):
        return not self.failures and not (strict and (self.warnings or self.unknown_keys or self.decimals))

    def summary(self, strict=False):
        return {
            "pass": self.passed(strict),
            "schema": self.schema,
            "lines": self.lines,
            "messages": self.messages,
            "by_type": dict(sorted(self.by_type.items())),
            "by_ev": dict(sorted(self.by_ev.items())),
            "demo_telemetry": self.demo,
            "by_fall_st": dict(sorted(self.by_fall_st.items())),
            "logs": self.logs,
            "blank": self.blank,
            "skipped_partial": self.skipped,
            "failed": len(self.failures),
            "warnings": len(self.warnings),
            "should_warnings": self.should,
            "sent": list(self.sent),
            "input_notes": list(self.infos),
            "unknown_keys": {k: {"count": c, "first": p} for k, (c, p) in sorted(self.unknown_keys.items())},
            "too_many_decimals": {k: {"count": c, "first": p, "max_decimals": d}
                                  for k, (c, p, d) in sorted(self.decimals.items())},
            "repeated_events": {"count": self.dup_events[0], "first": self.dup_events[1]},
            "late_events": {"count": self.late_events[0], "first": self.late_events[1]},
            "telemetry_without_sun_lim": {"count": self.no_sun_lim[0], "first": self.no_sun_lim[1]},
        }

    def print_summary(self, out, strict=False):
        s = self.summary(strict)
        types = ", ".join("%s %d" % kv for kv in s["by_type"].items()) or "none"
        print("checked %d lines: %d messages (%s), %d '#' logs, %d blank%s"
              % (s["lines"], s["messages"], types, s["logs"], s["blank"],
                 ", %d partial first line skipped" % s["skipped_partial"] if s["skipped_partial"] else ""), file=out)
        if s["by_ev"]:
            print("events: %s" % ", ".join("%s %d" % kv for kv in s["by_ev"].items()), file=out)
        if s["by_fall_st"]:
            print("fall flow telemetry: %s" % ", ".join("%s %d" % kv for kv in s["by_fall_st"].items()), file=out)
        if s["demo_telemetry"]:
            print("note: %d telemetry messages in demo mode: the fields listed in demo.sim come from the band's virtual "
                  "worker, they are not measurements (risk, why, psi built on them are not real either)"
                  % s["demo_telemetry"], file=out)
        for t in s["input_notes"]:
            print("note: %s" % t, file=out)
        if s["repeated_events"]["count"]:
            print("note: %d events seen twice (same dev, seq, ev, ts; first at %s): the band re-sends an event whose "
                  "MQTT delivery it could not confirm; the hub keeps and acts on it once (hub.py:966-978)"
                  % (s["repeated_events"]["count"], s["repeated_events"]["first"]), file=out)
        if s["late_events"]["count"]:
            print("note: %d late events (older seq and ts than the message before; first at %s): an event the band "
                  "sent again after an MQTT reconnect keeps its own seq and ts (net_link.h:25-28; WIFI-RUN.md:96; "
                  "hub.py:990-997)" % (s["late_events"]["count"], s["late_events"]["first"]), file=out)
        if s["telemetry_without_sun_lim"]["count"]:
            print("note: %d telemetry messages have sun_min but no sun_lim (first at %s): a build older than the "
                  "reference firmware, which always sends sun_lim (json_io.cpp:203-206); the hub stores null"
                  % (s["telemetry_without_sun_lim"]["count"], s["telemetry_without_sun_lim"]["first"]), file=out)
        for k, v in s["unknown_keys"].items():
            print("note: unknown key %s in %d messages (first at %s); not in this contract: the hub stores it only in "
                  "the raw JSON column (hub.py:1060-1071)" % (_show(k), v["count"], v["first"]), file=out)
        for k, v in s["too_many_decimals"].items():
            print("note: %s has more than %d decimals in %d messages (first at %s); a recommendation, not a rule"
                  % (k, v["max_decimals"], v["count"], v["first"]), file=out)
        print("failed %d, warnings %d (%d from SHOULD rules)%s"
              % (s["failed"], s["warnings"], s["should_warnings"], ", --strict" if strict else ""), file=out)
        print("PASS" if s["pass"] else "FAIL", file=out)


# --------------------------------------------------------------------------------------------------------- inputs ---
def expand_inputs(names):
    """Expand *, ? and [..] here, because PowerShell and cmd.exe pass them to python unexpanded."""
    out = []
    for name in names:
        if name != "-" and any(c in name for c in "*?[") and not Path(name).exists():
            hits = sorted(p for p in glob.glob(name) if Path(p).is_file())
            if not hits:
                raise UsageError("no file matches %s" % name)
            out += hits
        else:
            out.append(name)
    return out


def check_path(checker, path):
    p = Path(path)
    try:
        data = p.read_bytes()
    except OSError as e:
        raise UsageError("cannot read %s: %s" % (path, e))
    data = decode_capture(data, str(path), checker.infos)
    if p.suffix.lower() == ".json":
        checker.feed_document(data.decode("utf-8", "replace"), str(path))
        return
    lines = data.split(b"\n")
    if lines and lines[-1] == b"":
        lines.pop()  # the newline that ends the last line
    for i, raw in enumerate(lines, 1):
        checker.feed_line(raw, str(path), i)


def check_stdin(checker, stream=None):
    stream = stream if stream is not None else sys.stdin.buffer
    head = stream.peek(3)[:3] if hasattr(stream, "peek") else b""
    if head.startswith(BOM_UTF16):
        decode_capture(head, "<stdin>", checker.infos)
        text = io.TextIOWrapper(stream, encoding="utf-16", errors="replace", newline="")
        for i, line in enumerate(text, 1):
            checker.feed_line(line.encode("utf-8"), "<stdin>", i)
        return
    if head.startswith(BOM_UTF8):
        decode_capture(head, "<stdin>", checker.infos)
        stream.read(len(BOM_UTF8))
    for i, raw in enumerate(iter(stream.readline, b""), 1):
        checker.feed_line(raw, "<stdin>", i)


def list_ports():
    try:
        from serial.tools import list_ports as lp
        return sorted(p.device for p in lp.comports())
    except Exception:  # noqa: BLE001  (diagnostics only)
        return []


def open_error(port, e):
    text = "%s %r" % (e, e)
    if getattr(e, "errno", None) == 2 or "FileNotFoundError" in text or "No such file" in text \
            or "cannot find" in text:
        ports = list_ports()
        return "port %s not found. Serial ports on this PC: %s" % (port, ", ".join(ports) if ports else "none")
    if getattr(e, "errno", None) in (13, 16) or "PermissionError" in text or "Access is denied" in text \
            or "busy" in text.lower():
        return ("port %s is busy. Close hub.py --serial, the PlatformIO or Arduino serial monitor, then try again."
                % port)
    return "cannot open %s: %s" % (port, e)


def _open_port(serial, port, baud, dtr):
    s = serial.serial_for_url(port, do_not_open=True)
    s.baudrate, s.timeout, s.write_timeout = baud, 0.3, 2
    if not port.startswith(URL_PREFIXES):
        # Like hub.py SerialSource: DTR/RTS low so an ESP32 is not reset or put in boot mode. --dtr asserts DTR
        # (RTS stays low) for native-USB boards that only send while the host holds DTR.
        s.dtr = dtr
        s.rts = False
    s.open()
    return s


def check_serial(checker, port, baud, seconds, err, sends=(), dtr=False):
    try:
        import serial  # pyserial
    except ImportError:
        raise UsageError("pyserial is not installed. Install it with:  python -m pip install pyserial")
    try:
        s = _open_port(serial, port, baud, dtr)
    except (serial.SerialException, OSError, ValueError) as e:
        raise UsageError(open_error(port, e))
    print("reading %s at %d baud for %s (Ctrl+C stops)%s"
          % (port, baud, "%g s" % seconds if seconds > 0 else "ever", ", DTR high" if dtr else ""),
          file=err, flush=True)
    t0 = time.monotonic()
    deadline = t0 + seconds if seconds > 0 else None
    queue = [c.replace("\r", " ").replace("\n", " ").strip() for c in sends]
    next_send = t0 + SEND_WAIT_S
    buf, lineno, first, lost_at = b"", 0, True, None
    last_data_at, longest = None, 0.0  # wall clock of the last telemetry/event; longest silence between them

    def data_count():
        return checker.by_type.get("telemetry", 0) + checker.by_type.get("event", 0)
    try:
        while deadline is None or time.monotonic() < deadline:
            now = time.monotonic()
            if s is None:  # USB boards re-enumerate on reset: reopen like the hub does
                try:
                    s = _open_port(serial, port, baud, dtr)
                except (serial.SerialException, OSError, ValueError):
                    time.sleep(REOPEN_EVERY_S)
                    continue
                checker.warn_run("%s came back after %.1f s (board reset or cable?)" % (port, now - lost_at))
                buf, first, lost_at = b"", True, None
                continue
            try:
                if queue and (now >= next_send):
                    cmd = queue.pop(0)
                    s.write(cmd.encode("utf-8") + b"\n")
                    checker.sent.append(cmd)
                    checker._emit("SEND %s" % cmd)
                    next_send = now + SEND_GAP_S
                before = checker.messages
                chunk = s.read(s.in_waiting or 1)
            except (serial.SerialException, OSError) as e:
                print("serial error on %s: %s; reopening" % (port, e), file=err, flush=True)
                try:
                    s.close()
                except Exception:  # noqa: BLE001
                    pass
                s, lost_at = None, now
                continue
            if not chunk:
                continue
            buf += chunk
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                lineno += 1
                n_data = data_count()
                checker.feed_line(raw, port, lineno, allow_partial=first)
                first = False
                if data_count() > n_data:
                    t = time.monotonic()
                    if last_data_at is not None:
                        longest = max(longest, t - last_data_at)
                    last_data_at = t
            if checker.messages > before and queue and next_send > now + SEND_GAP_S / 2:
                next_send = now + SEND_GAP_S / 2  # the board is talking: send the first command soon
            if len(buf) > SERIAL_BUF_MAX:
                lineno += 1
                checker.overlong(len(buf), port, lineno)
                buf, first = b"", True
    except KeyboardInterrupt:
        pass
    finally:
        if s is not None:
            s.close()
    if last_data_at is not None:
        longest = max(longest, time.monotonic() - last_data_at)
        if longest * 1000 > HUB_OFFLINE_MS:
            checker.fail_run("%s: no telemetry or event for %.1f s (the hub shows a board offline after %d s)"
                             % (port, longest, HUB_OFFLINE_MS // 1000))
    if s is None and lost_at is not None:
        checker.fail_run("%s was lost %.1f s before the end and did not come back" % (port, time.monotonic() - lost_at))
    if queue:
        checker.warn_run("%d --send commands not sent (the run ended first): %s" % (len(queue), "; ".join(queue)))


# ----------------------------------------------------------------------------------------------------------- main ---
def resolve_sends(values):
    """--send values -> command lines: JSON as given, a shortcut name, or a file with one command per line."""
    out = []
    for v in values:
        if v.lstrip().startswith("{"):
            out.append(v)
        elif v in SEND_SHORTCUTS:
            out.append(SEND_SHORTCUTS[v])
        elif Path(v).is_file():
            out += [l.strip() for l in Path(v).read_text(encoding="utf-8").splitlines() if l.strip()]
        else:
            raise UsageError("--send %r: give JSON, a file, or one of %s" % (v, ", ".join(SEND_SHORTCUTS)))
    return out


def default_require(schema, live):
    if not live:
        return []
    if schema == "message":
        return ["telemetry", "status"]
    if schema in ("telemetry", "status"):
        return [schema]
    return []


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("inputs", nargs="*", help=".json (one message) or .jsonl/.txt (one per line) files or quoted "
                                              "patterns; '-' = stdin")
    ap.add_argument("--serial", metavar="PORT", help="read a board on this serial port (COM5, /dev/ttyACM0)")
    ap.add_argument("--baud", type=int, default=115200, help="serial baud rate (default 115200)")
    ap.add_argument("--seconds", type=float, default=60.0, help="serial read time, 0 = until Ctrl+C (default 60)")
    ap.add_argument("--send", action="append", default=[], metavar="CMD",
                    help="--serial: write a command to the board: JSON, a file with one command per line, or a "
                         "shortcut (%s). Repeatable; the first goes after the first message (or 3 s), then 1 s "
                         "apart. Turns on --show-logs." % ", ".join(SEND_SHORTCUTS))
    ap.add_argument("--dtr", action="store_true",
                    help="--serial: hold DTR high (RTS low). For native-USB boards (RP2040, nRF52840, SAMD) that "
                         "only send while DTR is high; the hub holds it low, so such a board must not depend on it.")
    ap.add_argument("--schema", default="message", choices=sorted(SCHEMA_FILES),
                    help="message (default: board output of any type), telemetry, event, status, or cmd "
                         "(hub -> board commands)")
    ap.add_argument("--schema-dir", default=str(SCHEMA_DIR), help="folder with the schema files")
    ap.add_argument("--require", metavar="TYPES", default=None,
                    help="message types that must appear at least once, comma separated, or 'none'. Default: "
                         "telemetry,status for --serial and stdin, none for files")
    ap.add_argument("--min-messages", type=int, default=1, help="fail with fewer messages than this (default 1)")
    ap.add_argument("--strict", action="store_true", help="warnings (SHOULD rules, seq gaps, ...) and notes fail too")
    ap.add_argument("--show-logs", action="store_true", help="print the board's '#' log lines")
    ap.add_argument("--quiet", action="store_true", help="print only the summary")
    ap.add_argument("--json", action="store_true", help="print one JSON report instead of text")
    args = ap.parse_args(argv)

    out, err = sys.stdout, sys.stderr

    def usage_error(text):
        print("error: %s" % text, file=err)
        if args.json:
            json.dump({"pass": False, "error": text}, out)
            out.write("\n")
        return 2

    if not args.inputs and not args.serial:
        ap.print_usage(err)
        return usage_error("give a file, '-' for stdin, or --serial PORT")
    if args.send and not args.serial:
        return usage_error("--send needs --serial")
    live = bool(args.serial) or "-" in args.inputs
    if args.require is None:
        require = default_require(args.schema, live)
    else:
        require = [t.strip() for t in args.require.split(",") if t.strip() and t.strip() != "none"]
    try:
        inputs = expand_inputs(args.inputs)
        checker = Checker(args.schema, args.schema_dir, out=None if args.json else out, quiet=args.quiet,
                          show_logs=args.show_logs or bool(args.send))
        for name in inputs:
            if name == "-":
                check_stdin(checker)
            else:
                check_path(checker, name)
        sends = resolve_sends(args.send)
        if args.serial:
            check_serial(checker, args.serial, args.baud, args.seconds, err, sends, args.dtr)
    except UsageError as e:
        return usage_error(str(e))
    checker.require(args.min_messages, require)
    if args.json:
        report = checker.summary(args.strict)
        report["failures"] = checker.failures
        report["warning_list"] = checker.warnings
        json.dump(report, out, indent=2)
        out.write("\n")
    else:
        checker.print_summary(out, args.strict)
    return 0 if checker.passed(args.strict) else 1


if __name__ == "__main__":
    sys.exit(main())
