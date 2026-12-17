#!/usr/bin/env python3
"""Record labelled raw IMU from the SafeFlow armband over USB, to tune the band's work-task rules (hammer / carry).

The band streams its calibrated 25 Hz accelerometer samples only while recording ({"cmd":"imu_rec","on":true}), as
USB Serial log lines that never go to MQTT:
  # imu <band ms> <x mg> <y mg> <z mg>
  # wt <band ms> <raw task> <held task> r <range> j <jerk> d <dyn> s <step ac> <step Hz> a <arm ac> <arm Hz> w <swing> t <tilt>
       [g <gait index> m <tag moving 1|0|-1>]   (firmware after 2026-12-17)
This tool turns recording on for each step of a plan, labels the lines with what the person is doing, writes two CSV
files and prints, per label, how the band's rules judged the windows and the median of each feature: the numbers to
move the WT_* thresholds in firmware/lib/core/work_task.h.

Needs pyserial (hub venv) and the port to itself: stop hub.py --serial and any serial monitor first.

Examples (PowerShell, from armband-system\\hub):
  python tools\\imu_record.py --serial COM8 --label hammer --secs 60
  python tools\\imu_record.py --serial COM8 --plan still:20,walk:40,carry:40,hammer:60
  python tools\\imu_record.py --serial COM8 --plan hammer:30,walk:30 --yes     # 3 s countdowns instead of Enter

Files: data\\imu\\imu-<time>.csv (pc_s, band_ms, ax_mg, ay_mg, az_mg, label) and imu-<time>-wt.csv (one row per
judged window). data\\ and *.csv are git-ignored: recordings stay on this PC.

Exit code: 0 = recorded, 1 = nothing recorded (all steps skipped), 2 = cannot open the port or the band sent no IMU
lines (old firmware, no IMU), 130 = Ctrl+C (what was recorded is still saved).
"""
import argparse
import csv
import json
import os
import re
import statistics
import sys
import time

IMU_PREFIX = "# imu "
WT_PREFIX = "# wt "
REFUSALS = ("# bad cmd imu_rec", "# unknown cmd")
TTL_SLACK_S = 15         # the band stops by itself this long after a step's planned end
SETTLE_S = 0.4           # lines right after opening the port are dropped (half lines / boot noise)
COUNTDOWN_S = 3
NO_DATA_S = 4.0          # a step that got no IMU line after this long: stop and say why
LABEL_RE = re.compile(r"^[a-z0-9_-]{1,24}$")
SUGGESTED = ("hammer", "carry", "walk", "still", "sit", "lift", "other")
WT_KEYS = ("r", "j", "d", "s", "a", "w", "t")
WT_OPT_KEYS = ("g", "m")  # newer firmware: gait index, tag moving (1 / 0 / -1 unknown)

INSTRUCTIONS = {
    "hammer": "Hammer nails (or swing a hammer on a block) with the arm that wears the band.",
    "carry": "Pick up a box with both hands and walk with it.",
    "walk": "Walk normally, arms relaxed.",
    "still": "Stand still.",
    "sit": "Sit on a chair, hands on the thighs.",
    "lift": "Lift a box from the floor to the table, again and again.",
}


class RecError(Exception):
    pass


def parse_plan(text):
    """'hammer:60,walk:30' -> [('hammer', 60), ('walk', 30)]. Raises ValueError with a readable message."""
    out = []
    for part in (text or "").split(","):
        part = part.strip()
        if not part:
            continue
        if ":" not in part:
            raise ValueError("plan step %r: use label:seconds, e.g. hammer:60" % part)
        label, secs = part.rsplit(":", 1)
        label = label.strip().lower()
        if not LABEL_RE.match(label):
            raise ValueError("label %r: 1-24 of a-z 0-9 _ -" % label)
        try:
            s = int(secs)
        except ValueError:
            raise ValueError("plan step %r: seconds must be a whole number" % part)
        if not 5 <= s <= 3600 - TTL_SLACK_S:
            raise ValueError("plan step %r: seconds must be 5..%d" % (part, 3600 - TTL_SLACK_S))
        out.append((label, s))
    if not out:
        raise ValueError("empty plan")
    return out


def parse_imu(line):
    """'# imu 1234 -584 136 812' -> (1234, -584, 136, 812); None for anything else."""
    if not line.startswith(IMU_PREFIX):
        return None
    w = line[len(IMU_PREFIX):].split()
    if len(w) != 4:
        return None
    try:
        return tuple(int(x) for x in w)
    except ValueError:
        return None


def _f(x):
    if x == "-":
        return None
    v = float(x)
    return v if v == v else None


def parse_wt(line):
    """'# wt <ms> <raw> <held> r .. j .. d .. s <ac> <hz> a <ac> <hz> w .. t <deg|->' -> dict; None otherwise.
    Keys: ms, raw, task ('-' = none -> None), range, jerk, dyn, step_ac, step_hz, arm_ac, arm_hz, swing, tilt,
    gait (None on older firmware), moving (True / False / None = unknown or older firmware)."""
    if not line.startswith(WT_PREFIX):
        return None
    w = line[len(WT_PREFIX):].split()
    try:
        ms, raw, task = int(w[0]), w[1], w[2]
        rest = w[3:]
        vals = {}
        i = 0
        while i < len(rest):
            k = rest[i]
            if k in ("s", "a"):
                vals[k] = (_f(rest[i + 1]), _f(rest[i + 2]))
                i += 3
            elif k in WT_KEYS or k in WT_OPT_KEYS:
                vals[k] = _f(rest[i + 1])
                i += 2
            else:
                return None
        if any(k not in vals for k in WT_KEYS):
            return None
    except (IndexError, ValueError):
        return None
    return {"ms": ms, "raw": None if raw == "-" else raw, "task": None if task == "-" else task,
            "range": vals["r"], "jerk": vals["j"], "dyn": vals["d"], "step_ac": vals["s"][0], "step_hz": vals["s"][1],
            "arm_ac": vals["a"][0], "arm_hz": vals["a"][1], "swing": vals["w"], "tilt": vals["t"],
            "gait": vals.get("g"), "moving": {1: True, 0: False}.get(vals.get("m"))}


def imu_rec_event(line):
    """The detail of an imu_rec event line ('on 75 s', 'off hub', 'off timeout'), else None."""
    if not line.startswith("{"):
        return None
    try:
        m = json.loads(line)
    except ValueError:
        return None
    if isinstance(m, dict) and m.get("type") == "event" and m.get("ev") == "imu_rec":
        d = m.get("detail")
        return d if isinstance(d, str) else ""
    return None


def cmd(on, ttl_s=None):
    c = {"v": 1, "type": "cmd", "cmd": "imu_rec", "on": bool(on)}
    if on and ttl_s:
        c["ttl_s"] = int(max(10, min(3600, ttl_s)))
    return c


def median(vals):
    vals = [v for v in vals if v is not None]
    return statistics.median(vals) if vals else None


def summarize(imu_rows, wt_rows):
    """Lines of text: per label, samples / seconds / rate, how the band judged the windows, feature medians."""
    labels = []
    for r in imu_rows + wt_rows:
        if r["label"] not in labels:
            labels.append(r["label"])
    out = []
    for lab in labels:
        imu = [r for r in imu_rows if r["label"] == lab]
        wt = [r for r in wt_rows if r["label"] == lab]
        secs = (imu[-1]["band_ms"] - imu[0]["band_ms"]) / 1000.0 if len(imu) > 1 else 0.0
        rate = (len(imu) - 1) / secs if secs > 0 else 0.0
        cnt = {}
        for r in wt:
            k = r["task"] or "none"
            cnt[k] = cnt.get(k, 0) + 1
        judged = ", ".join("%s %d" % (k, cnt[k]) for k in sorted(cnt)) or "no window"
        out.append("%-8s %5d samples %6.1f s (%4.1f Hz) | band: %s" % (lab, len(imu), secs, rate, judged))
        if wt:
            med = {k: median([r[k] for r in wt]) for k in ("range", "jerk", "dyn", "arm_ac", "arm_hz", "step_hz",
                                                           "swing", "tilt", "gait")}
            out.append("         medians: range %s g, jerk %s g, dyn %s g, arm %s @ %s Hz, steps %s Hz, swing %s deg, "
                       "tilt %s deg, gait %s" % tuple(_fmt(med[k]) for k in ("range", "jerk", "dyn", "arm_ac", "arm_hz",
                                                                             "step_hz", "swing", "tilt", "gait")))
    return out


def _fmt(v):
    if v is None:
        return "-"
    return ("%.3f" % v) if abs(v) < 1 else ("%.1f" % v)


def open_serial(port, baud):
    """Like hub.py SerialLink: DTR / RTS low so the ESP32 is not reset or put in boot mode."""
    try:
        import serial  # pyserial: the hub venv has it
    except ImportError:
        raise RecError("needs pyserial: use the hub venv python, or pip install -r requirements.txt")
    try:
        s = serial.serial_for_url(port, do_not_open=True)
        s.baudrate, s.timeout, s.write_timeout = baud, 0.1, 2.0
        if not port.startswith(("socket://", "rfc2217://", "loop://")):
            s.dtr = False
            s.rts = False
        s.open()
    except Exception as e:  # serial.SerialException, ValueError, OSError
        raise RecError("cannot open %s: %s (stop hub.py --serial and any serial monitor first)" % (port, e))
    return s


class Band:
    """The band on USB serial: JSON commands out, lines in."""

    def __init__(self, ser, clock=time.monotonic):
        self.ser, self.clock, self.buf = ser, clock, b""

    def send(self, obj):
        self.ser.write((json.dumps(obj, separators=(",", ":")) + "\n").encode())

    def drain(self):
        self.buf = b""
        try:
            self.ser.reset_input_buffer()
        except Exception:  # noqa: BLE001  fakes / URL ports without it
            while self.ser.in_waiting:
                self.ser.read(self.ser.in_waiting)

    def lines(self, until, stop=None):
        """Decoded lines until clock() >= until, or until stop() is true."""
        while self.clock() < until:
            if stop is not None and stop():
                return
            chunk = self.ser.read(self.ser.in_waiting or 1)
            if not chunk:
                continue
            self.buf += chunk
            while b"\n" in self.buf:
                raw, self.buf = self.buf.split(b"\n", 1)
                line = raw.decode("utf-8", "replace").strip()
                if line:
                    yield line


class UI:
    def __init__(self, yes=False, out=None, inp=None, sleep=None, countdown_s=COUNTDOWN_S):
        self.yes, self.out = yes, out or sys.stdout
        self.inp, self.sleep, self.countdown_s = inp or input, sleep or time.sleep, countdown_s

    def say(self, text=""):
        self.out.write(text + "\n")
        self.out.flush()

    def ready(self, text):
        """'go', 'skip' or 'quit'."""
        self.say(text)
        if self.yes:
            for i in range(self.countdown_s, 0, -1):
                self.say("  starting in %d..." % i)
                self.sleep(1)
            return "go"
        a = self.inp("  Enter = start, s = skip, q = quit: ").strip().lower()
        return "skip" if a == "s" else ("quit" if a == "q" else "go")


def record_step(band, label, secs, imu_rows, wt_rows, t0, clock=time.monotonic):
    """One labelled step. Returns the number of IMU lines. Raises RecError when the band refuses or stays silent."""
    band.drain()  # lines from before this step (prompt time) are not labelled
    band.send(cmd(True, secs + TTL_SLACK_S))
    start = clock()
    deadline = start + secs
    n = 0
    for line in band.lines(deadline, stop=lambda: not n and clock() - start > NO_DATA_S):
        now = clock()
        p = parse_imu(line)
        if p:
            imu_rows.append({"pc_s": round(now - t0, 3), "band_ms": p[0], "ax_mg": p[1], "ay_mg": p[2],
                             "az_mg": p[3], "label": label})
            n += 1
            continue
        w = parse_wt(line)
        if w:
            w["pc_s"] = round(now - t0, 3)
            w["label"] = label
            wt_rows.append(w)
            continue
        if line.startswith(REFUSALS):
            raise RecError("the band refused imu_rec (%s): flash the current firmware" % line[:80])
        if line.startswith("# imu_rec: no IMU"):
            raise RecError("the band has no IMU")
    if not n:
        raise RecError("no IMU lines from the band in %.0f s: firmware without imu_rec, IMU missing, or wrong port"
                       % min(secs, NO_DATA_S))
    return n


IMU_COLS = ("pc_s", "band_ms", "ax_mg", "ay_mg", "az_mg", "label")
WT_COLS = ("pc_s", "ms", "label", "raw", "task", "range", "jerk", "dyn", "step_ac", "step_hz", "arm_ac", "arm_hz",
           "swing", "tilt", "gait", "moving")


def write_csv(path, cols, rows):
    with open(path, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=cols, extrasaction="ignore")
        w.writeheader()
        for r in rows:
            w.writerow({k: ("" if r.get(k) is None else r.get(k)) for k in cols})


def run(a, band, ui, clock=time.monotonic):
    plan = parse_plan(a.plan) if a.plan else [(a.label, a.secs)]
    imu_rows, wt_rows = [], []
    t0 = clock()
    code = 0
    done = 0
    try:
        for i, (label, secs) in enumerate(plan, 1):
            hint = INSTRUCTIONS.get(label, "")
            act = ui.ready("\nStep %d/%d: %s for %d s. %s" % (i, len(plan), label.upper(), secs, hint))
            if act == "skip":
                continue
            if act == "quit":
                break
            ui.say("  recording %s ..." % label)
            n = record_step(band, label, secs, imu_rows, wt_rows, t0, clock)
            done += 1
            ui.say("  %s: %d samples" % (label, n))
    except RecError as e:
        ui.say("error: %s" % e)
        code = 2
    except KeyboardInterrupt:
        ui.say("\nstopped (Ctrl+C)")
        code = 130
    finally:
        try:
            band.send(cmd(False))
        except Exception:  # noqa: BLE001  port gone
            pass
    if imu_rows:
        os.makedirs(a.out, exist_ok=True)
        stamp = time.strftime("%Y%m%d-%H%M%S")
        base = os.path.join(a.out, "imu-%s" % stamp)
        write_csv(base + ".csv", IMU_COLS, imu_rows)
        write_csv(base + "-wt.csv", WT_COLS, wt_rows)
        ui.say("\nsaved %s.csv (%d samples) and %s-wt.csv (%d windows)" % (base, len(imu_rows), base, len(wt_rows)))
        for line in summarize(imu_rows, wt_rows):
            ui.say(line)
    elif code == 0:
        ui.say("nothing recorded")
        code = 1 if not done else 2
    return code


def parse_args(argv):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0], epilog=__doc__.split("\n", 2)[2],
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--serial", required=True, metavar="COMx", help="the band's USB port (no hub on it)")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--label", default="hammer", help="what the person does (one step; default hammer). Suggested: "
                    + ", ".join(SUGGESTED))
    ap.add_argument("--secs", type=int, default=60, help="seconds of that step (default 60)")
    ap.add_argument("--plan", help="several steps: label:seconds,... e.g. still:20,walk:40,carry:40,hammer:60")
    ap.add_argument("--out", default=os.path.join("data", "imu"), help="output folder (default data\\imu)")
    ap.add_argument("--yes", "-y", action="store_true", help="no prompts: a 3 s countdown before each step")
    a = ap.parse_args(argv)
    try:
        parse_plan(a.plan if a.plan else "%s:%d" % (a.label, a.secs))
    except ValueError as e:
        ap.error(str(e))
    return a


def main(argv=None, band=None, ui=None, clock=time.monotonic):
    a = parse_args(sys.argv[1:] if argv is None else argv)
    ui = ui or UI(yes=a.yes)
    if band is None:
        try:
            ser = open_serial(a.serial, a.baud)
        except RecError as e:
            ui.say("error: %s" % e)
            return 2
        band = Band(ser, clock)
        end = clock() + SETTLE_S
        for _ in band.lines(end):
            pass
    return run(a, band, ui, clock)


if __name__ == "__main__":
    sys.exit(main())
