"""story_audio.py - the synthesised sound track of the SafeFlow story film (?present=story).

    python -B tools/story_audio.py --cues cues.json --out mix.wav [--lufs -16] [--stems DIR]
    python -B tools/story_audio.py --selftest [--keep DIR]
    python -B tools/story_audio.py --list
    python -B tools/story_audio.py --demo OUT.wav          # every sound once (listening check)

Input: the cue list written by tools/story_cues.mjs (BUILD-SPEC 4.6 / 6):
    { v: 1, duration: 208,
      cues:  [{ T, id, side: 'L'|'R'|'C', gain_db, shot, src, dur? }],          # one-shots at T
      beds:  [{ id, T0, T1, side, gain_db, fade_in?, fade_out?, bpm?, rate?, period?, rpm? }],
      shots: [{ id, T0, T1, runs: { L?, R?, C? } }] }                          # optional (story_cues adds it)
Output: 48 kHz stereo 16-bit WAV, `duration` seconds long, integrated loudness --lufs (default -16 LUFS,
measured by ffmpeg ebur128), sample peak <= -1.5 dBFS (limiter).

Everything is synthesised here with numpy (no samples, no downloads). Three stems:
    L = WITHOUT side (mono)  -> ffmpeg lowpass 700 Hz, pan -0.6
    R = WITH side (mono)     -> pan +0.6
    C = centre (stereo)      -> as is
mixed by ffmpeg (amix, no normalisation), then loudness, limiter and dither here.

Levels: gain_db is the PEAK level (dBFS) of a sound with norm 'peak' and the RMS level (dBFS) of a sound
with norm 'rms' (beds such as amb_site at -24); `--list` shows the norm of every id. The whole mix is then
moved to the loudness target, so gain_db sets the balance between sounds.

Mixing rules (all derived from the cue list, nothing is timed here):
  - Beds of the same id and side that touch (gap <= 0.05 s) are one continuous sound (no restart).
  - In split shots (shots[].runs has L and R), the centre amb_site bed moves to the L and R stems, so the
    WITHOUT side is low-passed (and 3 dB quieter); where no amb bed covers a split shot, an amb floor at -30 dB RMS is added
    to L. The WITHOUT side is never fully silent.
  - lp_sweep at T low-passes the centre amb_site bed from 12 kHz to 700 Hz over 3 s (cue `dur`) and holds
    it to the end of that shot.
  - engine_backhoe / engine_crane beds drop to idle rpm at a same-side hyd_brake cue (machine STOP) and to
    a lower rpm at a same-side engine_rpm_down cue (SLOW) inside the bed or at its end; such an
    engine_rpm_down cue then adds no separate sound. A bed that ends at such a cue or in mid-shot is a
    machine stopping: it gets a 3 s idle tail (rpm down, 2 s fade). A bed `rpm: [[T, rpm], ...]` overrides.
  - A continuous sound (music_rise, pulse_synth, pad_warm, tone_rise) given as a cue without `dur` plays
    to the end of its shot.
  - Pattern sounds play one unit as a cue and repeat over a bed: beep_countdown every 1 s, beep_help and
    buzz_help every 3 s from T0 (firmware periods, in presentation seconds), heartbeat with its tempo ramp,
    footsteps_run, tick_map.
Firmware patterns: buzz_warning 2 x 300 ms and buzz_danger 3 x 600 ms, gap 250 ms
(ARM/firmware/include/config.h VIB_WARNING_* / VIB_DANGER_* / VIB_GAP_MS); beep_countdown 200 ms at 2200 Hz
every 1 s and beep_help 600 ms at 3000 Hz every 3 s with the motor in step (ARM/firmware/lib/core/fall_flow.h:57-58).
Illustration only (no hardware yet): beeper_machine, buzz_proximity, hyd_brake, heartbeat, thud_fall.
"""

import argparse
import json
import math
import os
import re
import shutil
import subprocess
import sys
import tempfile
import wave
import zlib

import numpy as np

SR = 48000
TWO_PI = 2.0 * math.pi
F32 = np.float32


# ----------------------------------------------------------------------------- helpers

def ns(sec):
    return max(0, int(round(sec * SR)))


def t_axis(n):
    return np.arange(n, dtype=np.float64) / SR


def rng_for(*parts):
    """Deterministic generator from any strings / numbers (same cues -> same audio)."""
    key = '|'.join(str(p) for p in parts).encode('utf8')
    return np.random.default_rng(zlib.crc32(key) & 0xFFFFFFFF)


def db(x):
    return 10.0 ** (x / 20.0)


def good_size(n):
    """Smallest 2^a 3^b 5^c >= n (fast FFT length)."""
    best = 1 << max(0, (n - 1).bit_length())
    p5 = 1
    while p5 < best:
        p35 = p5
        while p35 < best:
            m = p35
            while m < n:
                m *= 2
            best = min(best, m)
            p35 *= 3
        p5 *= 5
    return best


def fft_shape(x, H, pad_s=0.25):
    """Zero-phase spectral shaping. x (n,) or (n, ch); H(freqs) -> gain per bin."""
    x = np.asarray(x, dtype=np.float64)
    n = x.shape[0]
    if n == 0:
        return x.copy()
    m = good_size(n + ns(pad_s))
    f = np.fft.rfftfreq(m, 1.0 / SR)
    g = np.asarray(H(f), dtype=np.float64)
    if x.ndim == 1:
        return np.fft.irfft(np.fft.rfft(x, m) * g, m)[:n]
    return np.fft.irfft(np.fft.rfft(x, m, axis=0) * g[:, None], m, axis=0)[:n]


def lp(fc, order=2):
    return lambda f: 1.0 / np.sqrt(1.0 + (f / fc) ** (2 * order))


def hp(fc, order=2):
    return lambda f: 1.0 / np.sqrt(1.0 + (fc / np.maximum(f, 1e-6)) ** (2 * order))


def bp(lo, hi, order=2):
    a, b = hp(lo, order), lp(hi, order)
    return lambda f: a(f) * b(f)


def tilt(slope_db_oct, ref=1000.0, floor_hz=20.0):
    return lambda f: (np.maximum(f, floor_hz) / ref) ** (slope_db_oct / 6.0206)


def chain(*hs):
    def H(f):
        g = np.ones_like(f)
        for h in hs:
            g = g * h(f)
        return g
    return H


def fft_convolve(x, h):
    n = x.shape[0] + h.shape[0] - 1
    m = good_size(n)
    if x.ndim == 1:
        return np.fft.irfft(np.fft.rfft(x, m) * np.fft.rfft(h, m), m)[:n]
    return np.fft.irfft(np.fft.rfft(x, m, axis=0) * np.fft.rfft(h, m)[:, None], m, axis=0)[:n]


def stft_shape(x, gain_fn, n_fft=2048, hop=512):
    """Time-varying shaping (Hann analysis + synthesis, hop n_fft/4). gain_fn(tc [F], f [B]) -> [F, B]."""
    x = np.asarray(x, dtype=np.float64)
    n = x.shape[0]
    win = np.hanning(n_fft + 1)[:-1]
    pad = n_fft
    xp = np.concatenate([np.zeros(pad), x, np.zeros(pad + hop)])
    F = (len(xp) - n_fft) // hop + 1
    out = np.zeros(len(xp))
    freqs = np.fft.rfftfreq(n_fft, 1.0 / SR)
    base = np.arange(n_fft)
    for c0 in range(0, F, 512):
        idx = np.arange(c0, min(F, c0 + 512))
        starts = idx * hop
        frames = xp[starts[:, None] + base[None, :]] * win
        S = np.fft.rfft(frames, axis=1)
        tc = (starts + n_fft / 2 - pad) / SR
        S *= gain_fn(tc, freqs)
        y = np.fft.irfft(S, n=n_fft, axis=1) * win
        for k, s in enumerate(starts):
            out[s:s + n_fft] += y[k]
    return out[pad:pad + n] / 1.5          # sum of Hann^2 at hop n/4 = 1.5


def colored(n, rng, H):
    """White noise shaped by H, generated in 20 s chunks with equal-power crossfades (bounded memory)."""
    if n <= 0:
        return np.zeros(0)
    chunk, xf = ns(20.0), ns(0.5)
    if n <= chunk + xf:
        y = fft_shape(rng.standard_normal(n), H, pad_s=0.0)
        return y / (np.std(y) + 1e-12)
    out = np.zeros(n)
    fade = np.sin(np.linspace(0, math.pi / 2, xf)) ** 2
    pos = 0
    while pos < n:
        m = min(chunk + xf, n - pos)
        y = fft_shape(rng.standard_normal(m), H, pad_s=0.0)
        y /= np.std(y) + 1e-12
        if pos > 0:
            k = min(xf, m)
            y[:k] *= np.sqrt(fade[:k])
            out[pos:pos + k] *= np.sqrt(1.0 - fade[:k])
        out[pos:pos + m] += y
        pos += chunk
    return out


def slow_noise(n, rng, rate_hz, ctrl_hz=200.0):
    """Smooth random signal around 0 (std ~1), band-limited to ~rate_hz."""
    m = max(4, int(n / SR * ctrl_hz) + 4)
    fq = np.fft.rfftfreq(m, 1.0 / ctrl_hz)          # control-rate Gaussian lowpass
    c = np.fft.irfft(np.fft.rfft(rng.standard_normal(m)) * np.exp(-0.5 * (fq / rate_hz) ** 2), m)
    c /= np.std(c) + 1e-12
    return np.interp(np.arange(n) / SR, np.arange(m) / ctrl_hz, c)


def env_ar(n, attack, release, total=None):
    """Linear attack / cosine release envelope over n samples."""
    e = np.ones(n)
    a = min(n, ns(attack))
    if a > 0:
        e[:a] = np.linspace(0.0, 1.0, a, endpoint=False)
    r = min(n, ns(release))
    if r > 0:
        e[n - r:] *= 0.5 * (1 + np.cos(np.linspace(0, math.pi, r)))
    return e


def decay(t, tau):
    return np.exp(-t / tau)


def place(dst, src, start):
    """Add src into dst at sample `start` (clipped to dst)."""
    if src.shape[0] == 0:
        return
    a = max(0, start)
    b = min(dst.shape[0], start + src.shape[0])
    if b <= a:
        return
    dst[a:b] += src[a - start:b - start]


_IR = {}


def room_ir(stereo, rt60=1.1):
    key = (stereo, rt60)
    if key not in _IR:
        rng = rng_for('room', stereo, rt60)
        n = ns(rt60 * 1.1)
        t = t_axis(n)
        chans = []
        for _ in range(2 if stereo else 1):
            ir = rng.standard_normal(n) * np.exp(-6.91 * t / rt60)
            dark = fft_shape(ir, lp(2200, 1), pad_s=0.0)
            w = np.clip(t / (rt60 * 0.45), 0, 1)
            ir = ir * (1 - w) * 0.5 + dark * w
            ir[:ns(0.014)] = 0.0
            ir /= np.sqrt(np.sum(ir ** 2)) + 1e-12
            chans.append(ir)
        _IR[key] = np.stack(chans, 1) if stereo else chans[0]
    return _IR[key]


def add_room(x, wet, stereo):
    """x mono -> mono (stereo False) or stereo (n, 2) with a synthetic room tail."""
    if wet <= 0:
        return np.stack([x, x], 1) if stereo else x
    ir = room_ir(stereo)
    if stereo:
        tail = np.stack([fft_convolve(x, ir[:, 0]), fft_convolve(x, ir[:, 1])], 1)
        dry = np.zeros_like(tail)
        dry[:x.shape[0], 0] = x
        dry[:x.shape[0], 1] = x
    else:
        tail = fft_convolve(x, ir)
        dry = np.zeros_like(tail)
        dry[:x.shape[0]] = x
    return dry + wet * tail


# ----------------------------------------------------------------------------- sound units

def motor(pulses, f0=182.0, rng=None):
    """ERM vibration motor (the armband). pulses = [(t_on, on_s)]; spin-up 18 ms, spin-down 45 ms."""
    rng = rng or rng_for('motor', f0)
    end = max(a + d for a, d in pulses) + 0.22
    n = ns(end)
    t = t_axis(n)
    s = np.zeros(n)
    cur, prev_end = 0.0, 0.0
    for a, d in sorted(pulses):
        i0, i1 = ns(a), ns(a + d)
        j0 = ns(prev_end)
        if i0 > j0:                                   # spinning down before this pulse
            s[j0:i0] = cur * np.exp(-(t[j0:i0] - prev_end) / 0.045)
            cur = s[i0 - 1] if i0 > 0 else 0.0
        tt = t[i0:i1] - a
        s[i0:i1] = 1.0 - (1.0 - cur) * np.exp(-tt / 0.018)
        cur = s[i1 - 1] if i1 > i0 else cur
        prev_end = a + d
    j0 = ns(prev_end)
    s[j0:] = cur * np.exp(-(t[j0:] - prev_end) / 0.045)
    jit = 1.0 + 0.012 * slow_noise(n, rng, 6.0)
    f = f0 * s * jit
    ph = TWO_PI * np.cumsum(f) / SR
    amps = [1.0, 0.75, 0.55, 0.5, 0.35, 0.3, 0.2, 0.15, 0.1, 0.08]
    harm = sum(a * np.sin((k + 1) * ph + 0.4 * k) for k, a in enumerate(amps))
    body = np.tanh(1.6 * harm / 2.0)
    rattle = fft_shape(rng.standard_normal(n), bp(1200, 4500), pad_s=0.0)
    rattle /= np.std(rattle) + 1e-12
    rattle *= (0.5 + 0.5 * np.sin(ph)) ** 8 * 0.35
    y = (body + rattle) * s ** 1.3
    return fft_shape(y, hp(90, 2), pad_s=0.05)


def piezo(freq, on_s, rng=None):
    """Piezo buzzer tone (square-ish, mostly fundamental), 3 ms attack, 4 ms release."""
    n = ns(on_s + 0.01)
    t = t_axis(n)
    x = np.sin(TWO_PI * freq * t) + 0.18 * np.sin(TWO_PI * 3 * freq * t + 0.3)
    if 5 * freq < SR / 2 - 1000:
        x += 0.06 * np.sin(TWO_PI * 5 * freq * t + 0.7)
    e = np.zeros(n)
    k = ns(on_s)
    e[:k] = env_ar(k, 0.003, 0.004)
    return x * e


def click(rng, f=2600.0, body=1300.0, amp=1.0):
    n = ns(0.04)
    t = t_axis(n)
    nz = fft_shape(rng.standard_normal(n), hp(900, 2), pad_s=0.0) * decay(t, 0.0012)
    x = 0.8 * nz / (np.max(np.abs(nz)) + 1e-9) + 0.6 * np.sin(TWO_PI * f * t) * decay(t, 0.004) \
        + 0.4 * np.sin(TWO_PI * body * t) * decay(t, 0.009)
    return amp * x


def thump(f_hi, f_lo, tau_f, tau_a, dur, drive=2.0):
    n = ns(dur)
    t = t_axis(n)
    f = f_lo + (f_hi - f_lo) * decay(t, tau_f)
    ph = TWO_PI * np.cumsum(f) / SR
    x = np.sin(ph) * (1 - decay(t, 0.003)) * decay(t, tau_a)
    return np.tanh(drive * x) / np.tanh(drive)


def bell(f0, dur, ratios=(1.0, 2.0, 2.76, 5.4, 8.93), amps=(1.0, 0.5, 0.45, 0.25, 0.12),
         taus=(2.2, 1.4, 0.9, 0.45, 0.2)):
    n = ns(dur)
    t = t_axis(n)
    x = np.zeros(n)
    for r, a, tau in zip(ratios, amps, taus):
        if f0 * r < SR / 2 - 500:
            x += a * np.sin(TWO_PI * f0 * r * t + r) * decay(t, tau)
    return x * (1 - decay(t, 0.002))


def saw_note(freq, n, rng, detune=(-7.0, 0.0, 7.0)):
    """Detuned naive saws (aliasing is removed later by the pad lowpass)."""
    t = t_axis(n)
    x = np.zeros(n)
    for c in detune:
        fd = freq * 2.0 ** (c / 1200.0)
        x += 2.0 * ((fd * t + rng.random()) % 1.0) - 1.0
    return x / len(detune)


def chord_pad(notes, dur, rng, cutoff=1000.0, sub=True, attack=1.0, release=1.5):
    n = ns(dur)
    t = t_axis(n)
    x = np.zeros(n)
    for f in notes:
        x += saw_note(f, n, rng)
    if sub:
        x += 0.6 * np.sin(TWO_PI * notes[0] * t)
    x = fft_shape(x, chain(lp(cutoff, 2), hp(40, 2)), pad_s=0.1)
    trem = 1.0 + 0.06 * np.sin(TWO_PI * 0.23 * t + rng.random() * 6)
    return x * trem * env_ar(n, attack, release)


def pluck(freq, dur=0.5, bright=0.5):
    n = ns(dur)
    t = t_axis(n)
    x = np.sin(TWO_PI * freq * t) + bright * 0.35 * np.sin(TWO_PI * 2 * freq * t) * decay(t, 0.08) \
        + bright * 0.15 * np.sin(TWO_PI * 3 * freq * t) * decay(t, 0.05)
    return x * (1 - decay(t, 0.002)) * decay(t, dur / 3.5)


def hz(note):
    """'D3' / 'F#4' -> Hz (A4 = 440)."""
    m = re.fullmatch(r'([A-G])(#|b)?(-?\d)', note)
    base = {'C': -9, 'D': -7, 'E': -5, 'F': -4, 'G': -2, 'A': 0, 'B': 2}[m.group(1)]
    base += {'#': 1, 'b': -1, None: 0}[m.group(2)]
    return 440.0 * 2.0 ** ((base + 12 * (int(m.group(3)) - 4)) / 12.0)


def notes(*names):
    return [hz(x) for x in names]


# ----------------------------------------------------------------------------- the sound library
# Each generator: fn(dur_s, rng, ctx) -> mono (n,) or stereo (n, 2). ctx = bed / cue fields + derived data.

def s_amb_site(dur, rng, ctx):
    """Construction site ambience: broadband air, distant traffic rumble, wind swell, sparse far-off work
    sounds (clanks, hammering, shovel scrapes, a few birds). Stereo, no beeps or buzzes (those mean SafeFlow)."""
    n = ns(dur)
    if n == 0:
        return np.zeros((0, 2))
    air = chain(tilt(-3.0), lp(5200, 2), hp(60, 1))
    common = colored(n, rng, air)
    outs = []
    for _ in range(2):
        outs.append(0.55 * common + 0.85 * colored(n, rng, air))
    base = np.stack(outs, 1)
    base /= np.std(base) + 1e-12
    swell = 1.0 + 0.3 * slow_noise(n, rng, 0.12)
    base *= np.clip(swell, 0.4, 1.8)[:, None]
    rumble = colored(n, rng, chain(tilt(-6.0, ref=100.0), lp(180, 2), hp(22, 2)))
    rumble *= np.clip(1.0 + 0.4 * slow_noise(n, rng, 0.05), 0.3, 2.0)
    t = t_axis(n)
    hum = (np.sin(TWO_PI * 98 * t) + 0.5 * np.sin(TWO_PI * 147 * t + 1) + 0.25 * np.sin(TWO_PI * 196 * t + 2)) \
        * (0.6 + 0.4 * np.clip(slow_noise(n, rng, 0.08), -1, 1)) * 0.25
    out = 0.6 * base + (0.6 * rumble + 0.1 * hum)[:, None]

    def put(sig, at, pan, gain):
        gl, gr = math.cos((pan + 1) * math.pi / 4), math.sin((pan + 1) * math.pi / 4)
        i = ns(at)
        seg = np.stack([sig * gl, sig * gr], 1) * gain
        place(out, seg, i)

    far = lp(3000, 1)
    # metal clanks
    tt = rng.exponential(1 / 0.16)
    while tt < dur:
        f0 = rng.uniform(280, 820)
        x = bell(f0, 0.9, ratios=(1.0, 2.71, 5.13, 8.3), amps=(1.0, 0.6, 0.35, 0.15), taus=(0.45, 0.3, 0.15, 0.08))
        place(x, 0.5 * click(rng, f=rng.uniform(1800, 3200), body=f0 * 1.5), 0)
        x = fft_shape(x, far, pad_s=0.05)
        put(x / (np.max(np.abs(x)) + 1e-9), tt, rng.uniform(-0.9, 0.9), db(rng.uniform(-30, -22)))
        tt += rng.exponential(1 / 0.16)
    # hammering in bursts
    tt = rng.exponential(1 / 0.07)
    while tt < dur:
        k, per, pan, g = int(rng.integers(3, 8)), rng.uniform(0.42, 0.7), rng.uniform(-0.9, 0.9), db(rng.uniform(-30, -23))
        fk = rng.uniform(650, 1300)
        for j in range(k):
            x = click(rng, f=fk * 1.9, body=fk)
            place(x, 0.5 * thump(220, 140, 0.01, 0.03, 0.04), 0)
            x = fft_shape(x, far, pad_s=0.02)
            put(x / (np.max(np.abs(x)) + 1e-9), tt + j * per + rng.uniform(-0.02, 0.02), pan, g * rng.uniform(0.7, 1.0))
        tt += k * per + rng.exponential(1 / 0.07)
    # shovel scrapes
    tt = rng.exponential(1 / 0.05)
    while tt < dur:
        d = rng.uniform(0.35, 0.8)
        m = ns(d)
        x = fft_shape(rng.standard_normal(m), bp(900, 3200), pad_s=0.02) * env_ar(m, d * 0.6, d * 0.3)
        x *= 1 + 0.5 * np.sin(TWO_PI * rng.uniform(18, 30) * t_axis(m))
        put(x / (np.max(np.abs(x)) + 1e-9), tt, rng.uniform(-0.8, 0.8), db(rng.uniform(-34, -27)))
        tt += rng.exponential(1 / 0.05)
    # birds (rare, far)
    tt = rng.exponential(1 / 0.035)
    while tt < dur:
        pan, g = rng.uniform(-1, 1), db(rng.uniform(-38, -31))
        for j in range(int(rng.integers(2, 5))):
            d = rng.uniform(0.07, 0.16)
            m = ns(d)
            tm = t_axis(m)
            f = rng.uniform(2200, 3400) + rng.uniform(600, 1400) * np.sin(math.pi * tm / d)
            x = np.sin(TWO_PI * np.cumsum(f) / SR) * np.sin(math.pi * tm / d) ** 2
            put(x, tt + j * rng.uniform(0.12, 0.22), pan, g)
        tt += rng.exponential(1 / 0.035)
    return out


def s_pulse_synth(dur, rng, ctx):
    """Soft synth pulse in A (60 bpm): low plucked bass + a thin high drone."""
    n = ns(dur)
    t = t_axis(n)
    out = np.zeros(n)
    unit = ns(1.2)
    bass = saw_note(hz('A1'), unit, rng) + 0.7 * np.sin(TWO_PI * hz('A1') * t_axis(unit))
    bass = fft_shape(bass, lp(380, 2), pad_s=0.05) * (1 - decay(t_axis(unit), 0.012)) * decay(t_axis(unit), 0.45)
    k = 0
    while k * 1.0 < dur:
        place(out, bass * (0.85 + 0.15 * (k % 2 == 0)), ns(k * 1.0))
        k += 1
    drone = (np.sin(TWO_PI * hz('A4') * t) + 0.6 * np.sin(TWO_PI * hz('E5') * t + 1.0)) \
        * (0.6 + 0.4 * np.sin(TWO_PI * 0.17 * t)) * 0.12
    return (out + drone) * env_ar(n, 0.6, 1.0)


def s_whoosh(dur, rng, ctx):
    n = ns(dur)
    x = rng.standard_normal(n)
    lo, hi = 250.0, 2600.0

    def g(tc, f):
        u = np.clip(tc / max(dur, 1e-3), 0, 1)[:, None]
        c = lo * (hi / lo) ** u
        return np.exp(-0.5 * (np.log2(np.maximum(f[None, :], 20) / c) / 0.85) ** 2)

    y = stft_shape(x, g, n_fft=1024, hop=256)
    u = np.linspace(0, 1, n)
    e = np.sin(math.pi * np.clip(u, 0, 1) ** 0.75) ** 2
    return y * e


def heartbeat_onsets(dur, b0=62.0, b1=104.0):
    """Lub times over a bed: tempo ramps linearly b0 -> b1 bpm across the bed. -> [(t, bpm)]"""
    out, tt = [], 0.02
    while tt < dur:
        bpm = b0 + (b1 - b0) * min(1.0, tt / max(dur, 1e-3))
        out.append((tt, bpm))
        tt += 60.0 / bpm
    return out


def s_heartbeat(dur, rng, ctx):
    """Lub-dub with the tempo rising bpm[0] -> bpm[1] over the bed (default 62 -> 104). Illustration."""
    b0, b1 = (ctx.get('bpm') or [62.0, 104.0])[:2]
    n = ns(dur + 0.5)
    out = np.zeros(n)
    lub = thump(80, 46, 0.03, 0.075, 0.3, drive=2.6)
    dub = thump(92, 54, 0.025, 0.055, 0.25, drive=2.2) * 0.62
    for tt, bpm in heartbeat_onsets(dur, b0, b1):
        amp = 0.82 + 0.18 * min(1.0, tt / max(dur, 1e-3))
        place(out, lub * amp, ns(tt))
        place(out, dub * amp, ns(tt + 0.33 - (bpm - 60) * 0.0013))
    nz = fft_shape(rng.standard_normal(n), lp(160, 2), pad_s=0.0)
    out += 0.05 * nz / (np.std(nz) + 1e-9) * np.convolve(np.abs(out), np.ones(480) / 480, 'same')
    return fft_shape(out, chain(lp(420, 2), hp(28, 2)), pad_s=0.1)


def s_thud_fall(dur, rng, ctx):
    """A body falling on dirt (illustration)."""
    n = ns(max(dur, 1.0))
    t = t_axis(n)
    out = np.zeros(n)
    place(out, thump(85, 40, 0.035, 0.14, 0.6, drive=3.0), 0)
    place(out, 0.45 * thump(110, 55, 0.02, 0.07, 0.3, drive=2.0), ns(0.17))
    dirt = fft_shape(rng.standard_normal(n), lp(900, 2), pad_s=0.0)
    dirt = dirt / (np.std(dirt) + 1e-9) * decay(t, 0.09) * 0.35
    out += dirt
    for _ in range(14):
        at = rng.uniform(0.05, 0.6)
        c = fft_shape(rng.standard_normal(ns(0.01)), bp(2000, 6000), pad_s=0.0) * decay(t_axis(ns(0.01)), 0.002)
        place(out, c * 0.6 * math.exp(-at / 0.25), ns(at))
    return out


def s_rewind(dur, rng, ctx):
    """Tape-rewind chatter: rising, wobbling saw + noise band, then a stop clack."""
    n = ns(dur)
    t = t_axis(n)
    u = t / max(dur, 1e-3)
    f = 300.0 * 2.0 ** (3.2 * u) * (1 + 0.07 * np.sin(TWO_PI * 23 * t))
    ph = np.cumsum(f) / SR
    saw = 2.0 * (ph % 1.0) - 1.0
    saw = fft_shape(saw, lp(6000, 2), pad_s=0.05)

    def g(tc, fq):
        c = 1.5 * 300.0 * 2.0 ** (3.2 * np.clip(tc / max(dur, 1e-3), 0, 1))[:, None]
        return np.exp(-0.5 * (np.log2(np.maximum(fq[None, :], 20) / c) / 0.6) ** 2)

    nz = stft_shape(rng.standard_normal(n), g, n_fft=1024, hop=256)
    nz /= np.std(nz) + 1e-9
    flutter = 1.0 + 0.3 * np.sin(TWO_PI * 41 * t)
    y = (0.35 * saw + 0.5 * nz) * flutter * env_ar(n, 0.12, 0.08)
    place(y, 0.8 * click(rng, f=1800, body=600), max(0, n - ns(0.06)))
    return y


def s_buzz_warning(dur, rng, ctx):
    return motor([(0.0, 0.300), (0.300 + 0.250, 0.300)], rng=rng)      # VIB_WARNING_N 2 x ON 300, VIB_GAP_MS 250


def s_buzz_danger(dur, rng, ctx):
    on, gap = 0.600, 0.250                                              # VIB_DANGER_N 3 x ON 600, VIB_GAP_MS 250
    return motor([(k * (on + gap), on) for k in range(3)], rng=rng)


def s_buzz_proximity(dur, rng, ctx):
    return motor([(0.0, 0.400)], rng=rng)                               # illustration: 1 x 400 ms


def s_click_ok(dur, rng, ctx):
    n = ns(0.2)
    out = np.zeros(n)
    place(out, click(rng, f=3100, body=1500), 0)
    place(out, click(rng, f=2600, body=1200, amp=0.45), ns(0.09))
    return out


def repeat_units(unit, period, dur, extra=0.0):
    n = ns(dur + extra) + unit.shape[0]
    out = np.zeros(n)
    k = 0
    while k * period < dur - 1e-6:
        place(out, unit, ns(k * period))
        k += 1
    return out


def s_beep_countdown(dur, rng, ctx):
    """fall_flow.h:57 countdown: 200 ms beep at 2200 Hz every 1 s (one per presentation second)."""
    return repeat_units(piezo(2200.0, 0.200), float(ctx.get('period') or 1.0), dur)


def s_beep_help(dur, rng, ctx):
    """fall_flow.h:58 help: 600 ms at 3000 Hz every 3 s."""
    return repeat_units(piezo(3000.0, 0.600), float(ctx.get('period') or 3.0), dur)


def s_buzz_help(dur, rng, ctx):
    """Motor pulses in step with the help beeps (fall_flow.h vibeOn): 600 ms every 3 s."""
    return repeat_units(motor([(0.0, 0.600)], rng=rng), float(ctx.get('period') or 3.0), dur)


def s_beeper_machine(dur, rng, ctx):
    """Machine beeper (illustration: no machine siren hardware yet). One beep per unit, repeat 0.9 s."""
    n = ns(0.45)
    t = t_axis(n)
    f = 1150.0
    x = sum(np.sin(TWO_PI * f * k * t) / k for k in (1, 3, 5, 7, 9))
    x = fft_shape(x, chain(bp(500, 5000, 1)), pad_s=0.02) * env_ar(n, 0.005, 0.01)
    return repeat_units(x, float(ctx.get('period') or 0.9), dur)


def rpm_track(n, rng, rpm_work, events, base_rpm=None):
    """Control-rate rpm curve: starts at rpm_work, approaches each (t, target) with tau 0.45 s; wander 2.5 %."""
    ctrl = 500.0
    m = max(2, int(n / SR * ctrl) + 2)
    tgt = np.full(m, float(rpm_work))
    for t0, r in sorted(events, key=lambda e: (e[0], -e[1])):     # same time: the lower rpm (STOP) wins
        tgt[max(0, int(t0 * ctrl)):] = r
    if base_rpm is not None:
        tgt = base_rpm(np.arange(m) / ctrl)
    a = 1.0 - math.exp(-1.0 / (0.45 * ctrl))
    y = np.empty(m)
    cur = tgt[0]
    for i in range(m):
        cur += (tgt[i] - cur) * a
        y[i] = cur
    out = np.interp(np.arange(n) / SR, np.arange(m) / ctrl, y)
    return out * (1.0 + 0.025 * slow_noise(n, rng, 0.35))


def diesel(dur, rng, ctx, cyl, rpm_work, rpm_idle, rpm_slow, whine=0.0):
    n = ns(dur)
    if n == 0:
        return np.zeros(0)
    ev = []
    for t0, kind in ctx.get('rpm_events', []):
        ev.append((t0, rpm_idle if kind == 'stop' else rpm_slow))
    base = None
    if ctx.get('rpm'):
        kf = sorted((float(a) - ctx['T0'], float(b)) for a, b in ctx['rpm'])
        base = lambda tt: np.interp(tt, [k[0] for k in kf], [k[1] for k in kf])
    rpm = rpm_track(n, rng, ctx.get('rpm0', rpm_work), ev, base)
    ff = rpm / 60.0 * cyl / 2.0
    ph = TWO_PI * np.cumsum(ff) / SR
    cyc = np.floor(ph / TWO_PI).astype(np.int64)
    amp_c = 1.0 + 0.09 * rng.standard_normal(cyl)
    a = amp_c[cyc % cyl]
    pulse = ((1 + np.cos(ph)) / 2.0)
    x = a * (pulse ** 3 + 0.6 * pulse ** 12)
    x -= np.mean(x)
    exhaust = colored(n, rng, chain(lp(420, 2), hp(30, 2))) * (0.45 + pulse)
    clatter = colored(n, rng, bp(1500, 5000)) * pulse ** 2
    y = 1.0 * x / (np.std(x) + 1e-9) + 0.55 * exhaust + 0.16 * clatter
    if whine:
        t = t_axis(n)
        fw = rpm * 0.32
        pw = TWO_PI * np.cumsum(fw) / SR
        y += whine * (np.sin(pw) + 0.3 * np.sin(2 * pw)) * (0.7 + 0.3 * slow_noise(n, rng, 0.5))
    y *= 1.0 + 0.06 * slow_noise(n, rng, 0.4)
    y *= (rpm / float(rpm_work)) ** 0.9                       # quieter at idle
    return fft_shape(y, chain(lp(3200, 1), hp(28, 2)), pad_s=0.1)


def s_engine_backhoe(dur, rng, ctx):
    return diesel(dur, rng, ctx, cyl=4, rpm_work=1750, rpm_idle=780, rpm_slow=1150)


def s_engine_crane(dur, rng, ctx):
    return diesel(dur, rng, ctx, cyl=6, rpm_work=1450, rpm_idle=760, rpm_slow=1050, whine=0.12)


def s_engine_rpm_down(dur, rng, ctx):
    """One-shot: engine running at work rpm drops to a slow rpm (machine SLOW)."""
    c = dict(ctx)
    c['rpm_events'] = [(0.35, 'slow')]
    y = diesel(dur, rng, c, cyl=4, rpm_work=1750, rpm_idle=780, rpm_slow=1050)
    return y * env_ar(len(y), 0.25, 0.7)


def s_hyd_brake(dur, rng, ctx):
    """Hydraulic brake / valve: clunk, air hiss, short squeal (illustration)."""
    n = ns(max(dur, 1.6))
    t = t_axis(n)
    out = np.zeros(n)
    place(out, 0.9 * thump(140, 70, 0.02, 0.07, 0.25, drive=2.5), 0)
    place(out, 0.5 * click(rng, f=2300, body=900), 0)
    hiss = fft_shape(rng.standard_normal(n), chain(hp(2200, 2), lp(11000, 1)), pad_s=0.0)
    hiss /= np.std(hiss) + 1e-9
    he = np.where(t < 0.04, 0, (1 - decay(np.maximum(t - 0.04, 0), 0.01)) * decay(np.maximum(t - 0.04, 0), 0.38))
    out += 0.42 * hiss * he
    sq = (t > 0.08) & (t < 0.55)
    fsq = 2350 * (1 + 0.01 * np.sin(TWO_PI * 9 * t))
    out += 0.07 * np.sin(TWO_PI * np.cumsum(fsq) / SR) * sq * np.sin(math.pi * np.clip((t - 0.08) / 0.47, 0, 1))
    chuff = fft_shape(rng.standard_normal(n), lp(320, 2), pad_s=0.0)
    out += 0.3 * chuff / (np.std(chuff) + 1e-9) * decay(t, 0.12)
    return out


def s_impact(dur, rng, ctx):
    """Machine hits a person / steel: boom + clang + crunch (WITHOUT side, illustration)."""
    n = ns(max(dur, 2.5))
    t = t_axis(n)
    out = thump(95, 34, 0.05, 0.4, n / SR, drive=3.0)
    out = out + 0.6 * bell(215.0, n / SR, ratios=(1.0, 2.31, 3.89, 5.43, 6.98, 9.1),
                           amps=(1.0, 0.7, 0.5, 0.4, 0.25, 0.2), taus=(1.2, 0.9, 0.7, 0.5, 0.4, 0.3))
    cr = fft_shape(rng.standard_normal(n), bp(400, 6000), pad_s=0.0)
    out += 0.5 * cr / (np.std(cr) + 1e-9) * decay(t, 0.15)
    return out


def s_footsteps_run(dur, rng, ctx):
    """Running steps on gravel, ~3 steps/s (bed: crescendo -5 dB -> 0 as he comes in)."""
    rate = float(ctx.get('rate') or 3.0)
    n = ns(dur + 0.3)
    out = np.zeros(n)
    tt, k = 0.03, 0
    while tt < dur:
        m = ns(0.12)
        tm = t_axis(m)
        crunch = fft_shape(rng.standard_normal(m), bp(500, 4200), pad_s=0.0)
        crunch *= (rng.random(m) < 0.25) * 1.0 + 0.35
        crunch = crunch / (np.std(crunch) + 1e-9) * decay(tm, 0.035)
        st = 0.55 * crunch + thump(110, 62, 0.012, 0.03, 0.12, drive=1.5)
        lvl = db(-5.0 * (1.0 - tt / max(dur, 1e-3))) * (1.0 if k % 2 == 0 else db(-1.5))
        place(out, st * lvl, ns(tt + rng.uniform(-0.012, 0.012)))
        tt += 1.0 / rate
        k += 1
    return out


def s_ping_anchor(dur, rng, ctx):
    n = ns(0.7)
    t = t_axis(n)
    f = 1900.0 * (1 + 0.06 * rng.uniform(-1, 1))
    x = (np.sin(TWO_PI * f * t) + 0.35 * np.sin(TWO_PI * 2 * f * t) * decay(t, 0.04)) * (1 - decay(t, 0.002)) * decay(t, 0.12)
    y = x.copy()
    place(y, 0.3 * x, ns(0.11))
    place(y, 0.12 * x, ns(0.22))
    return y


def s_tick_map(dur, rng, ctx):
    """Soft UI tick; as a bed: random ticks (rate/s, default 5)."""
    m = ns(0.03)
    tm = t_axis(m)
    tick = np.sin(TWO_PI * 3900 * tm) * decay(tm, 0.0025) + 0.3 * fft_shape(rng.standard_normal(m), hp(3000), pad_s=0.0) * decay(tm, 0.001)
    if dur <= 0.06:
        return tick
    rate = float(ctx.get('rate') or 5.0)
    out = np.zeros(ns(dur) + m)
    tt = rng.exponential(1 / rate) * 0.5
    while tt < dur:
        place(out, tick * rng.uniform(0.4, 1.0), ns(tt))
        tt += rng.exponential(1 / rate)
    return out


def s_pad_warm(dur, rng, ctx):
    return chord_pad(notes('D3', 'A3', 'D4', 'F#4', 'E5'), dur, rng, cutoff=1100.0, attack=min(1.8, dur / 3),
                     release=min(2.5, dur / 3))


def s_music_rise(dur, rng, ctx):
    """Rising cue in D: Bm - G - D - A, filter opening, plucked eighths joining halfway."""
    n = ns(dur)
    out = np.zeros(n + ns(1.0))
    prog = [notes('B2', 'D3', 'F#3', 'B3'), notes('G2', 'D3', 'G3', 'B3'), notes('D3', 'F#3', 'A3', 'D4'),
            notes('A2', 'E3', 'A3', 'C#4')]
    seg = dur / len(prog)
    cut = [600.0, 1000.0, 1700.0, 2800.0]
    for i, ch in enumerate(prog):
        p = chord_pad(ch, seg + 0.4, rng, cutoff=cut[i], attack=0.25 if i else 0.8, release=0.4)
        place(out, p * (0.55 + 0.45 * i / (len(prog) - 1)), ns(i * seg))
    step = 60.0 / 96 / 2
    tt = dur * 0.4
    k = 0
    while tt < dur - 0.2:
        ch = prog[min(len(prog) - 1, int(tt / seg))]
        f = ch[1:][k % (len(ch) - 1)] * 2
        place(out, 0.22 * pluck(f, 0.45) * (0.5 + 0.5 * (tt - dur * 0.4) / (dur * 0.6)), ns(tt))
        tt += step
        k += 1
    return out[:n] * env_ar(n, 0.3, 0.8)


def s_music_resolve(dur, rng, ctx):
    """Asus4 -> D: tension released, with a soft bell on the resolution."""
    dur = max(dur, 3.0)
    n = ns(dur)
    out = np.zeros(n + ns(1.0))
    t1 = min(1.3, dur * 0.25)
    place(out, chord_pad(notes('A2', 'D3', 'E3', 'A3'), t1 + 0.3, rng, cutoff=900, attack=0.3, release=0.3), 0)
    place(out, chord_pad(notes('D2', 'D3', 'F#3', 'A3', 'D4', 'E5'), dur - t1, rng, cutoff=1300, attack=0.2,
                         release=min(2.5, (dur - t1) * 0.6)), ns(t1))
    place(out, 0.35 * bell(hz('D5'), min(3.0, dur - t1)), ns(t1))
    place(out, 0.2 * bell(hz('A5'), min(2.5, dur - t1 - 0.15)), ns(t1 + 0.15))
    return out[:n] * env_ar(n, 0.25, 0.2)


def s_chime(dur, rng, ctx):
    x = bell(hz('D6'), max(dur, 2.5))
    place(x, 0.5 * bell(hz('A6'), max(dur, 2.5) - 0.12)[:len(x) - ns(0.12)], ns(0.12))
    return x


def s_tone_rise(dur, rng, ctx):
    """Rising tone (S08: the stop ring grows): sine pair gliding up an octave, swelling."""
    n = ns(dur)
    t = t_axis(n)
    u = t / max(dur, 1e-3)
    f = 220.0 * 2.0 ** (1.0 * u)
    ph = TWO_PI * np.cumsum(f) / SR
    x = np.sin(ph) + 0.5 * np.sin(1.5 * ph + 0.3) + 0.25 * np.sin(2 * ph + 0.9)
    return x * (0.3 + 0.7 * u) * env_ar(n, 0.4, 0.5)


# id -> (generator, norm, default cue dur, room wet, kind, tag / source)
#   kind 'shot' = one-shot; 'loop' = continuous (bed); 'pattern' = one unit as a cue, repeats over a bed
SOUNDS = {
    'amb_site':       (s_amb_site, 'rms', 8.0, 0.0, 'loop', 'site ambience bed'),
    'pulse_synth':    (s_pulse_synth, 'rms', 6.0, 0.25, 'loop', 'music: synth pulse'),
    'whoosh':         (s_whoosh, 'peak', 0.9, 0.15, 'shot', 'transition'),
    'heartbeat':      (s_heartbeat, 'peak', 8.0, 0.0, 'pattern', 'ILLUS heartbeat 62 -> 104 bpm'),
    'thud_fall':      (s_thud_fall, 'peak', 1.0, 0.12, 'shot', 'ILLUS body fall'),
    'lp_sweep':       (None, 'peak', 3.0, 0.0, 'control', 'control: amb_site -> lowpass 700 Hz over 3 s'),
    'rewind':         (s_rewind, 'peak', 1.4, 0.1, 'shot', 'transition: replay'),
    'buzz_warning':   (s_buzz_warning, 'peak', 0.85, 0.0, 'shot', 'FW config.h VIB_WARNING 2 x 300 ms, gap 250'),
    'buzz_danger':    (s_buzz_danger, 'peak', 2.3, 0.0, 'shot', 'FW config.h VIB_DANGER 3 x 600 ms, gap 250'),
    'click_ok':       (s_click_ok, 'peak', 0.2, 0.0, 'shot', 'band button press'),
    'engine_backhoe': (s_engine_backhoe, 'rms', 6.0, 0.0, 'loop', 'backhoe engine bed (rpm down on STOP)'),
    'hyd_brake':      (s_hyd_brake, 'peak', 1.6, 0.1, 'shot', 'ILLUS hydraulic brake'),
    'beep_countdown': (s_beep_countdown, 'peak', 0.2, 0.0, 'pattern', 'FW fall_flow.h:57 200 ms 2200 Hz every 1 s'),
    'beep_help':      (s_beep_help, 'peak', 0.6, 0.0, 'pattern', 'FW fall_flow.h:58 600 ms 3000 Hz every 3 s'),
    'buzz_help':      (s_buzz_help, 'peak', 0.6, 0.0, 'pattern', 'FW motor in step with the help beeps'),
    'footsteps_run':  (s_footsteps_run, 'peak', 3.0, 0.08, 'pattern', 'running steps'),
    'music_resolve':  (s_music_resolve, 'peak', 6.0, 0.25, 'shot', 'music: Asus4 -> D'),
    'ping_anchor':    (s_ping_anchor, 'peak', 0.7, 0.2, 'shot', 'anchor ping'),
    'tick_map':       (s_tick_map, 'peak', 0.03, 0.05, 'pattern', 'map tick'),
    'pad_warm':       (s_pad_warm, 'rms', 8.0, 0.25, 'loop', 'music: warm pad'),
    'beeper_machine': (s_beeper_machine, 'peak', 0.45, 0.12, 'pattern', 'ILLUS machine beeper (no siren hardware yet)'),
    'buzz_proximity': (s_buzz_proximity, 'peak', 0.62, 0.0, 'shot', 'ILLUS proximity buzz 1 x 400 ms'),
    'engine_crane':   (s_engine_crane, 'rms', 6.0, 0.0, 'loop', 'crane engine bed'),
    'impact':         (s_impact, 'peak', 2.5, 0.2, 'shot', 'ILLUS impact'),
    'engine_rpm_down': (s_engine_rpm_down, 'rms', 3.0, 0.0, 'shot', 'engine slows (SLOW)'),
    'chime':          (s_chime, 'peak', 3.0, 0.3, 'shot', 'results chime'),
    'music_rise':     (s_music_rise, 'rms', 10.0, 0.25, 'loop', 'music: rise'),
    'tone_rise':      (s_tone_rise, 'rms', 6.0, 0.2, 'loop', 'rising tone (S08), extra id'),
}
ALIASES = {'rising_tone': 'tone_rise'}
CONTRACT_IDS = ['amb_site', 'pulse_synth', 'whoosh', 'heartbeat', 'thud_fall', 'lp_sweep', 'rewind', 'buzz_warning',
                'buzz_danger', 'click_ok', 'engine_backhoe', 'hyd_brake', 'beep_countdown', 'beep_help', 'buzz_help',
                'footsteps_run', 'music_resolve', 'ping_anchor', 'tick_map', 'pad_warm', 'beeper_machine',
                'buzz_proximity', 'engine_crane', 'impact', 'engine_rpm_down', 'chime', 'music_rise']
FADES = {  # bed (fade_in, fade_out) defaults; pattern beds ring out past T1 (no cut)
    'amb_site': (2.0, 1.5), 'engine_backhoe': (0.4, 0.6), 'engine_crane': (0.4, 0.6), 'pulse_synth': (0.5, 1.0),
    'pad_warm': (1.5, 2.0), 'music_rise': (0.3, 1.0), 'tone_rise': (0.3, 0.5),
}
ENGINES = ('engine_backhoe', 'engine_crane')
L_AMB_GAIN = db(-3.0)       # the centre amb moved to the WITHOUT (L) stem in split shots: -3 dB, then 700 Hz lowpass


def normalize(x, norm):
    if x.size == 0:
        return x
    if norm == 'rms':
        r = float(np.sqrt(np.mean(np.square(x))))
        return x / r if r > 1e-12 else x
    p = float(np.max(np.abs(x)))
    return x / p if p > 1e-12 else x


def render_sound(sid, dur, seed_parts, ctx=None):
    fn, norm, _, _, _, _ = SOUNDS[sid]
    y = fn(dur, rng_for(sid, *seed_parts), ctx or {})
    return normalize(np.asarray(y, dtype=np.float64), norm)


# ----------------------------------------------------------------------------- mixing

def canon_id(sid):
    return ALIASES.get(sid, sid)


def canon_side(s):
    s = (s or 'C').upper()
    return s if s in ('L', 'R', 'C') else 'C'


def split_windows(doc):
    out = []
    for s in doc.get('shots') or []:
        runs = s.get('runs') or {}
        if runs.get('L') and runs.get('R'):
            out.append((float(s['T0']), float(s['T1'])))
    return out


def shot_end(doc, T, shot_id=None):
    for s in doc.get('shots') or []:
        if (shot_id and s.get('id') == shot_id) or (not shot_id and float(s['T0']) <= T < float(s['T1'])):
            return float(s['T1'])
    return None


def bed_runs(beds):
    """Group beds by (id, side); touching beds (gap <= 0.05 s) become one run. Overlapping beds stay apart."""
    groups = {}
    for b in beds:
        groups.setdefault((canon_id(b['id']), canon_side(b.get('side'))), []).append(b)
    runs = []
    for (sid, side), bs in groups.items():
        bs = sorted(bs, key=lambda b: (float(b['T0']), float(b['T1'])))
        open_runs = []
        for b in bs:
            T0, T1 = float(b['T0']), float(b['T1'])
            if T1 <= T0:
                continue
            for r in open_runs:
                if abs(T0 - r['T1']) <= 0.05:
                    r['parts'].append(b)
                    r['T1'] = T1
                    break
            else:
                r = {'id': sid, 'side': side, 'T0': T0, 'T1': T1, 'parts': [b]}
                open_runs.append(r)
                runs.append(r)
    return runs


def gain_curve(run, n, kind):
    """Per-sample linear gain over a run: each part's gain_db, 0.25 s crossfades between parts, run fades."""
    g = np.zeros(n)
    T0 = run['T0']
    parts = run['parts']
    for k, b in enumerate(parts):
        a, e = ns(float(b['T0']) - T0), ns(float(b['T1']) - T0)
        g[a:min(e, n)] = db(float(b.get('gain_db', 0.0)))
        if k > 0:                                         # smooth the step at the boundary
            x = ns(0.25)
            lo, hi = max(0, a - x // 2), min(n, a + x // 2)
            if hi > lo:
                g[lo:hi] = np.linspace(g[lo - 1] if lo > 0 else g[lo], g[min(hi, n - 1)], hi - lo)
    if kind == 'pattern':                                 # ring out past T1 at the last part's gain
        e = ns(run['T1'] - T0)
        if e < n:
            g[e:] = db(float(parts[-1].get('gain_db', 0.0)))
    fi_d, fo_d = FADES.get(run['id'], (0.05, 0.1))
    fi = float(parts[0].get('fade_in', fi_d))
    fo = float(parts[-1].get('fade_out', fo_d))
    a = min(n, ns(fi))
    if a > 0:
        g[:a] *= np.sin(np.linspace(0, math.pi / 2, a)) ** 2
    if kind != 'pattern':
        e = min(n, ns(run['T1'] - T0))
        b = min(e, ns(fo))
        if b > 0:
            g[e - b:e] *= np.cos(np.linspace(0, math.pi / 2, b)) ** 2
        g[e:] = 0.0
    return g


def window_weight(n_total, windows, ramp=0.3):
    """0..1 weight over the timeline: 1 inside the windows, cosine ramps of `ramp` s outside their edges."""
    w = np.zeros(n_total)
    r = ns(ramp)
    for T0, T1 in windows:
        a, b = ns(T0), ns(T1)
        w[max(0, a):min(n_total, b)] = 1.0
        if r > 0:
            lo = max(0, a - r)
            if a > lo:
                w[lo:a] = np.maximum(w[lo:a], np.sin(np.linspace(0, math.pi / 2, a - lo, endpoint=False)) ** 2)
            hi = min(n_total, b + r)
            if hi > b:
                w[b:hi] = np.maximum(w[b:hi], np.cos(np.linspace(0, math.pi / 2, hi - b)) ** 2)
    return w


def apply_lp_sweep(A, run_T0, sweeps):
    """Low-pass the stereo amb A (from run_T0) for each (Ts, sweep_s, hold_end): 12 kHz -> 700 Hz, hold, release."""
    for Ts, sw, hold_end in sweeps:
        rel = 0.3
        a = ns(Ts - run_T0)
        b = min(A.shape[0], ns(hold_end + rel - run_T0))
        if b <= a:
            continue
        pad = 2048
        lo, hi = max(0, a - pad), min(A.shape[0], b + pad)
        seg = A[lo:hi]
        t_lo = run_T0 + lo / SR

        def g(tc, f, t_lo=t_lo, Ts=Ts, sw=sw, hold_end=hold_end):
            T = (t_lo + tc)[:, None]
            u = np.clip((T - Ts) / max(sw, 1e-3), 0, 1)
            c = 12000.0 * (700.0 / 12000.0) ** u
            r = np.clip((T - hold_end) / rel, 0, 1)
            c = c * (20000.0 / 700.0) ** r
            c = np.where(T < Ts, 24000.0, c)
            return 1.0 / np.sqrt(1.0 + (f[None, :] / c) ** 4)

        y = np.stack([stft_shape(seg[:, ch], g) for ch in range(2)], 1)
        k = ns(0.01)
        ia, ib = a - lo, b - lo
        out = seg.copy()
        out[ia:ib] = y[ia:ib]
        if k > 0 and ib - ia > 2 * k:
            w = np.linspace(0, 1, k)[:, None]
            out[ia:ia + k] = seg[ia:ia + k] * (1 - w) + y[ia:ia + k] * w
            out[ib - k:ib] = y[ib - k:ib] * (1 - w) + seg[ib - k:ib] * w
        A[lo:hi] = out
    return A


def build_stems(doc, log=print):
    D = float(doc['duration'])
    N = ns(D) + ns(6.0)                   # tails past the end are cut at the master
    L = np.zeros(N)
    R = np.zeros(N)
    C = np.zeros((N, 2))
    stem = {'L': L, 'R': R, 'C': C}
    splits = split_windows(doc)
    counts = {}
    warned = set()

    def known(sid):
        if sid in SOUNDS:
            return True
        if sid not in warned:
            log(f'[story_audio] warning: unknown sound id "{sid}" skipped')
            warned.add(sid)
        return False

    def add(side, y, T, wet):
        if side == 'C':
            if y.ndim == 1:
                y = add_room(y, wet, stereo=True)
            place(C, y, ns(T))
        else:
            if y.ndim == 2:
                y = y.mean(1)
            place(stem[side], add_room(y, wet, stereo=False), ns(T))

    cues = sorted((dict(c, id=canon_id(c['id']), side=canon_side(c.get('side'))) for c in doc.get('cues') or []),
                  key=lambda c: float(c['T']))
    runs = bed_runs(doc.get('beds') or [])
    consumed = set()

    # engines: rpm events from same-side STOP (hyd_brake) / SLOW (engine_rpm_down) cues inside the run or
    # at its end. A bed that ends at such a cue or in mid-shot is a machine stopping: it gets a 3 s idle
    # tail (rpm down, 2 s fade, clipped at the shot end) instead of a plain fade.
    bounds = sorted({float(s['T0']) for s in doc.get('shots') or []} | {float(s['T1']) for s in doc.get('shots') or []})
    for r in runs:
        if r['id'] in ENGINES:
            ev = []
            for i, c in enumerate(cues):
                T = float(c['T'])
                if c['side'] == r['side'] and r['T0'] <= T <= r['T1'] + 0.5:
                    if c['id'] == 'hyd_brake':
                        ev.append((T - r['T0'], 'stop'))
                    elif c['id'] == 'engine_rpm_down':
                        ev.append((T - r['T0'], 'slow'))
                        consumed.add(i)
            near_end = any(abs(r['T0'] + t - r['T1']) <= 0.5 for t, _ in ev)
            mid_shot = bool(bounds) and min(abs(r['T1'] - b) for b in bounds) > 0.05
            if near_end or mid_shot:
                if not near_end:
                    ev.append((r['T1'] - r['T0'], 'stop'))
                se = shot_end(doc, r['T1'] - 1e-6)
                tail = 3.0 if se is None else max(0.0, min(3.0, se - r['T1']))
                if tail > 0.05:
                    r['tail'] = tail
            r['rpm_events'] = ev

    # beds
    amb_cov = np.zeros(N)
    split_w = window_weight(N, splits) if splits else None
    for k, r in enumerate(runs):
        sid = r['id']
        if not known(sid) or SOUNDS[sid][4] == 'control':
            continue
        kind = SOUNDS[sid][4]
        if r.get('tail'):
            last = dict(r['parts'][-1], T1=r['T1'] + r['tail'], fade_out=min(2.0, r['tail']))
            r = dict(r, T1=r['T1'] + r['tail'], parts=r['parts'][:-1] + [last])
        dur = r['T1'] - r['T0']
        ctx = dict(r['parts'][0])
        ctx.update({'T0': r['T0'], 'rpm_events': r.get('rpm_events', [])})
        y = render_sound(sid, dur, (r['side'], round(r['T0'], 3), k), ctx)
        n = y.shape[0] if kind == 'pattern' else min(y.shape[0], ns(dur))
        y = y[:n]
        g = gain_curve(r, n, kind)
        y = y * (g[:, None] if y.ndim == 2 else g)
        counts[sid] = counts.get(sid, 0) + 1
        a = ns(r['T0'])
        if sid == 'amb_site':
            if y.ndim == 1:
                y = np.stack([y, y], 1)
            sweeps = []
            for c in cues:
                if c['id'] == 'lp_sweep' and r['T0'] <= float(c['T']) < r['T1']:
                    Ts = float(c['T'])
                    sw = float(c.get('dur') or 3.0)
                    he = shot_end(doc, Ts, c.get('shot')) or min(r['T1'], Ts + sw + 3.0)
                    sweeps.append((Ts, sw, max(he, Ts + sw)))
                    counts['lp_sweep'] = counts.get('lp_sweep', 0) + 1
            if sweeps:
                y = apply_lp_sweep(y, r['T0'], sweeps)
            cov = np.zeros(N)
            place(cov, g, a)
            amb_cov = np.maximum(amb_cov, cov)
            if r['side'] == 'C' and split_w is not None:
                w = np.zeros(n)
                w[:] = split_w[a:a + n] if a + n <= N else np.pad(split_w[a:], (0, a + n - N))
                place(C, y * (1 - w)[:, None], a)
                place(L, y[:, 0] * w * L_AMB_GAIN, a)        # WITHOUT side: quieter as well as muffled
                place(R, y[:, 1] * w, a)
                continue
        add(r['side'], y, r['T0'], 0.0 if kind == 'loop' else SOUNDS[sid][3])

    # WITHOUT side never silent: amb floor (-30 dB RMS) where a split shot has no amb bed
    floor = db(-30.0)
    for T0, T1 in splits:
        a, b = ns(T0), min(N, ns(T1))
        if b <= a:
            continue
        need = np.clip(1.0 - amb_cov[a:b] / floor, 0.0, 1.0)
        if need.max() <= 0.01:
            continue
        x = render_sound('amb_site', (b - a) / SR, ('floor', round(T0, 3)))[:, 0]
        x = x[:b - a] * floor * need * env_ar(b - a, 0.3, 0.3)
        place(L, x, a)
        counts['amb_floor_L'] = counts.get('amb_floor_L', 0) + 1

    # one-shots
    for i, c in enumerate(cues):
        sid = c['id']
        if i in consumed or not known(sid) or SOUNDS[sid][4] == 'control':
            if sid == 'engine_rpm_down' and i in consumed:
                counts['engine_rpm_down(bed)'] = counts.get('engine_rpm_down(bed)', 0) + 1
            continue
        dur = c.get('dur')
        if dur is None and SOUNDS[sid][4] == 'loop':            # continuous sound as a cue: to the end of its shot
            se = shot_end(doc, float(c['T']), c.get('shot'))
            dur = max(1.0, se - float(c['T'])) if se is not None else None
        dur = float(dur or SOUNDS[sid][2])
        y = render_sound(sid, dur, (c['side'], round(float(c['T']), 3), i), dict(c))
        add(c['side'], y * db(float(c.get('gain_db', 0.0))), float(c['T']), SOUNDS[sid][3])
        counts[sid] = counts.get(sid, 0) + 1
    return L, R, C, counts


def ffmpeg_mix(L, R, C, work):
    """L lowpass 700 Hz + pan -0.6, R pan +0.6, C as is; amix without normalisation -> (n, 2) float."""
    paths = {}
    for name, x, ch in (('L', L, 1), ('R', R, 1), ('C', C, 2)):
        p = os.path.join(work, f'stem_{name}.f32')
        np.ascontiguousarray(x, dtype='<f4').tofile(p)
        paths[name] = (p, ch)
    th = lambda pos: ((pos + 1) * math.pi / 4)   # constant-power pan law
    gl_l, gr_l = math.cos(th(-0.6)), math.sin(th(-0.6))
    gl_r, gr_r = math.cos(th(0.6)), math.sin(th(0.6))
    graph = (f'[0:a]lowpass=f=700,pan=stereo|c0={gl_l:.4f}*c0|c1={gr_l:.4f}*c0[l];'
             f'[1:a]pan=stereo|c0={gl_r:.4f}*c0|c1={gr_r:.4f}*c0[r];'
             f'[l][r][2:a]amix=inputs=3:normalize=0:dropout_transition=0[m]')
    out = os.path.join(work, 'mix.f32')
    cmd = ['ffmpeg', '-y', '-hide_banner', '-loglevel', 'error']
    for name in ('L', 'R', 'C'):
        p, ch = paths[name]
        cmd += ['-f', 'f32le', '-ar', str(SR), '-ac', str(ch), '-i', p]
    cmd += ['-filter_complex', graph, '-map', '[m]', '-f', 'f32le', '-ar', str(SR), '-ac', '2', out]
    subprocess.run(cmd, check=True)
    y = np.fromfile(out, dtype='<f4').astype(np.float64).reshape(-1, 2)
    for p, _ in paths.values():
        os.remove(p)
    os.remove(out)
    return y


def loudness(x, work):
    """Integrated loudness (LUFS) by ffmpeg ebur128; None if silent / unmeasurable."""
    p = os.path.join(work, 'meas.f32')
    np.ascontiguousarray(x, dtype='<f4').tofile(p)
    r = subprocess.run(['ffmpeg', '-hide_banner', '-nostats', '-f', 'f32le', '-ar', str(SR), '-ac', '2', '-i', p,
                        '-af', 'ebur128', '-f', 'null', '-'], capture_output=True, text=True)
    os.remove(p)
    m = re.findall(r'I:\s+(-?[\d.]+|-inf)\s+LUFS', r.stderr)
    if not m or m[-1] == '-inf':
        return None
    v = float(m[-1])
    return v if v > -70 else None


def limiter(x, ceiling_db=-1.5, lookahead=0.005, release=0.25):
    """Block (1 ms) peak limiter with look-ahead ramp and smooth release; then a hard clip at the ceiling."""
    c = db(ceiling_db)
    n = x.shape[0]
    B = 48
    nb = -(-n // B)
    pk = np.zeros(nb * B)
    pk[:n] = np.max(np.abs(x), axis=1)
    bp_ = pk.reshape(nb, B).max(1)
    g = np.minimum(1.0, c / np.maximum(bp_, 1e-12))
    la = max(1, int(lookahead * SR / B))
    gm = g.copy()
    for k in range(1, la + 1):
        gm[:-k] = np.minimum(gm[:-k], g[k:])
    rel = 1.0 - math.exp(-B / (release * SR))
    out = np.empty(nb)
    cur = 1.0
    gl = gm.tolist()
    for i in range(nb):
        v = gl[i]
        cur = v if v < cur else cur + (v - cur) * rel
        out[i] = cur
    gs = np.interp(np.arange(n), np.arange(nb) * B + B / 2, out)
    y = x * gs[:, None]
    return np.clip(y, -c, c)


def write_wav16(path, x, seed=1):
    """16-bit PCM stereo with TPDF dither (1 LSB), written in 10 s chunks."""
    rng = np.random.default_rng(seed)
    os.makedirs(os.path.dirname(os.path.abspath(path)) or '.', exist_ok=True)
    with wave.open(path, 'wb') as w:
        w.setnchannels(2)
        w.setsampwidth(2)
        w.setframerate(SR)
        step = ns(10.0)
        for i in range(0, x.shape[0], step):
            c = x[i:i + step]
            d = (rng.random(c.shape) - rng.random(c.shape)) / 32768.0
            q = np.clip(np.round((c + d) * 32767.0), -32768, 32767).astype('<i2')
            w.writeframes(q.tobytes())


def read_wav16(path):
    with wave.open(path, 'rb') as w:
        ch, sw, fr, nf = w.getnchannels(), w.getsampwidth(), w.getframerate(), w.getnframes()
        data = np.frombuffer(w.readframes(nf), dtype='<i2').astype(np.float64) / 32768.0
    return data.reshape(-1, ch), fr, sw


def render(doc, out_path, lufs=-16.0, stems_dir=None, log=print):
    D = float(doc['duration'])
    n = ns(D)
    L, R, C, counts = build_stems(doc, log=log)
    work = tempfile.mkdtemp(prefix='story_audio_')
    try:
        if stems_dir:
            os.makedirs(stems_dir, exist_ok=True)
            pk = max(1e-9, np.max(np.abs(L)), np.max(np.abs(R)), np.max(np.abs(C)))
            for name, x in (('L', L), ('R', R), ('C', C)):
                xs = x[:n] / pk * 0.9
                write_wav16(os.path.join(stems_dir, f'stem_{name}.wav'), xs if xs.ndim == 2 else np.stack([xs, xs], 1))
        y = ffmpeg_mix(L, R, C, work)[:n]
        if y.shape[0] < n:
            y = np.pad(y, ((0, n - y.shape[0]), (0, 0)))
        fo = min(n, ns(1.0))                                   # picture fades to black in the last 1 s
        if fo > 0:
            y[n - fo:] *= (np.cos(np.linspace(0, math.pi / 2, fo)) ** 2)[:, None]
        fi = min(n, ns(0.02))
        if fi > 0:
            y[:fi] *= np.linspace(0, 1, fi)[:, None]
        I0 = loudness(y, work) if lufs is not None else None
        gain = 0.0
        if I0 is not None:
            gain = float(np.clip(lufs - I0, -24.0, 24.0))
            y = y * db(gain)
        y = limiter(y)
        write_wav16(out_path, y)
        I1 = loudness(y, work)
    finally:
        shutil.rmtree(work, ignore_errors=True)
    peak = float(np.max(np.abs(y))) if y.size else 0.0
    info = {'out': os.path.abspath(out_path), 'duration': D, 'lufs_in': I0, 'gain_db': round(gain, 2),
            'lufs': I1, 'peak_dbfs': round(20 * math.log10(max(peak, 1e-12)), 2), 'counts': counts}
    return info


# ----------------------------------------------------------------------------- self-test

def on_segments(x, thr_rel=0.2, min_gap=0.03):
    """Segments where the 2 ms envelope exceeds thr_rel x max -> [(t_on, t_off)]."""
    a = np.abs(x if x.ndim == 1 else x.mean(1))
    k = ns(0.002)
    e = np.convolve(a, np.ones(k) / k, 'same')
    on = e > thr_rel * e.max()
    idx = np.flatnonzero(np.diff(on.astype(np.int8)))
    edges = list(idx + 1)
    if on[0]:
        edges = [0] + edges
    if on[-1]:
        edges = edges + [len(on)]
    segs = [(edges[i] / SR, edges[i + 1] / SR) for i in range(0, len(edges) - 1, 2)]
    merged = []
    for s in segs:
        if merged and s[0] - merged[-1][1] < min_gap:
            merged[-1] = (merged[-1][0], s[1])
        else:
            merged.append(s)
    return merged


def peak_freq(x):
    w = np.hanning(len(x))
    S = np.abs(np.fft.rfft(x * w, 1 << 18))
    f = np.fft.rfftfreq(1 << 18, 1.0 / SR)
    return float(f[np.argmax(S)])


def selftest(keep=None):
    fails = []

    def check(name, ok, detail=''):
        print(('PASS ' if ok else 'FAIL ') + name + (f'  [{detail}]' if detail else ''))
        if not ok:
            fails.append(name)

    # 1. library: every contract id renders, finite, normalised
    for sid in CONTRACT_IDS + ['tone_rise']:
        fn, norm, d0, _, kind, _ = SOUNDS[sid]
        if kind == 'control':
            check(f'lib {sid} (control)', fn is None)
            continue
        y = render_sound(sid, d0, ('selftest',))
        ok = y.size > 0 and np.all(np.isfinite(y)) and float(np.max(np.abs(y))) > 0.1
        check(f'lib {sid}', ok, f'{y.shape[0] / SR:.2f} s, {norm}')

    # 2. firmware patterns (durations, gaps, tones)
    def seg_check(name, sid, n_exp, on_exp, gap_exp):
        # motor: onset spacing = ON + GAP exactly; audible length = ON + spin-down tail (<= 50 ms)
        y = render_sound(sid, SOUNDS[sid][2], ('selftest',))
        s = on_segments(y, 0.25)
        ons = [round(float(b - a), 3) for a, b in s]
        pers = [round(float(s[i + 1][0] - s[i][0]), 3) for i in range(len(s) - 1)]
        ok = (len(s) == n_exp and all(on_exp - 0.005 <= o <= on_exp + 0.05 for o in ons)
              and all(abs(p - (on_exp + gap_exp)) <= 0.010 for p in pers))
        check(f'pattern {sid}: {n_exp} x {int(on_exp * 1000)} ms, gap {int(gap_exp * 1000)}', ok,
              f'audible {ons} onset spacing {pers}')

    seg_check('buzz_warning', 'buzz_warning', 2, 0.300, 0.250)
    seg_check('buzz_danger', 'buzz_danger', 3, 0.600, 0.250)
    seg_check('buzz_proximity', 'buzz_proximity', 1, 0.400, 0.0)

    def beep_check(sid, dur, n_exp, on_exp, per_exp, f_exp):
        y = render_sound(sid, dur, ('selftest',))
        s = on_segments(y, 0.3, min_gap=0.01)
        ons = [round(b - a, 3) for a, b in s]
        pers = [round(s[i + 1][0] - s[i][0], 3) for i in range(len(s) - 1)]
        a, b = s[0]
        f = peak_freq(y[ns(a):ns(b)])
        ok = (len(s) == n_exp and all(abs(o - on_exp) <= 0.006 for o in ons)
              and all(abs(p - per_exp) <= 0.003 for p in pers) and abs(f - f_exp) <= 3.0)
        check(f'pattern {sid}: {int(on_exp * 1000)} ms at {int(f_exp)} Hz every {per_exp:g} s', ok,
              f'n {len(s)} on {ons[:3]} period {pers[:3]} f {f:.1f} Hz')

    beep_check('beep_countdown', 5.0, 5, 0.200, 1.0, 2200.0)
    beep_check('beep_help', 9.0, 3, 0.600, 3.0, 3000.0)
    yb = render_sound('buzz_help', 9.0, ('selftest',))
    sb = on_segments(yb, 0.25)
    check('pattern buzz_help: 600 ms motor every 3 s (in step with beep_help)',
          len(sb) == 3 and all(abs((b - a) - 0.6) <= 0.03 for a, b in sb) and all(abs(sb[i][0] - 3.0 * i) <= 0.02 for i in range(3)),
          f'{[(round(a, 3), round(b - a, 3)) for a, b in sb]}')
    on = heartbeat_onsets(11.0)
    st = [a for a, _ in on]
    b_first, b_last = 60 / (st[1] - st[0]), 60 / (st[-1] - st[-2])
    hb = render_sound('heartbeat', 11.0, ('selftest',))
    k = ns(0.02)
    hit = all(np.max(np.abs(hb[ns(a):ns(a) + 4 * k])) > 0.3 for a in st)
    check('heartbeat tempo 62 -> 104 bpm (lub on every onset)', abs(b_first - 62) < 1.5 and abs(b_last - 104) < 6 and hit,
          f'{len(st)} beats, first {b_first:.1f} bpm, last {b_last:.1f} bpm')

    # 3. full pipeline on a synthetic cue list: one split shot, a centre shot, every id
    doc = {'v': 1, 'duration': 24.0, 'shots': [
        {'id': 'T1', 'T0': 0.0, 'T1': 8.0, 'runs': {'C': 'r1'}},
        {'id': 'T2', 'T0': 8.0, 'T1': 16.0, 'runs': {'L': 'noband', 'R': 'rest'}},
        {'id': 'T3', 'T0': 16.0, 'T1': 24.0, 'runs': {'L': 'noband', 'R': 'fall'}}],
        'beds': [
            {'id': 'amb_site', 'T0': 0.0, 'T1': 16.0, 'side': 'C', 'gain_db': -24},    # T3 has no amb: floor
            {'id': 'engine_backhoe', 'T0': 8.0, 'T1': 16.0, 'side': 'R', 'gain_db': -30},
            {'id': 'engine_backhoe', 'T0': 8.0, 'T1': 16.0, 'side': 'L', 'gain_db': -30},
            {'id': 'heartbeat', 'T0': 0.5, 'T1': 5.0, 'side': 'C', 'gain_db': -12},
            {'id': 'beep_countdown', 'T0': 17.0, 'T1': 20.0, 'side': 'R', 'gain_db': -14},
            {'id': 'beep_help', 'T0': 20.0, 'T1': 23.0, 'side': 'R', 'gain_db': -14},
            {'id': 'buzz_help', 'T0': 20.0, 'T1': 23.0, 'side': 'R', 'gain_db': -10},
            {'id': 'footsteps_run', 'T0': 20.5, 'T1': 22.5, 'side': 'R', 'gain_db': -14},
            {'id': 'music_rise', 'T0': 16.0, 'T1': 24.0, 'side': 'C', 'gain_db': -30},
        ],
        'cues': [
            {'T': 0.2, 'id': 'whoosh', 'side': 'C', 'gain_db': -10, 'shot': 'T1', 'src': 'test'},
            {'T': 5.0, 'id': 'thud_fall', 'side': 'C', 'gain_db': -8, 'shot': 'T1', 'src': 'test'},
            {'T': 5.0, 'id': 'lp_sweep', 'side': 'C', 'gain_db': 0, 'shot': 'T1', 'src': 'test'},
            {'T': 9.0, 'id': 'buzz_warning', 'side': 'R', 'gain_db': -6, 'shot': 'T2', 'src': 'test'},
            {'T': 11.0, 'id': 'hyd_brake', 'side': 'R', 'gain_db': -10, 'shot': 'T2', 'src': 'test'},
            {'T': 13.0, 'id': 'click_ok', 'side': 'L', 'gain_db': -6, 'shot': 'T2', 'src': 'test lowpass probe L'},
            {'T': 14.0, 'id': 'click_ok', 'side': 'R', 'gain_db': -6, 'shot': 'T2', 'src': 'test lowpass probe R'},
            {'T': 16.5, 'id': 'impact', 'side': 'L', 'gain_db': -8, 'shot': 'T3', 'src': 'test'},
            {'T': 23.0, 'id': 'chime', 'side': 'C', 'gain_db': -12, 'shot': 'T3', 'src': 'test'},
            {'T': 3.0, 'id': 'not_a_sound', 'side': 'C', 'gain_db': 0, 'shot': 'T1', 'src': 'unknown id is skipped'},
        ]}
    for sid in CONTRACT_IDS:                       # every id once more as a cue (sanity: nothing throws)
        if SOUNDS[sid][4] != 'control':
            doc['cues'].append({'T': 1.0 + 0.5 * (len(doc['cues']) % 20), 'id': sid, 'side': 'C', 'gain_db': -40,
                                'shot': 'T1', 'src': 'all ids'})
    work = keep or tempfile.mkdtemp(prefix='story_audio_test_')
    os.makedirs(work, exist_ok=True)
    try:
        out = os.path.join(work, 'selftest_mix.wav')
        msgs = []
        info = render(doc, out, lufs=-16.0, stems_dir=None, log=msgs.append)
        x, fr, sw = read_wav16(out)
        check('wav 48 kHz stereo 16-bit', fr == SR and x.shape[1] == 2 and sw == 2, f'{fr} Hz {x.shape[1]} ch {8 * sw} bit')
        check('duration = cues duration', abs(x.shape[0] / SR - doc['duration']) < 1e-3, f'{x.shape[0] / SR:.3f} s')
        pk = 20 * math.log10(max(1e-12, float(np.max(np.abs(x)))))
        check('peak below -1 dBFS', pk < -1.0, f'{pk:.2f} dBFS')
        check('loudness near target', info['lufs'] is not None and abs(info['lufs'] + 16.0) < 1.5, f"{info['lufs']} LUFS")
        check('unknown id warned and skipped', any('not_a_sound' in m for m in msgs))
        check('stereo (L != R)', float(np.mean(np.abs(x[:, 0] - x[:, 1]))) > 1e-4)
        # R-side cue louder on the right
        a, b = ns(9.0), ns(9.85)
        rl = np.sqrt(np.mean(x[a:b, 1] ** 2)) / max(1e-12, np.sqrt(np.mean(x[a:b, 0] ** 2)))
        check('R stem panned right (buzz_warning)', rl > 1.4, f'R/L rms {rl:.2f}')
        # the L stem is low-passed: click on L has much less > 3 kHz energy than the same click on R
        L, R, C, _ = build_stems(doc, log=lambda m: None)

        def hf_ratio(sig):
            S = np.abs(np.fft.rfft(sig * np.hanning(len(sig)))) ** 2
            f = np.fft.rfftfreq(len(sig), 1.0 / SR)
            return float(S[f > 3000].sum() / max(S.sum(), 1e-20))

        def mix_click(T, chan):
            seg = x[ns(T):ns(T + 0.12), chan]
            return hf_ratio(seg)

        hl, hr = mix_click(13.0, 0), mix_click(14.0, 1)
        check('WITHOUT stem low-passed (700 Hz)', hl < hr * 0.35, f'>3 kHz share L {hl:.3f} vs R {hr:.3f}')
        # WITHOUT side never silent in split shots (post-lowpass level on the L stem)
        Lf = fft_shape(L, lp(700, 1), pad_s=0.0)
        worst = 0.0
        for T0, T1 in split_windows(doc):
            blk = ns(0.5)
            seg = Lf[ns(T0):ns(T1)]
            rms = [np.sqrt(np.mean(seg[i:i + blk] ** 2)) for i in range(0, len(seg) - blk + 1, blk)]
            worst = min(rms) if worst == 0.0 else min(worst, min(rms))
        check('WITHOUT side never silent in split shots', worst > db(-60), f'min 0.5 s rms {20 * math.log10(max(worst, 1e-12)):.1f} dB (stem)')
        check('amb floor added where no amb bed covers a split shot', info['counts'].get('amb_floor_L', 0) >= 1, str(info['counts'].get('amb_floor_L')))
        check('lp_sweep cue applied', info['counts'].get('lp_sweep', 0) == 1, str(info['counts'].get('lp_sweep')))
        # lp_sweep darkens the amb bed (spectral share above 2 kHz), then releases at the hold end
        def share(sig):
            S = np.abs(np.fft.rfft(sig * np.hanning(len(sig)))) ** 2
            f = np.fft.rfftfreq(len(sig), 1.0 / SR)
            return float(S[f > 2000].sum() / max(S.sum(), 1e-20))
        A = render_sound('amb_site', 10.0, ('selftest-lp',))
        A = apply_lp_sweep(A.copy(), 0.0, [(3.0, 3.0, 8.0)])
        before, after, back = share(A[ns(1.0):ns(2.5), 0]), share(A[ns(6.2):ns(7.8), 0]), share(A[ns(8.6):ns(9.9), 0])
        check('lp_sweep low-passes the amb bed and releases', after < before * 0.2 and back > before * 0.7,
              f'>2 kHz share {before:.3f} -> {after:.4f} -> {back:.3f}')
        # engine rpm drops after the hyd_brake cue on the same side (firing frequency down)
        def fire_hz(sig):
            env = np.abs(fft_shape(sig, lp(150, 2), pad_s=0.0))
            S = np.abs(np.fft.rfft((env - env.mean()) * np.hanning(len(env)), 1 << 19))
            f = np.fft.rfftfreq(1 << 19, 1.0 / SR)
            m = (f > 15) & (f < 90)
            return float(f[m][np.argmax(S[m])])
        eng = render_sound('engine_backhoe', 8.0, ('R', 8.0, 1), {'T0': 8.0, 'rpm_events': [(3.0, 'stop')]})
        f_run, f_idle = fire_hz(eng[ns(0.5):ns(2.8)]), fire_hz(eng[ns(5.0):ns(7.8)])
        check('engine bed rpm down at STOP (hyd_brake)', f_idle < f_run * 0.6, f'firing {f_run:.1f} Hz -> {f_idle:.1f} Hz')
        # engine bed ending mid-shot = machine stopping: idle tail (quieter), gone after tail; loop cue to shot end
        d2 = {'v': 1, 'duration': 10.0, 'shots': [{'id': 'A', 'T0': 0.0, 'T1': 10.0, 'runs': {'C': 'r1'}}],
              'beds': [{'id': 'engine_crane', 'T0': 0.0, 'T1': 4.0, 'side': 'R', 'gain_db': -20}],
              'cues': [{'T': 1.0, 'id': 'music_rise', 'side': 'C', 'gain_db': -20, 'shot': 'A', 'src': 'test'}]}
        L2, R2, C2, _ = build_stems(d2, log=lambda m: None)
        rms = lambda x: float(np.sqrt(np.mean(np.square(x)))) if x.size else 0.0
        e_run, e_tail, e_after = rms(R2[ns(2.0):ns(3.5)]), rms(R2[ns(4.6):ns(5.2)]), rms(R2[ns(7.2):ns(9.0)])
        check('engine bed ending mid-shot gets an idle tail', e_tail > 0.05 * e_run and e_tail < e_run and e_after < 1e-6,
              f'rms run {e_run:.4f} tail {e_tail:.4f} after {e_after:.1e}')
        m_late, m_after = rms(C2[ns(8.0):ns(8.8), 0]), rms(C2[ns(10.2):ns(11.0), 0])
        check('loop cue without dur plays to its shot end (then only the room tail)', m_late > 1e-4 and m_after < 0.02 * m_late, f'rms 8.0-8.8 s {m_late:.4f}, after {m_after:.1e}')
        # determinism
        out2 = os.path.join(work, 'selftest_mix2.wav')
        render(doc, out2, lufs=-16.0, log=lambda m: None)
        with open(out, 'rb') as f1, open(out2, 'rb') as f2:
            check('deterministic (same cues -> same bytes)', f1.read() == f2.read())
        os.remove(out2)
    finally:
        if not keep:
            shutil.rmtree(work, ignore_errors=True)
    print(f'\n{len(fails)} failed' if fails else '\nALL PASS')
    return 1 if fails else 0


def demo(out):
    """Every sound once (beds as 4 s), 0.6 s apart, centre; for listening."""
    cues, beds, T = [], [], 0.5
    for sid in CONTRACT_IDS + ['tone_rise']:
        fn, norm, d0, _, kind, _ = SOUNDS[sid]
        if kind == 'control':
            continue
        if kind in ('loop',) or sid in ('heartbeat', 'beep_countdown', 'beep_help', 'buzz_help', 'footsteps_run', 'tick_map'):
            d = 5.0 if kind == 'loop' else 4.0
            beds.append({'id': sid, 'T0': T, 'T1': T + d, 'side': 'C', 'gain_db': -20 if norm == 'rms' else -6})
        else:
            d = d0
            cues.append({'T': T, 'id': sid, 'side': 'C', 'gain_db': -6, 'shot': 'demo', 'src': sid})
        print(f'{T:7.2f} s  {sid}')
        T += d + 0.8
    doc = {'v': 1, 'duration': T + 1.0, 'cues': cues, 'beds': beds}
    info = render(doc, out, lufs=-18.0)
    print(json.dumps(info, indent=1))


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--cues')
    ap.add_argument('--out')
    ap.add_argument('--lufs', default='-16', help="integrated loudness target, or 'none'")
    ap.add_argument('--stems', help='also write the three stems (pre-mix, normalised) to this folder')
    ap.add_argument('--selftest', action='store_true')
    ap.add_argument('--keep', help='selftest: keep the test wav in this folder')
    ap.add_argument('--list', action='store_true')
    ap.add_argument('--demo')
    a = ap.parse_args(argv)
    if a.selftest:
        return selftest(a.keep)
    if a.list:
        for sid, (fn, norm, d0, wet, kind, note) in SOUNDS.items():
            print(f'{sid:16s} {kind:8s} {norm:5s} {d0:5.2f} s  {note}')
        return 0
    if a.demo:
        demo(a.demo)
        return 0
    if not a.cues or not a.out:
        ap.error('--cues and --out are required (or --selftest / --list / --demo)')
    with open(a.cues, encoding='utf8') as f:
        doc = json.load(f)
    lufs = None if str(a.lufs).lower() == 'none' else float(a.lufs)
    info = render(doc, a.out, lufs=lufs, stems_dir=a.stems, log=lambda m: print(m, file=sys.stderr))
    print(json.dumps(info))
    return 0


if __name__ == '__main__':
    sys.exit(main())
