# Fatigue level (REC "body battery") — spec for dashboards

Reference implementation: `dashboard/index.html` (functions `updateRec`, `fatigueLevel`, `fatigue`).

## Source

Ahmad, Leggieri, Caldwell, Di Natali (2026). *Hybrid multimodal method for workers' activity fatigue detection
featuring human activity recognition.* Scientific Reports 16:40108. doi:10.1038/s41598-026-69420-7.
Notes: `refs/NOTES.md`.

The paper models **Remaining Endurance Capacity (REC)**, 0–100 %: it drains while working (faster for heavier
work) and recharges while resting. On site (5 construction workers, 1 h hauling task) REC was within
7.1 ± 5.1 % of the workers' self-reported fatigue.

REC is **derived on the dashboard**, not an API field. Label it as derived wherever it is shown.

## Inputs (API v1 telemetry, already sent by the band)

| Field | Values |
|---|---|
| `state` | `worn`, `working`, `resting`, `removed` |
| `act_lvl` | `rest`, `light`, `moderate`, `heavy` |

## Constants

| Name | Value | Meaning / origin |
|---|---|---|
| `IE` | 5400 J/kg | Initial energy = 1.5 W/kg × 3600 s (paper) |
| `K_FATIGUE.light` | 0.8 W/kg | By analogy to "carrying load" (paper, Table 2) |
| `K_FATIGUE.moderate` | 2.5 W/kg | **Ours**: interpolated between light and heavy |
| `K_FATIGUE.heavy` | 5.8 W/kg | By analogy to "standing with load" (paper, Table 2) |
| `K_RECOVERY.resting` | 6.8 W/kg | Recovery while resting ("standing", paper, Table 2) |
| `K_RECOVERY.idle` | 5.7 W/kg | Recovery while `working` but `act_lvl` is `rest` ("walking", paper, Table 2) |

The mapping from our single-arm-IMU `act_lvl` to these coefficients is **ours** and has not been calibrated on
real workers.

## Update rule (on every telemetry message)

`dt` = seconds since the previous telemetry of the same band, capped at 60 s. Use the **previous** message's
`state` / `act_lvl`: that is what the worker was doing during `dt`.

```js
const IE = 5400;
const K_FATIGUE  = { light: 0.8, moderate: 2.5, heavy: 5.8 };
const K_RECOVERY = { resting: 6.8, idle: 5.7 };

function updateRec(x, prev, dt) {            // x = per-band state, prev = previous telemetry
  if (!prev || prev.state === "removed" || prev.state === "worn") return;  // not worn / just put on
  x.rec ??= 100;                                                           // start of shift = 100 %
  const k = prev.state === "resting"              ? -K_RECOVERY.resting
          : K_FATIGUE[prev.act_lvl] != null       ?  K_FATIGUE[prev.act_lvl]
          :                                         -K_RECOVERY.idle;      // working, act_lvl "rest"
  x.rec = Math.max(0, Math.min(100, x.rec - k * dt / IE * 100));         // percent
}
```

Equivalent to the paper's equations: working `REC -= K_fatigue × dt`, resting `REC += K_recovery × dt`,
both normalised by `IE`.

## Levels

| Level | REC | Colour | Cut-off origin |
|---|---|---|---|
| Fresh | ≥ 60 % | green (ok) | ours |
| Tired | 40–59 % | yellow (caution) | ours |
| Very tired | 20–39 % | orange (warning) | ours |
| Exhausted | < 20 % | red (danger) | **paper** (REC below ~20 % = high fatigue) |

**Hysteresis:** a level gets worse at once; it gets better only when REC is 5 % above the better level's
threshold (e.g. Tired -> Fresh at REC ≥ 65 %), so the label does not flicker at a boundary.

```js
const LEVELS = [
  { min: 60, name: "Fresh" }, { min: 40, name: "Tired" },
  { min: 20, name: "Very tired" }, { min: 0, name: "Exhausted" },
];

function fatigueLevel(x) {
  if (x.rec == null) return null;
  const raw = LEVELS.findIndex(l => x.rec >= l.min);
  let i = x.fLevel ?? raw;
  if (raw > i) i = raw;                                        // worse: switch now
  else if (raw < i && x.rec >= LEVELS[i - 1].min + 5) i = raw; // better: past the +5 % band
  x.fLevel = i;
  return { ...LEVELS[i], rec: Math.round(x.rec) };
}
```

## Display

- Worker card: `Fatigue 52 %` plus a level tag (`Tired`).
- Heatmap "Fatigue" mode: value `100 − REC` (higher = more tired).
- Caption: "Derived from state / act_lvl (REC, Ahmad et al. 2026); coefficients need calibration."

## Caveats

1. REC lives in the page: a reload starts again at 100 %. For real use, keep it on the hub per band.
2. Not calibrated: with these coefficients, continuous `moderate` work takes REC from 100 % to 0 % in about
   36 minutes.
3. Fatigue level is advice for planning breaks. Do not raise alerts or stop work from it; use the band's `risk`
   for that.
4. The band has one arm IMU, so it cannot tell lifting a heavy load from waving an arm hard; the paper used a
   10-IMU suit with load / no-load recognition.
