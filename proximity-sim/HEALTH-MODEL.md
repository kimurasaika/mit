# Health-aware protective radius (proxsim `health.py`)

**Not validated. Not safety-certified. A design study.** The design follows the idea of
ISO/TS 15066 speed and separation monitoring (SSM); this is not a compliance claim.

## Idea

A worker in poor health (heat strain), with low alertness, just after a fall, or whose
health we cannot see, moves less predictably: they may stagger, fall, freeze, dart or run
in panic, and react late to the arm vibration. So the machine's protective distance grows.

`envelope(h: HealthState, P) -> HumanEnvelope` gives `v_h`, `a_h`, `t_react_h`,
`q_scale`, `extra_margin`, `can_self_evade`, `k_total`, `reasons`.
All numbers live in `proxsim/params_health.py` (`HEALTH_TABLE`, with tag + source;
`health_table_md()` prints it). They are also visible through `params.P`.

## Mapping

```
s_heat  = max(s_risk, s_psi, s_core, s_hr, S_UNKNOWN if unknown)   # one strain, no double count
s_alert = 0 at alertness >= 0.8 .. 1 at <= 0.2   (None = 0)

v_h          = 1.6 + (3.0 - 1.6) * s_heat                              m/s
a_h          = min(4.0, 2.0 + 2.0 * s_heat + 0.5 * heavy)               m/s^2
t_react_h    = 1.25 + 0.5 * s_heat + 1.0 * s_alert   (>= 10 s if unresponsive)
q_scale      = (1 + 2 s_heat)(1 + s_alert)(1.25 if heavy)   (>= 2 if fallen)
extra_margin = max(0.5 s_heat + 0.3 s_alert, collapse_reach)
               collapse_reach = body height (1.70 m) if fallen, else a ramp 0 -> 1.70 m
               for s_heat 0.85 -> 1.0. Fall reach is counted once (max, not sum).
can_self_evade = not (fallen or alertness <= 0.1 or core_upper >= 40.5 C)
unknown      = risk 'unknown', band 'removed' or 'worn' (settling), or health stale > 60 s
tag_on_body  = False when the band state is 'removed' (the tag no longer marks the worker)
```

Severities are piecewise linear: PSI 2 -> 0, 3 -> 0.1, 5 -> 0.35, 7 -> 0.6, 9 -> 0.85, 10 -> 1;
`core_upper = core + max(sqrt(core_var), 0.1)`: 37.5 -> 0, 38.0 -> 0.25, 38.5 -> 0.5,
39.0 -> 0.7, 39.5 -> 0.85, 40.5 -> 1; risk ok 0 / caution 0.15 / warning 0.4 / danger 0.7;
trusted HR 130 -> 0, 160 -> 0.25, 185 -> 0.5 (untrusted HR is ignored, like the armband).

**Monotone:** every severity grows with its field in the worse direction and every output
grows with the severities, so a worse state never gives a smaller envelope.
`tests/test_health.py` checks this on a 28 000-state full grid plus 2 500 random states
(one step worse in each of 10 fields). A mutation (lower `v_h` when fallen) fails it.

**Fallen worker:** a lying body moves slowly, but `v_h` is *not* lowered: that would make
`S_p` smaller than for the same worker standing, and a confused worker may get up and lurch
within the 30 s fall hold. The fall shows as body-height `extra_margin` and
`can_self_evade = False`, so `safety.py` must stop. (`safety.py` also adds `C_HUMAN_BODY`
0.5 m; with a fall the two overlap a little, which is on the safe side.)

**Reaction time:** `t_react_h` does not enter the machine's `S_p`. `S_p` already assumes
the worker keeps coming at `v_h` for the machine's whole reaction + stopping time.
`t_react_h` only decides whether the worker can step aside by themselves:
`can_evade_in_time(env, ttc, clear_m)` = `can_self_evade and t_react_h + clear_m / 1.0 < ttc`.

**Gaps in the data:** `jos3_bridge` carries missing numbers (psi, core, core_var, trusted HR)
and a known `warning` / `danger` risk over a later `unknown` / null row forward from the last row
that had them, within `STALE_MAX_S` (60 s). A gap never looks healthier than the last known
strain. Older than that, the `unknown` floor applies.

**Band removed:** the envelope grows (`unknown` floor) and `tag_on_body` is False. The tag then
lies wherever the band was put down, so its range says nothing about the worker: `safety.py`
stops every machine whose zone roster holds that band until it is worn again.

**k_total** = `S_p(env) / S_p(healthy)` for a reference tractor (v 3.33 m/s, a 2.5 m/s^2,
T_r 0.5 s, C 1.0 m, Z 0.8 m), `S_p = v T_r + v^2/(2a) + v_h (T_r + v/a) + C + Z + extra_margin`.
Healthy `S_p` = 8.61 m. Badge only: the real machine has a larger `C` and `T_r`, so its ratio is
smaller (crossing tractor: 1.22 where the badge says 1.29). `safety.py` computes its own
`S_p` from the envelope, and `run_scenarios.py` reports `k` for the actual machine.

| state | v_h | a_h | t_react_h | q_scale | extra_margin | self-evade | S_p ref (m) | k_total |
|---|---|---|---|---|---|---|---|---|
| healthy | 1.60 | 2.00 | 1.25 | 1.00 | 0.00 | yes | 8.6 | 1.00 |
| caution (psi 3, core 37.7) | 1.81 | 2.30 | 1.33 | 1.30 | 0.08 | yes | 9.1 | 1.05 |
| warning (psi 5, core 38.1) | 2.16 | 2.80 | 1.45 | 1.80 | 0.20 | yes | 9.8 | 1.14 |
| danger (psi 8, core 39.1) | 2.66 | 3.52 | 1.63 | 2.52 | 0.38 | yes | 10.9 | 1.27 |
| very high (psi 9.5, core 39.7) | 2.90 | 3.85 | 1.71 | 2.85 | 0.85 | yes | 11.8 | 1.37 |
| band removed / stale > 60 s | 2.16 | 2.80 | 1.45 | 1.80 | 0.20 | yes | 9.8 | 1.14 |
| alertness 0.3 (hypothetical) | 1.60 | 2.00 | 2.08 | 1.83 | 0.25 | yes | 8.9 | 1.03 |
| fallen (healthy before) | 1.60 | 2.00 | 10.0 | 2.00 | 1.70 | no | 10.3 | 1.20 |
| core >= 40.5 C (heat stroke level) | 3.00 | 4.00 | 10.0 | 3.00 | 1.70 | no | 12.9 | 1.50 |

JOS-3 fixture (4 h `full_shift`, current armband exe, seed 1): `k_total` 1.05-1.14 in the first
hour (caution / warning) up to 1.50 at peak strain (danger, PSI 10.0, core 39.5 C, minute 139);
the 10 min with the band removed (minutes 101-110) give 1.14, and the machines hold.

## Evidence vs our estimate

| item | value | status | source |
|---|---|---|---|
| healthy approach speed | 1.6 m/s | [std] | ISO 13855 via [Pilz](https://www.pilz.com/en-IE/support/law-standards-norms/iso-standards/efficiency-guards/en-iso-13855), [TUM arXiv 2412.10180](https://arxiv.org/html/2412.10180v2) |
| upper-limb speed / walk-run transition | 2.0 m/s | [std] context | ISO 13855; [walk-run transition](https://arxiv.org/html/2501.00720v1) |
| impaired max speed | 3.0 m/s | [est] | running 1.5-4.0 m/s (forensic summary, primary page not read: unverified). A 3.5 m/s sprint (scenario `panic_run`) is outside the envelope; the TTC rule has to catch it |
| PSI scale and bands | 0-10; 7-8 high, 9-10 very high | [paper] | Moran 1998, Am J Physiol 275:R129 (bands quoted in `armband-system/docs/ALGORITHMS.md`; band table unverified); at-risk cutoff 7.5 (Buller 2008, summary) |
| core limits | 38.0 / 38.5 C | [std] | ACGIH TLV via [NIOSH 2016-106](https://www.cdc.gov/niosh/docs/2016-106/) |
| cognition vs core | ~38.5 C proposed threshold, mixed | [paper] | [Schmit 2017 review](https://www.springermedizin.de/cognitive-functioning-and-heat-strain-performance-responses-and-/12118552); no effect at 38.5 C in [PMC7797274](https://pmc.ncbi.nlm.nih.gov/articles/PMC7797274); [Hancock & Vasmatzidis 2003](https://pubmed.ncbi.nlm.nih.gov/12745975/) (abstract only) |
| complex motor tasks impaired | core ~39.5 C | [paper] | [Piil 2017](https://pmc.ncbi.nlm.nih.gov/articles/PMC5800368) (simple tasks little changed) |
| heat stroke: CNS signs, collapse | core > 40.5 C | [paper] | [NATA 2015](https://pmc.ncbi.nlm.nih.gov/articles/PMC4639891): disorientation, loss of balance, staggering, irrational behaviour, hysteria, collapse |
| heat worsens balance | direction only | [paper] | [PMC4580810](https://www.ncbi.nlm.nih.gov/pmc/articles/PMC4580810/); null field result [PMC5912891](https://pmc.ncbi.nlm.nih.gov/articles/PMC5912891) |
| reaction to an unexpected cue | 1.25 s | [paper], transfer [est] | [Green 2000](https://doi.org/10.1207/STHF0203_1) (pp. 195-216) (drivers: 0.75 expected / 1.25 unexpected / 1.5 s surprise) |
| simple RT to touch | ~0.16-0.2 s | [paper] context | [PMC6069424](https://pmc.ncbi.nlm.nih.gov/articles/PMC6069424), [PMC10977079](https://pmc.ncbi.nlm.nih.gov/articles/PMC10977079) |
| fatigue slows reaction, lapses >= 0.5 s | direction | [paper] | [Lim & Dinges 2008](https://www.med.upenn.edu/uep/assets/user-content/documents/LimDinges2008VigilantAttention.pdf), [Basner & Dinges 2011](https://pmc.ncbi.nlm.nih.gov/articles/PMC3079937), [Dawson & Reid 1997](https://www.nature.com/articles/40775) |
| fall from standing | ~0.7 s to ground | [paper] | as cited in [Frontiers Neurol 2018](https://www.frontiersin.org/articles/10.3389/fneur.2018.00986/full) |
| fall reach | body height 1.70 m | [est] | JOS-3 reference person; conservative (tag is on the upper arm) |
| all severity weights, a_h, t_react increments, q_scale, stagger margins, unknown floor | see table | [est] | unverified |

## Limits

- The armband has **no mental-state sensor**. `alertness` is a hypothetical 0..1 input; with
  `None` it has no effect.
- Severity weights and most increments are our estimates. The heat-cognition evidence is
  mixed (simple reaction time can stay the same at 38.5-39 C). Nothing here is validated on
  people near machines.
- `core` is the armband's ECTemp estimate from heart rate, not a measurement; we use
  `core + 1 sigma`. PSI is `null` when there is no trusted HR; then the armband `risk` carries it.
- A rule of thumb for growth, not a prediction of what a person will do.
- Not safety-certified. Do not use it to run real machines near people.

## Ethics

- Health data stays on the armband / worker side. The machine receives only the envelope
  numbers (`v_h`, `a_h`, `extra_margin`, `can_self_evade`, `k_total`), never the diagnosis,
  PSI, core temperature or heart rate. `reasons` are for the on-device log and the demo only.
- Even a radius multiplier hints at a state: turn it on only with the worker's consent, and
  never use it to rate or punish workers.

## Plug-in (JOS-3 session)

```python
from proxsim.jos3_bridge import Jos3JsonlHealth; from proxsim.health import envelope
src = Jos3JsonlHealth("tests/fixtures/jos3_full_shift_1min.jsonl", t0_min=140)  # file, text, lines, or .feed(line)
env = envelope(src.get(t, "arm-02"))   # sim time t (s) -> HealthState -> HumanEnvelope
```

`Jos3JsonlHealth.from_program(args)` runs a temp copy of `program.exe` (never the exe in
place) with its stdout in a temp file that is deleted after parsing. `StaticHealth(h)`, `ScriptedHealth([(t, h), ...])` and
`shift_series(src, 240)` (one `HealthState` per minute; `fall` is set if a fall event happened
anywhere in that minute) cover the scripted scenarios.
