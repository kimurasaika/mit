# The story film (`?present=story`)

A 24-shot, ~208 s film of the SafeFlow construction site for the MIT BBL AI & Robotics final
(storyboard: `../docs/presentation/STORYBOARD-TH.md`, shots S01-S24). It runs in the same page
as the 3D app; every motion, range and machine decision comes from the proxsim Python simulator.

## Play it

```
python -B -m http.server <free port> --directory proximity-3d      (never 8080 / 8081 / 8765)
http://127.0.0.1:<port>/index.html?present=story
http://127.0.0.1:<port>/dist/proxsim-3d.html?present=story          (the built single file)
```

The page shows "Preparing the scenes…" for about 9 s while it loads. **P** / Space / arrow keys
work as in the other presentations; `?present=1` (construction, 9 shots) and `?present=farm`
(13 shots) are unchanged.

| URL parameter | effect |
|---|---|
| `shot=S06` | start at that shot |
| `storybase=<url>` | where `data/story/*.js` is loaded from. Default: `data/story/` for `index.html`, `../data/story/` for a page under `dist/`; without the parameter a missing manifest retries the other one. Copy `data/story/` along with `dist/` when the film moves |
| `render=1` | the captured picture hides presenter-only bits (progress bar); `tools/render_story.mjs` sets it |
| `warm=0`, `sandbox=0` | as in the app (render uses both) |

## Data

`data/story/*.js` (one `window.PX_DATA` key each, plus `story_manifest.js` with the sha256 of
every file) is written by proxsim:

```
cd proximity-sim
python -B -m proxsim.story --check                 # all tiers, ~20 min
python -B -m proxsim.story --export [--only r2,r3n,r3,r4,map16,shifts]
```

| file | what | shots |
|---|---|---|
| `story_noband.js` | R3n: the hero (Min, arm-10) without a band: heat, fall at the scripted `fall_at` | S03-S04, S07 L |
| `story_rest.js` | R3: same shift with the band: WARNING, DANGER, he walks to the shade | S05-S08 |
| `story_fall.js` | R4: another day, he keeps working; the fall (scripted), FALL check, HELP, helpers by walking distance | S09-S12 |
| `story_map16.js` | 16 bands, 5 min: the site map fills in | S13-S15 |
| `story_shifts.js` | 5 simulated shifts × 8 hours (one 90 s sample per hour): zone × hour heat exposure and close calls | S17-S18 |
| `construction_site_noshield.js` | R2: the construction run without SafeFlow (contact) | S19, S21 |

The top-level `data/*.js` files (R1 and the farm runs) are not touched by `proxsim.story`; the
export checks their sha256 before and after.

## Honesty

- Footer on every frame: "Simulation only. Not safety-certified." and the proxsim line.
- Tags on every 2D overlay: SIM (proxsim output), MODEL (JOS-3 / response-time model), FW (text as
  the firmware writes it), HUB, CITED (source URL in the storyboard section 4), CONCEPT (not built),
  ILLUS (sound or picture illustration). Nothing that proxsim did not produce is placed in the 3D
  scene as if simulated.
- The fall is scripted (`fall_at`); the film says so.
- Privacy (S16-S18): places, not people. Zone × hour totals only; a zone × hour cell of one shift
  is published only with 5 or more distinct workers (k = 5), the shift totals add only published
  cells, and the JS overlay applies the same rule again. No per-worker position is exported.

## Render the mp4

```
node tools/render_story.mjs            # full film -> out/story/safeflow-story.mp4 + safeflow-story.th.srt
node tools/render_story.mjs --qa-only  # preflight: QA frame per shot + contact sheet, no capture
node tools/render_story.mjs --from S17 --to S18   # a partial render (goes to %TEMP%/px3d/)
```

The full render takes 45-90 min (6240 frames); run it in the background, one render at a time.
It starts its own static server on a free port, refuses stand-in data unless `--allow-standin`,
checks that the page's sound cue sheet equals `tools/story_cues.mjs`, mixes the sound with
`tools/story_audio.py` and writes the Thai subtitles (`tools/story_srt.mjs`, the storyboard's
"ซับไทย" lines with numbers from the data) as a sidecar `.th.srt`. The picture has no burned-in
Thai text.

## Tests

```
node tools/test_story.mjs                       # overlay model + DOM (pure)
node tools/test_story_director.mjs              # timing, cues, Director (pure)
node tools/test_story_director.mjs --page       # + the page in headless Chrome, against tools/baseline_present.json
node tools/story_cues.mjs                       # cue sheet contract
python -B tools/story_audio.py --selftest
cd ../proximity-sim && python -B -m unittest tests.test_walkgrid tests.test_story
```

## Code

| file | role |
|---|---|
| `src/story/director-story.js` | the 24 shots: cameras, captions, overlays per shot; reached from `src/director.js` when `kind === 'story'` |
| `src/story/timing.js` | pure: shot lengths, sim-time segments, sound cues from the data |
| `src/story/overlays.js`, `overlay_model.js` | 2D overlays (DOM / SVG) and their pure model |
| `src/story/cards.js`, `style.js`, `caption.js` | cards, captions, CSS |
| `src/story/bundle.js`, `standin.js` | data loader; stand-ins when a file is missing (marked STAND-IN on screen) |
| `src/story/actors_story.js` | the hero's fall / rest poses in the 3D scene |
| `src/story/subs_th.js` | Thai subtitle lines (sidecar .srt) |
