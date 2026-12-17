# proximity-3d tools

All tools use only what is on this PC (Node 24, Python 3.12, Blender 5.2.3, esbuild 0.28 from
`02-Software/calorie-line-bot`, chrome-headless-shell from the HyperFrames cache, ffmpeg). Run them
from the `proximity-3d` folder. Scratch output goes to `$TEMP/px3d/...`, never into the project.
Browser jobs (`snap`, `capture`, `selftest`) take one machine-wide lock (`$TEMP/px3d/browser.lock`),
so parallel agents queue instead of starting several Chromes on the 15 GB laptop.

| tool | what |
|---|---|
| `serve.py` | no-cache static server for the dev entry `index.html` |
| `build.mjs` | single-file offline build `dist/proxsim-3d.html` (+ refreshes `index.html`'s asset block) |
| `snap.mjs` | deterministic screenshots via `window.__px` |
| `capture.mjs` | frame sequence / mp4 for the video |
| `cdp.mjs` | the shared headless-Chrome + DevTools-protocol driver (library) |
| `selftest.mjs` + `test_main.js` | end-to-end test of the model pipeline (see MODEL-FORMAT.md §11) |
| `export_working.py` | makes `data/three_tractors_working.js` (3 tractors working, 4 workers) with proxsim; `--check` = dry run |
| `test_mode_e2e.mjs` | headless-Chrome e2e of the LIVE DATA / SIMULATION switch (below) |
| `test_construction.mjs` | headless-Chrome acceptance of the construction site (default view, scene switches without GPU leaks, kinds, site map, tool nodes, layout at 4 sizes with the event toast clear of the big map, draw calls, console, anchors on their hosts + the site border through the surveyed corners); `--print-times` prints the encounter times |
| `test_site_models.mjs` | Node test of the two site machines and `src/site.js` (budgets, roles, markers, site kinds) |
| `fakehub_cli.py` | test only: the test FakeHub as a process for `test_mode_e2e.mjs` (below) |

## The page contract (`window.__px`)

Tools drive any page that defines:

```js
window.__px = {
  ready: false,              // set true when the first frame can be rendered (tools wait for it)
  setTime(t) {},             // render state at sim time t (seconds); may return a promise
  setCam(name) {},           // camera preset; may return a promise; cut, no transition, in automation
  scenarios: [],             // optional
};
```

Same `t` -> same picture (no `Math.random` at render time). The tools wait 2-3
`requestAnimationFrame`s after `setTime`/`setCam` before capturing, so the page may render in its
own rAF loop or synchronously inside `setTime`.

## serve.py

```
python tools/serve.py [port=8765] [--root DIR] [--mount prefix=DIR ...] [--open]
```

`http://127.0.0.1:8765/index.html`. `Cache-Control: no-store` on everything, `.js` as
`text/javascript`, bound to 127.0.0.1. `--mount _tmp=$TEMP/px3d` serves the temp dir at `/_tmp/`
(test pages kept in temp can import `/src/...`). In Git Bash write the prefix without a leading `/`.
Stop: Ctrl+C (or `taskkill //PID <pid> //F`, find it with `netstat -ano | grep :8765`).

## build.mjs

```
node tools/build.mjs [--entry src/main.js] [--html index.html] [--out dist/proxsim-3d.html]
     [--models assets/models] [--data data] [--no-minify] [--dev-only] [--no-dev-refresh] [--quiet]
```

1. Refreshes the block between `<!-- px:assets -->` and `<!-- /px:assets -->` in the dev HTML with
   one `<script src>` per `assets/models/*.js` then `data/*.js` (sorted). Only written back when
   all asset folders are inside the HTML's folder. `--dev-only` stops here (use after adding a model).
2. esbuild bundles `--entry` as an IIFE (three.js inlined, es2022, minified).
3. Writes `--out`: local `<link rel="stylesheet">` -> `<style>`, the asset block -> inline classic
   scripts, the module `<script type="module" src=entry>` -> the inline bundle, plus
   `<meta name="px-build">`. Tags inside HTML comments are left alone.

Prints the output path; ~0.3-0.5 s. The dist file opens from `file://` with no server.

## snap.mjs

```
node tools/snap.mjs <page> [--shots shots.json | --shots '<json>'] [--out DIR]
     [--w 1920] [--h 1080] [--angle d3d11|swiftshader] [--timeout 60000] [--frames 3]
     [--ready "<js expr>"] [--eval "<js once after ready>"] [--quiet] [--strict]
```

- `<page>`: file path (query allowed: `dist/proxsim-3d.html?scenario=crossing&hud=1`) or URL.
- shots: `[{"name":"crossing-12s","t":12.5,"cam":"chase","js":"document.body.classList.add('no-hud')","frames":3,"waitMs":0}]`.
  Per shot: `setTime(t)` -> `setCam(cam)` -> `js` -> `frames` rAFs (+`waitMs`) -> `<out>/<name>.png`.
  No `--shots` = one `snap.png` of the page as loaded. Default out: `$TEMP/px3d/snap`.
- Prints one PNG path per line (stdout); page console errors / uncaught exceptions to stderr,
  plus the WebGL renderer (`d3d11` uses the NVIDIA RTX 3060 via `--force_high_performance_gpu`).
- Exit: 0 ok, 2 usage, 3 page errors (uncaught exception, failed resource load; `--strict` also
  console.error), 4 not ready within `--timeout`, 1 other.

```
node tools/snap.mjs dist/proxsim-3d.html --shots '[{"name":"a","t":12,"cam":"chase"},{"name":"b","t":14,"cam":"top"}]' --out "$TEMP/px3d/app"
```

## capture.mjs

```
node tools/capture.mjs <page> --t0 0 --t1 14 [--fps 30] (--out DIR | --mp4 FILE.mp4)
     [--cam chase] [--setup "<js once>"] [--js "<js per frame; const t is defined>"]
     [--w 1920] [--h 1080] [--angle d3d11|swiftshader] [--frames 2] [--format png|jpeg]
     [--quality 95] [--crf 18] [--timeout 60000] [--quiet]
```

Frame i = picture at `t0 + i/fps`, i = 0..round((t1-t0)*fps)-1. `--out` writes
`frame_000001.png...` (ffmpeg: `-framerate 30 -i DIR/frame_%06d.png`); `--mp4` pipes straight into
ffmpeg (H.264 yuv420p, crf 18, +faststart). Measured: 1280x720 ~150 ms/frame on the RTX 3060
(1 s clip in 8 s incl. Chrome start). Heavy job: one at a time.

## selftest.mjs

```
node tools/selftest.mjs [--angle d3d11|swiftshader] [--skip-blender]
```

Blender scene -> export -> build -> headless Chrome -> 31 numeric checks + 7 PNGs in
`$TEMP/px3d/selftest/`. Exit 0 = pass. Run after any change to `blender/export_pxm.py` or
`src/loader.js`.

## test_mode_e2e.mjs + fakehub_cli.py

```
node tools/test_mode_e2e.mjs [--page dev|dist|both] [--angle d3d11|swiftshader] [--shots DIR] [--only A,B,C,D,E,F,G]
python -B tools/fakehub_cli.py [--devs arm-fab0,arm-02] [--sim arm-02] [--period 0.1] [--port 0]
```

The e2e starts its own `python -B tools/server.py --port <free> --quiet` and FakeHubs
(`fakehub_cli.py`, 127.0.0.1, free ports; 8080 / 8081 / 8765 refused) and drives the switch on
`index.html` and `dist/proxsim-3d.html` (run `node tools/build.mjs` first: a dist older than any
`src/` file fails). Every page that clicks LIVE DATA carries `?hub=<fake hub>`; the switch's target
URL is asserted before each click. Flows: A main (1536x639), B remembered URL + hub down, C picker
(1280x800), D layout (1920, 1240, 1100), E offline `file://` (A-E pinned to `?scenario=crossing`),
F the construction default at 1536x639, 1280x800, 1240x700 and 1100x700 (LIVE on with the
server's `drive_bases`, the forced live bar <= 110 px and clear of the panels), G LIVE DATA on the
construction site (arm-09 walks; Fall (test) at t = 14 s, when the 2 nearest crew are about 20 m
away -> two "coming to help" labels, "FALL: 2 coming", the card's help line and two help lines
within 2 s, later "with you"; Fall off -> normal labels; Stop -> REPLAY, the same labels in the
middle of the walk over; SIMULATION -> the site; `loadRun` < 1.5 s; then the hub session is
dropped so the next page starts with one connect). Screenshots go to `$TEMP/px3d/mode`
(or `--shots`, never the project). Exit 0 = every check passed with 0 page / console errors.
`fakehub_cli.py` prints `FAKEHUB <url>`, takes stdin `set <dev> <key> <json>` (answers `SET <dev>
<key>`) and `quit` / EOF (prints `REQUESTS <json>`: what the hub was asked; only GET /api/state,
GET /api/stream and POST /api/cmd are expected).
