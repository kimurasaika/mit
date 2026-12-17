// lead/css.js - the site-lead view's look: the team's site-lead palette (judge-view/theme.css:
// --bg #050506, --s2 #17181C, --s3 #22232A, --mint #2FE0B5, --red #FF3B4E, rest #FF8A1F, --muted
// #8B8F98, --text #F4F5F7) and its glass panels, Inter type. Everything is scoped to body.px-lead /
// .ld-ui, so the developer view (style.css) is unchanged. Sizes in rem: the HUD's html font-size
// grows with the viewport (projector-first, >= 16 px).

export const LEAD_CSS = `
body.px-lead { --ld-col-w: min(21rem, 30vw); --ld-mint: #2FE0B5; --ld-rest: #FF8A1F; --ld-red: #FF3B4E; --ld-close: #E8EAEE;
  --ld-text: #F4F5F7; --ld-muted: #8B8F98; --ld-dim: #5B5F68; --ld-s2: #17181C; --ld-s3: #22232A; --ld-line: rgba(255,255,255,.09); }
body.px-lead, body.px-lead .hud, body.px-lead .px-mode, body.px-lead .sbx-drive-ov, body.px-lead #px-footer {
  font-family: Inter, "Segoe UI", system-ui, -apple-system, Arial, sans-serif; font-feature-settings: "tnum"; }
/* the developer HUD steps aside: cards, machine panels, site map, toolbar, timeline, toast, What if */
body.px-lead .hud .hud-tl, body.px-lead .hud .hud-tr, body.px-lead .hud .hud-br, body.px-lead .hud .hud-bottom,
body.px-lead .hud .hud-toast, body.px-lead .hud .layers-menu, body.px-lead .hud .compare-strip,
body.px-lead .sbx, body.px-lead .sbx-label, body.px-lead .sbx-btn { display: none !important; }
/* LIVE DATA / SIMULATION: top of the right column */
body.px-lead .px-mode { left: auto !important; right: 0.75rem !important; top: 0.75rem !important; width: var(--ld-col-w) !important;
  margin: 0 !important; transform: none !important; border-radius: 1rem; background: rgba(12,13,16,.8); border-color: var(--ld-line);
  box-shadow: 0 18px 40px -18px rgba(0,0,0,.9); }
/* the live drive card (Fall test, Stop): bottom left, above the legend; no body data from the band's demo mode */
body.px-lead .sbx-drive-ov { left: 0.75rem !important; right: auto !important; transform: none !important; top: auto !important;
  bottom: calc(var(--ld-legend-h, 2.6rem) + 2.6rem) !important; width: min(33rem, calc(100vw - var(--ld-col-w) - 3rem)) !important;
  border-radius: 1rem; background: rgba(12,13,16,.86); border-color: rgba(88,166,255,.55); }
body.px-lead .sbx-drive-ov .dv-demo { display: none !important; }
/* compact: what the band says (speed, fall) and the test buttons; the dev lines stay in Developer view */
body.px-lead .sbx-drive-ov { grid-template-columns: 1fr; width: min(26rem, calc(100vw - var(--ld-col-w) - 3rem)) !important; padding: 0.55rem 0.8rem 0.6rem; font-size: 0.9rem; }
body.px-lead .sbx-drive-ov .dv-side, body.px-lead .sbx-drive-ov .dv-seg, body.px-lead .sbx-drive-ov .dv-band,
body.px-lead .sbx-drive-ov .dv-extra, body.px-lead .sbx-drive-ov .dv-run, body.px-lead .sbx-drive-ov .dv-lag,
body.px-lead .sbx-drive-ov .dv-help { display: none !important; }
body.px-lead .sbx-drive-ov .dv-title { font-size: 0.95rem; color: #58A6FF; }
body.px-lead .sbx-drive-ov .dv-sim { font-weight: 600; color: var(--ld-muted); font-size: 0.82rem; }
body.px-lead .sbx-drive-ov .dv-speed b { font-size: 1.6rem; }
body.px-lead .sbx-drive-ov .dv-fall.down { color: #FF3B4E; }
/* the mode bar in the right column: three buttons while live (LIVE DATA, SIMULATION, Stop). Compact:
   the long developer lines go (the drive sentence is on the live drive card and the hover card, the
   disclaimer on the footer line, raw error details and "Advanced (What if…)" in Developer view), so the
   bar stays short in the waiting / replay states and the column under it keeps its room */
body.px-lead .px-mode .pm-row1 button { font-size: 0.95rem; padding: 0.3rem 0.45rem; letter-spacing: 0.02em; }
body.px-lead .px-mode .pm-sim-line, body.px-lead .px-mode .pm-disc, body.px-lead .px-mode .pm-details { display: none !important; }
body.px-lead .px-mode .pm-card { font-size: 0.85rem; gap: 0.3rem; }
body.px-lead .px-mode .pm-badge { font-size: 0.9rem; }
body.px-lead .px-mode .pm-card button { font-size: 0.85rem; padding: 0.18rem 0.55rem; }
body.px-lead .hud .lbl .vtag { font-size: 0.92rem; }
body.px-lead .hud .lbl .zlabel { opacity: 0.8; }

.ld-ui { display: none; position: fixed; inset: 0; z-index: 20; pointer-events: none; color: var(--ld-text); font-size: 1rem; line-height: 1.3; }
body.px-lead .ld-ui { display: block; }
body.px-lead .ld-ui.hud-off { display: none; }
body.px-presenting .ld-ui { display: none !important; }
/* reset with zero specificity: the panel classes below set their own background */
:where(.ld-ui) button { font: inherit; color: inherit; border: 0; background: none; cursor: pointer; padding: 0; }
.ld-glass { background: rgba(12,13,16,.74); -webkit-backdrop-filter: blur(14px) saturate(1.3); backdrop-filter: blur(14px) saturate(1.3);
  box-shadow: inset 0 0 0 1px rgba(255,255,255,.09), 0 18px 40px -18px rgba(0,0,0,.9); border-radius: 1.1rem; pointer-events: auto; }

/* top left: brand, headline, summary strip */
.ld-top { position: absolute; left: 0.75rem; top: 0.75rem; max-width: calc(100vw - var(--ld-col-w) - 2.5rem); display: flex; flex-direction: column; align-items: flex-start; gap: 0.5rem; }
.ld-bar { display: flex; align-items: center; flex-wrap: wrap; gap: 0.5rem 0.9rem; padding: 0.5rem 0.75rem 0.5rem 0.65rem; }
.ld-brand { display: flex; align-items: center; gap: 0.5rem; white-space: nowrap; }
.ld-logo { width: 1.35rem; height: 1.35rem; border-radius: 50%; border: 0.22rem solid var(--ld-mint); border-right-color: var(--ld-red); box-sizing: border-box; }
.ld-brand b { font-size: 1.12rem; font-weight: 700; letter-spacing: -0.03em; }
.ld-brand span { color: var(--ld-muted); font-size: 0.9rem; font-weight: 500; }
.ld-chip { display: inline-flex; align-items: center; gap: 0.4rem; padding: 0.22rem 0.6rem; border-radius: 99rem; background: rgba(255,255,255,.06);
  font-size: 0.82rem; font-weight: 600; white-space: nowrap; color: var(--ld-text); }
.ld-chip i { width: 0.5rem; height: 0.5rem; border-radius: 50%; background: var(--ld-muted); }
.ld-chip.sim i { background: var(--ld-close); }
.ld-chip.live { background: rgba(255,59,78,.16); } .ld-chip.live i { background: var(--ld-red); box-shadow: 0 0 8px var(--ld-red); }
.ld-chip.replay { background: rgba(255,194,51,.14); } .ld-chip.replay i { background: #FFC233; }
.ld-head { display: flex; align-items: center; gap: 0.65rem; padding: 0.6rem 1rem 0.6rem 0.85rem; font-size: 1.08rem; font-weight: 650; letter-spacing: -0.015em;
  box-shadow: inset 0 0 0 1px color-mix(in srgb, var(--c) 55%, transparent), 0 0 40px -12px var(--c); }
.ld-head i { flex: none; width: 0.65rem; height: 0.65rem; border-radius: 50%; background: var(--c); box-shadow: 0 0 12px var(--c); }
.ld-head.alarm i { animation: ld-blink 1s infinite; }
.ld-head span { color: var(--ld-muted); font-weight: 500; }
@keyframes ld-blink { 50% { opacity: 0.25; } }
.ld-kpis { display: flex; gap: 0.5rem; flex-wrap: wrap; }
.ld-kpi { position: relative; min-width: 6.3rem; padding: 0.5rem 0.85rem 0.55rem; text-align: left; border-radius: 1rem; }
.ld-kpi .k { display: flex; align-items: center; gap: 0.4rem; font-size: 0.8rem; color: var(--ld-muted); font-weight: 500; white-space: nowrap; }
.ld-kpi .k i { width: 0.45rem; height: 0.45rem; border-radius: 50%; background: var(--c); }
.ld-kpi .v { font-size: 1.85rem; font-weight: 620; letter-spacing: -0.045em; line-height: 1.05; margin-top: 0.3rem; }
.ld-kpi.hot { box-shadow: inset 0 0 0 1.5px color-mix(in srgb, var(--c) 65%, transparent), 0 0 34px -12px var(--c); }
.ld-kpi.hot .v { color: var(--c); }
.ld-kpi.sel { box-shadow: inset 0 0 0 2px var(--c), 0 0 30px -10px var(--c); }
.ld-kpi:hover { background: rgba(30,32,38,.82); }

/* right column under the mode bar: filters, then machines (the machine list shrinks and scrolls first
   when the mode bar grows: waiting / replay cards); it ends above the view buttons (bottom right) */
.ld-col { position: absolute; right: 0.75rem; top: calc(var(--px-mode-bottom, 5.5rem) + 0.5rem); width: var(--ld-col-w);
  max-height: calc(100vh - var(--px-mode-bottom, 5.5rem) - 0.5rem - 2.3rem - var(--ld-btns-h, 2.3rem) - 0.9rem);
  display: flex; flex-direction: column; gap: 0.5rem; overflow: hidden; pointer-events: none; }
.ld-col > .ld-filters { flex: none; }
.ld-col > .ld-mach { flex: 0 1 auto; min-height: 3.2rem; display: flex; flex-direction: column; }
.ld-mlist { min-height: 0; overflow-y: auto; scrollbar-width: thin; scrollbar-color: rgba(255,255,255,.25) transparent; }
.ld-mlist.more { -webkit-mask-image: linear-gradient(to bottom, #000 calc(100% - 1.4rem), transparent); mask-image: linear-gradient(to bottom, #000 calc(100% - 1.4rem), transparent); }
.ld-panel { padding: 0.65rem 0.7rem 0.7rem; }
.ld-panel h3 { margin: 0 0.2rem 0.45rem; display: flex; justify-content: space-between; align-items: baseline; font-size: 0.98rem; font-weight: 700; letter-spacing: -0.01em; }
.ld-panel h3 span, .ld-panel h3 button { font-size: 0.8rem; color: var(--ld-muted); font-weight: 500; }
.ld-panel h3 button:hover { color: var(--ld-text); }
.ld-grp { margin-top: 0.35rem; }
.ld-gl { display: block; margin: 0 0.2rem 0.28rem; font-size: 0.8rem; font-weight: 600; letter-spacing: 0.05em; text-transform: uppercase; color: var(--ld-muted); }
.ld-chips { display: flex; flex-wrap: wrap; gap: 0.3rem; }
.ld-f { display: inline-flex; align-items: center; gap: 0.38rem; padding: 0.26rem 0.55rem 0.26rem 0.5rem; border-radius: 0.65rem; background: rgba(255,255,255,.05);
  font-size: 0.84rem; font-weight: 600; white-space: nowrap; box-shadow: inset 0 0 0 1px transparent; }
.ld-ui .ld-f:hover { background: rgba(255,255,255,.1); }
.ld-f i { width: 0.5rem; height: 0.5rem; border-radius: 50%; background: var(--c, var(--ld-muted)); flex: none; }
.ld-f i.sq { border-radius: 0.12rem; }
.ld-f b { min-width: 1.1rem; padding: 0 0.3rem; border-radius: 0.5rem; background: rgba(255,255,255,.08); color: var(--ld-muted); font-size: 0.8rem; font-weight: 700; text-align: center; }
.ld-ui .ld-f.on { background: color-mix(in srgb, var(--c, #fff) 18%, rgba(255,255,255,.04)); box-shadow: inset 0 0 0 1.5px color-mix(in srgb, var(--c, #fff) 70%, transparent); }
.ld-f.on b { color: var(--ld-text); }
.ld-f.zero { opacity: 0.55; }
.ld-mrow { display: grid; grid-template-columns: 1fr auto; align-items: center; gap: 0.1rem 0.6rem; padding: 0.4rem 0.3rem; border-top: 1px solid var(--ld-line); }
.ld-mrow:first-of-type { border-top: 0; }
.ld-mrow b { font-size: 0.92rem; font-weight: 650; }
.ld-mrow small { grid-column: 1 / -1; color: var(--ld-muted); font-size: 0.8rem; }
.ld-pill { padding: 0.12rem 0.55rem; border-radius: 99rem; font-size: 0.8rem; font-weight: 750; letter-spacing: 0.03em; color: #000; background: var(--c); }
.ld-btns { position: absolute; right: 0.75rem; bottom: 2.3rem; width: var(--ld-col-w); display: flex; gap: 0.4rem; pointer-events: auto; }
.ld-btn { flex: 1 1 0; padding: 0.45rem 0.6rem; border-radius: 0.8rem; background: rgba(12,13,16,.74); box-shadow: inset 0 0 0 1px var(--ld-line);
  font-size: 0.86rem; font-weight: 650; white-space: nowrap; }
.ld-ui .ld-btn:hover { background: rgba(40,42,50,.9); }

/* bottom left: legend */
.ld-legend { position: absolute; left: 0.75rem; bottom: 2.3rem; display: flex; flex-wrap: wrap; align-items: center; gap: 0.35rem 1rem; padding: 0.45rem 0.85rem;
  font-size: 0.82rem; color: var(--ld-muted); font-weight: 500; max-width: calc(100vw - var(--ld-col-w) - 2.5rem); }
.ld-legend span { display: inline-flex; align-items: center; gap: 0.4rem; white-space: nowrap; }
.ld-legend .ring { width: 0.8rem; height: 0.8rem; border-radius: 50%; box-sizing: border-box; border: 0.2rem solid var(--c); box-shadow: 0 0 8px var(--c); }
.ld-legend .ring.dim { border-color: #5B5F68; opacity: 0.6; box-shadow: none; }
.ld-legend .hint { color: var(--ld-muted); }

/* hover / pinned card */
.ld-card { position: absolute; left: 0; top: 0; z-index: 2; min-width: 15rem; max-width: 23rem; padding: 0.6rem 0.8rem 0.6rem; pointer-events: none;
  border-radius: 0.95rem; box-shadow: inset 0 0 0 1px color-mix(in srgb, var(--c) 45%, rgba(255,255,255,.1)), 0 18px 40px -14px rgba(0,0,0,.95); display: none; }
.ld-card.on { display: block; }
.ld-card.pinned { pointer-events: auto; }
.ld-card .c-head { display: flex; align-items: center; gap: 0.5rem; }
.ld-card .c-av { flex: none; width: 1.9rem; height: 1.9rem; border-radius: 50%; display: grid; place-items: center; font-size: 0.85rem; font-weight: 750; color: #000; background: var(--c); }
.ld-card .c-name { flex: 1; min-width: 0; }
.ld-card .c-name b { display: block; font-size: 1rem; font-weight: 700; letter-spacing: -0.01em; white-space: nowrap; }
.ld-card .c-name small { display: block; color: var(--ld-muted); font-size: 0.8rem; white-space: nowrap; overflow: hidden; text-overflow: ellipsis; }
.ld-card:not(.pinned) .c-x { display: none; }
.ld-card .c-x { pointer-events: auto; width: 1.5rem; height: 1.5rem; border-radius: 50%; color: var(--ld-muted); font-size: 1rem; line-height: 1; }
.ld-card .c-x:hover { background: rgba(255,255,255,.1); color: var(--ld-text); }
.ld-card .c-grid { display: grid; grid-template-columns: auto 1fr; gap: 0.18rem 0.7rem; margin-top: 0.5rem; font-size: 0.86rem; }
.ld-card .c-grid span { color: var(--ld-muted); }
.ld-card .c-grid b { font-weight: 600; }
.ld-card .c-grid b.st { color: var(--c); }
.ld-card .c-foot { margin-top: 0.45rem; padding-top: 0.4rem; border-top: 1px solid var(--ld-line); font-size: 0.8rem; color: var(--ld-muted); }
.ld-card.pinned { box-shadow: inset 0 0 0 1.5px color-mix(in srgb, var(--c) 70%, transparent), 0 0 34px -12px var(--c), 0 18px 40px -14px rgba(0,0,0,.95); }
/* the pinned card's leader line to the worker (under every panel) */
.ld-leader { position: absolute; inset: 0; width: 100%; height: 100%; z-index: -1; display: none; pointer-events: none; overflow: visible; }
.ld-leader line { stroke-width: 2; stroke-dasharray: 5 4; opacity: 0.9; }
.ld-leader circle { fill: none; stroke-width: 2.5; }

/* the way in from the developer view (toolbar button; construction site only) */
.hud .toolbar button.ld-enter { border-color: rgba(47,224,181,.7); color: #2FE0B5; font-weight: 700; }
.hud:not(.site) .toolbar button.ld-enter { display: none; }

@media (max-width: 1100px) { body.px-lead { --ld-col-w: min(19rem, 40vw); } .ld-kpi { min-width: 5.2rem; } .ld-kpi .v { font-size: 1.5rem; } }
/* laptop / projector heights (720-820 px): tighter filter and machine rows so the view buttons stay on screen */
/* (padding only: the type keeps its size, readable on a projector) */
@media (max-height: 820px) {
  .ld-panel { padding: 0.5rem 0.6rem 0.55rem; } .ld-panel h3 { margin-bottom: 0.3rem; } .ld-grp { margin-top: 0.22rem; }
  .ld-gl { margin-bottom: 0.18rem; } .ld-chips { gap: 0.22rem 0.25rem; }
  .ld-f { padding: 0.15rem 0.45rem 0.15rem 0.4rem; }
  .ld-mrow { padding: 0.26rem 0.3rem; } .ld-btn { padding: 0.36rem 0.5rem; } .ld-col { gap: 0.4rem; }
}
@media (max-height: 700px) { .ld-kpi .v { font-size: 1.5rem; } .ld-panel { padding: 0.5rem 0.6rem 0.55rem; } .ld-head { padding: 0.45rem 0.9rem 0.45rem 0.75rem; } }
`;
