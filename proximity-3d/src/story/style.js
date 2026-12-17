// story/style.js - CSS of the ?present=story Director layer, injected once as <style id="px-story-css">.
// Stacking (body level; #px-footer stays on top at z 50 and is never covered):
//   43 grade / panel layer (left-half grayscale, wipe, dim, freeze)   44 cards, captions, chips
//   46 story overlays (story/overlays.js, OVERLAYS lane)               48 dip to black
//   49 STAND-IN DATA chip                                              50 #px-footer (index.html)

export const STORY_CSS = `
body.px-story .hud-banner, body.px-story .pres-step, body.px-story .hud-caption, body.px-story .compare-strip { display: none !important; }
/* the HUD site map is a picture here, not a tool: no buttons; shots whose overlay quotes a map number
   (S14 counter, S15 crew bars) hide the HUD's own totals, which count machine cells too */
body.px-story .minimap .mm-chips { display: none !important; }
body.px-story-mapnum .minimap .mm-stats, body.px-story-mapnum .minimap .mm-err, body.px-story-mapnum .minimap .mm-fleet { display: none !important; }
/* film capture (render_story.mjs, &render=1): no presenter progress bar burned into the picture */
body.px-story-render .pres-progress { display: none !important; }
.sty-layer { position: fixed; inset: 0; pointer-events: none; }
#px-story-grade { z-index: 43; }
#px-story-ui { z-index: 44; font-family: 'Segoe UI', system-ui, sans-serif; color: #f1f5f9; }
#px-story-fade { z-index: 48; background: #000; opacity: 0; }
#px-story-standin { position: fixed; z-index: 49; top: 0.6rem; right: 1rem; padding: 0.3rem 0.8rem; border-radius: 0.4rem; pointer-events: none;
  background: #ff3ea5; color: #fff; font: 800 1rem/1.2 'Segoe UI', system-ui, sans-serif; letter-spacing: 0.08em; box-shadow: 0 0 0 2px rgba(255,255,255,0.7); }
.sty-gray { position: absolute; top: 0; bottom: 0; left: 0; width: 50%; backdrop-filter: grayscale(1); -webkit-backdrop-filter: grayscale(1); }
.sty-sat { position: absolute; inset: 0; }
/* warm grade (S01 afternoon, S22 golden hour): a soft-light tint over the picture */
.sty-warm { position: absolute; inset: 0; opacity: 0; mix-blend-mode: soft-light;
  background: linear-gradient(180deg, rgba(255, 178, 96, 0.55), rgba(255, 140, 64, 0.38)); }
.sty-pane { position: absolute; top: 0; bottom: 0; width: 50%; background: #000; }
.sty-pane.l { left: 0; } .sty-pane.r { right: 0; }
.sty-freeze { position: absolute; top: 0; bottom: 0; left: 0; width: 50%;
  background: radial-gradient(ellipse at 50% 55%, rgba(120,0,0,0) 35%, rgba(150,0,0,0.55) 100%); box-shadow: inset 0 0 0 0.4rem rgba(239,68,68,0.85); }
.sty-divider { position: absolute; top: 0; bottom: 0; left: calc(50% - 1px); width: 2px; background: rgba(255,255,255,0.75); box-shadow: 0 0 0.6rem rgba(0,0,0,0.6); }

/* tag chips [SIM] [MODEL] ... */
.sty-tag { display: inline-block; margin-left: 0.4em; padding: 0.05em 0.45em 0.1em; border-radius: 0.3em; font-size: 0.62em; font-weight: 800;
  letter-spacing: 0.06em; vertical-align: 0.18em; line-height: 1.25; border: 1px solid currentColor; white-space: nowrap; }
.sty-tag.SIM { color: #67e8f9; } .sty-tag.MODEL { color: #c4b5fd; } .sty-tag.FW { color: #86efac; } .sty-tag.HUB { color: #5eead4; }
.sty-tag.CITED { color: #fcd34d; } .sty-tag.CONCEPT { color: #f9a8d4; } .sty-tag.ILLUS { color: #cbd5e1; }

/* caption (lower third, bottom left above the footer; the MIT chip takes the bottom right) */
.sty-cap { position: absolute; left: 1.2rem; bottom: 2.9rem; width: max-content; max-width: 60vw; padding: 0.6rem 1.5rem 0.7rem;
  background: rgba(6, 9, 13, 0.82); border-left: 0.35rem solid #22d3ee; border-radius: 0.5rem; text-align: left; opacity: 0; }
.sty-cap .m { display: block; font-size: 2rem; font-weight: 750; line-height: 1.22; }
.sty-cap .s { display: block; font-size: 1.22rem; color: #dbe5ee; margin-top: 0.3rem; line-height: 1.3; }
.sty-cap .x { display: block; font-size: 0.98rem; color: #a8b5c3; margin-top: 0.3rem; line-height: 1.3; }
.sty-cap.quote { border-left-color: #fcd34d; }
.sty-cap.narrow { max-width: 38vw; }   /* the HUD's big site map holds the right half */
.sty-cap.top { top: 1rem; bottom: auto; }   /* S18: the zone map fills the lower half */
.sty-cap.half-r { left: calc(50% + 1rem); max-width: calc(50% - 2.2rem); box-sizing: border-box; }   /* S07: the left half shows the collapse */
.sty-cap.half-r .m { font-size: 1.7rem; }

/* chips */
.sty-chip { position: absolute; padding: 0.28rem 0.75rem; border-radius: 0.45rem; background: rgba(6, 9, 13, 0.8); border: 1px solid rgba(255,255,255,0.16);
  font-size: 1.05rem; font-weight: 700; white-space: nowrap; font-variant-numeric: tabular-nums; }
.sty-tl { position: absolute; top: 1rem; left: 1rem; display: flex; flex-direction: column; align-items: flex-start; gap: 0.45rem; }
.sty-tl .sty-chip { position: static; }
.sty-chip.clock small { font-weight: 600; color: #9fb0c0; margin-left: 0.4em; }
.sty-chip.rate { color: #fde68a; border-color: rgba(253,230,138,0.4); }
.sty-chip.note { color: #e2e8f0; font-weight: 600; font-size: 0.98rem; }
.sty-chip.mit { bottom: 2.9rem; right: 1rem; max-width: 30vw; white-space: normal; text-align: right; border-color: rgba(163, 31, 52, 0.9); background: rgba(20, 6, 9, 0.82); }
.sty-chip.mit.top { bottom: auto; top: 1rem; max-width: 20vw; }
.sty-chip.mit.top.left { right: auto; left: 1rem; text-align: left; max-width: 26vw; }   /* the big site map holds the top right */
.sty-chip.mit.left:not(.top) { right: auto; left: 1rem; text-align: left; }   /* bottom left: a half-width caption holds the right */
body.px-standin .sty-chip.mit.top { top: 3.2rem; }
.sty-chip.mit b { display: block; font-size: 0.72rem; letter-spacing: 0.1em; color: #fca5a5; text-transform: uppercase; }
.sty-chip.mit span { font-size: 1.05rem; font-weight: 650; font-style: italic; }
.sty-half { position: absolute; top: 1rem; display: flex; flex-direction: column; align-items: flex-start; gap: 0.45rem; }
.sty-half.l { left: 1rem; } .sty-half.r { left: calc(50% + 1rem); }
.sty-half .lab { padding: 0.2rem 0.8rem; border-radius: 0.4rem; font-size: 1.35rem; font-weight: 850; letter-spacing: 0.08em; background: rgba(6, 9, 13, 0.85); }
.sty-half.l .lab { color: #e5e7eb; border: 1px solid rgba(255,255,255,0.3); }
.sty-half.r .lab { color: #22d3ee; border: 1px solid rgba(34,211,238,0.7); }
.sty-half .st { position: static; }
.sty-half .st.alert { color: #fde047; } .sty-half .st.danger { color: #fca5a5; }
.sty-half .st.note { color: #cbd5e1; font-weight: 600; font-size: 0.92rem; }

/* full-screen cards */
.sty-card-wrap { position: absolute; inset: 0; display: flex; align-items: center; justify-content: center; opacity: 0; }
.sty-card-wrap.dim { background: rgba(3, 6, 10, 0.62); }
.sty-card-wrap.top { align-items: flex-start; padding-top: 7vh; box-sizing: border-box; }   /* S24 beats: the trio stays visible */
.sty-title { text-align: center; padding: 2.2rem 3.4rem 2.4rem; background: rgba(5, 9, 14, 0.62); border-radius: 1rem; border: 1px solid rgba(255,255,255,0.12); box-shadow: 0 1rem 4rem rgba(0,0,0,0.5); }
.sty-title .k { font-size: 1.1rem; color: #a5f3fc; letter-spacing: 0.1em; text-transform: uppercase; font-weight: 700; }
.sty-title h1 { margin: 0.6rem 0 0.4rem; font-size: 4rem; line-height: 1.08; font-weight: 820; }
.sty-title p { margin: 0.2rem 0 0; font-size: 1.5rem; color: #cbd5e1; font-weight: 600; }
.sty-title .brand { display: inline-flex; align-items: center; gap: 0.4em; font-size: 1.3rem; font-weight: 800; color: #e2e8f0; margin-bottom: 0.4rem; }
.sty-title .brand::before { content: ''; width: 0.62em; height: 0.62em; border-radius: 50%; background: #22d3ee; box-shadow: 0 0 1rem #22d3ee; }
.sty-facts { position: absolute; left: 2rem; top: 50%; transform: translateY(-50%); display: flex; flex-direction: column; gap: 1rem; width: min(44rem, 58vw); }
.sty-fact { padding: 1rem 1.4rem; background: rgba(6, 9, 13, 0.86); border-radius: 0.8rem; border-left: 0.4rem solid #fcd34d; opacity: 0; }
.sty-fact b { display: block; font-size: 1.75rem; line-height: 1.25; font-weight: 780; }
.sty-fact small { display: block; margin-top: 0.4rem; font-size: 0.95rem; color: #a8b5c3; }
.sty-card { width: min(70rem, 88vw); padding: 1.5rem 2rem 1.3rem; background: rgba(8, 12, 18, 0.92); border-radius: 1rem; border: 1px solid rgba(255,255,255,0.14); box-shadow: 0 1rem 4rem rgba(0,0,0,0.55); }
.sty-card h2 { margin: 0 0 0.9rem; font-size: 2rem; font-weight: 800; display: flex; align-items: baseline; justify-content: space-between; gap: 1rem; }
.sty-card h2 span { font-size: 1rem; font-weight: 500; color: #94a3b8; }
.sty-card h2 span.t { font-size: inherit; font-weight: inherit; color: inherit; }
.sty-kick { margin: -0.3rem 0 0.6rem; font-size: 1.05rem; font-style: italic; font-weight: 650; color: #fecdd3; }
.sty-kick small { margin-left: 0.6em; font-style: normal; font-size: 0.72rem; letter-spacing: 0.1em; color: #fca5a5; text-transform: uppercase; font-weight: 800; }
.sty-row { display: grid; grid-template-columns: 13rem 1fr; gap: 1rem; align-items: center; padding: 0.75rem 1rem; margin-bottom: 0.6rem; border-radius: 0.7rem; background: rgba(255,255,255,0.05); }
.sty-row > b { font-size: 1.25rem; font-weight: 850; letter-spacing: 0.04em; }
.sty-row.good { border-left: 0.4rem solid #22c55e; } .sty-row.good > b { color: #4ade80; }
.sty-row.bad { border-left: 0.4rem solid #ef4444; } .sty-row.bad > b { color: #ff7a7a; }
.sty-row.cost { border-left: 0.4rem solid #fbbf24; } .sty-row.cost > b { color: #fcd34d; }
.sty-row div { font-size: 1.35rem; line-height: 1.35; font-variant-numeric: tabular-nums; }
.sty-row div small { display: block; font-size: 1rem; color: #a8b5c3; margin-top: 0.2rem; }
.sty-disc { margin-top: 0.8rem; font-size: 1.4rem; font-weight: 800; text-align: center; padding-top: 0.6rem; border-top: 1px solid rgba(255,255,255,0.14); }
.sty-limits { display: grid; grid-template-columns: 1fr 1fr; gap: 0.8rem 1.2rem; }
.sty-limits section { padding: 0.7rem 1rem; border-radius: 0.7rem; background: rgba(255,255,255,0.05); }
.sty-limits h3 { margin: 0 0 0.35rem; font-size: 1.15rem; font-weight: 800; }
.sty-limits ul { margin: 0; padding-left: 1.1rem; font-size: 1.05rem; line-height: 1.35; color: #e2e8f0; }
.sty-limits section.lim { grid-column: 1 / -1; border-left: 0.35rem solid #fbbf24; }
.sty-limits section.lim p { margin: 0.15rem 0; font-size: 1.15rem; font-weight: 650; }
.sty-close { text-align: center; }
.sty-close .q { font-size: 3.1rem; font-weight: 800; line-height: 1.15; max-width: 70vw; text-shadow: 0 0.2rem 1.2rem rgba(0,0,0,0.7);
  padding: 1.1rem 2rem 1.2rem; border-radius: 1rem; background: rgba(5, 9, 14, 0.55); }
.sty-close .q small { display: block; margin-top: 0.6rem; font-size: 1rem; font-weight: 700; letter-spacing: 0.1em; color: #fca5a5; text-transform: uppercase; }
.sty-close .logo { display: inline-flex; align-items: center; gap: 0.5em; font-size: 4.2rem; font-weight: 850; }
.sty-close .logo::before { content: ''; width: 0.5em; height: 0.5em; border-radius: 50%; background: #22d3ee; box-shadow: 0 0 1.4rem #22d3ee; }
.sty-close .mot { margin-top: 0.6rem; font-size: 1.6rem; font-weight: 650; color: #e2e8f0; font-style: italic; }
.sty-close .src { margin-top: 0.3rem; font-size: 0.95rem; color: #fca5a5; letter-spacing: 0.08em; text-transform: uppercase; font-weight: 700; }
.sty-beat { position: absolute; left: 50%; top: 40%; transform: translate(-50%, -50%); text-align: center; max-width: 72vw; opacity: 0;
  padding: 1.1rem 2rem 1.2rem; border-radius: 1rem; background: rgba(5, 9, 14, 0.62); box-shadow: 0 1rem 4rem rgba(0,0,0,0.45); }
.sty-beat .q { font-size: 2.7rem; font-weight: 800; line-height: 1.2; text-shadow: 0 0.2rem 1.2rem rgba(0,0,0,0.75); }
.sty-beat .q.pair { font-size: 2.4rem; }
.sty-beat small { display: block; margin-top: 0.6rem; font-size: 1rem; font-weight: 700; letter-spacing: 0.1em; color: #fca5a5; text-transform: uppercase; }
`;

export function injectStoryCss() {
  if (typeof document === 'undefined' || document.getElementById('px-story-css')) return;
  const st = document.createElement('style');
  st.id = 'px-story-css';
  st.textContent = STORY_CSS;
  document.head.appendChild(st);
}
