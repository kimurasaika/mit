// story/overlays_css.js - CSS of the story-film 2D insets (overlays.js), injected once as
// <style id="px-story-ov-css">. Root #px-story-ov sits at z-index 46: above the canvas, the 3D
// labels and the Director's cards / captions (44), below the footer #px-footer (50), which stays
// visible on every frame. Sizes are in em; overlays.js sets the root font size from the window
// height (18 px at 1080 p). No transitions or CSS animations: every frame is a pure function of
// the presentation time (same T -> same picture).

export const STORY_OV_CSS_ID = 'px-story-ov-css';

export const STORY_OV_CSS = `
#px-story-ov { position: fixed; inset: 0; z-index: 46; pointer-events: none; overflow: hidden;
  font-family: "Segoe UI", "Inter", system-ui, -apple-system, Arial, sans-serif; color: #f1f5f9;
  font-size: 18px; line-height: 1.3; }
#px-story-ov .sov-svg { position: absolute; left: 0; top: 0; width: 100%; height: 100%; overflow: visible; }
#px-story-ov .sov-box { position: absolute; left: 0; top: 0; display: none; }
#px-story-ov .sov-box.on { display: block; }
#px-story-ov .sov-abs { position: absolute; left: 0; top: 0; width: max-content; }
#px-story-ov .sov-panel { background: rgba(9, 13, 19, 0.84); border: 1px solid rgba(255, 255, 255, 0.16);
  border-radius: 0.6em; padding: 0.6em 0.75em; box-shadow: 0 0.4em 1.4em rgba(0, 0, 0, 0.42); }
#px-story-ov .sov-hd { display: flex; align-items: center; justify-content: space-between; gap: 0.6em;
  font-size: 0.8em; color: #b4c0cc; margin-bottom: 0.4em; white-space: nowrap; }
#px-story-ov .sov-ttl { font-weight: 700; font-size: 1em; color: #f8fafc; white-space: nowrap; }
#px-story-ov .sov-sub { font-size: 0.78em; color: #b4c0cc; margin-top: 0.3em; }
#px-story-ov .sov-num { font-variant-numeric: tabular-nums; }

/* tag chips (same words as the Director's caption chips) */
#px-story-ov .sov-tag { display: inline-block; font-size: 0.72em; font-weight: 800; letter-spacing: 0.04em;
  line-height: 1.25; padding: 0.06em 0.38em; margin-left: 0.45em; border-radius: 0.25em;
  vertical-align: 0.12em; background: #a5e3f5; color: #082f49; white-space: nowrap; }
#px-story-ov .sov-tag[data-tag="SIM"] { background: #67e8f9; }
#px-story-ov .sov-tag[data-tag="CITED"] { background: #e2e8f0; color: #1e293b; }
#px-story-ov .sov-tag[data-tag="CONCEPT"] { background: #fde68a; color: #422006; }
#px-story-ov .sov-tag[data-tag="ILLUS"] { background: #fbcfe8; color: #500724; }

/* chips placed on projected points */
#px-story-ov .sov-chip { position: absolute; left: 0; top: 0; white-space: nowrap; font-size: 0.86em; font-weight: 600;
  background: rgba(9, 13, 19, 0.86); border: 1px solid rgba(255, 255, 255, 0.18); border-radius: 0.4em;
  padding: 0.18em 0.5em; box-shadow: 0 0.2em 0.6em rgba(0, 0, 0, 0.4); }
#px-story-ov .sov-chip.help { border-color: #fb7185; }
#px-story-ov .sov-chip.arrived { border-color: #4ade80; }
#px-story-ov .sov-chip.stop { border-color: #ef4444; }
#px-story-ov .sov-chip.slow { border-color: #f59e0b; }
#px-story-ov .sov-chip.rest { border-color: #38bdf8; }
#px-story-ov .sov-chip.muted { border-color: #94a3b8; color: #cbd5e1; font-style: italic; }

/* band screen (firmware OLED page, 8 rows x 16 characters) */
#px-story-ov .sov-band { width: 15.2em; }
#px-story-ov .sov-led { display: inline-block; width: 0.62em; height: 0.62em; border-radius: 50%; margin-right: 0.45em;
  background: #22e06a; box-shadow: 0 0 0.5em #22e06a; vertical-align: -0.02em; }
#px-story-ov .sov-band[data-level="caution"] .sov-led { background: #e8e020; box-shadow: 0 0 0.5em #e8e020; }
#px-story-ov .sov-band[data-level="warning"] .sov-led { background: #ff9a1f; box-shadow: 0 0 0.6em #ff9a1f; }
#px-story-ov .sov-band[data-level="danger"] .sov-led,
#px-story-ov .sov-band[data-kind="fall"] .sov-led, #px-story-ov .sov-band[data-kind="ok"] .sov-led,
#px-story-ov .sov-band[data-kind="help"] .sov-led { background: #ff3030; box-shadow: 0 0 0.7em #ff3030; }
#px-story-ov .sov-oled { background: #000; border-radius: 0.35em; padding: 0.5em 0.6em;
  font-family: Consolas, "Cascadia Mono", "Courier New", monospace; font-size: 1.02em; line-height: 1.2;
  color: #e0f4ff; white-space: pre; box-shadow: inset 0 0 0 2px #1e293b, 0 0 0 0.22em #2a3340; }
#px-story-ov .sov-band[data-level="warning"] .sov-oled { box-shadow: inset 0 0 0 2px #1e293b, 0 0 0 0.22em #2a3340, 0 0 1em rgba(255, 154, 31, 0.55); }
#px-story-ov .sov-band[data-level="danger"] .sov-oled,
#px-story-ov .sov-band[data-kind="fall"] .sov-oled, #px-story-ov .sov-band[data-kind="ok"] .sov-oled,
#px-story-ov .sov-band[data-kind="help"] .sov-oled { box-shadow: inset 0 0 0 2px #1e293b, 0 0 0 0.22em #2a3340, 0 0 1.1em rgba(255, 48, 48, 0.6); }
#px-story-ov .sov-oled .r { height: 1.2em; overflow: hidden; }
#px-story-ov .sov-oled .r.big { height: 2.4em; font-size: 1em; }
#px-story-ov .sov-oled .r.big span { display: inline-block; font-size: 2em; line-height: 1.2; font-weight: 700; }
#px-story-ov .sov-band .sov-ft { font-size: 0.74em; color: #b4c0cc; margin-top: 0.35em; }
#px-story-ov .sov-band .sov-ack { font-size: 0.8em; color: #86efac; margin-top: 0.35em; font-weight: 600; }

/* first-aider screen (hub dashboard banner text) */
#px-story-ov .sov-phone { width: 14em; border-radius: 1.3em; border: 0.16em solid #64748b; background: rgba(15, 23, 42, 0.92); padding: 0.75em 0.8em 0.9em; }
#px-story-ov .sov-phone .ban { border-radius: 0.5em; padding: 0.55em 0.65em; font-weight: 700; font-size: 0.98em; line-height: 1.25;
  background: #b45309; color: #fff; }
#px-story-ov .sov-phone[data-stage="help"] .ban { background: #dc2626; }

#px-story-ov .sov-alone { font-size: 1.3em; font-weight: 700; color: #fee2e2; background: rgba(69, 10, 10, 0.86); border-color: rgba(248, 113, 113, 0.55); white-space: nowrap; }

#px-story-ov .sov-chart { width: 23em; }
#px-story-ov .sov-chart svg { display: block; width: 100%; height: auto; overflow: visible; }
#px-story-ov .sov-chart text { font-family: "Segoe UI", system-ui, sans-serif; fill: #cbd5e1; }

#px-story-ov .sov-name { padding: 0.45em 0.7em; }
#px-story-ov .sov-name b { font-size: 1.15em; }

#px-story-ov .sov-raw { width: 25em; }

#px-story-ov .sov-dash { width: 60em; max-width: 90vw; background: rgba(9, 13, 19, 0.8);
  backdrop-filter: blur(8px) saturate(1.1); -webkit-backdrop-filter: blur(8px) saturate(1.1); padding: 0.9em 1em; }
#px-story-ov .sov-dash .cols { display: grid; grid-template-columns: 1.55fr 1fr; gap: 0.9em; }
#px-story-ov .sov-dash .tile { border: 1px solid rgba(255, 255, 255, 0.14); border-radius: 0.55em; padding: 0.6em 0.7em; }
#px-story-ov .sov-dash .tile h4 { margin: 0 0 0.45em; font-size: 0.92em; }
#px-story-ov .sov-grid { display: grid; gap: 0.2em; font-size: 0.78em; align-items: center; }
#px-story-ov .sov-grid .z { white-space: nowrap; padding-right: 0.4em; color: #e2e8f0; }
#px-story-ov .sov-grid .h { text-align: center; color: #b4c0cc; }
#px-story-ov .sov-grid .c { height: 1.7em; border-radius: 0.25em; text-align: center; line-height: 1.7em; font-weight: 700; color: #fff; }
#px-story-ov .sov-grid .c.sup { background: #4b5563; color: #d1d5db; font-weight: 600; }
#px-story-ov .sov-bars .row { display: grid; grid-template-columns: 7.5em 1fr 2.4em; gap: 0.4em; align-items: center; font-size: 0.84em; margin: 0.15em 0; }
#px-story-ov .sov-bars .bar { height: 0.85em; border-radius: 0.2em; background: #fb923c; }
#px-story-ov .sov-dash .plan { background: #ea580c; border-radius: 0.55em; padding: 0.55em 0.7em; font-weight: 700; }
#px-story-ov .sov-dash .muted { color: #b4c0cc; font-size: 0.84em; }

#px-story-ov .sov-map .big { font-size: 2.2em; font-weight: 800; line-height: 1.05; }
#px-story-ov .sov-crew { width: 19em; }
#px-story-ov .sov-crew .row { display: grid; grid-template-columns: 6.6em 1fr 4.6em; gap: 0.45em; align-items: center; margin: 0.3em 0; }
#px-story-ov .sov-crew .bar { height: 1.05em; border-radius: 0.22em; background: #38bdf8; }
#px-story-ov .sov-priv { width: 22em; }
#px-story-ov .sov-priv ul { margin: 0.35em 0 0; padding-left: 1.1em; font-size: 0.86em; color: #e2e8f0; }
#px-story-ov .sov-priv li { margin: 0.12em 0; }
`;

/** inject the CSS once (no-op without a document or when already present) */
export function injectOverlayCss(doc = typeof document !== 'undefined' ? document : null) {
  if (!doc || doc.getElementById(STORY_OV_CSS_ID)) return false;
  const st = doc.createElement('style');
  st.id = STORY_OV_CSS_ID;
  st.textContent = STORY_OV_CSS;
  (doc.head || doc.documentElement).appendChild(st);
  return true;
}
