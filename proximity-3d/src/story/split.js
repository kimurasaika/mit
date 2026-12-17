// story/split.js - split screen between ANY two runs (G1) and single-run switches for the story,
// without touching main.js: the SimView class is taken from the view on screen.
//
//   setPair(app, keyL, keyR, { labels }) -> boolean   left | right halves, same sim time
//   setSingle(app, key) -> boolean                    one full-screen run (keeps the built site)
//   pairKey(app) -> 'L|R' | null                      the pair on screen
//
// Both halves share the camera and the playback clock (main.js frame(): equal viewport widths).
// The construction site is built once: runs on the same site (same siteSig) keep the layout (a
// rebuild takes 6-7 s). The split labels (WITHOUT / WITH SafeFlow) are Director DOM (story/cards.js).

import { layoutFromData, siteSig } from '../env.js';

export function pairKey(app) {
  return app.compare && app.views.length === 2 ? `${app.views[0].key}|${app.views[1].key}` : null;
}

/** keep the site on screen when the new run is on the same construction site */
function sameSite(app, lay) {
  const cur = app.env.layout;
  return !!cur && cur.theme === 'construction' && lay.theme === 'construction' && siteSig(cur.site) === siteSig(lay.site);
}

export function setPair(app, keyL, keyR, { labels = ['WITHOUT', 'WITH SafeFlow'] } = {}) {
  if (!app.hasScenario(keyL) || !app.hasScenario(keyR)) return false;
  if (pairKey(app) === `${keyL}|${keyR}`) return true;
  const SimView = app.views[0] && app.views[0].constructor;
  if (!SimView) return false;
  app._clearViews();
  app.compare = true;
  const a = new SimView(app, keyL, app.data[keyL], labels[0]);
  const b = new SimView(app, keyR, app.data[keyR], labels[1]);
  app.views = [a, b];
  app.key = keyR;
  const lay = layoutFromData(a.data, a.timeline);
  if (!sameSite(app, lay)) app.env.setLayout(lay);
  const tMax = Math.min(a.tMax, b.tMax);
  app.playback.setRange(0, tMax);
  app._themeDefaults(b.theme);
  // the right run's fields (no no-shield banner, no farm compare strip)
  app.hud.setScenario({ key: b.key, data: b.data, timeline: b.timeline, title: b.title, note: b.note, group: b.group, tMax, center: b.center, siteMap: b.siteMap });
  app.hud.setCompare(null);
  return true;
}

export function setSingle(app, key) {
  if (!app.hasScenario(key)) return false;
  if (!app.compare && app.key === key && app.views.length === 1) return true;
  return app.setScenario(key, { keepCam: true, keepSiteLayout: true });
}
