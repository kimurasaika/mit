// story/bundle.js - loads the ?present=story data bundle (data/story/*.js, BUILD-SPEC section 2)
// with classic <script> tags before the app reads window.PX_DATA, plus the 2D overlay modules of
// the story (story/overlays.js, story/actors_story.js). Only main.js calls it, and only when the URL
// has present=story: the other modes never load any of this.
//
//   await loadStoryBundle({ base, files, timeoutMs })   -> { base, loaded:[...], missing:[...] }
//      never rejects; sets window.PX_STORY_BUNDLE = { base, loaded, missing, modules }
//   base = ?storybase=<url>, else '../data/story/' for a page under /dist/ (the launcher and the
//   offline dist), else 'data/story/'; without ?storybase a missing manifest retries the other one.
//   Copy data/story/ along with dist/ when the film moves to another machine.
//   storyModules() -> { overlays: module | null, actors: module | null }
//
// The data files are not in index.html or the dist (tools/build.mjs only inlines top-level
// data/*.js). Names are composed at run time so the dist carries no literal story data key.

const SK = (name) => ['story', name].join('_');
export const STORY_FILES = [SK('manifest'), 'construction_site_noshield', SK('noband'), SK('rest'), SK('fall'), SK('map16'), SK('shifts')];

const MODS = { overlays: null, actors: null };
export function storyModules() { return MODS; }

const BASE_DEV = 'data/story/', BASE_DIST = '../data/story/';

/** explicit ?storybase=, else null */
function storyBaseParam() {
  try {
    const q = new URLSearchParams(location.search).get('storybase');
    if (q) return q.endsWith('/') ? q : q + '/';
  } catch (e) { /* no location (node) */ }
  return null;
}

/** the page's default: dist/proxsim-3d.html sits one level below data/ */
function storyBase() {
  const q = storyBaseParam();
  if (q) return q;
  try { if (/\/dist\//.test(location.pathname)) return BASE_DIST; } catch (e) { /* node */ }
  return BASE_DEV;
}

function loadScript(src, timeoutMs) {
  return new Promise((resolve) => {
    const el = document.createElement('script');
    let done = false;
    const fin = (ok) => { if (done) return; done = true; clearTimeout(t); resolve(ok); };
    const t = setTimeout(() => fin(false), timeoutMs);
    el.onload = () => fin(true);
    el.onerror = () => fin(false);
    el.src = src;
    el.dataset.pxStory = '1';
    document.head.appendChild(el);
  });
}

/** the 2D overlay modules (OVERLAYS lane); a missing or broken one only disables its overlays */
async function loadModules() {
  try { MODS.overlays = await import('./overlays.js'); } catch (e) { console.warn('[story] overlays not loaded:', e && e.message); }
  try { MODS.actors = await import('./actors_story.js'); } catch (e) { console.warn('[story] actors_story not loaded:', e && e.message); }
}

export async function loadStoryBundle({ base, files = STORY_FILES, timeoutMs = 20000 } = {}) {
  const explicit = base != null || storyBaseParam() != null;
  if (base == null) base = storyBase();
  const loaded = [], missing = [];
  const res = { base, loaded, missing, modules: { overlays: false, actors: false } };
  try {
    window.PX_DATA = window.PX_DATA || {};
    // the manifest first: when it lists its files, only those are requested (no 404 noise for a
    // tier proxsim has not exported yet); without a manifest every file is tried
    const man = files.find((n) => n === SK('manifest'));
    let rest = files.filter((n) => n !== man);
    if (man) {
      let ok = await loadScript(`${base}${man}.js`, timeoutMs);
      if (!ok && !explicit) {          // the other default once (dev page vs dist page)
        const alt = base === BASE_DIST ? BASE_DEV : BASE_DIST;
        if (await loadScript(`${alt}${man}.js`, timeoutMs)) { ok = true; base = alt; res.base = alt; }
      }
      (ok ? loaded : missing).push(man);
      const listed = ok && window.PX_STORY_MANIFEST && window.PX_STORY_MANIFEST.files ? Object.keys(window.PX_STORY_MANIFEST.files).map((f) => f.replace(/\.js$/, '')) : null;
      if (listed) { for (const n of rest) if (!listed.includes(n)) missing.push(n); rest = rest.filter((n) => listed.includes(n)); }
    }
    const oks = await Promise.all(rest.map((name) => loadScript(`${base}${name}.js`, timeoutMs)));
    rest.forEach((name, i) => (oks[i] ? loaded : missing).push(name));
    await loadModules();
    res.modules = { overlays: !!MODS.overlays, actors: !!MODS.actors };
    if (missing.length) console.warn(`[story] bundle: ${missing.length} of ${files.length} files not loaded from ${base} (stand-ins): ${missing.join(', ')}`);
  } catch (e) {
    console.warn('[story] bundle:', e && e.message);
  }
  window.PX_STORY_BUNDLE = res;
  return res;
}
