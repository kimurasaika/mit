// story_cues.mjs - the sound cue sheet of the ?present=story film (BUILD-SPEC 4.6 / 6), for
// tools/story_audio.py. No browser: the data files run in a node vm context (window = {}).
//
//   node tools/story_cues.mjs [--out FILE] [--standin] [--quiet]
//
// Loads data/construction_site.js, data/jos3_curve.js and every data/story/*.js (not with --standin),
// resolves the story inputs with the Director's src/story/standin.js storyInputs() (a missing run plays
// its stand-in, exactly as the page does; S.r1.n_surveyed from src/sitemap.js as director-story.js buildK),
// then src/story/timing.js storyTiming(S) / storyCues(timing, S). render_story.mjs checks that the page's
// __px.story.cues() equals this sheet.
// Writes (default out/story/cues.json):
//   { v: 1, duration, cues: [{T, id, side, gain_db, shot, src}], beds: [{id, T0, T1, side, gain_db, ...}],
//     shots: [{id, T0, T1, runs}], standin, missing: [data keys played by stand-ins] }
// `shots` tells story_audio.py which shots are split (WITHOUT | WITH). Every time comes from the data
// through timing.js; nothing is timed here. Exit 0 on success (also with stand-ins: the flag says so),
// 1 on an error, 2 on bad usage. Prints the cue counts per sound id unless --quiet.

import { readFileSync, writeFileSync, mkdirSync, existsSync, readdirSync } from 'node:fs';
import path from 'node:path';
import vm from 'node:vm';
import { fileURLToPath, pathToFileURL } from 'node:url';
import { parseArgs } from './cdp.mjs';

const ROOT = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..');

/** sound ids of the contract with story_audio.py (BUILD-SPEC 6); others are warned about */
export const SOUND_IDS = ['amb_site', 'pulse_synth', 'whoosh', 'heartbeat', 'thud_fall', 'lp_sweep', 'rewind',
  'buzz_warning', 'buzz_danger', 'click_ok', 'engine_backhoe', 'hyd_brake', 'beep_countdown', 'beep_help',
  'buzz_help', 'footsteps_run', 'music_resolve', 'ping_anchor', 'tick_map', 'pad_warm', 'beeper_machine',
  'buzz_proximity', 'engine_crane', 'impact', 'engine_rpm_down', 'chime', 'music_rise', 'tone_rise', 'rising_tone'];

/** run the data scripts in a vm context; returns window (PX_DATA, PX_STORY_MANIFEST, ...) */
export function loadData({ standin = false, root = ROOT } = {}) {
  const ctx = { window: {} };
  vm.createContext(ctx);
  const files = [path.join(root, 'data', 'construction_site.js'), path.join(root, 'data', 'jos3_curve.js')];
  const dir = path.join(root, 'data', 'story');
  if (!standin && existsSync(dir)) {
    for (const f of readdirSync(dir).filter((x) => x.endsWith('.js')).sort()) files.push(path.join(dir, f));
  }
  const loaded = [];
  for (const f of files) {
    if (!existsSync(f)) continue;
    vm.runInContext(readFileSync(f, 'utf8'), ctx, { filename: f });
    loaded.push(path.relative(root, f).replace(/\\/g, '/'));
  }
  return { window: ctx.window, loaded };
}

/** build the cue document; { doc, inputs } */
export async function buildCues({ standin = false, root = ROOT } = {}) {
  const { window, loaded } = loadData({ standin, root });
  if (!window.PX_DATA || !window.PX_DATA.construction_site) throw new Error('data/construction_site.js did not load');
  const imp = (p) => import(pathToFileURL(path.join(root, p)).href);
  const timingMod = await imp('src/story/timing.js');
  const standinMod = await imp('src/story/standin.js');
  const app = { data: window.PX_DATA };
  const inputs = standinMod.storyInputs(app);
  // as src/story/director-story.js buildK(): surveyed anchors = the site map's known landmarks
  try {
    const r1 = inputs.runs.R1.data;
    if (r1 && r1.meta && r1.meta.sitemap) {
      const { SiteMapData } = await imp('src/sitemap.js');
      inputs.S.r1.n_surveyed = new SiteMapData(r1.meta).landmarks.filter((l) => l.known).length;
    }
  } catch (e) { console.error('[story_cues] warning: n_surveyed from the site map: ' + e.message); }
  const timing = timingMod.storyTiming(inputs.S);
  const doc = timingMod.storyCues(timing, inputs.S);
  doc.shots = timing.map((s) => ({ id: s.id, T0: s.T0, T1: Math.round((s.T0 + s.dur) * 1000) / 1000, runs: s.runs }));
  doc.standin = !!inputs.standin;
  doc.missing = inputs.missing || [];
  doc.loaded = loaded;
  return { doc, inputs, timing };
}

/** contract checks: sorted, inside the film and its shot, known ids, valid sides -> [problem strings] */
export function checkCues(doc) {
  const out = [];
  const shots = Object.fromEntries((doc.shots || []).map((s) => [s.id, s]));
  let prev = -Infinity;
  for (const c of doc.cues || []) {
    if (!(c.T >= 0 && c.T <= doc.duration)) out.push(`cue ${c.id} T=${c.T} outside 0..${doc.duration}`);
    if (c.T < prev) out.push(`cues not sorted at ${c.id} T=${c.T}`);
    prev = c.T;
    const s = shots[c.shot];
    if (s && (c.T < s.T0 - 1e-6 || c.T > s.T1 + 1e-6)) out.push(`cue ${c.id} T=${c.T} outside its shot ${c.shot} [${s.T0}, ${s.T1}]`);
    if (!SOUND_IDS.includes(c.id)) out.push(`unknown sound id ${c.id}`);
    if (!['L', 'R', 'C'].includes(c.side)) out.push(`cue ${c.id} side ${c.side}`);
    if (!Number.isFinite(c.gain_db)) out.push(`cue ${c.id} gain_db ${c.gain_db}`);
  }
  for (const b of doc.beds || []) {
    if (!(b.T0 >= 0 && b.T1 <= doc.duration + 1e-6 && b.T1 > b.T0)) out.push(`bed ${b.id} [${b.T0}, ${b.T1}] invalid`);
    if (!SOUND_IDS.includes(b.id)) out.push(`unknown sound id ${b.id}`);
    if (!['L', 'R', 'C'].includes(b.side)) out.push(`bed ${b.id} side ${b.side}`);
  }
  return out;
}

async function main() {
  const a = parseArgs(process.argv.slice(2), ['standin', 'quiet', 'help']);
  if (a.help) {
    console.error(readFileSync(new URL(import.meta.url)).toString().split('\n').filter((l) => l.startsWith('//')).map((l) => l.slice(3)).join('\n'));
    process.exit(2);
  }
  const out = path.resolve(a.out || path.join(ROOT, 'out', 'story', 'cues.json'));
  const { doc } = await buildCues({ standin: !!a.standin });
  const problems = checkCues(doc);
  mkdirSync(path.dirname(out), { recursive: true });
  writeFileSync(out, JSON.stringify(doc, null, 1));
  if (!a.quiet) {
    const n = {};
    for (const c of doc.cues) n[c.id] = (n[c.id] || 0) + 1;
    for (const b of doc.beds) n[b.id + ' (bed)'] = (n[b.id + ' (bed)'] || 0) + 1;
    console.error(`[story_cues] ${doc.cues.length} cues, ${doc.beds.length} beds, ${doc.duration} s, ${doc.shots.length} shots`
      + (doc.standin ? `, STAND-IN (${doc.missing.join(', ')})` : ', real data'));
    console.error('[story_cues] ' + Object.entries(n).map(([k, v]) => `${k} ${v}`).join(' · '));
  }
  for (const p of problems) console.error('[story_cues] warning: ' + p);
  console.log(out);
}

if (process.argv[1] && path.resolve(process.argv[1]) === fileURLToPath(import.meta.url)) {
  main().catch((e) => { console.error('[story_cues] ' + (e.stack || e.message)); process.exit(1); });
}
