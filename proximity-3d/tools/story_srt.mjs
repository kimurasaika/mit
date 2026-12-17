// story_srt.mjs - Thai subtitles of the ?present=story film as a sidecar SubRip file (one cue per
// shot, the storyboard's "ซับไทย" lines; numbers from the same data as the picture). No browser.
//
//   node tools/story_srt.mjs [--out FILE] [--standin]
//
// Default out: out/story/safeflow-story.th.srt (next to the film; render_story.mjs writes it too).
// The picture is unchanged: the subtitles are a separate file a player can show or hide. Burning
// them into the picture is an owner decision (not done here).

import { writeFileSync, mkdirSync } from 'node:fs';
import path from 'node:path';
import { fileURLToPath, pathToFileURL } from 'node:url';
import { parseArgs } from './cdp.mjs';
import { buildCues } from './story_cues.mjs';

const ROOT = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..');

export async function buildSrt({ standin = false } = {}) {
  const { inputs, timing } = await buildCues({ standin });
  const subs = await import(pathToFileURL(path.join(ROOT, 'src', 'story', 'subs_th.js')).href);
  const lines = subs.thaiSubs(subs.storyFacts(inputs));
  return { text: subs.srtOf(timing, lines), lines, standin: !!inputs.standin, n: timing.length };
}

async function main() {
  const a = parseArgs(process.argv.slice(2), ['standin']);
  const out = path.resolve(a.out || path.join(ROOT, 'out', 'story', 'safeflow-story.th.srt'));
  const { text, lines, standin, n } = await buildSrt({ standin: !!a.standin });
  const missing = Object.keys(lines).length !== n ? ` (${Object.keys(lines).length} lines for ${n} shots)` : '';
  mkdirSync(path.dirname(out), { recursive: true });
  writeFileSync(out, '﻿' + text, 'utf8');   // BOM: Windows players read the Thai as UTF-8
  console.error(`[story_srt] ${Object.keys(lines).length} Thai lines${missing}${standin ? ', STAND-IN data' : ''}`);
  console.log(out);
}

if (process.argv[1] && path.resolve(process.argv[1]) === fileURLToPath(import.meta.url)) {
  main().catch((e) => { console.error('[story_srt] ' + (e && e.stack || e)); process.exit(1); });
}
