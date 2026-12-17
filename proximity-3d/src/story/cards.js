// story/cards.js - the Director's own 2D layer of the story film: title (S01), facts (S02),
// results (S21), limits (S23), close (S24) cards, the MIT chips (verbatim Handout phrases,
// STORYBOARD-TH.md section 3), shift clock, time-lapse badge, split labels and status chips, the
// left-half grade / wipe / dim / freeze panels, the dip to black and the STAND-IN DATA chip.
// Every number on a card is read from the exported data (R1 construction_site, R2 no-shield run);
// [CITED] facts carry their source (URLs: STORYBOARD-TH.md section 4).

import { esc, tagChips, StoryCaption } from './caption.js';

/** MIT AI & Robotics Hackathon 2026 Handout phrases, verbatim (STORYBOARD-TH.md section 3) */
export const MIT = {
  wellbeing: { text: 'Employee well-being and engagement', src: 'MIT Track 03' },
  agency: { text: 'Human agency and autonomy', src: 'MIT ethics' },
  safety: { text: 'Worker safety, skills development, and well-being', src: 'MIT Track 01' },
  sensing: { text: 'sensing technologies, and human-machine collaboration', src: 'MIT Track 01' },
  privacy: { text: 'Privacy and data protection', src: 'MIT ethics' },
  oversight: { text: 'Preserve meaningful human oversight where appropriate.', src: 'MIT Handout' },
  hrc: { text: 'Human-robot collaboration and intelligent automation', src: 'MIT Track 01' },
  hmc: { text: 'human-machine collaboration', src: 'MIT Track 01' },
  guiding: { text: 'How might AI and robotics empower people to work more creatively, meaningfully, and effectively?', src: 'MIT Track 03 · Future of Work · guiding question' },
  augment: { text: 'Human-AI collaboration and augmentation', src: 'MIT Track 03' },
  distinguish: { text: 'Distinguish demonstrated capabilities from future aspirations.', src: 'MIT Handout' },
  future: { text: 'What future are you trying to create?', src: 'MIT Handout' },
  motto: { text: 'Learn together. Create together. Build better futures together.', src: 'MIT Handout' },
};

/** [CITED] facts of S02 (sources: STORYBOARD-TH.md section 4) */
export const FACTS = [
  { text: 'Thailand 2024: 63 deaths possibly related to heat · 62% during outdoor work', src: 'Department of Disease Control, Thailand, 18 Mar 2025',
    url: 'https://ddc.moph.go.th/brc/news.php?news=51051&deptcode=brc' },
  { text: 'Worldwide: ~19,000 workers die from heat at work each year', src: 'ILO 2024',
    url: 'https://www.ilo.org/resource/news/climate-change-creates-cocktail-serious-health-hazards-70-cent-worlds' },
];

const fin = (v) => v != null && Number.isFinite(+v);
export const f1 = (v) => (fin(v) ? (+v).toFixed(1) : '–');
export const f2 = (v) => (fin(v) ? (+v).toFixed(2) : '–');
/** 2 decimals, half-up (6.337 -> 6.34; toFixed can round 6.335 down) */
export const f2h = (v) => (fin(v) ? (Math.round(+v * 100 + 1e-6) / 100).toFixed(2) : '–');
const rnd = (v) => (fin(v) ? String(Math.round(+v)) : '–');

export function titleHtml() {
  return `<div class="sty-title"><div class="brand">SafeFlow</div><div class="k">MIT Track 03 · Future of Work · 3D simulation</div>
    <h1>Same site. Same heat.<br>One difference.</h1></div>`;
}

export function factsHtml(i) {
  const f = FACTS[i];
  return f ? `<b>${esc(f.text)}${tagChips(['CITED'])}</b><small>${esc(f.src)}</small>` : '';
}

/**
 * S21 results card from R1 (construction_site) metrics and the R2 contact time (BUILD-SPEC 4.8,
 * owner Q6: the cost row shows, no efficiency claim). opts.params = proxsim constants
 * (window.PX_PARAMS.constants: NUISANCE_HORIZON, NUISANCE_CLEAR of metrics.unneeded_stop_pct);
 * opts.storyCost = share of the act-2 run (R4, before the fall) the backhoe spent in SLOW / STOP.
 */
export function resultsHtml(r1, r2contact, opts = {}) {
  if (!r1 || !r1.metrics) return '<div class="sty-card"><h2>Results</h2><p>Run data not loaded.</p><div class="sty-disc">Simulation only. Not safety-certified.</div></div>';
  const m = r1.metrics, c = m.construction || {}, meta = r1.meta || {};
  const contacts = m.collision ? 'contact' : '0 contacts';
  const tc = fin(r2contact) ? r2contact : (m.baseline && m.baseline.t_contact);
  const without = fin(tc) ? `Contact at ${f2(tc)} s` : 'no contact in this replay';
  const P = opts.params || {};
  const hz = fin(P.NUISANCE_HORIZON) ? +P.NUISANCE_HORIZON : null, cl = fin(P.NUISANCE_CLEAR) ? +P.NUISANCE_CLEAR : null;
  // pct_stopped = % of frames on STOP (mean over machines); unneeded_stop_pct = % of frames on STOP whose
  // no-stop look-ahead (drive on for NUISANCE_HORIZON s) kept every worker > NUISANCE_CLEAR m away
  const why = hz != null && cl != null
    ? `In ${rnd(m.unneeded_stop_pct)} of those ${rnd(m.pct_stopped)} points, driving on for ${rnd(hz)} s would still have kept everyone more than ${rnd(cl)} m away: precautionary stops.`
    : `${rnd(m.unneeded_stop_pct)} of those ${rnd(m.pct_stopped)} points were precautionary stops.`;
  const sc = opts.storyCost;
  const story = sc && fin(sc.slow) && fin(sc.stop)
    ? ` In the act-2 runs the backhoe digs next to his path: it was slowed ${rnd(sc.slow)}% and stopped ${rnd(sc.stop)}% of the time before the fall.` : '';
  return `<div class="sty-card">
    <h2><span class="t">Results${tagChips(['SIM'])}</span> <span>proxsim · construction site · ${rnd(meta.duration)} s run · ${(meta.workers || []).length} armbands · seed ${esc(meta.seed)}</span></h2>
    <div class="sty-row good"><b>WITH SafeFlow</b><div>${contacts} · closest gap ${f2h(m.min_clearance)} m · ${rnd(c.n_slow_events)} SLOW + ${rnd(c.n_stop_events)} STOP</div></div>
    <div class="sty-row bad"><b>WITHOUT</b><div>${without}<small>Same run, same seed, no proximity shield</small></div></div>
    <div class="sty-row cost"><b>COST</b><div>Machines were on STOP ${rnd(m.pct_stopped)}% of this run's time. ${esc(why)}
      <small>This run is staged for frequent encounters, not a normal shift.${esc(story)} Planned rest, not a lost shift: to measure in pilot.</small></div></div>
    <div class="sty-disc">Simulation only. Not safety-certified.</div>
  </div>`;
}

/** S23 demonstrated vs built vs concept vs limits (BUILD-SPEC 4.8, owner Q3 wording); mit = the
 *  Handout phrase shown as the card's kicker */
export function limitsHtml(mit) {
  const kick = mit ? `<div class="sty-kick">“${esc(mit.text)}”<small>${esc(mit.src)}</small></div>` : '';
  return `<div class="sty-card">${kick}
    <h2>What is shown, what is built, what is next</h2>
    <div class="sty-limits">
      <section><h3>Demonstrated in simulation${tagChips(['SIM'])}</h3><ul>
        <li>SLOW / STOP for crane and backhoe</li><li>Fall: machine stops and holds</li>
        <li>HELP to the 2 nearest co-workers by walking distance</li><li>Site map from UWB ranges as the crew walks</li>
        <li>Heat widens the stop distance</li><li>Supervisor zone × hour totals from simulated shifts (k = 5)</li></ul></section>
      <section><h3>Built in firmware and hub${tagChips(['FW', 'HUB'])}</h3><ul>
        <li>Fall flow (15 s + 30 s)</li><li>Heat alert vibration patterns</li><li>HELP banner</li></ul>
        <h3 style="margin-top:0.6rem">Not built yet${tagChips(['CONCEPT'])}</h3><ul>
        <li>UWB ranging hardware (band, anchors, machine receivers) and the machine SLOW / STOP interface</li>
        <li>HELP routing to co-workers in the hub</li><li>Supervisor dashboard in the hub</li>
        <li>Events-only uplink and zone-only storage (today the band sends telemetry every 2 s and the hub keeps per-band history)</li>
        <li>Machine beacon / siren hardware</li><li>Autonomous machines taking the command</li></ul></section>
      <section class="lim"><h3>Limits</h3>
        <p>A worker without a band is invisible. SafeFlow adds to on-machine sensors; it does not replace them.</p>
        <p>The fall is scripted; heat comes from the JOS-3 model.</p></section>
    </div>
    <div class="sty-disc">Simulation only. Not safety-certified.</div>
  </div>`;
}

const quote = (m, cls = '') => `<div class="q ${cls}">“${esc(m.text)}”<small>${esc(m.src)}</small></div>`;

/** S24 close beats: 0 question, 1 our answer, 2 logo + motto */
export function closeHtml(beat) {
  if (beat === 0) return `<div class="sty-close">${quote(MIT.future)}</div>`;
  if (beat === 1) return '<div class="sty-close"><div class="q">Sites where people and machines work side by side, and nobody collapses alone.</div></div>';
  return `<div class="sty-close"><div class="logo">SafeFlow</div><div class="mot">“${esc(MIT.motto.text)}”</div><div class="src">${esc(MIT.motto.src)}</div></div>`;
}

/** S22 beats 0 / 1 (beat 2 is the caption) */
export function s22Html(beat) {
  if (beat === 0) return quote(MIT.guiding);
  return `<div class="q pair">“${esc(MIT.hmc.text)}” · “${esc(MIT.augment.text)}”<small>${esc(MIT.hmc.src)} · ${esc(MIT.augment.src)}</small></div>`;
}

// ------------------------------------------------------------------ DOM

const mk = (parent, tag, cls) => { const e = document.createElement(tag); if (cls) e.className = cls; parent.appendChild(e); return e; };
function setHtml(e, html) { if (e._h !== html) { e._h = html; e.innerHTML = html; } }
function setStyle(e, k, v) { if (e.style[k] !== v) e.style[k] = v; }
function show(e, on) { setStyle(e, 'display', on ? '' : 'none'); }
const op = (a) => Math.max(0, Math.min(1, +a || 0)).toFixed(3);

/** every story DOM element of the Director (built once, updated per frame, removed on stop) */
export class StoryDom {
  constructor() {
    const b = document.body;
    this.grade = mk(b, 'div', 'sty-layer'); this.grade.id = 'px-story-grade';
    this.gray = mk(this.grade, 'div', 'sty-gray');
    this.sat = mk(this.grade, 'div', 'sty-sat');
    this.warm = mk(this.grade, 'div', 'sty-warm');
    this.paneL = mk(this.grade, 'div', 'sty-pane l');
    this.paneR = mk(this.grade, 'div', 'sty-pane r');
    this.freezeL = mk(this.grade, 'div', 'sty-freeze');
    this.divider = mk(this.grade, 'div', 'sty-divider');
    this.ui = mk(b, 'div', 'sty-layer'); this.ui.id = 'px-story-ui';
    this.cardWrap = mk(this.ui, 'div', 'sty-card-wrap');
    this.facts = mk(this.ui, 'div', 'sty-facts');
    this.fact = [mk(this.facts, 'div', 'sty-fact'), mk(this.facts, 'div', 'sty-fact')];
    this.beat = mk(this.ui, 'div', 'sty-beat');
    this.tl = mk(this.ui, 'div', 'sty-tl');   // top-left column: shift clock, time-lapse badge, note
    this.clock = mk(this.tl, 'div', 'sty-chip clock');
    this.rate = mk(this.tl, 'div', 'sty-chip rate');
    this.note = mk(this.tl, 'div', 'sty-chip note');
    this.mit = mk(this.ui, 'div', 'sty-chip mit');
    this.half = { L: mk(this.ui, 'div', 'sty-half l'), R: mk(this.ui, 'div', 'sty-half r') };
    this.caption = new StoryCaption(this.ui);
    this.fade = mk(b, 'div', 'sty-layer'); this.fade.id = 'px-story-fade';
    this.standin = mk(b, 'div'); this.standin.id = 'px-story-standin'; this.standin.textContent = 'STAND-IN DATA';
    for (const e of [this.gray, this.sat, this.warm, this.paneL, this.paneR, this.freezeL, this.divider, this.facts, this.beat, this.clock, this.rate, this.note, this.mit, this.half.L, this.half.R, this.standin]) show(e, false);
    this._card = '';
  }

  remove() {
    for (const e of [this.grade, this.ui, this.fade, this.standin]) e.remove();
  }

  /**
   * u = { split, grayL, satCss (null = none), paneL, paneR (0..1 opacity), wipeR (0..1 still covered),
   *       freezeL, card: {html, opacity, dim} | null, facts: [{html, opacity, dx}] | null,
   *       beat: {html, opacity} | null, caption: {c, opacity}, clock: {text, small} | null,
   *       rate, note, mit: {text, src} | null, mitTop, halves: {L: {label, chips:[{text, cls, tags}], opacity}, R} | null,
   *       fade, standin, capNarrow, capTop, capHalf ('R' = caption inside the right half), warm (0..1) }
   */
  update(u) {
    document.body.classList.toggle('px-standin', !!u.standin);
    show(this.standin, !!u.standin);
    // grade layer
    show(this.gray, !!u.grayL);
    show(this.sat, u.satCss != null);
    show(this.warm, u.warm > 0.001);
    if (u.warm > 0.001) setStyle(this.warm, 'opacity', op(u.warm));
    if (u.satCss != null) { const f = `saturate(${(+u.satCss).toFixed(3)})`; setStyle(this.sat, 'backdropFilter', f); setStyle(this.sat, 'webkitBackdropFilter', f); }
    show(this.paneL, u.paneL > 0.001);
    if (u.paneL > 0.001) setStyle(this.paneL, 'opacity', op(u.paneL));
    const wipe = Math.max(u.paneR || 0, 0), wr = u.wipeR || 0;
    show(this.paneR, wipe > 0.001 || wr > 0.001);
    if (wr > 0.001) { setStyle(this.paneR, 'opacity', '1.000'); setStyle(this.paneR, 'clipPath', `inset(0 0 0 ${((1 - wr) * 100).toFixed(2)}%)`); }
    else if (wipe > 0.001) { setStyle(this.paneR, 'opacity', op(wipe)); setStyle(this.paneR, 'clipPath', 'none'); }
    show(this.freezeL, u.freezeL > 0.001);
    if (u.freezeL > 0.001) setStyle(this.freezeL, 'opacity', op(u.freezeL));
    show(this.divider, !!u.split);
    // cards
    const card = u.card;
    if (card && card.html) {
      if (this._card !== card.html) { this._card = card.html; this.cardWrap.innerHTML = card.html; }
      this.cardWrap.classList.toggle('dim', !!card.dim);
      this.cardWrap.classList.toggle('top', !!card.top);
      setStyle(this.cardWrap, 'opacity', op(card.opacity));
      show(this.cardWrap, true);
    } else show(this.cardWrap, false);
    show(this.facts, !!u.facts);
    if (u.facts) u.facts.forEach((f, i) => {
      const e = this.fact[i];
      if (!e) return;
      setHtml(e, f.html);
      setStyle(e, 'opacity', op(f.opacity));
      setStyle(e, 'transform', `translateX(${(f.dx || 0).toFixed(2)}rem)`);
    });
    show(this.beat, !!(u.beat && u.beat.html));
    if (u.beat && u.beat.html) { setHtml(this.beat, u.beat.html); setStyle(this.beat, 'opacity', op(u.beat.opacity)); }
    // chips
    show(this.clock, !!u.clock);
    if (u.clock) setHtml(this.clock, `${esc(u.clock.text)}${u.clock.small ? `<small>${esc(u.clock.small)}</small>` : ''}`);
    show(this.rate, !!u.rate);
    if (u.rate) setHtml(this.rate, esc(u.rate));
    show(this.note, !!u.note);
    if (u.note) setHtml(this.note, typeof u.note === 'string' ? esc(u.note) : `${esc(u.note.text)}${tagChips(u.note.tags)}`);
    show(this.mit, !!u.mit);
    if (u.mit) { setHtml(this.mit, `<b>${esc(u.mit.src)}</b><span>“${esc(u.mit.text)}”</span>`); this.mit.classList.toggle('top', u.mitTop === true || u.mitTop === 'left'); this.mit.classList.toggle('left', u.mitTop === 'left' || u.mitTop === 'bl'); }
    for (const side of ['L', 'R']) {
      const h = u.halves && u.halves[side];
      show(this.half[side], !!h);
      if (!h) continue;
      const chips = (h.chips || []).filter((c) => c && c.text).map((c) => `<div class="sty-chip st ${c.cls || ''}">${esc(c.text)}${tagChips(c.tags)}</div>`).join('');
      setHtml(this.half[side], `<div class="lab">${esc(h.label)}</div>${chips}`);
      setStyle(this.half[side], 'opacity', op(h.opacity == null ? 1 : h.opacity));
    }
    // caption + dip to black
    this.caption.set(u.caption && u.caption.c, u.caption ? u.caption.opacity : 0);
    this.caption.el.classList.toggle('narrow', !!u.capNarrow);
    this.caption.el.classList.toggle('top', !!u.capTop);
    this.caption.el.classList.toggle('half-r', u.capHalf === 'R');
    setStyle(this.fade, 'opacity', op(u.fade));
  }
}
