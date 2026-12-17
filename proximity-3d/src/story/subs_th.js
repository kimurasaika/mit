// story/subs_th.js - Thai subtitle lines of the ?present=story film (STORYBOARD-TH.md, the
// "ซับไทย" line of every shot S01-S24), as a sidecar .srt for the mp4 (tools/story_srt.mjs). Pure:
// no DOM. Every number is read from the story inputs (same sources as the English on-screen text);
// the hero is "เขา" (he): his name lives in one constant in proxsim (meta.story.hero).
//
//   storyFacts(inputs)            -> facts {tW, tD, mps, A1, H, nHelp, timers, nSurveyed, topZone, minClear, collision, contact}
//   thaiSubs(facts)               -> { S01: 'ไซต์เดียวกัน ...', ... }
//   srtOf(timing, subs, {lead})   -> SubRip text, one cue per shot (T0 + lead .. T0 + dur - 0.1)

import { storyTimes, FW_SOUND } from './timing.js';

const fin = (v) => v != null && Number.isFinite(+v);
const f1 = (v) => (fin(v) ? (+v).toFixed(1) : '–');
const f2 = (v) => (fin(v) ? (+v).toFixed(2) : '–');
const THAI_COUNT = { 1: 'หนึ่ง', 2: 'สอง', 3: 'สาม', 4: 'สี่', 5: 'ห้า' };
const times = (n) => (THAI_COUNT[n] ? `${THAI_COUNT[n]}ครั้ง` : `${n} ครั้ง`);
const people = (n) => (THAI_COUNT[n] ? `${THAI_COUNT[n]}คน` : `${n} คน`);

/** Thai names of the story_shifts zones (S18 "add shade + water at ...") */
export const ZONE_TH = {
  laydown: 'ลานกองวัสดุ', earthworks: 'บ่อขุด', crossing: 'ทางข้าม', rebar_yard: 'โรงเหล็กเส้น',
  south_road: 'ถนนด้านใต้', building: 'ตัวอาคาร', gate: 'ประตูทางเข้า', office: 'ลานสำนักงาน',
};

/** facts the Thai lines quote, from storyInputs() (src/story/standin.js) */
export function storyFacts(inputs) {
  const S = (inputs && inputs.S) || {};
  const k = storyTimes(S);
  const fa = S.fall || {}, nb = S.noband || {};
  const r1 = inputs && inputs.runs && inputs.runs.R1 ? inputs.runs.R1.data : null;
  const m = (r1 && r1.metrics) || {};
  const agg = (inputs && inputs.agg) || {};
  const clock = nb.clock || fa.clock || { min_per_s: 2 };
  return {
    tW: k.tW, tD: k.tD, mps: clock.min_per_s, A1: k.A1, H: k.H,
    nHelp: Array.isArray(fa.helpers) ? fa.helpers.length : 0,
    timers: fa.timers || { fall_check_s: 15, fall_countdown_s: 30 },
    nSurveyed: S.r1 ? S.r1.n_surveyed : null,
    topZone: agg.top_zone ? agg.top_zone.id : null, k: agg.k_min ?? 5,
    minClear: m.min_clearance, collision: !!m.collision, contact: k.Tc,
  };
}

/** the 24 Thai lines (storyboard wording; {numbers} from the facts) */
export function thaiSubs(f) {
  const tm = f.timers || {};
  const still = (+tm.fall_check_s || 0) + (+tm.fall_countdown_s || 0);
  return {
    S01: 'ไซต์เดียวกัน ร้อนเท่ากัน ต่างกันแค่สายรัดแขน',
    S02: 'ปี 2567 ไทยมีผู้เสียชีวิตที่อาจเกี่ยวกับความร้อน 63 ราย 62% ขณะทำงานกลางแจ้ง',
    S03: 'ไม่มีอะไรเตือน ร่างกายร้อนขึ้นเรื่อยๆ ไม่มีใครรู้ แม้แต่ตัวเขาเอง',
    S04: 'กรมควบคุมโรค: "ไม่ควรอยู่กลางแจ้งคนเดียว … จะได้มีคนช่วยเหลือได้ทัน"',
    S05: 'ย้อนกะเดิม ฝั่งขวาเขาใส่ SafeFlow',
    S06: `สายสั่น${times(FW_SOUND.buzz_warning.n)} เตือนก่อนถึงขั้นอันตราย ${Math.round((f.tD - f.tW) * f.mps)} นาที`,
    S07: 'ขวา: ถึงขั้นอันตราย เขาไปพักในร่ม / ซ้าย: ยังฝืนจนล้ม',
    S08: 'คนที่ร้อนจัดตอบสนองช้าลง ระบบจึงเพิ่มระยะหยุดให้',
    S09: 'อีกวันหนึ่ง สายเตือนแล้ว แต่เขาเลือกทำงานต่อ สายแนะนำ ไม่บังคับ',
    S10: 'ระบบรู้ว่าล้ม เครื่องจักรข้างตัวหยุดและรอ',
    S11: `ไม่ขยับและไม่ตอบใน ${still} วินาที สายส่งขอความช่วยเหลือเอง`,
    S12: `เพื่อน${people(f.nHelp)}ที่อยู่ใกล้ที่สุดได้รับสัญญาณ และมาถึงใน ${f1(f.A1 - f.H)} วินาที`,
    S13: `ไม่ใช้ GPS ใช้วิทยุ Ultra-wideband (UWB) กับหมุด ${fin(f.nSurveyed) ? f.nSurveyed : '–'} ตัวบนรั้ว ที่เหลือสายของคนงานช่วยกันหา`,
    S14: 'ยิ่งคนเดิน แผนที่ยิ่งเต็ม แผนที่จำพื้นที่ ไม่ได้จำคน',
    S15: 'คนใส่มากขึ้นและเดินนานขึ้น แผนที่ก็ครบและเร็วขึ้น',
    S16: 'ข้อมูลดิบไม่ออกจากแขน ไม่ให้คะแนนผลงาน คนงานรู้ก่อนเสมอ',
    S17: `หัวหน้าเห็นภาพรวมทั้งไซต์แต่ไม่เห็นชื่อใคร ช่องที่มีคนน้อยกว่า ${f.k} คนจะถูกซ่อน`,
    S18: `แผนที่บอกว่าต้องแก้ตรงไหนของไซต์ เช่น เพิ่มร่มและน้ำที่${ZONE_TH[f.topZone] || 'จุดที่ร้อนที่สุด'} ไม่ได้บอกว่าใครผิด`,
    S19: 'ไฟบนเครื่องให้ทุกคนเห็น สายสั่นให้คนที่อยู่ใกล้ แล้วเครนก็หยุดเอง',
    S20: 'ชะลอก่อน หยุดเฉพาะเมื่อคนเข้าใกล้เกินระยะ งานยังเดินต่อ',
    S21: `${f.collision ? 'มี SafeFlow ยังชน' : 'มี SafeFlow ไม่ชนเลย'} ระยะใกล้สุด ${f1(f.minClear)} เมตร ไม่มี SafeFlow ชนที่ ${f2(f.contact)} วินาที`,
    S22: 'อนาคตของงาน: คนกับเครื่องจักรอยู่ร่วมกันได้ เพราะเครื่องจักรหลีกทางให้คน',
    S23: 'แยกให้ชัดว่าอะไรพิสูจน์แล้วใน simulator อะไรยังเป็นแนวคิด',
    S24: 'ไซต์ที่คนกับเครื่องจักรทำงานข้างกัน และไม่มีใครต้องล้มอยู่คนเดียว',
  };
}

const ts = (s) => {
  const ms = Math.max(0, Math.round(s * 1000));
  const h = Math.floor(ms / 3600000), m = Math.floor((ms % 3600000) / 60000), sec = Math.floor((ms % 60000) / 1000);
  const p = (v, n = 2) => String(v).padStart(n, '0');
  return `${p(h)}:${p(m)}:${p(sec)},${p(ms % 1000, 3)}`;
};

/** SubRip text: one cue per shot of `timing` (story/timing.js storyTiming) */
export function srtOf(timing, subs, { lead = 0.3 } = {}) {
  let n = 0;
  return timing.filter((s) => subs[s.id]).map((s) => {
    n += 1;
    return `${n}\n${ts(s.T0 + lead)} --> ${ts(s.T0 + s.dur - 0.1)}\n${subs[s.id]}\n`;
  }).join('\n');
}
