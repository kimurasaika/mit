// Evaluate optional work tags without adding fields to live telemetry or sending commands.
const fs=require("node:fs"), assert=require("node:assert/strict");
require("../../band-motion.js");
const names={
  stand:"ยืนนิ่ง",sit:"นั่งพัก",lie:"นอนหงาย",walk:"เดินปกติ",brisk:"เดินเร็ว",uneven:"เดินไม่สม่ำเสมอ",load:"เดินถือของ",
  phone:"เดินดูโทรศัพท์",cart:"เดินเข็นรถ",hammer_slow:"ตอกช้า",hammer:"ตอกปกติ",hammer_fast:"ตอกเร็ว",hammer_seated:"นั่งตอกตะปู",
  hammer_pause:"ตอกสลับพัก",hammer_other_arm:"ตอกด้วยแขนอีกข้าง",chisel:"สกัดซ้ำ",saw:"เลื่อยมือ",sand:"ขัดผิว",paint_wall:"ทาสีผนัง",
  paint_high:"ทาสีเหนือศีรษะ",hold_high:"ยืนชูแขนค้าง",reach:"เอื้อมเป็นครั้งคราว",lift:"ยกของซ้ำ",shovel:"ตักด้วยพลั่ว",
  wave:"โบกมือ",typing:"นั่งทำงานบนโต๊ะ",clap:"ปรบมือ",fall:"ล้มแรง",soft_fall:"ล้มเบา",bump:"ชนครั้งเดียว",screw:"ขันสกรู",
  drill_high:"จำลองเจาะเหนือศีรษะ",sit_high:"นั่งชูแขนค้าง",walk_to_hammer:"เดินแล้วตอก",hammer_to_walk:"ตอกแล้วเดิน",
  short_high:"ยกแขนสูงชั่วครู่",walk_high:"เดินชูแขน",high_wave:"โบกแขนสูง",hammer_light:"ตอกเบา",tap:"เคาะโต๊ะ",
  horizontal:"ยื่นแขนแนวนอน",paint_mid:"ทาสีระดับไหล่"
};
const hammer=Object.keys(names).filter(k=>(k.startsWith("hammer")&&k!=="hammer_to_walk")||k==="walk_to_hammer");
const targets={
  high:["hold_high","paint_high","drill_high","sit_high","high_wave","walk_high"],
  strike:[...hammer.filter(k=>k!=="hammer_other_arm"),"clap","tap","chisel"],
  hammer,carry:["load"]
};
// Pure read-only proposal. An uncertain or alarm state cannot show a work badge.
function extras(s,r) {
  if (!["moving","still","walking"].includes(s)) return [];
  if (+r.elevation>=120) return ["high"];
  if(s==="moving" && +r.hits>=4 && +r.cv<=.34) return ["strike"];
  return [];
}
const [csv,output]=process.argv.slice(2);
const [header,...lines]=fs.readFileSync(csv,"utf8").trim().split(/\r?\n/);
const cols=header.split(","), scenes={}, comparisons={}, tests={};
let changes=0,total=0;
const tally=(obj,key)=>obj[key]=(obj[key]||0)+1;
for (const line of lines) {
  const fields=line.split(",");
  const r=Object.fromEntries(cols.map((c,i)=>[c,fields[i]]));
  const key=r.scene, t=+r.t;
  assert(names[key]);
  const w=Object.freeze({arm_motion:r.arm_motion,pose:r.pose,fall_st:r.fall_st,work_task:r.work_task==="-"?null:r.work_task,
    online:true,seen_s:0,sensors:{imu:true}});
  const before=BandMotion.resolve(w);
  const tags=extras(before.state,r);
  const after=BandMotion.resolve({...w,work_hint:tags[0]||null});
  if(JSON.stringify(before)!==JSON.stringify(after)) changes++;
  total++;
  if (["fall","impact","possible","sos"].includes(before.state)) assert(!tags.length);
  const scene=scenes[key]??={name:names[key],frames:{}};
  const bucket=scene.frames[t]??={n:0,base:{},badges:{},raw:{},checks:0};
  bucket.n++;
  tally(bucket.base,before.state);
  if(r.fall_st!=="none")bucket.checks++;
  if (w.work_task) tally(bucket.raw,w.work_task);
  // Reproduce the existing Work cell gate. Raw work output is kept separately.
  if(["moving","walking"].includes(before.state)&&w.work_task) tags.push(w.work_task);
  for(const tag of tags) tally(bucket.badges,tag);
  if(t===10) {
    for(const [tag,truth] of Object.entries(targets)){
      const cm=tests[tag]??={tp:0,fp:0,fn:0,tn:0};
      cm[truth.includes(key)?(tags.includes(tag)?"tp":"fn"):(tags.includes(tag)?"fp":"tn")]++;
    }
    // Only states with a defined primary label. Do not count an arm movement
    // as ground truth for sitting or standing while the trunk is unobserved.
    const expected=({stand:"still",sit:"sit",lie:"lie",walk:"walking",brisk:"walking",uneven:"walking",
      load:"walking",phone:"walking",cart:"walking",fall:"fall",soft_fall:"fall"})[key];
    if(expected) {
      const a=comparisons[key]??={n:0,before:0,after:0};
      a.n++;a.before+=+(before.state===expected);a.after+=+(after.state===expected);
    }
  }
}
assert.equal(Object.keys(scenes).length,Object.keys(names).length);
assert.equal(changes,0);
for(const v of Object.values(scenes)) for(const t of [2,4,6,8,10,12,14]) assert.equal(v.frames[t].n,scenes.stand.frames[10].n);
const report={total,changes,tests,comparisons,scenes,targets};
console.log(JSON.stringify({total,changes,tests,comparisons}));
if(output){
  const page=fs.readFileSync(__dirname+"/report.tpl","utf8").replace("/*DATA*/",JSON.stringify(report));
  fs.writeFileSync(output,page);
}
