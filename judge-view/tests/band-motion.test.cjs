// node judge-view/tests/band-motion.test.cjs [--replay]  (JSONL via stdin)
const assert = require('node:assert/strict');
require('../band-motion.js');
const classify = msg => BandMotion.resolve({online:true, seen_s:0, sensors:{imu:true}, ...msg}).state;
const cases = [
  [{act_lvl:'heavy'}, 'unknown'],
  [{act_lvl:'light',task:'still'}, 'still'],
  [{task:'walking',pose:'sit'},'moving'],
  [{task:'walking',pose:'sit',work_task:'carry'},'walking'],
  [{task:'walking',work_task:'hammer'},'moving'],
  [{task:'still',pose:'lie',tilt:12},'still'],
  [{task:'still',pose:'lie',tilt:87},'lie'],
  [{task:'still',pose:'sit',tilt:38},'sit'],
  [{task:'walking',arm_motion:null},'unknown'],
  [{arm_motion:'moving',act_lvl:'heavy'},'moving'],
  [{arm_motion:'walking',pose:'sit'},'walking'],
  [{arm_motion:'walking',fall_st:'check'},'fall'],
  [{arm_motion:'impact',fall_st:'check'},'impact'],
  [{arm_motion:'possible_fall'},'possible'],
  [{arm_motion:'still',fall_st:'help',fall_src:'button'},'sos'],
  [{arm_motion:'lie',fall_st:'countdown'},'fall'],
  [{arm_motion:'walking',seen_s:7},'unknown'],
  [{arm_motion:'walking',state:'removed'},'unknown'],
  [{arm_motion:'walking',sensors:{imu:false}},'unknown'],
  [{arm_motion:'walking',check:['imu_stuck']},'unknown'],
];
for(const [msg,expected] of cases) assert.equal(classify(msg),expected,JSON.stringify(msg));
const traces=require('./motion-samples.json');
for(const [name,samples] of traces) {
  assert.equal(samples.length,5);
  for(const [arm_motion,pose,fall_st] of samples) {
    const m=BandMotion.resolve({arm_motion,pose,fall_st});
    assert(!(m.task==='walking' && m.pose),name);
    if(fall_st==='check') assert(['impact','fall'].includes(m.state),name);
  }
}
console.log(cases.length,'rules and',traces.length,'motion traces passed');
if(process.argv.includes('--replay')) {
  const summary={}, inputs=require('fs').readFileSync(0,'utf8').trim().split(/\r?\n/);
  for(const line of inputs) {
    const msg=JSON.parse(line), s=classify(msg);
    const conflict=msg.pose==='sit' && msg.task==='walking';
    const key=conflict?'conflicts':'other';
    const counts=summary[key]??={};
    counts[s]=(counts[s]||0)+1;
  }
  console.log('Unlabelled telemetry. Decision counts only.',summary);
}
