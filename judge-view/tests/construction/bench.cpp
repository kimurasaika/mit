// Construction motion benchmark. No communications, storage or device commands.
// Compile against the team kit's actual motion, work and fall detectors.
#include "arm_motion.h"
#include "work_task.h"
#include "fall_flow.h"
#include "motion.h"
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cmath>
#include <stdint.h>
using namespace core;

static uint32_t rng;
static float randf(float a, float b) {
  rng = 1664525u*rng + 1013904223u;
  return a+(b-a)*(float(rng>>8)/16777216.f);
}
const float PI=3.14159265f, RAD=PI/180;
enum Scene {STAND, SIT, LIE, WALK, FAST, UNEVEN, LOAD, PHONE, CART,
  HAM_SLOW, HAM, HAM_FAST, HAM_SEAT, HAM_STOP, HAM_OTHER, CHISEL, SAW, SAND,
  ROLL, OVERHEAD, HIGH_HOLD, REACH, LIFT, DIG, WAVE, TYPE, CLAP, TRIP, DROP,
  BUMP, SCREW, DRILL, SITTING_HIGH, HAM_AFTER_WALK, WALK_AFTER_HAM, SHORT_HIGH, WALK_HIGH, HIGH_WAVE, LIGHT_HAM, TAP, HORIZONTAL, PAINT_MID, COUNT};
const char* scenes[]={"stand","sit","lie","walk","brisk","uneven","load","phone","cart",
  "hammer_slow","hammer","hammer_fast","hammer_seated","hammer_pause","hammer_other_arm",
  "chisel","saw","sand","paint_wall","paint_high","hold_high","reach","lift","shovel",
  "wave","typing","clap","fall","soft_fall","bump","screw","drill_high","sit_high",
  "walk_to_hammer","hammer_to_walk","short_high","walk_high","high_wave","hammer_light","tap","horizontal","paint_mid"};
static_assert(sizeof(scenes)/sizeof(*scenes)==COUNT,"scene ids");
struct Vec { float x,y,z; };
float norm(Vec a) {return sqrtf(a.x*a.x+a.y*a.y+a.z*a.z);}
Vec sub(Vec a,Vec b) {return {a.x-b.x,a.y-b.y,a.z-b.z};}

// Read only. Four 1 s blocks with consistent acceleration directions relative
// to calibrated standing, plus count distinct high-frequency, short jolts.
struct Evidence {
  float minAngle=180, regularity=0;
  int shocks=0;
  Evidence(const Vec* a) {
    for (int block=0;block<4;block++) {
      Vec mu={};
      for(int i=block*25; i<(block+1)*25;i++) {
        mu.x+=a[i].x/25; mu.y+=a[i].y/25; mu.z+=a[i].z/25;
      }
      const float len=norm(mu);
      float angle=(len<.76f || len>1.25f)?0:acosf(fmaxf(-1,fminf(1,mu.y/len)))/RAD;
      minAngle=fminf(minAngle,angle);
    }
    float sum=0,sq=0;
    int last=-100;
    for(int i=1;i<99;++i) {
      Vec d=sub(sub(a[i],a[i-1]),sub(a[i+1],a[i]));
      if (norm(d)<.52f || i-last<6) continue;
      if (last>=0) {int delta=i-last;sum+=delta;sq+=delta*delta;}
      last=i; ++shocks;
    }
    regularity=shocks<3?1:sqrtf(fmaxf(0,(shocks-1)*sq/(sum*sum)-1));
  }
};

struct Trial {
  // Independent mounting error and wearer-specific sitting / lying references.
  float sit=randf(26,49), lie=randf(78,104), drift=randf(-8,8), roll=randf(-PI,PI);
  float noise=randf(.004,.028), bias=randf(-.018,.018), lever=randf(.105,.215)/9.81f;
  float phase=randf(0,2*PI), side=randf(-.17,.17), cadence=randf(1.45,2.18);
  float swing=randf(.13,.47), bounce=randf(.055,.148), reach=randf(128,168);
  float workRate=randf(1.65,2.55), hitAmp=randf(.32,1.45), toolArc=randf(.11,.37);
  float effort=randf(.65,1.2), variability=randf(.02,.24), restErr=randf(-12,12);
  float softPeak=randf(1.60,2.35), hardPeak=randf(2.7,5.5), dip=randf(.32,.56);
  float base=randf(28,67), jitter=0, hit=0;
  WorkTaskDetector work;
  UpperArmDetector arm;
  PoseTracker pose;
  Motion motion;
  FallFlow fall;
  Vec samples[100]={};
  Trial() {
    CalData ref; ref.has=7;
    for (int i=0;i<3;i++) {
      float angle=(i==0?0:i==1?sit:lie)*RAD;
      ref.vec[i][0]=sinf(angle)*cosf(roll);
      ref.vec[i][1]=cosf(angle);
      ref.vec[i][2]=sinf(angle)*sinf(roll);
    }
    pose.setRefs(ref); work.setStandRef(ref.vec[0]);
  }
  Vec generate(int scene,int j) {
    int k=scene;
    const bool seated=scene==HAM_SEAT || scene==TYPE || scene==SITTING_HIGH;
    // 6 s lead-in and 4 s quiet recovery. Two scenes have an active lead-in.
    if(j<0 || j>=250) k=seated?SIT:STAND;
    if(scene==HAM_AFTER_WALK) k=j<0?WALK:j<250?HAM:STAND;
    if(scene==WALK_AFTER_HAM) k=j<0?HAM:j<250?WALK:STAND;
    float time=j/25.f;
    jitter=.84f*jitter+randf(-.065,.065);
    float rate=1+variability*sinf(2.15f*time)+jitter*.55f;
    float g=1, theta=0, tangent=0, centr=0, cross=0;
    if (k<=LIE) theta=((k==STAND?0:k==SIT?sit:lie)+restErr)*RAD + .008f*sinf(4*time);
    else if((k>=WALK && k<=CART) || k==WALK_HIGH) {
      bool fixed=k>=LOAD;
      float omega=PI*(cadence+(k==FAST?.55f:0))*(k==UNEVEN?rate+.19f*sinf(4*time):1+.23f*(rate-1));
      phase+=omega/25;
      float amp=fixed?.042f:swing;
      float angle=amp*sinf(phase);
      theta=(k==WALK_HIGH?reach*RAD:fixed?base*RAD:side)+angle;
      g+=bounce*sinf(2*phase)+(fmodf(phase,PI)<omega/25?randf(.015,.095):0);
      tangent=-lever*omega*omega*angle;
      centr=lever*powf(omega*amp*cosf(phase),2);
      cross=.04f*cosf(phase);
    } else if(k==TRIP || k==DROP || k==BUMP) {
      if(k!=BUMP) {
        theta=(lie+restErr)*RAD*fminf(1,j/8.f);
        if(j<4) g=k==TRIP?.14f:dip;
      }
      if(j==6) g=k==DROP?softPeak:hardPeak;
    } else {
      float hz=workRate, mean=base*RAD, amp=toolArc;
      bool strike=(k>=HAM_SLOW && k<=CHISEL) || k==LIGHT_HAM || k==TAP;
      if(k==HAM_SLOW) hz*=.57f;
      if(k==HAM_FAST) hz*=1.39f;
      if(k==HAM_SEAT) mean=sit*RAD+.09f;
      if(k==HAM_OTHER) {amp*=.15f; mean=.19f;}
      if(k==LIGHT_HAM) {amp*=.5f;mean=.88f;}
      if(k==TAP) {amp*=.18f;mean=sit*RAD;hz*=1.25f;}
      if(k==HORIZONTAL) {mean=(94+restErr)*RAD; amp=.017f;hz=.38f;}
      if(k==SHORT_HIGH) {mean=(j>=35 && j<98?reach*RAD:.2f);amp=.02f;hz=.65f;}
      if(k==HIGH_WAVE) {mean=reach*RAD;amp=.48f;hz*=.47f;}
      if(k==PAINT_MID) {mean=(107+restErr)*RAD;amp=.31f;hz*=.33f;}
      if(k==CHISEL) {amp*=.52f;mean=.64f;}
      if(k==SAW || k==SAND) {amp*=.82f;hz*=k==SAW?.72f:1.15f;}
      if(k==ROLL || k==OVERHEAD) {mean=(k==ROLL?86:reach)*RAD;hz*=.34f;amp=.41f*effort;}
      if(k==HIGH_HOLD || k==SITTING_HIGH || k==DRILL) {
        mean=reach*RAD; amp=k==DRILL?.045f:.013f;hz=.65f;
        if(k==DRILL) cross=.08f*sinf(time*54);
      }
      if(k==REACH) {mean=.25f+2.38f*powf(fmaxf(0,sinf(time*2.1f)),4);amp=.02f;}
      if(k==LIFT || k==DIG) {mean=k==LIFT?.87f:1.17f;hz*=.25f;amp=.78f*effort;}
      if(k==WAVE) {mean=1.7f;hz*=.58f;amp=.48f;}
      if(k==TYPE || k==SCREW) {mean=k==TYPE?sit*RAD:base*RAD;amp=k==TYPE?.018f:.08f;}
      if(k==CLAP) {mean=.93f;amp=.19f;}
      const float omega=2*PI*hz*rate;
      phase+=omega/25;
      bool pause=k==HAM_STOP && (j/45)%2==1;
      if(pause) amp=0;
      float angle=amp*sinf(phase);
      theta=mean+angle;
      // Shoulder rotation, vertical bounce, tangential and radial acceleration.
      tangent=-lever*omega*omega*angle;
      centr=lever*powf(omega*amp*cosf(phase),2);
      g+=effort*amp*.18f*sinf(phase+.43f);
      if(fmodf(phase,2*PI)<omega/25 && !pause) {
        float strength=strike?(k==HAM_OTHER?.16f:k==LIGHT_HAM?.38f:k==TAP?.25f:1.f):k==CLAP?.62f:k==DIG?.42f:0;
        hit=hitAmp*strength*randf(.55,1.3);
      }
      g+=hit*.63f; tangent+=hit*.61f; cross+=hit*.45f; hit*=-.17f;
    }
    theta+=drift*RAD;
    float x=sinf(theta)*g+tangent, y=cosf(theta)*g+centr;
    return {x*cosf(roll)-cross*sinf(roll)+randf(-noise,noise),y+bias+randf(-noise,noise),
            x*sinf(roll)+cross*cosf(roll)+randf(-noise,noise)};
  }
  void simulate(int scene,int id,FILE* out) {
    for(int j=-150;j<350;j++) {
      Vec a=generate(scene,j);
      int n=j+151;
      samples[(n-1)%100]=a;
      unsigned t=n*40;
      hal::ImuSample s={a.x,a.y,a.z,0,0,0};
      motion.push(s,t); fall.pushSample(t,a.x,a.y,a.z,motion.takeFall(),false);fall.tick(t,false);
      pose.push(a.x,a.y,a.z,t); if(n%25==0) pose.update(t);
      arm.push(a.x,a.y,a.z,t);work.push(a.x,a.y,a.z);
      if(j<0 || n%50) continue;
      Vec ordered[100];
      for (int i=0;i<100;i++) ordered[i]=samples[(n+i)%100];
      Evidence e(ordered);
      const auto& f=work.features();
      const char* state=fall.impactOnly()?"impact":fall.possible(t)?"possible_fall":arm.label(pose,t);
      const char* w=workTaskName(work.task());
      fprintf(out,"%s,%d,%d,%s,%s,%s,%s,%.2f,%d,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f\n",
        scenes[scene],id,(j+1)/25,state,fallStateName(fall.state()),poseName(pose.pose()),w?w:"-",
        e.minAngle,e.shocks,e.regularity,f.gait,f.jerk,f.armAc,f.armHz,f.dynRms,f.swingDeg);
    }
  }
};
int main(int argc,char** argv) {
  if(argc!=4) return 1;
  FILE* out=fopen(argv[3],"w");
  if(!out) return 2;
  fprintf(out,"scene,id,t,arm_motion,fall_st,pose,work_task,elevation,hits,cv,gait,jerk,armAc,armHz,dyn,swing\n");
  for(int s=0;s<COUNT;s++) for(int i=0;i<atoi(argv[2]);i++) {
    // Negative controls: phone, load and cart use matched movements and seeds.
    const int group=(s==PHONE || s==CART)?LOAD:s;
    rng=uint32_t(atoi(argv[1]))+104729u*group+2654435761u*i;
    Trial r;
    // More mount drift, noise and timing variation for the unseen test set.
    if (atoi(argv[1])!=9221) {
      r.drift=randf(-13,13);
      r.noise=randf(.004f,.035f);
      r.variability=randf(.03f,.30f);
      r.workRate*=randf(.89f,1.11f);
    }
    r.simulate(s,i,out);
  }
  return fclose(out)!=0;
}
