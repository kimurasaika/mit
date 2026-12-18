// Portable deterministic stress test of the actual firmware. These are synthetic
// signals, not measured accuracy. Use separate development and holdout seeds.
#include "arm_motion.h"
#include "motion.h"
#include "fall_flow.h"
#include "safeflow_monitor.h"
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cassert>
#include <algorithm>
using namespace core;
static unsigned seed;
static float rnd(float a,float b) {
  seed=1664525u*seed+1013904223u;
  return a+(b-a)*float(seed>>8)/16777216.f;
}
static const float rad=.017453293f;
struct Rig {
  UpperArmDetector a;
  SafeflowMonitor old;
  Motion m;
  PoseTracker pose;
  FallFlow flow;
  unsigned t=0;
  float mount,roll,noise;
  Rig(float sit, float lie) {
    mount=rnd(-3,3); roll=rnd(-180,180)*rad; noise=rnd(.002f,.016f);
    CalData d; d.has=7;
    for(int i=0;i<3;++i) {
      float u=(i==0?0:i==1?sit:lie)*rad;
      d.vec[i][0]=sinf(u)*cosf(roll);d.vec[i][1]=cosf(u);d.vec[i][2]=sinf(u)*sinf(roll);
    }
    pose.setRefs(d);
  }
  void feed(float theta,float g,float tang=0,float centr=0) {
    t+=40;
    theta+=mount*rad;
    float x=sinf(theta)*g+tang;
    hal::ImuSample s={x*cosf(roll)+rnd(-noise,noise),cosf(theta)*g+centr+rnd(-noise,noise),
                     x*sinf(roll)+rnd(-noise,noise),0,0,0};
    m.push(s,t);
    flow.pushSample(t,s.ax,s.ay,s.az,m.takeFall(),false);
    flow.tick(t,false);
    pose.push(s.ax,s.ay,s.az,t);
    a.push(s.ax,s.ay,s.az,t);
    old.pushImu(s.ax,s.ay,s.az,m.gRef());
    if (t%1000==0) pose.update(t);
  }
  const char* label(bool before) {
    if (!before && flow.impactOnly()) return "impact";
    if (flow.active()) return "fall";
    if (!before && flow.possible(t)) return "possible";
    if (!before) return a.label(pose,t);
    if (pose.pose()==Pose::Sit || pose.pose()==Pose::Lie) return poseName(pose.pose());
    const char* task=old.taskName();
    return (task && strcmp(task,"still")!=0) || m.level()==ActLevel::Moderate || m.level()==ActLevel::Heavy ? "walking":"still";
  }
};
int main(int argc,char**argv) {
  seed=argc>1?unsigned(atoi(argv[1])):23;
  const bool stress=argc>2;
  const bool latency=argc>4 && !strcmp(argv[4],"latency");
  FILE* fixture=argc>3?fopen(argv[3],"w"):nullptr;
  if (argc>3) assert(fixture);
  if (fixture) fprintf(fixture, "[");
  const char* names[]={"quiet","sitting","lying","slow","typical","brisk","carrying","wave","hammer","reach","chair","fall","soft_fall","arm_horizontal","bump","jump","quick_lie","wrist_task","irregular"};
  const char* want[]={"still","sit","lie","walking","walking","walking","walking","no_walk","no_walk","no_walk","sit","fall","fall","no_lie","still","still","lie","moving","walking"};
  for (int k=0;k<19;k++) {
    int ok=0,base=0,falseFall=0,counts[8]={};
    int onset[100]={}, found=0;
    const char* labels[]={"still","sit","lie","walking","fall","moving","possible","impact"};
    for (int run=0;run<100;run++) {
      float sit=rnd(24,48), lie=rnd(78,101), err=rnd(-11,11);
      Rig r(sit,lie);
      if (stress) { r.noise=rnd(.004f,.028f); err=rnd(-15,15); }
      if (fixture && !run) fprintf(fixture,"%s[\"%s\",[",k?",":"",names[k]);
      float hz=k==3?rnd(1.18,1.60):k==5?rnd(2.10,2.65):rnd(1.55,2.15);
      float amp=k==6?rnd(.005f,.05f):rnd(.14f,.48f);
      float bounce=k==3?rnd(.034f,.083f):rnd(.063f,.155f);
      float L=rnd(.11f,.22f)/9.81f, phase=rnd(0,6.28f), turn=rnd(-.16,.16);
      float strike=rnd(1.78f,2.85f), swing=rnd(.6f,1.5f), peak=rnd(2.7f,6.5f);
      float dip=rnd(.34f,.56f), soft=rnd(1.65f,2.32f);
      int stableFrom=0;
      for (int j=-125;j<250;++j) {
        float t=j/25.f, th=0,g=1,tang=0,centr=0;
        if (j>=0) {
          if(k==0) th=err*rad;
          if(k==1 || k==10) th=(sit+err)*rad;
          if(k==2) th=(lie+err)*rad;
          if((k>=3 && k<=6) || k==18) {
            float w=3.141593f*hz*(1+.047f*sinf(t*1.9f));
            if(k==18) w*=1+.23f*sinf(t*3.5f);
            phase+=w/25;
            float u=amp*sinf(phase);
            th=(k==6?sit*rad:turn)+u;
            g+=bounce*sinf(2*phase)+rnd(-.012f,.012f);
            if(fmodf(phase,3.141593f)<w/25) g+=rnd(.02,.09);
            tang=-L*w*w*u;
            centr=L*powf(w*amp*cosf(phase),2);
          }
          if(k==7) {th=.73f+.55f*sinf(swing*t*6.283f);g+=.038f*sinf(swing*t*6.283f);}
          if(k==8) {th=.9f+.29f*sinf(strike*t*6.283f);g+=.16f*sinf(strike*t*6.283f);}
          if(k==9) th=(.8f+.8f*sinf(t*3.f));
          if(k==10 && j<12) {th*=j/12.f;g=j<6?.69f:1.58f;}
          if(k==11 || k==12) {
            th=(lie+err)*rad*fminf(1,j/7.f);
            if(j<4) g=k==11?.12f:dip;
            if(j==5) g=k==11?peak:soft;
          }
          if(k==13) th=90*rad;
          if(k==14 && j==6) g=peak;
          if(k==15) { if(j<4) g=.21f; if(j==5) g=peak; }
          if(k==16) {th=(lie+err)*rad*fminf(1,j/16.f); if (j==16) g=1.55f;}
          if(k==17) {th=.27f+.22f*sinf(strike*t*6.283f); g+=.08f*sinf(strike*t*6.283f);}
        }
        r.feed(th,g,tang,centr);
        if (latency && j>=0 && (k==1 || k==2 || (k>=3 && k<=6) || k==10 || k==18)) {
          // Start of the last uninterrupted run of correct labels. No radio or rendering.
          if (strcmp(r.label(false),want[k])) stableFrom=0;
          else if (!stableFrom) stableFrom=(j+1)*40;
        }
        if(fixture && !run && j>=0 && (j+1)%50==0) {
          const char* post=poseName(r.pose.pose());
          const char* motion=r.flow.impactOnly()?"impact":r.flow.possible(r.t)?"possible_fall":r.a.label(r.pose,r.t);
          fprintf(fixture,"%s[\"%s\",\"%s\",\"%s\"]",j<50?"":",",motion,post?post:"unknown",fallStateName(r.flow.state()));
        }
      }
      if (stableFrom) onset[found++]=stableFrom;
      if (fixture && !run) fprintf(fixture,"]]");
      auto hit=[&](const char* got) {
        if(k>=7 && k<=9) return !strcmp(got,"moving");
        if(k==14 || k==15) return !strcmp(got,"impact");
        return k==13 ? strcmp(got,"lie")==0 ? false : true : !strcmp(got,want[k]);
      };
      const char* out=r.label(false);
      base+=hit(r.label(true));ok+=hit(out);
      if(k!=11 && k!=12 && (r.flow.active() || r.flow.possible(r.t)))++falseFall;
      for(int h=0;h<8;h++) counts[h]+=!strcmp(out,labels[h]);
    }
    if (latency && found) {
      std::sort(onset,onset+found);
      printf("stable_ms %s correct=%d/100 p50=%d p95=%d\n",names[k],found,onset[(found-1)/2],onset[(found-1)*95/100]);
    }
    printf("%-15s %3d -> %3d | %3d %3d %3d %3d %3d %3d %3d %3d | unexpected fall %d\n",names[k],base,ok,counts[0],counts[1],counts[2],counts[3],counts[4],counts[5],counts[6],counts[7],falseFall);
  }
  if (fixture) { fprintf(fixture,"]"); fclose(fixture); }
  Rig r(35,90);
  for(int i=0;i<126;i++) r.feed(0,1);
  assert(!strcmp(r.label(false),"still"));
  r.feed(0,.1f); r.feed(0,.1f); r.t+=1200; r.feed(0,3.f);
  assert(!strcmp(r.label(false),"unknown"));
  for(int i=0;i<150;i++) r.feed(0,1);
  assert(!r.flow.active());
  r.flow.trigger(r.t,FallSrc::Button); r.t+=1000; r.feed(0,1);
  assert(r.flow.active());
}
