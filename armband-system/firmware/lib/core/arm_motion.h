// Display estimate only. Uses the upper-arm LIS3DH at 25 Hz. Never raises or
// clears an alarm. Body posture is only inferred near the wearer's references.
#pragma once
#include "calib.h"
#include <math.h>

namespace core {
class UpperArmDetector {
  static constexpr int N = 75, HOP = 12;
  struct Sample { float x, y, z, m; };
  Sample ring_[N];
  int head_, count_, hop_, votes_;
  unsigned gaitHistory_;
  uint32_t last_;
  enum State { Unknown, Quiet, Gait, Other } current_, candidate_;

  const Sample& at(int i) const { return ring_[(head_ + i) % N]; }
  // Normalized autocorrelation of acceleration magnitude or the 3D residual.
  float corr(int lag, const Sample& mu, bool vector) const {
    float ab = 0, aa = 0, bb = 0;
    for (int i = lag; i < N; ++i) {
      const Sample &a = at(i), &b = at(i-lag);
      auto add = [&](float u, float v) { ab += u*v; aa += u*u; bb += v*v; };
      if (vector) {
        add(a.x-mu.x,b.x-mu.x); add(a.y-mu.y,b.y-mu.y); add(a.z-mu.z,b.z-mu.z);
      } else add(a.m-mu.m,b.m-mu.m);
    }
    return ab / sqrtf(aa*bb + 1e-12f);
  }
  bool variableStride(const Sample& mu) const {
    const float gg=mu.x*mu.x+mu.y*mu.y+mu.z*mu.z;
    if (gg<.40f) return false;
    float vx=0, vy=0, vz=0, max2=0;
    for (int i=0; i<N; ++i) {
      const Sample& a=at(i);
      float k=(a.x*mu.x+a.y*mu.y+a.z*mu.z)/gg;
      float x=a.x-k*mu.x, y=a.y-k*mu.y, z=a.z-k*mu.z;
      float n=x*x+y*y+z*z;
      if (n>max2) { vx=x; vy=y; vz=z; max2=n; }
    }

    const float width=.28f*max2;
    bool consistent=true;
    int swings=0, steps=0, lastStep=-1, lastArm=-1;
    bool arm=false, bounce=false;
    for (int i=1; i<N-1; ++i) {
      const Sample& a=at(i);
      float side=a.x*vx+a.y*vy+a.z*vz;
      float up=(at(i-1).m+a.m+at(i+1).m)/3-mu.m;
      if (side < -width) arm=true;
      if (side > width && arm) {
        if (lastArm>=0 && (i-lastArm<15 || i-lastArm>48)) consistent=false;
        arm=false; ++swings; lastArm=i;
      }
      if (up < -.024f) bounce=true;
      if (up > .024f && bounce) {
        if (lastStep>=0 && (i-lastStep<7 || i-lastStep>25)) return false;
        bounce=false; ++steps; lastStep=i;
      }
    }
    if (steps>=4 && steps<=8 && max2<.0256f) return true;
    return consistent && swings>=2 && steps>=4 && steps>=2*swings-1 && steps<=2*swings+1;
  }
  State classify() const {
    Sample mu = {};
    float peak = 0;
    for (int i=0; i<N; ++i) {
      const Sample& a = at(i);
      mu.x += a.x/N; mu.y += a.y/N; mu.z += a.z/N; mu.m += a.m/N;
      peak = fmaxf(peak, a.m);
    }
    if (mu.m < .78f || mu.m > 1.35f) return Unknown;
    float power = 0, dyn = 0, low = 10, high = 0;
    for (int i=0; i<N; ++i) {
      const Sample& a = at(i);
      float x=a.x-mu.x, y=a.y-mu.y, z=a.z-mu.z;
      dyn += x*x+y*y+z*z;
      power += (a.m-mu.m)*(a.m-mu.m);
      if (i%25==24) {
        low = fminf(low,power); high = fmaxf(high,power); power=0;
      }
    }
    const float rms = sqrtf(dyn/N);
    if (rms < .047f && high < 25*.022f*.022f) return Quiet;
    // Require bounce in every second. Suppress isolated impacts and transitions.
    if (peak > 2.35f || low < 25*.018f*.018f || low < .12f*high) return Other;
    float best=-1;
    int step=0;
    for (int lag=8; lag<=22; ++lag) {
      const float r=corr(lag,mu,false);
      if (r > best) { best=r; step=lag; }
    }
    // Variable pace can smear the lag peak. Count hysteretic crossings of
    // vertical bounce and transverse swing along its strongest horizontal axis.
    // Walking has about two bounces per swing, a tool strike usually has one.
    if (low > 25*.023f*.023f && rms < .64f && variableStride(mu)) return Gait;
    if (best < .50f) {
      // A change in pace can wash out the fixed-lag peak.
      if (best>.23f && low>25*.033f*.033f && rms<.34f &&
          corr(step,mu,true)<.30f && corr(2*step,mu,true)>.15f) return Gait;
      return Other;
    }
    // The arm reverses every step and repeats every two. When carrying,
    // little arm swing is visible, require stronger vertical periodicity.
    const float one=corr(step,mu,true), two=corr(2*step,mu,true);
    if (two > .32f && two-one > .26f) return Gait;
    const float along = sqrtf(high/25);
    if (best > .67f && along > .033f && rms < along*1.55f && rms < .21f && two > .34f) return Gait;
    return Other;
  }
 public:
  UpperArmDetector() { reset(); }
  void reset() {
    gaitHistory_=0; head_=count_=hop_=votes_=0; last_=0; current_=candidate_=Unknown;
  }
  void push(float x,float y,float z,uint32_t now) {
    if (count_ && now-last_ > 3*IMU_PERIOD_MS) reset();
    if (!isfinite(x) || !isfinite(y) || !isfinite(z)) { reset(); return; }
    last_=now;
    ring_[head_]={x,y,z,sqrtf(x*x+y*y+z*z)};
    head_=(head_+1)%N;
    if (count_<N) { if (++count_<N) return; }
    else if (++hop_ < HOP) return;
    hop_=0;
    State next=classify();
    // Tolerate a single weak window during variable pace, never bridge
    // an invalid measurement or a quiet window with walking votes.
    gaitHistory_=(next==Quiet || next==Unknown) ? 0u :
        ((gaitHistory_<<1) | unsigned(next==Gait)) & 7u;
    if (candidate_!=next) { candidate_=next; votes_=0; }
    if (votes_<2) ++votes_;
    // Two overlapping windows to enter a stable pose or walk. Do not keep
    // walking through a transition just because the last window was walking.
    if (gaitHistory_==3 || gaitHistory_>=5) { current_=Gait; return; }
    current_=(votes_>=2 || next==Other) ? next : Unknown;
  }
  const char* label(const PoseTracker& pose, uint32_t now) const {
    if (!count_ || now-last_ > 3*IMU_PERIOD_MS || current_==Unknown) return "unknown";
    if (current_==Gait) return "walking";
    if (current_==Other) return "moving";
    // Require a distinct reference. Ambiguous quiet arms still tell us stillness.
    const float a=pose.angleDeg(0), b=pose.angleDeg(1), c=pose.angleDeg(2);
    if (pose.pose()==Pose::Lie && c<=24 && a>=55 && (!isfinite(b) || b>=c+8)) return "lie";
    if (pose.pose()==Pose::Sit && b<=21 && a>=14 && a>=b+4 && (!isfinite(c) || c>=b+7)) return "sit";
    return "still";
  }
};
}  // namespace core
