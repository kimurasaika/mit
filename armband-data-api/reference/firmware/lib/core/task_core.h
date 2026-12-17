// Copied unchanged from the teammate package SafeFlow-models-merge/lib/core/task_core.h (16 Dec 2026).
// Wired in through safeflow_monitor.h; read that file for what is used on the upper arm and why.
// SafeFlow task detection: what the worker is doing, from the accelerometer.
// Every 2 s it looks at the last 4 s (100 samples at 25 Hz) and a decision
// tree (task_model.h, trained by train_task.py) picks one of:
//   walking, fast, bending, still
// Leave-one-subject-out, 17 people, 6,236 windows: 90.3 % balanced accuracy.
#pragma once

#include <math.h>
#include <stdint.h>
#include "task_model.h"

namespace safeflow {

enum Task : int8_t { TaskUnknown = -1, TaskWalking = 0, TaskFast = 1, TaskBending = 2, TaskStill = 3 };

inline const char* taskName(int t) {
  switch (t) {
    case TaskWalking: return "walking";
    case TaskFast: return "fast";
    case TaskBending: return "bending";
    case TaskStill: return "still";
    default: return nullptr;  // JSON null
  }
}

class TaskDetector {
 public:
  static const int FS = 25, WIN = 100, HOP = 50;

  TaskDetector() { reset(); }
  void reset() { n_ = 0; task_ = TaskUnknown; }

  // One sample in g. Returns true when a new task decision was made.
  bool push(float ax, float ay, float az) {
    const int i = n_ % WIN;
    a_[i][0] = ax; a_[i][1] = ay; a_[i][2] = az;
    n_++;
    if (n_ < (uint32_t)WIN || (n_ - WIN) % HOP != 0) return false;
    float f[TASK_N_FEATURES];
    features(f);
    task_ = (int8_t)taskPredict(f);
    return true;
  }

  int task() const { return task_; }

  // Same arithmetic as window_features() in train_task.py (oldest sample first).
  void features(float* f) const {
    float m[WIN];
    double s = 0, s2 = 0, jerk = 0;
    float mx = -1e9f, mn = 1e9f;
    for (int j = 0; j < WIN; j++) {
      const float* v = at(j);
      m[j] = sqrtf(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
      s += m[j]; s2 += (double)m[j] * m[j];
      mx = fmaxf(mx, m[j]); mn = fminf(mn, m[j]);
      if (j) jerk += fabsf(m[j] - m[j - 1]);
    }
    const double mean = s / WIN;
    const double var = s2 / WIN - mean * mean;
    double den = 1e-9;
    for (int j = 0; j < WIN; j++) den += (m[j] - mean) * (m[j] - mean);
    double peak = -1e9;
    for (int L = 8; L <= 30; L++) {
      double c = 0;
      for (int j = 0; j + L < WIN; j++) c += (m[j] - mean) * (m[j + L] - mean);
      if (c / den > peak) peak = c / den;
    }
    float st[3] = {0, 0, 0}, en[3] = {0, 0, 0};
    for (int j = 0; j < FS; j++)
      for (int c = 0; c < 3; c++) { st[c] += at(j)[c] / FS; en[c] += at(WIN - FS + j)[c] / FS; }
    const float dot = st[0] * en[0] + st[1] * en[1] + st[2] * en[2];
    const float ns = sqrtf(st[0] * st[0] + st[1] * st[1] + st[2] * st[2]);
    const float ne = sqrtf(en[0] * en[0] + en[1] * en[1] + en[2] * en[2]);
    float c = dot / (ns * ne + 1e-9f);
    c = fmaxf(-1.0f, fminf(1.0f, c));
    f[0] = (float)mean;
    f[1] = var > 0 ? (float)sqrt(var) : 0.0f;
    f[2] = mx - mn;
    f[3] = (float)(jerk / (WIN - 1));
    f[4] = (float)peak;
    f[5] = acosf(c) * 57.2957795f;
  }

 private:
  const float* at(int j) const { return a_[(n_ - WIN + j) % WIN]; }
  float a_[WIN][3];
  uint32_t n_;
  int8_t task_;
};

}  // namespace safeflow
