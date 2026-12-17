// sim_main.cpp - PC simulator: the real lib/core apps on virtual sensors.
//
//   program.exe --role armband --dev arm-02 --scenario full_shift --speed 60
//               [--start 2026-12-16T08:00:00+07:00] [--duration-min 240] [--seed 1]
//               [--sensors ppg,skin,imu,amb,globe[,light]] [--hr-rest 68] [--age 32] [--truth]
//               (light = the Grove light sensor for the sun-exposure rule; opt-in)
//               [--person reference|random] [--cooling-effect 0.2] [--cooling-rest]
//               [--acc-offset X,Y,Z] [--acc-gain G] [--diastolic R,S] [--amb-bias C]
//               [--body jos3|simple] [--sex m|f] [--height 1.70] [--weight 65] [--fat 18]
//               [--wind 0.5] [--fan-speed 2.5] [--mist] [--robot-shade] [--clo 0.6]
//               [--cooling-window HH:MM-HH:MM] [--met-scale 1.0] [--met-shift 0]
//               [--site-env robot] [--env-period-s 10] [--hr-offset 0] [--profile-hr-rest N]
//               [--no-calib] [--cal-file PATH]
//   program.exe --role robot --dev robot-01 --scenario full_shift --speed 60
//
// stdout: JSON lines per docs/DATA-CONTRACT.md + "# ..." logs, flushed per line.
// stdin : JSON command lines, read without blocking (pipe or file; a console
//         stdin is ignored). EOF on stdin is not an error.
// --speed N: N simulated seconds per real second; 0 = as fast as possible.
// Exits with code 0 after --duration-min simulated minutes, or with code 3 as
// soon as stdout is broken (the reader closed the pipe or was killed).
// Model options (see lib/sim/sim_world.h and docs/SIMULATOR.md):
//   --body jos3|simple   body model: JOS-3 thermoregulation (default) or the old first-order model
//   --sex --age --height --weight --fat --hr-rest
//                        body profile (default male, 32 y, 1.70 m, 65 kg, 18 %, 68 bpm)
//   --wind V             air speed at the worker, m/s (JOS-3; default 0.5)
//   --fan-speed V        air speed at the worker while the robot cools, m/s (JOS-3; default 2.5)
//   --mist               the robot also mists the air at the worker (JOS-3)
//   --robot-shade        the robot also shades the worker (canopy; JOS-3). Default: fan only,
//                        as the robot being built (docs/WIRING.md section 5)
//   --met-scale F        true metabolic rate x F while working, 0.5..2.0 (JOS-3); the arm
//                        motion (IMU) is unchanged: tests a wrong act_lvl -> M mapping
//   --met-shift N        true ISO 8996 class = the work level's class + N while working,
//                        -2..2 (JOS-3): +1 = carrying / shovelling with little arm swing,
//                        -1 = arm-heavy light work
//   --site-env robot     armband: a virtual robot (same weather, seed, start) runs the real
//                        RobotApp beside the band and its telemetry is sent to the band as
//                        "env" commands every --env-period-s (default 10 s), as hub.py does.
//                        Use with --sensors ppg,skin,imu,amb (an armband without a globe,
//                        hub.py --arm-no-globe).
//   --clo C              clothing insulation, clo (JOS-3; default 0.6 workwear)
//   --person random      one virtual person per --seed (simple: hr_rest, HR-core slope, work,
//                        core gains; jos3: sex, age, height, BMI, fat, hr_rest)
//   --cooling-effect C   simple body only: steady-state core drop while cooled, C (default 0.2)
//   --cooling-rest       the worker also rests in the shade while cooled
//   --cooling-window HH:MM-HH:MM
//                        scripted "cooling" on/off at these local times (as if the hub sent the
//                        commands; for validation runs without a hub)
//   --acc-offset X,Y,Z   accelerometer zero-g offset (g); --acc-gain G: accelerometer gain
//   --diastolic R,S      diastolic wave R x systolic, S s after it (default 0.32 at ~0.24 s)
//   --amb-bias C         extra armband SHT31 error in the sun (radiation / hot skin), C
//   --hr-offset F        the body's HR + F x hr_rest at all times (-0.5..0.5): a personal HR offset
//                        (fitness, drugs) that the band must learn; robustness check of its HR model
//   --profile-hr-rest N  hr_rest sent to the band in "profile" (35-110 bpm), instead of the body's
//                        own: a wrong or default (70) profile; robustness check
//   --no-calib           armband: start without a posture calibration (pose null until
//                        calib stand / sit / lie commands arrive on stdin). Default: the
//                        simulated worker was calibrated at the start of the shift (the
//                        simulated arm's stand / sit / lie directions), so pose / tilt show
//   --cal-file PATH      armband: keep the calibration in PATH (survives a restart); without
//                        it the calibration lives in RAM
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifdef _WIN32
#include <fcntl.h>
#include <io.h>
#include <windows.h>
#else
#include <sys/select.h>
#include <time.h>
#include <unistd.h>
#endif

#include <ArduinoJson.h>

#include "armband_app.h"
#include "config.h"
#include "robot_app.h"
#include "sim_world.h"

namespace {

// --site-env robot: keeps the virtual robot's last telemetry line (not printed).
class CaptureTelemetry : public hal::IOutput {
 public:
  void publish(const char* type, const char* json) override {
    if (strcmp(type, "telemetry") != 0) return;
    strncpy(last_, json, sizeof(last_) - 1);
    last_[sizeof(last_) - 1] = 0;
    have_ = true;
  }
  void log(const char* text) override { (void)text; }
  bool have() const { return have_; }
  const char* last() const { return last_; }

 private:
  char last_[1024] = {0};
  bool have_ = false;
};

// The hub's site env from a robot telemetry line (hub.py _maybe_env + send_env):
// {"v":1,"type":"cmd","cmd":"env","src":<dev>,"ts":<ts>,"amb","rh","globe","wbgt","hi"}.
bool envCmdFromRobot(const char* telemetry, char* out, size_t n) {
  JsonDocument d;
  if (deserializeJson(d, telemetry)) return false;
  char num[5][16];
  const char* keys[5] = {"amb", "rh", "globe", "wbgt", "hi"};
  for (int i = 0; i < 5; ++i) {
    JsonVariantConst v = d[keys[i]];
    if (v.is<float>())
      snprintf(num[i], sizeof(num[i]), "%.2f", (double)v.as<float>());
    else
      snprintf(num[i], sizeof(num[i]), "null");
  }
  JsonVariantConst tsv = d["ts"];
  const uint64_t ts = tsv.is<uint64_t>() ? tsv.as<uint64_t>() : (uint64_t)tsv.as<double>();
  const int len = snprintf(out, n,
                           "{\"v\":1,\"type\":\"cmd\",\"cmd\":\"env\",\"src\":\"%s\",\"ts\":%.0f,\"amb\":%s,"
                           "\"rh\":%s,\"globe\":%s,\"wbgt\":%s,\"hi\":%s}",
                           d["dev"].as<const char*>() ? d["dev"].as<const char*>() : "robot-01",
                           (double)ts, num[0], num[1], num[2], num[3], num[4]);
  return len > 0 && (size_t)len < n;
}

// The simulated band's calibration store (hal::IStore): one file for key "cal"
// (--cal-file), else RAM (core::RamStore).
class FileStore : public hal::IStore {
 public:
  explicit FileStore(const char* path) : path_(path) {}
  size_t load(const char* key, void* buf, size_t max) override {
    if (strcmp(key, "cal") != 0) return 0;
    FILE* f = fopen(path_, "rb");
    if (!f) return 0;
    const size_t n = fread(buf, 1, max, f);
    const bool more = fgetc(f) != EOF;
    fclose(f);
    return more ? 0 : n;
  }
  bool save(const char* key, const void* buf, size_t len) override {
    if (strcmp(key, "cal") != 0) return false;
    FILE* f = fopen(path_, "wb");
    if (!f) return false;
    const bool ok = fwrite(buf, 1, len, f) == len;
    return fclose(f) == 0 && ok;
  }
  bool erase(const char* key) override {
    if (strcmp(key, "cal") == 0) remove(path_);
    return true;
  }

 private:
  const char* path_;
};

// ---------------------------------------------------------------- stdin ------
class StdinLines {
 public:
  StdinLines() : len_(0), dead_(false) {
#ifdef _WIN32
    h_ = GetStdHandle(STD_INPUT_HANDLE);
    type_ = (h_ == NULL || h_ == INVALID_HANDLE_VALUE) ? FILE_TYPE_UNKNOWN : GetFileType(h_);
    if (type_ != FILE_TYPE_PIPE && type_ != FILE_TYPE_DISK) dead_ = true;  // console: ignore
#endif
  }

  // Calls fn(line) for every complete line available now. Never blocks.
  template <typename F>
  void poll(F fn) {
    if (dead_) return;
    char tmp[512];
    for (int iter = 0; iter < 16; ++iter) {
      long got = readSome(tmp, sizeof(tmp));
      if (got <= 0) break;
      for (long i = 0; i < got; ++i) {
        const char c = tmp[i];
        if (c == '\n' || c == '\r') {
          if (len_ > 0) {
            buf_[len_] = 0;
            fn(buf_);
            len_ = 0;
          }
        } else if (len_ < sizeof(buf_) - 1) {
          buf_[len_++] = c;
        }
      }
    }
  }

 private:
  long readSome(char* out, size_t n) {
#ifdef _WIN32
    DWORD avail = 0, rd = 0;
    if (type_ == FILE_TYPE_PIPE) {
      if (!PeekNamedPipe(h_, NULL, 0, NULL, &avail, NULL)) {
        dead_ = true;  // writer closed the pipe: EOF, not an error
        return 0;
      }
      if (avail == 0) return 0;
      if (avail > n) avail = (DWORD)n;
      if (!ReadFile(h_, out, avail, &rd, NULL)) {
        dead_ = true;
        return 0;
      }
      return (long)rd;
    }
    // regular file redirected to stdin: ReadFile never blocks
    if (!ReadFile(h_, out, (DWORD)n, &rd, NULL) || rd == 0) {
      dead_ = true;
      return 0;
    }
    return (long)rd;
#else
    fd_set fds;
    FD_ZERO(&fds);
    FD_SET(0, &fds);
    struct timeval tv = {0, 0};
    if (select(1, &fds, NULL, NULL, &tv) <= 0) return 0;
    const ssize_t r = read(0, out, n);
    if (r <= 0) {
      dead_ = true;
      return 0;
    }
    return (long)r;
#endif
  }

  char buf_[2048];
  size_t len_;
  bool dead_;
#ifdef _WIN32
  HANDLE h_;
  DWORD type_;
#endif
};

// ---------------------------------------------------------------- pacing -----
double wallMs() {
#ifdef _WIN32
  static LARGE_INTEGER f = {};
  if (f.QuadPart == 0) QueryPerformanceFrequency(&f);
  LARGE_INTEGER c;
  QueryPerformanceCounter(&c);
  return (double)c.QuadPart * 1000.0 / (double)f.QuadPart;
#else
  struct timespec ts;
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return ts.tv_sec * 1000.0 + ts.tv_nsec / 1e6;
#endif
}

void sleepMs(double ms) {
  if (ms <= 0) return;
#ifdef _WIN32
  Sleep((DWORD)ms);
#else
  usleep((useconds_t)(ms * 1000.0));
#endif
}

// ---------------------------------------------------------------- args -------
void usage() {
  fprintf(stderr,
          "usage: program --role armband|robot [--dev ID]\n"
          "               [--scenario full_shift|shade_light|rest|artifact|removed|loose_band]\n"
          "               [--speed N] [--start 2026-12-16T08:00:00+07:00] [--duration-min 240] [--seed 1]\n"
          "               [--sensors ppg,skin,imu,amb,globe[,light]] [--hr-rest 68] [--age 32] [--truth]\n"
          "               [--person reference|random] [--cooling-effect 0.2] [--cooling-rest]\n"
          "               [--acc-offset X,Y,Z] [--acc-gain G] [--diastolic R,S] [--amb-bias C]\n"
          "               [--body jos3|simple] [--sex m|f] [--height 1.70] [--weight 65] [--fat 18]\n"
          "               [--wind 0.5] [--fan-speed 2.5] [--mist] [--robot-shade] [--clo 0.6]\n"
          "               [--cooling-window HH:MM-HH:MM] [--met-scale 1.0] [--met-shift 0]\n"
          "               [--site-env robot] [--env-period-s 10] [--hr-offset 0] [--profile-hr-rest N]\n"
          "               [--no-calib] [--cal-file PATH]\n");
}

// Strict number parse: the whole string must be a finite number.
bool parseNum(const char* v, double& out) {
  if (!v || !*v) return false;
  char* end = nullptr;
  const double x = strtod(v, &end);
  if (end == v || *end != 0 || !(x == x) || x > 1e9 || x < -1e9) return false;
  out = x;
  return true;
}

bool hasToken(const char* list, const char* tok) {
  const size_t n = strlen(tok);
  const char* p = list;
  while (p && *p) {
    const char* e = strchr(p, ',');
    const size_t len = e ? (size_t)(e - p) : strlen(p);
    if (len == n && strncmp(p, tok, n) == 0) return true;
    p = e ? e + 1 : nullptr;
  }
  return false;
}

}  // namespace

int main(int argc, char** argv) {
#ifdef _WIN32
  _setmode(_fileno(stdout), _O_BINARY);  // lines end in "\n" exactly, like the contract says
#endif
  setvbuf(stdout, NULL, _IOFBF, 1 << 16);  // flushed after every line by SimOutput

  sim::SimOptions opt;
  const char* role = "armband";
  const char* dev = nullptr;
  const char* scenario = "full_shift";
  const char* start = "2026-12-16T08:00:00+07:00";
  const char* sensors = nullptr;
  double speed = 60.0;
  double durationMin = 240.0;
  bool coolingEffectSet = false;
  bool siteEnv = false;     // --site-env robot
  double envPeriodS = 10.0;  // --env-period-s (hub default)
  int coolFromMin = -1, coolToMin = -1;  // --cooling-window, local minutes
  bool coolPrev = false;
  bool noCalib = false;             // --no-calib
  const char* calFile = nullptr;    // --cal-file
  // range-checked body options: name, target, min, max
  struct NumOpt {
    const char* name;
    float* dst;
    double lo, hi;
  };
  const NumOpt numOpts[] = {
      {"--height", &opt.heightM, 1.2, 2.2},  {"--weight", &opt.weightKg, 30.0, 150.0},
      {"--fat", &opt.fatPct, 3.0, 60.0},     {"--wind", &opt.windMs, 0.1, 5.0},
      {"--fan-speed", &opt.fanMs, 0.1, 6.0}, {"--clo", &opt.clo, 0.0, 2.0},
      {"--met-scale", &opt.metScale, 0.5, 2.0},
      {"--hr-offset", &opt.hrOffset, -0.5, 0.5},
      {"--profile-hr-rest", &opt.profileHrRest, 35.0, 110.0},
  };

  for (int i = 1; i < argc; ++i) {
    const char* a = argv[i];
    const char* v = (i + 1 < argc) ? argv[i + 1] : nullptr;
    if (strcmp(a, "--truth") == 0) {
      opt.truth = true;
      continue;
    }
    if (strcmp(a, "--cooling-rest") == 0) {
      opt.coolingRest = true;
      continue;
    }
    if (strcmp(a, "--mist") == 0) {
      opt.mist = true;
      continue;
    }
    if (strcmp(a, "--robot-shade") == 0) {
      opt.robotShade = true;
      continue;
    }
    if (strcmp(a, "--no-calib") == 0) {
      noCalib = true;
      continue;
    }
    if (strcmp(a, "--help") == 0 || strcmp(a, "-h") == 0) {
      usage();
      return 0;
    }
    if (!v) {
      fprintf(stderr, "missing value for %s\n", a);
      usage();
      return 2;
    }
    if (strcmp(a, "--role") == 0) role = v;
    else if (strcmp(a, "--dev") == 0) dev = v;
    else if (strcmp(a, "--scenario") == 0) scenario = v;
    else if (strcmp(a, "--cal-file") == 0) calFile = v;
    else if (strcmp(a, "--speed") == 0) speed = atof(v);
    else if (strcmp(a, "--start") == 0) start = v;
    else if (strcmp(a, "--duration-min") == 0) durationMin = atof(v);
    else if (strcmp(a, "--seed") == 0) opt.seed = (uint32_t)strtoul(v, NULL, 10);
    else if (strcmp(a, "--sensors") == 0) sensors = v;
    else if (strcmp(a, "--hr-rest") == 0) opt.hrRest = (float)atof(v);
    else if (strcmp(a, "--age") == 0) opt.age = (float)atof(v);
    else if (strcmp(a, "--person") == 0) {
      if (strcmp(v, "random") == 0) opt.randomPerson = true;
      else if (strcmp(v, "reference") == 0) opt.randomPerson = false;
      else {
        fprintf(stderr, "bad --person %s (reference|random)\n", v);
        return 2;
      }
    }
    else if (strcmp(a, "--cooling-effect") == 0) {
      opt.coolingEffect = (float)atof(v);
      coolingEffectSet = true;
    }
    else if (strcmp(a, "--body") == 0) {
      if (strcmp(v, "jos3") == 0) opt.body = sim::BodyModel::Jos3;
      else if (strcmp(v, "simple") == 0) opt.body = sim::BodyModel::Simple;
      else {
        fprintf(stderr, "bad --body %s (jos3|simple)\n", v);
        return 2;
      }
    }
    else if (strcmp(a, "--sex") == 0) {
      if (strcmp(v, "m") == 0 || strcmp(v, "male") == 0) opt.female = false;
      else if (strcmp(v, "f") == 0 || strcmp(v, "female") == 0) opt.female = true;
      else {
        fprintf(stderr, "bad --sex %s (m|f)\n", v);
        return 2;
      }
    }
    else if (strcmp(a, "--acc-offset") == 0) {
      if (sscanf(v, "%f,%f,%f", &opt.accOffset[0], &opt.accOffset[1], &opt.accOffset[2]) != 3) {
        fprintf(stderr, "bad --acc-offset %s (want X,Y,Z in g)\n", v);
        return 2;
      }
    }
    else if (strcmp(a, "--acc-gain") == 0) opt.accGain = (float)atof(v);
    else if (strcmp(a, "--diastolic") == 0) {
      if (sscanf(v, "%f,%f", &opt.diaRatio, &opt.diaOffsetS) != 2) {
        fprintf(stderr, "bad --diastolic %s (want RATIO,DELAY_S)\n", v);
        return 2;
      }
    }
    else if (strcmp(a, "--amb-bias") == 0) opt.ambBiasSun = (float)atof(v);
    else if (strcmp(a, "--met-shift") == 0) {
      double x = 0;
      if (!parseNum(v, x) || x != (double)(int)x || x < -2 || x > 2) {
        fprintf(stderr, "bad --met-shift %s (want an integer -2..2)\n", v);
        return 2;
      }
      opt.metShift = (int)x;
    }
    else if (strcmp(a, "--site-env") == 0) {
      if (strcmp(v, "robot") == 0) siteEnv = true;
      else if (strcmp(v, "none") == 0) siteEnv = false;
      else {
        fprintf(stderr, "bad --site-env %s (robot|none)\n", v);
        return 2;
      }
    }
    else if (strcmp(a, "--env-period-s") == 0) {
      if (!parseNum(v, envPeriodS) || envPeriodS < 2 || envPeriodS > 600) {
        fprintf(stderr, "bad --env-period-s %s (want 2..600)\n", v);
        return 2;
      }
    }
    else if (strcmp(a, "--cooling-window") == 0) {
      int h1, m1, h2, m2;
      char tail = 0;
      if (sscanf(v, "%d:%d-%d:%d%c", &h1, &m1, &h2, &m2, &tail) != 4 || h1 < 0 || h1 > 23 || m1 < 0 || m1 > 59 ||
          h2 < 0 || h2 > 23 || m2 < 0 || m2 > 59 || h2 * 60 + m2 <= h1 * 60 + m1) {
        fprintf(stderr, "bad --cooling-window %s (want HH:MM-HH:MM)\n", v);
        return 2;
      }
      coolFromMin = h1 * 60 + m1;
      coolToMin = h2 * 60 + m2;
    }
    else {
      const NumOpt* no = nullptr;
      for (const NumOpt& n : numOpts)
        if (strcmp(a, n.name) == 0) no = &n;
      if (no) {
        double x = 0;
        if (!parseNum(v, x) || x < no->lo || x > no->hi) {
          fprintf(stderr, "bad %s %s (want %g..%g)\n", a, v, no->lo, no->hi);
          return 2;
        }
        *no->dst = (float)x;
        ++i;
        continue;
      }
      fprintf(stderr, "unknown option %s\n", a);
      usage();
      return 2;
    }
    ++i;
  }

  if (strcmp(role, "armband") == 0) {
    opt.robot = false;
  } else if (strcmp(role, "robot") == 0) {
    opt.robot = true;
  } else {
    fprintf(stderr, "bad --role %s\n", role);
    return 2;
  }
  opt.dev = dev ? dev : (opt.robot ? "robot-01" : "arm-02");
  if (!sim::Scenario::parse(scenario, opt.scenario)) {
    fprintf(stderr, "bad --scenario %s\n", scenario);
    return 2;
  }
  if (!sim::parseIsoTime(start, opt.startEpochMs, opt.tzOffsetMin)) {
    fprintf(stderr, "bad --start %s (want 2026-12-16T08:00:00+07:00)\n", start);
    return 2;
  }
  if (sensors) {
    opt.hasPpg = hasToken(sensors, "ppg");
    opt.hasSkin = hasToken(sensors, "skin");
    opt.hasImu = hasToken(sensors, "imu");
    opt.hasAmb = hasToken(sensors, "amb");
    opt.hasGlobe = hasToken(sensors, "globe");
    opt.hasLight = hasToken(sensors, "light");
  }
  if (speed < 0) speed = 0;
  if (durationMin <= 0) durationMin = 240;
  if (opt.hrRest < 35 || opt.hrRest > 110) opt.hrRest = 68;
  if (opt.age < 15 || opt.age > 90) opt.age = 32;
  if (opt.coolingEffect < 0 || opt.coolingEffect > 3) opt.coolingEffect = 0.2f;
  if (opt.accGain < 0.5f || opt.accGain > 1.5f) opt.accGain = 1.0f;
  if (opt.diaRatio < 0 || opt.diaRatio > 1.5f) opt.diaRatio = 0.32f;

  sim::SimWorld world(opt);
  if (!world.bodyValid()) {
    fprintf(stderr, "bad body profile: %s\n", world.body()->error());
    return 2;
  }
  core::AppConfig cfg;
  cfg.devId = opt.dev;
  cfg.fw = FW_VERSION;
  cfg.isSim = true;
  cfg.telemetryPeriodMs = TELEMETRY_PERIOD_MS;
  cfg.statusPeriodMs = STATUS_PERIOD_MS;

  printf("# sim %s %s scenario=%s start=%s speed=%g duration_min=%g seed=%u%s\n", role, opt.dev,
         sim::Scenario::name(opt.scenario), start, speed, durationMin, (unsigned)opt.seed,
         opt.truth ? " truth" : "");
  if (!opt.robot && !world.body()) {
    const sim::Person& p = world.person();
    printf("# person %s body=simple hr_rest=%.1f k_hr=%.1f bpm/C work_x=%.2f M_x=%.2f K_x=%.2f; cooling_effect=%.2f C%s\n",
           opt.randomPerson ? "random" : "reference", p.hrRest, p.kHrPerC, p.workScale, p.mScale, p.kScale,
           (double)opt.coolingEffect, opt.coolingRest ? " + rest in shade" : "");
  } else if (!opt.robot) {
    const sim::Jos3Body& b = *world.body();
    const sim::BodyProfile& p = world.bodyProfile();
    const sim::SimOptions& wo = world.options();
    printf("# person %s body=jos3 sex=%s age=%.0f height=%.2f weight=%.1f fat=%.1f hr_rest=%.1f\n",
           opt.randomPerson ? "random" : "reference", p.female ? "f" : "m", p.age, p.heightM, p.weightKg, p.fatPct,
           p.hrRest);
    printf("# body bmr=%.1f W/m2 (%.0f W) bsa=%.2f m2 sv0=%.1f mL co_rest=%.2f L/min hr_max=%.1f "
           "par resting/low/moderate/high/very_high=%.2f/%.2f/%.2f/%.2f/%.2f\n",
           b.bmrWm2(), b.bmrW(), b.bsaM2(), b.sv0(), b.coRestLmin(), b.hrMax(), b.parFor(sim::MetClass::Resting),
           b.parFor(sim::MetClass::Low), b.parFor(sim::MetClass::Moderate), b.parFor(sim::MetClass::High),
           b.parFor(sim::MetClass::VeryHigh));
    printf("# env wind=%.2f m/s clo=%.2f; robot cooling = fan %.2f m/s%s%s%s\n", (double)wo.windMs, (double)wo.clo,
           (double)wo.fanMs, wo.robotShade ? " + canopy (MRT -18 K max)" : "", wo.mist ? " + mist" : "",
           opt.coolingRest ? " + rest in shade" : "");
    if (wo.metScale != 1.0f || wo.metShift != 0)
      printf("# met true metabolic rate while working: ISO class %+d, x%.2f (the IMU work level is unchanged)\n",
             wo.metShift, (double)wo.metScale);
    if (coolingEffectSet) printf("# note: --cooling-effect applies to --body simple only (ignored)\n");
  }
  if (!opt.robot && (opt.hrOffset != 0.0f || opt.profileHrRest > 0.0f))
    printf("# hr robustness: body HR %+.2f x hr_rest; band profile hr_rest %.0f (body %.0f)\n", (double)opt.hrOffset,
           (double)(opt.profileHrRest > 0.0f ? opt.profileHrRest : world.options().hrRest),
           (double)world.options().hrRest);
  fflush(stdout);

  if (siteEnv && !opt.robot)
    printf("# site env: virtual robot-01 (sun, same weather) -> env cmd every %.0f s, as the hub\n", envPeriodS);
  fflush(stdout);

  core::ArmbandApp* arm = nullptr;
  core::RobotApp* robot = nullptr;
  // --site-env robot: a robot world + RobotApp beside the armband (telemetry captured, not printed)
  sim::SimWorld* envWorld = nullptr;
  core::RobotApp* envRobot = nullptr;
  CaptureTelemetry envOut;
  if (siteEnv && !opt.robot) {
    sim::SimOptions ro = opt;
    ro.robot = true;
    ro.dev = "robot-01";
    ro.truth = false;
    ro.hasAmb = ro.hasGlobe = true;
    envWorld = new sim::SimWorld(ro);
    hal::RobotHal rh = envWorld->robotHal();
    rh.out = &envOut;
    core::AppConfig rc = cfg;
    rc.devId = "robot-01";
    envRobot = new core::RobotApp(rh, rc);
    envRobot->begin();
  }
  const uint64_t envPeriodMs = (uint64_t)(envPeriodS * 1000.0);
  uint64_t nextEnvMs = 0;
  if (opt.robot) {
    static core::RobotApp r(world.robotHal(), cfg);
    robot = &r;
    robot->begin();
  } else {
    // Calibration store: --cal-file or RAM; pre-calibrated with the simulated arm's
    // stand / sit / lie directions unless --no-calib (or the file already holds one).
    static core::RamStore ramStore;
    static FileStore fileStore(calFile ? calFile : "");
    hal::IStore* store = calFile ? (hal::IStore*)&fileStore : (hal::IStore*)&ramStore;
    {
      uint8_t blob[core::CAL_BLOB_BYTES + 8];
      core::CalData have;
      const size_t n = store->load("cal", blob, sizeof(blob));
      const bool stored = n > 0 && core::calDecode(blob, n, have) && have.has;
      if (!noCalib && !stored) {
        core::CalData d;
        for (int i = 0; i < core::CAL_POSES; ++i) {
          sim::SimWorld::poseVector(i, d.vec[i]);
          d.mark((core::CalItem)i, world.epochMs());
        }
        const size_t len = core::calEncode(d, blob, sizeof(blob));
        if (len) store->save("cal", blob, len);
        printf("# calib: simulated worker pre-calibrated (stand sit lie); --no-calib starts without\n");
      }
    }
    hal::ArmbandHal ah = world.armbandHal();
    ah.store = store;
    static core::ArmbandApp a(ah, cfg);
    arm = &a;
    world.watchFall(&a.fallFlow());  // the simulated worker answers false fall alarms with the button
    arm->begin();
    // The simulated worker's baseline, as if the hub had sent "profile".
    char prof[128];
    snprintf(prof, sizeof(prof), "{\"v\":1,\"type\":\"cmd\",\"cmd\":\"profile\",\"hr_rest\":%.0f,\"age\":%.0f}",
             (double)(opt.profileHrRest > 0.0f ? opt.profileHrRest : world.options().hrRest),
             (double)world.options().age);
    arm->onCommand(prof);
  }

  StdinLines in;
  const uint64_t totalMs = (uint64_t)(durationMin * 60000.0);
  const double wall0 = wallMs();
  uint64_t steps = 0;
  double peakCore = 0, peakHr = 0, cappedS = 0;
  while (world.simMs() < totalMs) {
    if (world.outputBroken()) {
      fprintf(stderr, "sim %s: stdout closed, exiting\n", opt.dev);
      return 3;
    }
    world.step40ms();
    if (envWorld) {
      envWorld->step40ms();
      envRobot->loop();
      if (world.simMs() >= nextEnvMs && envOut.have()) {
        nextEnvMs = world.simMs() + envPeriodMs;
        char line[320];
        if (envCmdFromRobot(envOut.last(), line, sizeof(line))) arm->onCommand(line);
      }
    }
    if (arm) arm->loop();
    if (robot) robot->loop();
    if (arm && coolFromMin >= 0) {  // scripted cooling window
      const double m = world.localSec() / 60.0;
      const bool want = m >= coolFromMin && m < coolToMin;
      if (want != coolPrev) {  // edges only, so hub commands outside the window still work
        coolPrev = want;
        arm->onCommand(want ? "{\"v\":1,\"type\":\"cmd\",\"cmd\":\"cooling\",\"on\":true}"
                            : "{\"v\":1,\"type\":\"cmd\",\"cmd\":\"cooling\",\"on\":false}");
        world.setCooling(arm->cooling());
      }
    }
    if (arm && world.body() && (steps % 25) == 0) {  // once per simulated second
      const sim::Truth t = world.truth();
      if (t.core > peakCore) peakCore = t.core;
      if (t.hr > peakHr) peakHr = t.hr;
      if (t.hrCapped) cappedS += 1.0;
    }

    // Commands every 200 ms of simulated time (and every step when paced slowly).
    if ((++steps % 5) == 0 || (speed > 0 && speed <= 10)) {
      in.poll([&](const char* line) {
        if (arm) {
          arm->onCommand(line);
          world.setCooling(arm->cooling());
        } else if (robot) {
          robot->onCommand(line);
        }
      });
    }

    if (speed > 0) {
      const double target = wall0 + (double)world.simMs() / speed;
      const double ahead = target - wallMs();
      if (ahead >= 2.0) sleepMs(ahead);
    }
  }
  delete envRobot;
  delete envWorld;
  printf("# sim end %s after %g min\n", opt.dev, durationMin);
  if (arm && world.body()) {
    const sim::Jos3Body& b = *world.body();
    printf("# body end peak_core=%.2f C peak_hr=%.0f bpm hr_capped=%.0f s water_loss=%.2f L drunk=%.2f L deficit=%.2f %%\n",
           peakCore, peakHr, cappedS, b.grossWaterLossG() / 1000.0, b.drunkG() / 1000.0, b.waterLossPct());
  }
  fflush(stdout);
  return 0;
}
