#include "test_suite.hpp"

#include <algorithm>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <fstream>
#include <functional>
#include <iostream>
#include <map>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <thread>

#include "cli.hpp"
#include "run_output.hpp"
#include "hts2/motor.hpp"
#include "hts2/runner.hpp"
#include "hts2/zero.hpp"

#ifndef HTS2_SOURCE_DIR
#define HTS2_SOURCE_DIR "."
#endif

namespace suite {

using namespace hts2;

namespace {

constexpr double kDeg = 1.0 / 360;  // turns per degree

// ---- grades ----------------------------------------------------------------------------------------
enum class Grade { Pass = 0, Info = 1, Warn = 2, Fail = 3 };

const char* tag(Grade g) {
  switch (g) {
    case Grade::Pass: return "PASS";
    case Grade::Info: return "INFO";
    case Grade::Warn: return "WARN";
    case Grade::Fail: return "FAIL";
  }
  return "?";
}

struct Check {
  Grade grade;
  std::string what;    // "link", "safety", "ID 1 ..."
  std::string detail;
  bool safety = false;  // a FAIL here stops `test all`
};

struct Result {
  std::string name;
  std::vector<Check> checks;
  std::string key;  // one number for the summary table
  Grade verdict() const {
    Grade g = Grade::Pass;
    for (const auto& c : checks) {
      if (c.grade == Grade::Info) continue;
      if (static_cast<int>(c.grade) > static_cast<int>(g)) g = c.grade;
    }
    return g;
  }
  bool safety_fail() const {
    for (const auto& c : checks) {
      if (c.safety && c.grade == Grade::Fail) return true;
    }
    return false;
  }
};

// |x| <= pass -> PASS, <= warn -> WARN, else FAIL
Grade band(double x, double pass, double warn) {
  if (!std::isfinite(x)) return Grade::Fail;
  x = std::fabs(x);
  return x <= pass ? Grade::Pass : x <= warn ? Grade::Warn : Grade::Fail;
}

std::string fmt(const char* f, ...) __attribute__((format(printf, 1, 2)));
std::string fmt(const char* f, ...) {
  char b[512];
  va_list ap;
  va_start(ap, f);
  std::vsnprintf(b, sizeof(b), f, ap);
  va_end(ap);
  return b;
}

// ---- CSV written by the runner ---------------------------------------------------------------------
struct Row {
  double t;  // s since the run phase started
  std::string phase;
  int id;
  double pos, vel, tqe, lat_us;
};

struct Log {
  std::vector<Row> rows;
  // run-phase rows of one motor in [t0, t1)
  std::vector<const Row*> of(int id, double t0 = -1e9, double t1 = 1e9) const {
    std::vector<const Row*> v;
    for (const auto& r : rows) {
      if (r.id == id && r.phase == "run" && r.t >= t0 && r.t < t1) v.push_back(&r);
    }
    return v;
  }
  double mean(int id, double Row::*f, double t0, double t1) const {
    const auto v = of(id, t0, t1);
    if (v.empty()) return NAN;
    double s = 0;
    for (const Row* r : v) s += r->*f;
    return s / v.size();
  }
  double max_abs(int id, double Row::*f, double t0 = -1e9, double t1 = 1e9) const {
    double m = 0;
    for (const Row* r : of(id, t0, t1)) m = std::max(m, std::fabs(r->*f));
    return m;
  }
};

// The run's trace (in memory, full rate) as rows.
Log log_from(const RunTrace& tr) {
  static const char* ph[] = {"run", "brake", "stop", "silence"};
  Log log;
  for (const auto& m : tr.motors) {
    for (const auto& r : m.rx) log.rows.push_back({r.t, ph[static_cast<int>(r.phase)], m.id, r.pos, r.vel, r.tqe, r.lat_us});
  }
  return log;
}

[[maybe_unused]] Log load_log(const std::string& path) {
  std::ifstream in(path);
  if (!in) throw std::runtime_error("cannot read " + path);
  Log log;
  double run_start = 0;
  std::string line;
  while (std::getline(in, line)) {
    if (line.empty()) continue;
    if (line[0] == '#') {
      const auto k = line.find("run phase starts at t_s=");
      if (k != std::string::npos) run_start = std::atof(line.c_str() + k + 24);
      continue;
    }
    if (line.rfind("t_s", 0) == 0) continue;
    std::stringstream ss(line);
    std::string f[10];
    for (auto& x : f) std::getline(ss, x, ',');
    Row r;
    r.t = std::atof(f[0].c_str());
    r.phase = f[1];
    r.id = std::atoi(f[2].c_str());
    r.pos = std::atof(f[5].c_str());
    r.vel = std::strtod(f[6].c_str(), nullptr);
    r.tqe = std::strtod(f[7].c_str(), nullptr);
    r.lat_us = std::strtod(f[8].c_str(), nullptr);
    log.rows.push_back(r);
  }
  for (auto& r : log.rows) r.t -= run_start;
  return log;
}

// ---- per model parameters (measured 2026-12-01) ----------------------------------------------------
struct ModelParams {
  double tqe_test;      // Nm, torque test (above static friction)
  double kt_lo, kt_hi;  // Nm/A at the output, current test PASS band
  double ff;            // Nm, friction feedforward while moving (track)
};

ModelParams params_for(const std::string& model) {
  if (model == "4530_02") return {0.12, 0.7, 1.3, 0.09};
  if (model == "5036_02") return {0.22, 1.4, 2.5, 0.18};
  throw std::runtime_error("no test parameters for model '" + model + "'");
}

// ---- common checks ---------------------------------------------------------------------------------
void link_checks(const RunReport& r, Result& res) {
  uint64_t sent = 0, steady = 0, edge = 0, age_n = 0, age1 = 0, gap = 0;
  for (const auto& m : r.motors) {
    sent += m.sent_run;
    steady += m.lost_run - m.lost_start;
    edge += m.lost_start + m.lost_exit;
    for (const auto& [a, c] : m.age) {
      age_n += c;
      if (a <= 1) age1 += c;
    }
    gap = std::max(gap, m.max_gap_ticks);
  }
  const double allowed = std::max(1.0, 1e-4 * sent);
  const Grade gl = steady == 0 ? Grade::Pass : steady <= allowed ? Grade::Warn : Grade::Fail;
  res.checks.push_back({gl, "link", fmt("steady-state lost %llu / %llu (%.4f %%)", (unsigned long long)steady,
                                        (unsigned long long)sent, sent ? 100.0 * steady / sent : 0.0)});
  if (edge) res.checks.push_back({Grade::Warn, "link", fmt("lost at a mode change (start / exit): %llu", (unsigned long long)edge)});
  const bool bus_bad = r.adapter_errors > 0 || !r.after.clean();
  res.checks.push_back({bus_bad ? Grade::Fail : Grade::Pass, "link",
                        fmt("adapter ERR %llu, CAN %s", (unsigned long long)r.adapter_errors, r.status_after.c_str())});
  const double a1 = age_n ? 100.0 * age1 / age_n : 0;
  res.checks.push_back({a1 >= 99.5 ? Grade::Pass : a1 >= 95 ? Grade::Warn : Grade::Fail, "link",
                        fmt("state before the next tick (age 1): %.1f %%, longest gap %llu ticks", a1, (unsigned long long)gap)});
  if (gap > 10) {
    res.checks.push_back({Grade::Fail, "link", fmt("longest reply gap %llu ticks > 10", (unsigned long long)gap)});
  } else if (gap > 3) {
    res.checks.push_back({Grade::Warn, "link", fmt("longest reply gap %llu ticks > 3", (unsigned long long)gap)});
  }
  if (r.late_sends) {
    res.checks.push_back({Grade::Warn, "link", fmt("host sent %llu ticks late (max %.0f us): host scheduling",
                                                   (unsigned long long)r.late_sends, r.max_send_delay_us)});
  }
}

void safety_checks(const RunReport& r, Result& res, bool reached_ok) {
  const bool stop_ok = r.stop == RunReport::Stop::Done || (reached_ok && r.stop == RunReport::Stop::Reached);
  res.checks.push_back({stop_ok ? Grade::Pass : Grade::Fail, "safety",
                        std::string("stop reason: ") + stop_name(r.stop) + (r.stop_detail.empty() ? "" : " - " + r.stop_detail),
                        true});
  for (const auto& m : r.motors) {
    uint64_t faults = 0;
    for (const auto& [f, c] : m.faults) {
      if (f != 0) faults += c;
    }
    const bool in_stop = m.final_mode && *m.final_mode == static_cast<uint8_t>(Mode::Stop);
    Grade g = faults ? Grade::Fail : !in_stop ? Grade::Fail : m.stop_retries ? Grade::Warn : Grade::Pass;
    res.checks.push_back({g, "safety", fmt("ID %u: faults %llu, final mode 0x%02X%s", m.id, (unsigned long long)faults,
                                           m.final_mode ? *m.final_mode : 0,
                                           m.stop_retries ? " (stop had to be re-sent)" : ""),
                          true});
  }
}

// ---- test definitions ------------------------------------------------------------------------------
struct Ctx {
  const Env& env;
  std::vector<int> ids;
  std::vector<ModelParams> mp;  // per motor
};

// Context of one finished run, for the motion checks.
struct Done {
  const RunReport& report;
  const Log& log;
  const std::vector<int>& ids;
  const std::vector<ModelParams>& mp;
  double s0(size_t i) const { return *report.motors[i].start.position; }
};

struct Test {
  std::string name, what;
  double duration = 0;
  std::function<CommandFn(const Ctx&)> make;          // command per tick
  std::function<void(const Done&, Result&)> evaluate;  // motion checks
};

// Piecewise command: segment k is active while t < ends[k].
using SegFn = std::function<Command(size_t i, size_t seg, const MotorState& s0)>;
CommandFn segments(std::vector<double> ends, SegFn f) {
  return [ends, f](size_t i, double t, const MotorState& s0, const MotorState&) {
    size_t k = 0;
    while (k + 1 < ends.size() && t >= ends[k]) k++;
    return f(i, k, s0);
  };
}

// End error of a position move: mean position over the last 0.1 s of a segment vs start + target.
void end_error(const Done& d, Result& res, const char* label, double t_end, double target_turns, double pass_deg,
               double warn_deg) {
  for (size_t i = 0; i < d.ids.size(); i++) {
    const double p = d.log.mean(d.ids[i], &Row::pos, t_end - 0.1, t_end);
    const double e = (p - d.s0(i) - target_turns) / kDeg;
    res.checks.push_back({band(e, pass_deg, warn_deg), fmt("ID %d", d.ids[i]),
                          fmt("%s: end error %+.3f deg (PASS <= %.2f, WARN <= %.2f)", label, e, pass_deg, warn_deg)});
  }
}

// Sine reference used by the tracking tests (amplitude ramped in over the first period).
double sine_ref(double s0, double amp_turns, double f, double t, double* vel) {
  const double w = 2 * M_PI * f, T = 1.0 / f;
  const double r = t < T ? t / T : 1.0, dr = t < T ? 1.0 / T : 0.0;
  if (vel) *vel = amp_turns * (dr * std::sin(w * t) + r * w * std::cos(w * t));
  return s0 + r * amp_turns * std::sin(w * t);
}

struct TrackErr {
  double rms = NAN, max = NAN, lag = NAN;
};
TrackErr track_error(const Done& d, size_t i, double amp_turns, double f) {
  double ss = 0, mx = 0, lag = 0;
  size_t n = 0, nl = 0;
  for (const Row* r : d.log.of(d.ids[i])) {
    if (!std::isfinite(r->lat_us)) continue;
    const double ts = r->t - 0.5e-6 * r->lat_us;  // measured about half the round trip before arrival
    if (ts < 1.0 / f) continue;
    double v = 0;
    const double e = r->pos - sine_ref(d.s0(i), amp_turns, f, ts, &v);
    ss += e * e;
    mx = std::max(mx, std::fabs(e));
    n++;
    if (std::fabs(v) > 1e-3) {
      lag += v > 0 ? -e : e;
      nl++;
    }
  }
  TrackErr out;
  if (n) {
    out.rms = std::sqrt(ss / n) / kDeg;
    out.max = mx / kDeg;
  }
  if (nl) out.lag = lag / nl / kDeg;
  return out;
}

std::vector<Test> all_tests() {
  std::vector<Test> T;

  T.push_back({"brake", "brake (0x18) for 1 s: no motion", 1.0,
               [](const Ctx& c) { const DataType t = c.env.type; return segments({1.0}, [t](size_t, size_t, const MotorState&) { return brake(t); }); },
               [](const Done& d, Result& res) {
                 for (size_t i = 0; i < d.ids.size(); i++) {
                   const double v = d.log.max_abs(d.ids[i], &Row::vel, 0.1);
                   double travel = 0;
                   for (const Row* r : d.log.of(d.ids[i])) travel = std::max(travel, std::fabs(r->pos - d.s0(i)) / kDeg);
                   res.checks.push_back({std::max(band(v, 0.01, 0.03), band(travel, 1, 3)), fmt("ID %d", d.ids[i]),
                                         fmt("max |vel| %.4f r/s (PASS <= 0.01), travel %.2f deg (PASS <= 1)", v, travel)});
                 }
                 res.key = "brake";
               }});

  // Bang-bang: +tq for T, -tq for 2T, +tq for T: ends near the start at rest.
  {
    const double Tq = 0.15;
    T.push_back({"torque", "torque (0x1B) +tq / -tq / +tq (0.12 / 0.22 Nm, 0.15 s steps)", 4 * Tq,
                 [Tq](const Ctx& c) {
                   const DataType t = c.env.type;
                   const auto mp = c.mp;
                   return segments({Tq, 3 * Tq, 4 * Tq}, [t, mp](size_t i, size_t k, const MotorState&) {
                     return torque(t, (k == 1 ? -1 : 1) * mp[i].tqe_test);
                   });
                 },
                 [Tq](const Done& d, Result& res) {
                   for (size_t i = 0; i < d.ids.size(); i++) {
                     const double cmd = d.mp[i].tqe_test;
                     const double a = d.log.mean(d.ids[i], &Row::tqe, 0.03, Tq) / cmd - 1;
                     const double b = d.log.mean(d.ids[i], &Row::tqe, Tq + 0.03, 3 * Tq) / -cmd - 1;
                     const double moved = (d.log.mean(d.ids[i], &Row::pos, Tq - 0.01, Tq) - d.s0(i)) / kDeg;
                     res.checks.push_back({std::max(band(a, 0.2, 0.4), band(b, 0.2, 0.4)), fmt("ID %d", d.ids[i]),
                                           fmt("torque reading vs command: %+.0f %% / %+.0f %% (PASS <= 20 %%)", 100 * a, 100 * b)});
                     res.checks.push_back({moved > 0.2 ? Grade::Pass : moved > -0.2 ? Grade::Warn : Grade::Fail, fmt("ID %d", d.ids[i]),
                                           fmt("+torque moved %+.2f deg (PASS > +0.2: positive torque = positive motion)", moved)});
                   }
                 }});
  }

  for (const bool with_acc : {false, true}) {
    const double v = 0.05;
    T.push_back({with_acc ? "vel-acc" : "velocity",
                 with_acc ? "velocity + acceleration (0x1E) +0.05 r/s 1 s, -0.05 r/s 1 s, acc 1"
                          : "velocity (0x1C) +0.05 r/s 1 s, -0.05 r/s 1 s",
                 2.0,
                 [with_acc, v](const Ctx& c) {
                   const DataType t = c.env.type;
                   return segments({1.0, 2.0}, [t, with_acc, v](size_t, size_t k, const MotorState&) {
                     const double s = k == 0 ? v : -v;
                     return with_acc ? vel_acc(t, s, 1.0) : velocity(t, s);
                   });
                 },
                 [v](const Done& d, Result& res) {
                   for (size_t i = 0; i < d.ids.size(); i++) {
                     const double a = d.log.mean(d.ids[i], &Row::vel, 0.5, 1.0) / v - 1;
                     const double b = d.log.mean(d.ids[i], &Row::vel, 1.5, 2.0) / -v - 1;
                     res.checks.push_back({std::max(band(a, 0.15, 0.3), band(b, 0.15, 0.3)), fmt("ID %d", d.ids[i]),
                                           fmt("steady velocity vs command: %+.0f %% / %+.0f %% (PASS <= 15 %%)", 100 * a, 100 * b)});
                   }
                 }});
  }

  {
    const double Tc = 0.15, q = 0.12;
    T.push_back({"current", "q current (0x1A) +0.12 A / -0.12 A / +0.12 A, 0.15 s steps", 4 * Tc,
                 [Tc, q](const Ctx& c) {
                   const DataType t = c.env.type;
                   return segments({Tc, 3 * Tc, 4 * Tc}, [t, q](size_t, size_t k, const MotorState&) {
                     return current(t, (k == 1 ? -1 : 1) * q);
                   });
                 },
                 [Tc, q](const Done& d, Result& res) {
                   for (size_t i = 0; i < d.ids.size(); i++) {
                     const double kt1 = d.log.mean(d.ids[i], &Row::tqe, 0.03, Tc) / q;
                     const double kt2 = d.log.mean(d.ids[i], &Row::tqe, Tc + 0.03, 3 * Tc) / -q;
                     const auto& p = d.mp[i];
                     auto g = [&](double kt) {
                       if (!std::isfinite(kt) || kt <= 0) return Grade::Fail;
                       if (kt >= p.kt_lo && kt <= p.kt_hi) return Grade::Pass;
                       return kt >= 0.75 * p.kt_lo && kt <= 1.25 * p.kt_hi ? Grade::Warn : Grade::Fail;
                     };
                     res.checks.push_back({std::max(g(kt1), g(kt2)), fmt("ID %d", d.ids[i]),
                                           fmt("torque / current: %.2f / %.2f Nm/A (PASS %.1f .. %.1f; > 0 = right direction)", kt1,
                                               kt2, p.kt_lo, p.kt_hi)});
                   }
                 }});
  }

  T.push_back({"voltage", "q voltage (0x19) +0.25 V 0.3 s, 0 V 0.2 s, -0.25 V 0.3 s", 0.8,
               [](const Ctx& c) {
                 const DataType t = c.env.type;
                 return segments({0.3, 0.5, 0.8}, [t](size_t, size_t k, const MotorState&) {
                   return voltage(t, k == 0 ? 0.25 : k == 1 ? 0.0 : -0.25);
                 });
               },
               [](const Done& d, Result& res) {
                 for (size_t i = 0; i < d.ids.size(); i++) {
                   const double v1 = d.log.mean(d.ids[i], &Row::vel, 0.15, 0.3);
                   const double v2 = d.log.mean(d.ids[i], &Row::vel, 0.65, 0.8);
                   const Grade gd = (v1 > 0.005 && v2 < -0.005) ? Grade::Pass : (v1 >= 0 && v2 <= 0) ? Grade::Warn : Grade::Fail;
                   res.checks.push_back({gd, fmt("ID %d", d.ids[i]),
                                         fmt("velocity at +V / -V: %+.3f / %+.3f r/s (PASS: > +0.005 / < -0.005)", v1, v2)});
                   const double pk = d.log.max_abs(d.ids[i], &Row::tqe);
                   res.checks.push_back({band(pk, 1.2, 1.6), fmt("ID %d", d.ids[i]),
                                         fmt("peak |torque| %.2f Nm (voltage step inrush; PASS <= 1.2, WARN <= 1.6)", pk)});
                 }
               }});

  // Position moves: out to +D, back to 0.
  struct PosCase {
    const char* name;
    const char* what;
    double deg, seg;
    int kind;  // 0 position, 1 pos-vel-acc, 2 pos-vel-tqe, 3 pos-vel
    double pass, warn;
  };
  for (const PosCase pc : {PosCase{"position", "position (0x1D, firmware max speed) +2 deg, back", 2, 0.6, 0, 0.2, 0.5},
                           PosCase{"pos-vel-acc", "pos + vel + acc (0x20) +5 deg, back; vel 0.05, acc 0.5", 5, 1.0, 1, 0.2, 0.5},
                           PosCase{"pos-vel-tqe", "pos + vel + torque limit (0x1F) +5 deg, back; vel 0.05, max 0.5 Nm", 5, 1.0, 2, 0.3, 0.8},
                           PosCase{"pos-vel", "pos + vel, no torque limit (0x1F) +3 deg, back; vel 0.05", 3, 0.8, 3, 0.2, 0.5}}) {
    T.push_back({pc.name, pc.what, 2 * pc.seg,
                 [pc](const Ctx& c) {
                   const DataType t = c.env.type;
                   return segments({pc.seg, 2 * pc.seg}, [t, pc](size_t, size_t k, const MotorState& s0) {
                     const double target = *s0.position + (k == 0 ? pc.deg * kDeg : 0.0);
                     switch (pc.kind) {
                       case 0: return position(t, target);
                       case 1: return pos_vel_acc(t, target, 0.05, 0.5);
                       case 2: return pos_vel_tqe(t, target, 0.05, 0.5);
                       default: return pos_vel_tqe(t, target, 0.05, std::nullopt);
                     }
                   });
                 },
                 [pc](const Done& d, Result& res) {
                   end_error(d, res, "out", pc.seg, pc.deg * kDeg, pc.pass, pc.warn);
                   end_error(d, res, "back", 2 * pc.seg, 0.0, pc.pass, pc.warn);
                   for (size_t i = 0; i < d.ids.size(); i++) {
                     if (pc.kind == 0) {
                       double over = 0;
                       for (const Row* r : d.log.of(d.ids[i], 0, pc.seg)) over = std::max(over, (r->pos - d.s0(i)) / kDeg - pc.deg);
                       res.checks.push_back({band(over, 1, 2), fmt("ID %d", d.ids[i]),
                                             fmt("overshoot %.2f deg (PASS <= 1, WARN <= 2)", over)});
                     } else if (pc.kind == 1) {
                       const double v = d.log.max_abs(d.ids[i], &Row::vel);
                       res.checks.push_back({band(v / 0.05, 1.3, 1.6), fmt("ID %d", d.ids[i]),
                                             fmt("peak velocity %.3f r/s = %.2f x the limit (PASS <= 1.3)", v, v / 0.05)});
                     } else if (pc.kind == 2) {
                       const double q = d.log.max_abs(d.ids[i], &Row::tqe, 0.02);
                       res.checks.push_back({band(q, 0.55, 0.65), fmt("ID %d", d.ids[i]),
                                             fmt("peak |torque| %.3f Nm with a 0.5 Nm limit (PASS <= 0.55)", q)});
                     }
                   }
                 }});
  }

  // MIT: static torque must equal kp x error (kp in Nm/turn).
  auto kp_consistency = [](const Done& d, Result& res, const char* label, double kp, double t0, double t1, double target) {
    for (size_t i = 0; i < d.ids.size(); i++) {
      const double err = target - (d.log.mean(d.ids[i], &Row::pos, t0, t1) - d.s0(i));  // turns
      const double q = d.log.mean(d.ids[i], &Row::tqe, t0, t1);
      if (std::fabs(err) < 0.3 * kDeg) {
        res.checks.push_back({Grade::Pass, fmt("ID %d", d.ids[i]), fmt("%s: reached the target (error %+.2f deg)", label, err / kDeg)});
        continue;
      }
      const double ratio = q / (kp * err) - 1;
      res.checks.push_back({band(ratio, 0.25, 0.5), fmt("ID %d", d.ids[i]),
                            fmt("%s: torque %.3f Nm vs kp x error %.3f Nm (error %+.2f deg): %+.0f %% (PASS <= 25 %%)", label, q,
                                kp * err, err / kDeg, 100 * ratio)});
    }
  };
  T.push_back({"mit-hold", "MIT (0x21) kp 5, kd 0.2, target +3 deg (less than friction: barely moves)", 1.5,
               [](const Ctx& c) {
                 const DataType t = c.env.type;
                 return segments({1.5}, [t](size_t, size_t, const MotorState& s0) { return mit(t, *s0.position + 3 * kDeg, 0, 0, 5, 0.2); });
               },
               [kp_consistency](const Done& d, Result& res) { kp_consistency(d, res, "hold", 5, 0.7, 1.5, 3 * kDeg); }});
  T.push_back({"mit-pd", "MIT (0x21) kp 15, kd 1, +6 deg for 2 s, back for 2 s", 4.0,
               [](const Ctx& c) {
                 const DataType t = c.env.type;
                 return segments({2.0, 4.0}, [t](size_t, size_t k, const MotorState& s0) {
                   return mit(t, *s0.position + (k == 0 ? 6 * kDeg : 0.0), 0, 0, 15, 1);
                 });
               },
               [kp_consistency](const Done& d, Result& res) {
                 kp_consistency(d, res, "out", 15, 1.5, 2.0, 6 * kDeg);
                 kp_consistency(d, res, "back", 15, 3.5, 4.0, 0.0);
               }});

  // Tracking: +-15 deg, 0.5 Hz, 10 s (5 periods: ends at the start).
  {
    const double amp = 15 * kDeg, f = 0.5;
    T.push_back({"mit-track", "MIT tracking +-15 deg 0.5 Hz 10 s: kp 50, kd 1, p_ref + v_ref + friction ff, lead 0.5 ms", 10.0,
                 [amp, f](const Ctx& c) {
                   const DataType t = c.env.type;
                   const auto mp = c.mp;
                   return [t, mp, amp, f](size_t i, double tt, const MotorState& s0, const MotorState&) {
                     double v = 0;
                     const double p = sine_ref(*s0.position, amp, f, tt + 0.0005, &v);
                     return mit(t, p, v, mp[i].ff * std::tanh(v / 0.005), 50, 1);
                   };
                 },
                 [amp, f](const Done& d, Result& res) {
                   std::string key;
                   for (size_t i = 0; i < d.ids.size(); i++) {
                     const TrackErr e = track_error(d, i, amp, f);
                     const Grade g = std::max({band(e.rms, 0.5, 1.5), band(e.max, 1.0, 3.0), band(e.lag, 0.2, 0.5)});
                     res.checks.push_back({g, fmt("ID %d", d.ids[i]),
                                           fmt("tracking rms %.3f deg (PASS <= 0.5), max %.3f (<= 1.0), mean lag %+.3f (|.| <= 0.2)", e.rms,
                                               e.max, e.lag)});
                     key += fmt("%srms %.2f deg", i ? " / " : "", e.rms);
                   }
                   res.key = key;
                 }});
    T.push_back({"pva-track", "same reference with pos-vel-acc (0x20), for comparison only (INFO)", 10.0,
                 [amp, f](const Ctx& c) {
                   const DataType t = c.env.type;
                   const double w = 2 * M_PI * f, pv = amp * w;
                   return [t, amp, f, w, pv](size_t, double tt, const MotorState& s0, const MotorState&) {
                     return pos_vel_acc(t, sine_ref(*s0.position, amp, f, tt, nullptr), 2 * pv + 0.02, 2 * pv * w + 0.2);
                   };
                 },
                 [amp, f](const Done& d, Result& res) {
                   std::string key;
                   for (size_t i = 0; i < d.ids.size(); i++) {
                     const TrackErr e = track_error(d, i, amp, f);
                     res.checks.push_back({Grade::Info, fmt("ID %d", d.ids[i]),
                                           fmt("tracking rms %.3f deg, max %.3f, mean lag %+.3f (0x20 plans a stop at every target)",
                                               e.rms, e.max, e.lag)});
                     key += fmt("%srms %.2f deg", i ? " / " : "", e.rms);
                   }
                   res.key = key + " (info)";
                 }});
  }

  T.push_back({"go-zero", "synchronized move to the stored zero (go_to_zero), then hold check", 0, nullptr, nullptr});
  return T;
}

// ---- running ---------------------------------------------------------------------------------------
std::string now_stamp() {
  std::time_t t = std::time(nullptr);
  char b[32];
  std::strftime(b, sizeof(b), "%Y%m%d_%H%M%S", std::localtime(&t));
  return b;
}

class Out {
 public:
  explicit Out(const std::string& path) : f_(path, std::ios::app) {}
  void operator()(const std::string& s) {
    std::cout << s << std::flush;
    if (f_) f_ << s << std::flush;
  }

 private:
  std::ofstream f_;
};

void print_result(const Result& res, Out& out) {
  for (const auto& c : res.checks) out(fmt("  [%s] %-7s %s\n", tag(c.grade), c.what.c_str(), c.detail.c_str()));
  out(fmt("VERDICT %s: %s\n\n", res.name.c_str(), tag(res.verdict())));
}

}  // namespace

int run(Env& env, const std::string& which) {
  const auto tests = all_tests();
  if (which == "list") {
    std::printf("tests (s2_tool test <name> | all):\n");
    for (const auto& t : tests) std::printf("  %-12s %s\n", t.name.c_str(), t.what.c_str());
    return 0;
  }
  std::vector<const Test*> todo;
  for (const auto& t : tests) {
    if (which == "all" || which == t.name) todo.push_back(&t);
  }
  if (todo.empty()) throw std::runtime_error("unknown test '" + which + "' (s2_tool test list)");

  // Motors: verified once.
  Ctx ctx{env, env.ids, {}};
  std::vector<std::unique_ptr<Motor>> owned;
  std::vector<Motor*> motors;
  for (int id : env.ids) {
    const auto it = env.cfg->models.find(static_cast<uint8_t>(id));
    if (it == env.cfg->models.end()) throw std::runtime_error("ID " + std::to_string(id) + " is not in " + env.cfg->path);
    owned.push_back(std::make_unique<Motor>(*env.bus, static_cast<uint8_t>(id), Motor::Options{env.timeout}));
    owned.back()->set_expected_model(it->second);
    std::string reported;
    if (!owned.back()->verify_identity(&reported)) {
      throw std::runtime_error("ID " + std::to_string(id) + " reports model '" + reported + "', config expects '" + it->second + "'");
    }
    motors.push_back(owned.back().get());
    ctx.mp.push_back(params_for(it->second));
  }

  const std::string dir = env.out_dir.empty() ? std::string(HTS2_SOURCE_DIR) + "/logs/test_" + now_stamp() : env.out_dir;
  cli::prepare_log(dir + "/summary.txt");
  Out out(dir + "/summary.txt");
  out(fmt("s2_tool test %s, IDs", which.c_str()));
  for (int id : env.ids) out(fmt(" %d", id));
  out(fmt(", %s frames, 1000 Hz, stagger %.0f us, results in %s\n\n", env.type == DataType::Float ? "float" : "int", env.cfg->stagger_us,
          dir.c_str()));

  std::vector<Result> results;
  bool stopped = false;
  for (const Test* t : todo) {
    if (env.stop_flag && *env.stop_flag) {
      out("interrupted (Ctrl-C)\n");
      stopped = true;
      break;
    }
    Result res;
    res.name = t->name;
    out(fmt("=== test %s: %s\n", t->name.c_str(), t->what.c_str()));
    try {
      if (t->name == "go-zero") {
        GoZeroOptions o;
        o.type = env.type;
        o.stop_flag = env.stop_flag;
        const GoZeroResult R = go_to_zero(*env.bus, motors, *env.cfg, env.zero_path, o);
        if (!R.run) {
          res.checks.push_back({Grade::Fail, "setup", std::string("refused: ") + to_string(R.status) + " " + R.detail});
        } else {
          link_checks(*R.run, res);
          safety_checks(*R.run, res, true);
          std::string key;
          for (const auto& g : R.motors) {
            const double e = g.final_error / kDeg;
            const Grade gr = !g.settled ? Grade::Fail : std::fabs(e) <= 0.2 ? Grade::Pass : std::fabs(e) <= 0.72 ? Grade::Warn : Grade::Fail;
            res.checks.push_back({gr, fmt("ID %u", g.id),
                                  fmt("from %+.2f deg: final error %+.3f deg, %s (PASS <= 0.2, WARN <= 0.72)", g.start_offset / kDeg, e,
                                      g.settled ? "settled" : "NOT settled")});
            key += fmt("%s%+.3f deg", key.empty() ? "" : " / ", e);
          }
          res.key = "final " + key;
          out::save(dir, "go-zero", *R.run, env.zero_path, "test go-zero", {t->what}, format_motion_report(*R.run) + format_link_report(*R.run),
                    true);
        }
      } else {
        // Joints must be near the stored zero (the tests move up to +-20 deg from where they start).
        bool have_zero = true;
        for (size_t i = 0; i < motors.size(); i++) {
          const auto z = load_zero(env.zero_path, motors[i]->id());
          if (!z) {
            have_zero = false;
            continue;
          }
          const auto q = motors[i]->query(env.type, Query::State);
          if (!q || !q->state.position) throw std::runtime_error(fmt("ID %u: no reply", motors[i]->id()));
          const double off = wrap_turns(*q->state.position - z->position) / kDeg;
          if (std::fabs(off) > 30) {
            res.checks.push_back({Grade::Fail, "safety", fmt("ID %u is %+.1f deg from its zero (> 30): run `s2_tool go-zero` first", motors[i]->id(), off),
                                  true});
          }
        }
        if (!have_zero) res.checks.push_back({Grade::Warn, "setup", "no zero stored: start position not checked (run set-zero)"});
        if (!res.safety_fail()) {
          RunOptions opt;
          opt.rate = 1000;
          opt.duration = t->duration;
          opt.type = env.type;
          opt.stagger_us = motors.size() > 1 ? env.cfg->stagger_us : 0;
          opt.stop_flag = env.stop_flag;
          const RunReport r = run_pipelined(*env.bus, motors, t->make(ctx), opt);
          out::save(dir, t->name, r, env.zero_path, "test " + t->name, {t->what}, format_motion_report(r) + format_link_report(r), true);
          link_checks(r, res);
          safety_checks(r, res, false);
          if (r.stop == RunReport::Stop::Done && r.trace) {
            const Log log = log_from(*r.trace);
            t->evaluate(Done{r, log, ctx.ids, ctx.mp}, res);
          }
          if (res.key.empty()) {
            uint64_t lost = 0;
            for (const auto& m : r.motors) lost += m.lost_run;
            res.key = fmt("lost %llu", (unsigned long long)lost);
          }
        }
      }
    } catch (const std::exception& e) {
      res.checks.push_back({Grade::Fail, "safety", std::string("error: ") + e.what(), true});
    }
    print_result(res, out);
    results.push_back(res);
    if (res.safety_fail() && todo.size() > 1) {
      out("SAFETY FAIL: stopping here (the remaining tests were not run)\n\n");
      stopped = true;
      break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(300));
  }

  if (todo.size() > 1) {
    out("summary:\n");
    for (const auto& r : results) out(fmt("  %-12s %s   %s\n", r.name.c_str(), tag(r.verdict()), r.key.c_str()));
    if (stopped) out(fmt("  (%zu of %zu tests run)\n", results.size(), todo.size()));
  }
  out(fmt("results: %s  (one <test>.html plot per test)\n", dir.c_str()));
  bool ok = !stopped;
  for (const auto& r : results) ok = ok && r.verdict() != Grade::Fail;
  return ok ? 0 : 1;
}

}  // namespace suite
