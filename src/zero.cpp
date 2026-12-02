#include "hts2/zero.hpp"

#include <sys/stat.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <fstream>
#include <stdexcept>

namespace hts2 {

namespace {

std::string now_string() {
  const std::time_t t = std::time(nullptr);
  std::tm tm{};
  localtime_r(&t, &tm);
  char buf[32];
  std::strftime(buf, sizeof(buf), "%Y-%m-%d %H:%M:%S", &tm);
  return buf;
}

std::string field(const std::string& line, const std::string& key) {
  const auto p = line.find(key + "=");
  if (p == std::string::npos) return "";
  const auto b = p + key.size() + 1;
  const auto e = line.find(' ', b);
  return line.substr(b, e == std::string::npos ? std::string::npos : e - b);
}

std::string parent_dir(const std::string& path) {
  const auto slash = path.find_last_of('/');
  return slash == std::string::npos ? std::string() : path.substr(0, slash);
}

}  // namespace

// Line format:  id=2 model=5036_02 position=-0.158920 time=2026-11-30 14:03:00
std::optional<ZeroRecord> parse_zero_line(const std::string& line) {
  if (line.empty() || line[0] == '#') return std::nullopt;
  ZeroRecord r;
  const std::string id = field(line, "id"), pos = field(line, "position");
  if (id.empty() || pos.empty()) return std::nullopt;
  char* end = nullptr;
  const long v = std::strtol(id.c_str(), &end, 10);
  if (*end || v < kMinId || v > kMaxId) return std::nullopt;
  const double p = std::strtod(pos.c_str(), &end);
  if (*end || !std::isfinite(p)) return std::nullopt;
  r.id = static_cast<uint8_t>(v);
  r.position = p;
  r.model = field(line, "model");
  const auto t = line.find("time=");
  if (t != std::string::npos) r.time = line.substr(t + 5);
  return r;
}

std::string format_zero_line(const ZeroRecord& r) {
  char buf[128];
  std::snprintf(buf, sizeof(buf), "id=%u model=%s position=%.6f time=", r.id, r.model.c_str(), r.position);
  return std::string(buf) + r.time;
}

std::string default_zero_file() {
  const char* home = std::getenv("HOME");
  return std::string(home ? home : ".") + "/.hightorque_s2/zero_positions.txt";
}

std::optional<ZeroRecord> load_zero(const std::string& path, uint8_t id) {
  std::ifstream in(path);
  if (!in) return std::nullopt;
  std::optional<ZeroRecord> found;
  std::string line;
  while (std::getline(in, line)) {
    auto r = parse_zero_line(line);
    if (r && r->id == id) found = r;  // last line for this ID wins
  }
  return found;
}

bool save_zero(const std::string& path, const ZeroRecord& record, std::string* error) {
  std::vector<std::string> keep;
  {
    std::ifstream in(path);
    std::string line;
    while (std::getline(in, line)) {
      auto r = parse_zero_line(line);
      if (r && r->id == record.id) continue;
      if (!line.empty()) keep.push_back(line);
    }
  }
  const std::string dir = parent_dir(path);
  if (!dir.empty()) ::mkdir(dir.c_str(), 0755);
  const std::string tmp = path + ".tmp";
  {
    std::ofstream out(tmp, std::ios::trunc);
    if (!out) {
      if (error) *error = "cannot write " + tmp;
      return false;
    }
    if (keep.empty() || keep[0].rfind("#", 0) != 0) {
      out << "# hightorque_s2 host-side zero positions (raw motor position in turns). One line per motor ID.\n";
    }
    for (const auto& l : keep) out << l << "\n";
    out << format_zero_line(record) << "\n";
    if (!out) {
      if (error) *error = "write failed: " + tmp;
      return false;
    }
  }
  if (std::rename(tmp.c_str(), path.c_str()) != 0) {
    if (error) *error = "cannot rename " + tmp + " to " + path;
    return false;
  }
  return true;
}

double wrap_turns(double x) { return x - std::floor(x + 0.5); }
double effective_zero(double zero_raw, double pos_raw) { return pos_raw - wrap_turns(pos_raw - zero_raw); }

std::optional<JointLimits> joint_limits(const Config& cfg, uint8_t id) {
  const auto it = cfg.limits_deg.find(id);
  if (it == cfg.limits_deg.end()) return std::nullopt;
  JointLimits l{it->second.first / 360.0, it->second.second / 360.0};
  if (!(l.min > -0.5 && l.min < l.max && l.max < 0.5)) {
    throw std::runtime_error("limits of ID " + std::to_string(id) + " must be strictly inside -180 .. +180 deg");
  }
  return l;
}

bool within_limits(const JointLimits& lim, double zero_eff, double pos_raw, double margin) {
  const double off = pos_raw - zero_eff;
  return off >= lim.min - margin && off <= lim.max + margin;
}

double clamp_to_limits(const JointLimits& lim, double zero_eff, double target_raw) {
  return std::clamp(target_raw, zero_eff + lim.min, zero_eff + lim.max);
}

std::optional<ZeroRecord> set_zero_here(Motor& motor, const std::string& path, DataType type, int samples,
                                        std::string* error) {
  if (!motor.verified()) {
    if (error) *error = "motor is not verified (identity check)";
    return std::nullopt;
  }
  double sum = 0;
  int n = 0;
  for (int i = 0; i < std::max(samples, 1); i++) {
    auto r = motor.query(type, Query::State);
    if (!r || !r->matches || !r->state.position) continue;
    const MotorState& s = r->state;
    if (s.fault && *s.fault != 0) {
      if (error) *error = "motor reports fault " + std::to_string(*s.fault);
      return std::nullopt;
    }
    if (s.velocity && std::fabs(*s.velocity) > 0.01) {
      if (error) *error = "motor is moving; hold it still";
      return std::nullopt;
    }
    sum += *s.position;
    n++;
  }
  if (n < std::max(samples, 1) / 2 + 1) {
    if (error) *error = "too few replies (" + std::to_string(n) + ")";
    return std::nullopt;
  }
  ZeroRecord r;
  r.id = motor.id();
  r.model = motor.expected_model();
  r.position = sum / n;
  r.time = now_string();
  if (!save_zero(path, r, error)) return std::nullopt;
  return r;
}

double min_jerk(double tau) {
  const double t = std::clamp(tau, 0.0, 1.0);
  return t * t * t * (10.0 + t * (-15.0 + 6.0 * t));
}

double min_jerk_duration(double distance, double vel_max, double acc) {
  const double d = std::fabs(distance);
  if (d <= 0.0) return 0.0;
  double t = 0.0;
  if (vel_max > 0) t = std::max(t, 1.875 * d / vel_max);
  if (acc > 0) t = std::max(t, std::sqrt(5.7735 * d / acc));
  return t;
}

GoZeroPlan::GoZeroPlan(double start, double target, double duration, std::optional<JointLimits> limits,
                       const GoZeroOptions& opt)
    : start_(start), target_(target), duration_(duration), limits_(limits), opt_(opt) {}

double GoZeroPlan::command(double t, const MotorState& s) {
  const double dt = std::clamp(t - last_t_, 0.0, 0.05);
  last_t_ = t;
  const double tau = duration_ > 0 ? std::min(t / duration_, 1.0) : 1.0;
  if (tau >= 1.0 && s.position) {
    const double err = *s.position - target_;
    const double v = s.velocity ? std::fabs(*s.velocity) : 0.0;
    if (std::fabs(err) <= opt_.tolerance && v < 0.01) {
      if (in_tol_since_ < 0) in_tol_since_ = t;
      if (t - in_tol_since_ >= opt_.settle_s) settled_ = true;
    } else if (!settled_) {
      in_tol_since_ = -1.0;
    }
    // Slow integral on the target: only near the zero and while (almost) still, bounded.
    if (opt_.correction_rate > 0 && v < 0.02 && std::fabs(err) < opt_.correction_capture &&
        std::fabs(err) > 0.5 * opt_.tolerance) {
      correction_ = std::clamp(correction_ - opt_.correction_rate * err * dt, -opt_.correction_max, opt_.correction_max);
    }
  }
  double c = tau >= 1.0 ? target_ + correction_ : start_ + min_jerk(tau) * (target_ - start_);
  if (limits_) c = clamp_to_limits(*limits_, target_, c);
  return c;
}

const char* to_string(GoZeroResult::Status s) {
  switch (s) {
    case GoZeroResult::Status::Reached: return "reached";
    case GoZeroResult::Status::NoZero: return "no zero stored for this ID (run set-zero first)";
    case GoZeroResult::Status::ModelMismatch: return "the stored zero belongs to another motor model";
    case GoZeroResult::Status::NoLimits: return "no joint limits in config [limits] for this ID (not moved)";
    case GoZeroResult::Status::OutOfLimits: return "motor is outside its joint limits (not moved)";
    case GoZeroResult::Status::NoReply: return "no reply from motor";
    case GoZeroResult::Status::NotVerified: return "motor not verified (identity check)";
    case GoZeroResult::Status::Failed: return "move did not reach the zero";
  }
  return "?";
}

GoZeroResult go_to_zero(Adapter& bus, const std::vector<Motor*>& motors, const Config& cfg,
                        const std::string& zero_path, const GoZeroOptions& opt) {
  GoZeroResult R;
  const size_t n = motors.size();
  R.motors.resize(n);
  std::vector<std::optional<JointLimits>> lims(n);
  auto fail = [&](size_t i, GoZeroResult::Status st, const std::string& d) {
    R.status = st;
    R.detail = "ID " + std::to_string(motors[i]->id()) + ": " + d;
    return R;
  };

  // ---- checks (queries only) ----
  for (size_t i = 0; i < n; i++) {
    Motor& m = *motors[i];
    GoZeroMotor& g = R.motors[i];
    g.id = m.id();
    if (!m.verified()) return fail(i, GoZeroResult::Status::NotVerified, to_string(GoZeroResult::Status::NotVerified));
    const auto rec = load_zero(zero_path, m.id());
    if (!rec) return fail(i, GoZeroResult::Status::NoZero, "no zero in " + zero_path);
    if (rec->model != m.expected_model()) {
      return fail(i, GoZeroResult::Status::ModelMismatch,
                  "zero was set on a '" + rec->model + "', this motor is a '" + m.expected_model() + "'");
    }
    g.zero = *rec;
    if (opt.check_limits) lims[i] = joint_limits(cfg, m.id());  // no [limits] entry: no limit checks for this joint
    auto r = m.query(opt.type, Query::State);
    if (!r || !r->matches || !r->state.position) return fail(i, GoZeroResult::Status::NoReply, "no state reply");
    g.start = *r->state.position;
    g.target = effective_zero(rec->position, g.start);
    g.start_offset = g.start - g.target;
    g.final_error = g.start_offset;
    if (lims[i] && !within_limits(*lims[i], g.target, g.start, opt.limit_margin)) {
      char b[160];
      std::snprintf(b, sizeof(b), "at %+.1f deg from its zero, limits %+.0f .. %+.0f deg", 360 * g.start_offset,
                    360 * lims[i]->min, 360 * lims[i]->max);
      return fail(i, GoZeroResult::Status::OutOfLimits, b);
    }
  }

  // ---- plan: one duration for all ----
  double T = 0.0, max_dist = 0.0;
  for (const auto& g : R.motors) {
    T = std::max(T, min_jerk_duration(g.target - g.start, opt.vel_max, opt.acc));
    max_dist = std::max(max_dist, std::fabs(g.target - g.start));
  }
  R.planned_s = T;
  std::vector<GoZeroPlan> plans;
  for (size_t i = 0; i < n; i++) {
    GoZeroMotor& g = R.motors[i];
    const double d = std::fabs(g.target - g.start);
    const double peak_v = T > 0 ? 1.875 * d / T : 0.0;
    const double peak_a = T > 0 ? 5.7735 * d / (T * T) : 0.0;
    // Headroom so the motor's own planner does not lag behind the host trajectory, at most 1.5x the
    // user limits; a small floor for the final correction.
    g.vel_cmd = std::min(std::max(1.5 * peak_v, 0.05), 1.5 * opt.vel_max);
    g.acc_cmd = std::min(std::max(1.5 * peak_a, 0.2), 1.5 * opt.acc);
    plans.emplace_back(g.start, g.target, T, lims[i], opt);
  }

  RunOptions ro;
  ro.rate = opt.rate;
  ro.type = opt.type;
  ro.duration = T + opt.timeout_s;
  // no max_travel: no position limits (user, 2026-12-01); the speed check stays
  ro.max_vel = 1.5 * opt.vel_max + 0.1;
  ro.brake_s = opt.brake_s;
  ro.log_path = opt.log_path;
  ro.stop_flag = opt.stop_flag;
  ro.observer = opt.observer;
  ro.stagger_us = motors.size() > 1 ? cfg.stagger_us : 0;
  for (size_t i = 0; i < n; i++) {
    if (lims[i]) {
      ro.pos_window.push_back({R.motors[i].target + lims[i]->min - opt.limit_margin,
                               R.motors[i].target + lims[i]->max + opt.limit_margin});
    } else {
      ro.pos_window.push_back({-1e9, 1e9});
    }
  }
  ro.until = [&](double) {
    for (const auto& p : plans) {
      if (!p.settled()) return false;
    }
    return true;
  };
  const DataType type = opt.type;
  CommandFn fn = [&, type](size_t i, double t, const MotorState&, const MotorState& latest) {
    const double c = plans[i].command(t, latest);
    return pos_vel_acc(type, c, R.motors[i].vel_cmd, R.motors[i].acc_cmd);
  };
  R.run = run_pipelined(bus, motors, fn, ro);

  for (size_t i = 0; i < n; i++) {
    GoZeroMotor& g = R.motors[i];
    const auto& last = R.run->motors[i].last;
    if (last.position) g.final_error = *last.position - g.target;
    g.correction = plans[i].correction();
    g.settled = plans[i].settled();
  }
  if (R.run->stop == RunReport::Stop::Reached) {
    R.status = GoZeroResult::Status::Reached;
  } else {
    R.status = GoZeroResult::Status::Failed;
    R.detail = std::string(stop_name(R.run->stop)) + (R.run->stop_detail.empty() ? "" : " - " + R.run->stop_detail);
  }
  return R;
}

}  // namespace hts2
