#include "hts2/control.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <memory>
#include <sstream>
#include <stdexcept>

namespace hts2 {

const char* to_string(ControlMode m) {
  switch (m) {
    case ControlMode::Position: return "position";
    case ControlMode::Velocity: return "velocity";
    case ControlMode::Torque: return "torque";
    case ControlMode::Impedance: return "impedance";
  }
  return "?";
}

std::optional<ControlMode> parse_control_mode(const std::string& s) {
  if (s == "position") return ControlMode::Position;
  if (s == "velocity") return ControlMode::Velocity;
  if (s == "torque") return ControlMode::Torque;
  if (s == "impedance") return ControlMode::Impedance;
  return std::nullopt;
}

// ---- pure helpers ----------------------------------------------------------------------------------
namespace {
double brake_speed(double dist, double acc, double dt) {
  if (dist <= 0 || acc <= 0) return 0;
  return acc * (-dt / 2 + std::sqrt(dt * dt / 4 + 2 * dist / acc));  // v^2 / 2a + v dt / 2 = dist
}
}  // namespace

void SetpointShaper::step(double target, double target_vel, double dt) {
  const double e = target - p_;
  double vdes = target_vel + std::copysign(brake_speed(std::fabs(e), acc_, dt), e);
  vdes = std::clamp(vdes, -vmax_, vmax_);
  v_ += std::clamp(vdes - v_, -acc_ * dt, acc_ * dt);
  p_ += v_ * dt;
  // Arrived (crossed the target, speed already matches): snap instead of oscillating around it.
  const double e2 = target - p_;
  if ((e2 == 0 || (e2 > 0) != (e > 0)) && std::fabs(v_ - target_vel) <= acc_ * dt) {
    p_ = target;
    v_ = target_vel;
  }
}

double limit_speed(double dist, double acc, double dt) { return brake_speed(dist, acc, dt); }

double outward_scale(double dist_deg, double zone_deg) {
  if (dist_deg <= 0) return 0;
  if (zone_deg <= 0 || dist_deg >= zone_deg) return 1;
  return dist_deg / zone_deg;
}

// ---- control.conf ----------------------------------------------------------------------------------
namespace {
std::string trim(const std::string& s) {
  const auto a = s.find_first_not_of(" \t\r");
  if (a == std::string::npos) return "";
  const auto b = s.find_last_not_of(" \t\r");
  return s.substr(a, b - a + 1);
}
bool valid_section(const std::string& s) {
  const auto dot = s.find('.');
  const std::string base = s.substr(0, dot);
  if (base != "common" && !parse_control_mode(base)) return false;
  if (dot == std::string::npos) return true;
  const std::string id = s.substr(dot + 1);
  if (id.empty() || id.find_first_not_of("0123456789") != std::string::npos) return false;
  const int v = std::stoi(id);
  return v >= 1 && v <= 126;
}
}  // namespace

ControlConfig ControlConfig::parse(const std::string& text, const std::string& name,
                                   const std::vector<std::string>& known_keys) {
  ControlConfig c;
  c.path = name;
  std::istringstream in(text);
  std::string line, section;
  int n = 0;
  while (std::getline(in, line)) {
    n++;
    const std::string where = name + ":" + std::to_string(n);
    const auto hash = line.find('#');
    if (hash != std::string::npos) line = line.substr(0, hash);
    line = trim(line);
    if (line.empty()) continue;
    if (line.front() == '[') {
      if (line.back() != ']') throw std::runtime_error(where + ": bad section line");
      section = trim(line.substr(1, line.size() - 2));
      if (!valid_section(section)) {
        throw std::runtime_error(where + ": unknown section [" + section +
                                 "] (common, position, velocity, torque, impedance, optionally .<id>)");
      }
      c.sections_[section];
      continue;
    }
    const auto eq = line.find('=');
    if (eq == std::string::npos) throw std::runtime_error(where + ": expected key = value");
    if (section.empty()) throw std::runtime_error(where + ": key outside a section");
    const std::string key = trim(line.substr(0, eq)), value = trim(line.substr(eq + 1));
    if (std::find(known_keys.begin(), known_keys.end(), key) == known_keys.end()) {
      throw std::runtime_error(where + ": unknown key '" + key + "'");
    }
    if (value.empty()) throw std::runtime_error(where + ": empty value for '" + key + "'");
    c.sections_[section][key] = value;
  }
  return c;
}

ControlConfig ControlConfig::load(const std::string& path, const std::vector<std::string>& known_keys) {
  std::ifstream f(path);
  if (!f) throw std::runtime_error("cannot read " + path);
  std::stringstream ss;
  ss << f.rdbuf();
  return parse(ss.str(), path, known_keys);
}

std::optional<std::string> ControlConfig::get(const std::string& key, const std::string& mode, int id) const {
  std::vector<std::string> order;
  if (id > 0) order.push_back(mode + "." + std::to_string(id));
  order.push_back(mode);
  if (id > 0) order.push_back("common." + std::to_string(id));
  order.push_back("common");
  for (const auto& s : order) {
    const auto it = sections_.find(s);
    if (it == sections_.end()) continue;
    const auto k = it->second.find(key);
    if (k != it->second.end()) return k->second;
  }
  return std::nullopt;
}

// ---- the loop --------------------------------------------------------------------------------------
namespace {

struct Acc {
  double ss = 0, sum = 0, mx = 0, lag = 0;
  size_t n = 0, nl = 0;
  void add(double e, double ref_vel, bool directional) {
    ss += e * e;
    sum += e;
    mx = std::max(mx, std::fabs(e));
    n++;
    if (directional && std::fabs(ref_vel) > 1e-3) {
      lag += ref_vel > 0 ? -e : e;
      nl++;
    }
  }
  ErrorStats stats() const {
    ErrorStats s;
    s.n = n;
    if (n) {
      s.rms = std::sqrt(ss / n);
      s.max = mx;
      s.mean = sum / n;
    }
    if (nl) s.lag = lag / nl;
    return s;
  }
};

struct LoopState {
  std::vector<std::optional<SetpointShaper>> shaper;
  std::vector<double> v_cmd;  // velocity mode (turns/s)
  std::vector<bool> has_prev;
  std::vector<double> prev_ref, prev_ref_vel;  // reference sent last tick (turns, turns/s or Nm)
  std::vector<double> last_p, last_v, last_q;  // newest reply seen (duplicate detection)
  std::vector<Acc> err;
};

}  // namespace

ControlReport run_control(Adapter& bus, const std::vector<Motor*>& motors, const Config& cfg,
                          const std::string& zero_path, const ControlSpec& spec, const SetpointFn& setpoint) {
  ControlReport R;
  const size_t n = motors.size();
  if (n == 0) throw std::invalid_argument("run_control: no motors");
  if (spec.motors.size() != n) throw std::invalid_argument("run_control: one MotorControlParams per motor");
  if (spec.rate <= 0 || spec.rate > 1000) throw std::invalid_argument("rate must be in (0, 1000] Hz");
  const double dt = 1.0 / spec.rate;

  // Checks (queries only).
  std::vector<double> zero_eff(n);
  // No [limits] entry: unbounded (no clamp, no window, no braking / torque fade at a limit).
  std::vector<JointLimits> lim(n, JointLimits{-INFINITY, INFINITY});
  char b[256];
  for (size_t i = 0; i < n; i++) {
    Motor& m = *motors[i];
    if (!m.verified()) throw std::runtime_error("run_control: motor " + std::to_string(m.id()) + " is not verified");
    const auto z = load_zero(zero_path, m.id());
    if (!z) {
      R.refused = "ID " + std::to_string(m.id()) + ": no zero stored (s2_tool set-zero)";
      return R;
    }
    if (z->model != m.expected_model()) {
      R.refused = "ID " + std::to_string(m.id()) + ": the stored zero belongs to a '" + z->model + "'";
      return R;
    }
    const auto l = joint_limits(cfg, m.id());
    if (l) lim[i] = *l;
    const auto q = m.query(spec.type, Query::State);
    if (!q || !q->state.position) {
      R.refused = "ID " + std::to_string(m.id()) + ": no reply";
      return R;
    }
    zero_eff[i] = effective_zero(z->position, *q->state.position);
    const double off = *q->state.position - zero_eff[i];
    R.start_deg.push_back(360 * off);
    if (!within_limits(lim[i], zero_eff[i], *q->state.position)) {
      std::snprintf(b, sizeof(b), "ID %u at %+.1f deg is outside its limits %+.0f .. %+.0f deg (s2_tool go-zero)", m.id(),
                    360 * off, 360 * lim[i].min, 360 * lim[i].max);
      R.refused = b;
      return R;
    }
    if (spec.mode == ControlMode::Position || spec.mode == ControlMode::Impedance) {
      const Setpoint s0 = setpoint(i, 0);
      if (std::fabs(s0.pos_deg - 360 * off) > spec.max_start_deg) {
        std::snprintf(b, sizeof(b), "ID %u at %+.1f deg, first setpoint %+.1f deg: more than max-start-deg %.0f apart", m.id(),
                      360 * off, s0.pos_deg, spec.max_start_deg);
        R.refused = b;
        return R;
      }
    }
  }

  auto st = std::make_shared<LoopState>();
  st->shaper.resize(n);
  st->v_cmd.assign(n, 0);
  st->has_prev.assign(n, false);
  st->prev_ref.assign(n, 0);
  st->prev_ref_vel.assign(n, 0);
  st->last_p.assign(n, NAN);
  st->last_v.assign(n, NAN);
  st->last_q.assign(n, NAN);
  st->err.resize(n);

  const ControlSpec S = spec;  // the lambda outlives nothing, but keep a copy for clarity
  const DataType type = spec.type;
  const bool pos_like = spec.mode == ControlMode::Position || spec.mode == ControlMode::Impedance;

  CommandFn fn = [st, S, type, dt, zero_eff, lim, pos_like, &setpoint](size_t i, double t, const MotorState& s0,
                                                                       const MotorState& latest) -> Command {
    const MotorControlParams& P = S.motors[i];
    const double z = zero_eff[i], lo = z + lim[i].min, hi = z + lim[i].max;

    // Error of the newest state against the reference sent one tick earlier.
    if (latest.position && latest.velocity && latest.torque) {
      const bool fresh = *latest.position != st->last_p[i] || *latest.velocity != st->last_v[i] || *latest.torque != st->last_q[i];
      st->last_p[i] = *latest.position;
      st->last_v[i] = *latest.velocity;
      st->last_q[i] = *latest.torque;
      if (fresh && st->has_prev[i] && t >= S.skip_s) {
        double e = 0;
        if (pos_like) e = 360 * (*latest.position - st->prev_ref[i]);
        else if (S.mode == ControlMode::Velocity) e = 360 * (*latest.velocity - st->prev_ref[i]);
        else e = *latest.torque - st->prev_ref[i];
        st->err[i].add(e, st->prev_ref_vel[i], pos_like);
      }
    }

    const Setpoint sp = setpoint(i, t);
    st->has_prev[i] = true;
    switch (S.mode) {
      case ControlMode::Position: {
        if (!st->shaper[i]) st->shaper[i].emplace(*s0.position, P.vel_max_dps / 360, P.acc_dps2 / 360);
        const double target = std::clamp(z + sp.pos_deg / 360, lo, hi);
        st->shaper[i]->step(target, sp.vel_dps / 360, dt);
        const double p = st->shaper[i]->p(), v = st->shaper[i]->v();
        st->prev_ref[i] = p;
        st->prev_ref_vel[i] = v;
        return mit(type, p + v * P.lead_ms / 1000, v, sp.tqe_nm + P.ff_tqe * std::tanh(v / 0.005), P.kp, P.kd);
      }
      case ControlMode::Velocity: {
        const double acc = P.acc_dps2 / 360;
        double& v = st->v_cmd[i];
        v += std::clamp(sp.vel_dps / 360 - v, -acc * dt, acc * dt);
        const double pos = latest.position ? *latest.position : *s0.position;
        const double margin = 1.0 / 360;  // stop 1 deg before the limit
        if (v > 0) v = std::min(v, limit_speed(hi - margin - pos, acc, dt));
        if (v < 0) v = std::max(v, -limit_speed(pos - (lo + margin), acc, dt));
        st->prev_ref[i] = v;
        st->prev_ref_vel[i] = v;
        return vel_acc(type, v, acc);
      }
      case ControlMode::Torque: {
        double tau = sp.tqe_nm - P.damping * (latest.velocity ? *latest.velocity : 0.0);
        const double pos = latest.position ? *latest.position : *s0.position;
        if (tau > 0) tau *= outward_scale(360 * (hi - pos), P.limit_zone_deg);
        if (tau < 0) tau *= outward_scale(360 * (pos - lo), P.limit_zone_deg);
        tau = std::clamp(tau, -P.max_tqe, P.max_tqe);
        st->prev_ref[i] = tau;
        st->prev_ref_vel[i] = 0;
        return torque(type, tau);
      }
      case ControlMode::Impedance: {
        const double p = std::clamp(z + sp.pos_deg / 360, lo, hi), v = sp.vel_dps / 360;
        const double g = P.gain_ramp_s > 0 ? std::min(1.0, t / P.gain_ramp_s) : 1.0;
        st->prev_ref[i] = p;
        st->prev_ref_vel[i] = v;
        return mit(type, p, v, sp.tqe_nm + P.ff_tqe * std::tanh(v / 0.005), g * P.kp, g * P.kd);
      }
    }
    return brake(type);
  };

  RunOptions opt;
  opt.rate = spec.rate;
  opt.duration = spec.duration;
  opt.type = spec.type;
  opt.max_travel = 1.0;  // the joint limits are the bound here
  opt.max_vel = spec.safe_vel_dps / 360;
  opt.brake_s = spec.brake_s;
  opt.stagger_us = n > 1 ? spec.stagger_us : 0;
  opt.log_path = spec.log_path;
  opt.stop_flag = spec.stop_flag;
  for (size_t i = 0; i < n; i++) {
    const double m = spec.limit_margin_deg / 360;
    opt.pos_window.push_back({zero_eff[i] + lim[i].min - m, zero_eff[i] + lim[i].max + m});
  }
  R.run = run_pipelined(bus, motors, fn, opt);
  for (size_t i = 0; i < n; i++) R.error.push_back(st->err[i].stats());
  return R;
}

std::string format_control_report(const ControlSpec& spec, const std::vector<Motor*>& motors, const ControlReport& r) {
  std::string out;
  char b[320];
  const bool pos_like = spec.mode == ControlMode::Position || spec.mode == ControlMode::Impedance;
  const char* unit = pos_like ? "deg" : spec.mode == ControlMode::Velocity ? "deg/s" : "Nm";
  const char* what = pos_like ? "position - reference" : spec.mode == ControlMode::Velocity ? "velocity - command" : "torque - command";
  std::snprintf(b, sizeof(b), "control error (%s, after the first %.1f s):\n", what, spec.skip_s);
  out += b;
  for (size_t i = 0; i < r.error.size() && i < motors.size(); i++) {
    const ErrorStats& e = r.error[i];
    std::snprintf(b, sizeof(b), "  ID %u: start %+.2f deg | rms %.3f %s, max %.3f, mean %+.3f", motors[i]->id(),
                  i < r.start_deg.size() ? r.start_deg[i] : NAN, e.rms, unit, e.max, e.mean);
    out += b;
    if (pos_like) {
      std::snprintf(b, sizeof(b), ", mean lag %+.3f (> 0 = behind)", e.lag);
      out += b;
    }
    std::snprintf(b, sizeof(b), "  (%zu samples)\n", e.n);
    out += b;
  }
  return out;
}

}  // namespace hts2
