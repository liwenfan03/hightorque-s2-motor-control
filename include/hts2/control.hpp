// Phase 5: the four host controls on the 1 kHz pipelined loop (runner.hpp), 2026-12-01.
//
//   position   MIT 0x21: host-shaped p_ref / v_ref (vel-max, acc), friction feedforward, kp / kd.
//              (0x20 plans a stop at every target and lags 2-3 deg on a moving target.)
//   velocity   0x1E velocity + acceleration: host acceleration ramp, braking before the joint limits.
//   torque     0x1B: host clamp (max-tqe), optional damping, outward torque faded out near the limits.
//   impedance  MIT 0x21: kp / kd around the setpoint (ramped in over gain-ramp seconds).
//              The MIT frame has NO torque limit: the motor gives kp x error.  Guards: kp cap, gain ramp,
//              guard_tqe (host-side torque check every tick, 2026-12-09).
//              No position limits (user, 2026-12-01): no travel / start-distance check; joint limits only
//              if config [limits] has an entry (none now).
//
// Angles are degrees relative to the stored zero (zero.hpp, folded into +-180 deg); kp Nm/turn, kd
// Nm*s/turn (the motor's units).  A zero is required for every motor.  Joint limits are optional: without
// a config [limits] entry the joint is unbounded (2026-12-01: limits removed for now, user request).
// The library sets no thread priority (that belongs to the integration).
#pragma once

#include <atomic>
#include <functional>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include "hts2/adapter.hpp"
#include "hts2/config.hpp"
#include "hts2/motor.hpp"
#include "hts2/runner.hpp"
#include "hts2/zero.hpp"

namespace hts2 {

enum class ControlMode { Position, Velocity, Torque, Impedance };
const char* to_string(ControlMode m);
std::optional<ControlMode> parse_control_mode(const std::string& s);

// What the caller asks for at time t (s since the run started), per motor.
//   position / impedance: pos_deg (from the zero), vel_dps (feedforward), tqe_nm (feedforward)
//   velocity: vel_dps        torque: tqe_nm
struct Setpoint {
  double pos_deg = 0;
  double vel_dps = 0;
  double tqe_nm = 0;
};
using SetpointFn = std::function<Setpoint(size_t motor, double t)>;

struct MotorControlParams {
  double kp = 50;           // Nm/turn (position, impedance)
  double kd = 1;            // Nm*s/turn (position, impedance)
  double ff_tqe = 0;        // Nm, friction feedforward x tanh(v_ref / 0.005 r/s) (position; impedance optional)
  double vel_max_dps = 90;  // position: shaping limit
  double acc_dps2 = 360;    // position: shaping limit; velocity: host ramp and the 0x1E limit
  double lead_ms = 0.5;     // position: reference sent this much ahead (one-way bus delay)
  double max_tqe = 0.3;     // torque: host clamp (Nm)
  double damping = 0;       // torque: Nm*s/turn, minus damping x velocity
  double gain_ramp_s = 1;   // impedance: kp / kd from 0 to full
  double limit_zone_deg = 10;  // torque: outward torque fades to 0 over this zone before a limit
  double guard_tqe = INFINITY; // position / impedance: stop when |torque| (reported, or what the MIT command
                               // implies) exceeds this, Nm (runner max_tqe; 2026-12-09)
};

struct ControlSpec {
  ControlMode mode = ControlMode::Position;
  double rate = 1000;
  double duration = 10;  // s
  DataType type = DataType::Float;
  double stagger_us = 200;
  double safe_vel_dps = 180;   // any motor faster -> stop all
  double limit_margin_deg = 3; // stop when a joint goes this far past a limit
  double brake_s = 0.5;
  double skip_s = 0.2;         // error statistics ignore the first skip_s (mode switch)
  std::string log_path;
  const std::atomic<bool>* stop_flag = nullptr;
  RunObserver* observer = nullptr;  // optional (live plot)
  std::vector<MotorControlParams> motors;  // one per motor
};

struct ErrorStats {
  // position / impedance: deg (state - reference); velocity: deg/s; torque: Nm
  double rms = NAN, max = NAN, mean = NAN;
  double lag = NAN;  // position / impedance: mean error against the reference direction (> 0 = behind)
  size_t n = 0;
};

struct ControlReport {
  std::string refused;  // non-empty: nothing was moved, this is why
  std::optional<RunReport> run;
  std::vector<double> start_deg;  // joint angle (from the zero) at the start
  std::vector<ErrorStats> error;
};

// Blocking.  Motors must be verified.
ControlReport run_control(Adapter& bus, const std::vector<Motor*>& motors, const Config& cfg,
                          const std::string& zero_path, const ControlSpec& spec, const SetpointFn& setpoint);

std::string format_control_report(const ControlSpec& spec, const std::vector<Motor*>& motors, const ControlReport& r);

// ---- pure helpers (unit-tested) --------------------------------------------------------------------

// Position shaping: moves (p, v) toward a target (+ its velocity) with |v| <= vel_max and |dv| <= acc*dt,
// approaching so that it can stop exactly at the target (discrete braking v^2/2a + v dt/2 = distance).
// The target velocity is a feedforward: a target inside the limits is followed without lag.
class SetpointShaper {
 public:
  SetpointShaper(double p0, double vel_max, double acc) : p_(p0), vmax_(vel_max), acc_(acc) {}
  void step(double target, double target_vel, double dt);
  double p() const { return p_; }
  double v() const { return v_; }

 private:
  double p_, v_ = 0, vmax_, acc_;
};

// Velocity mode: largest speed toward a limit that can still stop before it with deceleration acc.
//   dist = distance left to the limit in the direction of motion (>= 0).
double limit_speed(double dist, double acc, double dt);

// Torque mode: scale of an outward torque at distance d (deg) inside a limit: 1 beyond the zone, 0 at the
// limit and outside.
double outward_scale(double dist_deg, double zone_deg);

// config/control.conf: [common] [common.<id>] [<mode>] [<mode>.<id>], key = value (option names).
// Lookup: command line (by the caller) > [mode.id] > [mode] > [common.id] > [common] > built-in default.
class ControlConfig {
 public:
  static ControlConfig parse(const std::string& text, const std::string& name, const std::vector<std::string>& known_keys);
  static ControlConfig load(const std::string& path, const std::vector<std::string>& known_keys);
  std::optional<std::string> get(const std::string& key, const std::string& mode, int id) const;
  std::string path;

 private:
  std::map<std::string, std::map<std::string, std::string>> sections_;
};

}  // namespace hts2
