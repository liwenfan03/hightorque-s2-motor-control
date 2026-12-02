// Host-side zero ("软件零位") and synchronized go-to-zero.  Ported from the 4438 / 5047 project
// (hightorque/zero.hpp, 2026-11-10); same logic, adapted to the S2 motors:
//   * zero file ~/.hightorque_s2/zero_positions.txt (the old motors use the same IDs: never mix the files),
//     each line also stores the motor MODEL, go-to-zero refuses a line whose model does not match
//   * joint limits from config/motors.conf [limits] (deg from the zero), strictly inside +-180 deg
//   * the move runs in the pipelined runner (runner.hpp) at 1 kHz with its safety checks and link report
//   * command mode 0x20 (pos-vel-acc) carries the host trajectory target every tick (old: case 7)
//
// Nothing is written to the motor's flash (the vendor rezero, 03 03 03, is never used here).
//
// Angles never compare raw positions directly: the joint angle is
//     offset = wrap(raw - zero)   folded into [-0.5, +0.5) turns,
// the same physical angle whatever whole turns the reading carries (a power cycle may change the turn
// count; to be measured on the S2 motors).  effective_zero() is the zero in the motor's current frame.
// This needs limits strictly inside +-180 deg, so a joint can never be half a turn from its zero.
//
// go_to_zero(): one minimum-jerk trajectory for all motors (start together, arrive together, peak
// velocity / acceleration within the options), then hold the zero with a slow host-side integral that
// removes the steady error left by static friction, until every motor is within tolerance and still
// for settle_s.  Then brake -> stop.  Any problem on any motor stops all of them.
#pragma once

#include <atomic>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "hts2/adapter.hpp"
#include "hts2/config.hpp"
#include "hts2/motor.hpp"
#include "hts2/runner.hpp"

namespace hts2 {

struct ZeroRecord {
  uint8_t id = 0;
  std::string model;      // model the motor reported when the zero was set
  double position = 0.0;  // raw motor position in turns (may carry whole turns)
  std::string time;       // local time "YYYY-MM-DD HH:MM:SS"
};

std::string default_zero_file();  // $HOME/.hightorque_s2/zero_positions.txt
// save_zero() replaces the line of that ID and keeps the others (atomic rename).
bool save_zero(const std::string& path, const ZeroRecord& record, std::string* error = nullptr);
std::optional<ZeroRecord> load_zero(const std::string& path, uint8_t id);
std::optional<ZeroRecord> parse_zero_line(const std::string& line);
std::string format_zero_line(const ZeroRecord& r);

double wrap_turns(double x);                              // into [-0.5, +0.5)
double effective_zero(double zero_raw, double pos_raw);  // zero_raw + n turns, nearest to pos_raw

// Allowed range relative to the zero, in turns; -0.5 < min < max < 0.5.
struct JointLimits {
  double min = 0.0;
  double max = 0.0;
};
// From config [limits] (deg).  nullopt if the ID has none; throws if they are not inside +-180 deg.
std::optional<JointLimits> joint_limits(const Config& cfg, uint8_t id);
bool within_limits(const JointLimits& lim, double zero_eff, double pos_raw, double margin = 0.0);
double clamp_to_limits(const JointLimits& lim, double zero_eff, double target_raw);

// Average `samples` position queries of a STILL motor (|vel| < 0.01 r/s, fault 0) and store them as the
// zero.  The motor must be verified (its model is stored with the zero).  Nothing is commanded.
std::optional<ZeroRecord> set_zero_here(Motor& motor, const std::string& path, DataType type, int samples = 20,
                                        std::string* error = nullptr);

// Minimum-jerk profile s(tau) = 10 tau^3 - 15 tau^4 + 6 tau^5, clamped to [0, 1].
double min_jerk(double tau);
// Shortest T with peak velocity (1.875 d / T) <= vel_max and peak acceleration (5.7735 d / T^2) <= acc.
double min_jerk_duration(double distance, double vel_max, double acc);

struct GoZeroOptions {
  double vel_max = 0.2;            // turns / s
  double acc = 0.5;                // turns / s^2
  double tolerance = 0.002;        // turns (0.72 deg)
  double settle_s = 0.3;           // within tolerance and still this long = reached
  double timeout_s = 15.0;         // after the planned move
  double rate = 1000.0;            // Hz
  DataType type = DataType::Float;
  bool check_limits = true;        // false (--force): no joint limit checks (still the short way)
  double limit_margin = 0.01;      // turns of slack on the limits (3.6 deg)
  double correction_rate = 0.5;    // 1/s, host integral on the target while still near the zero (0 = off)
  double correction_max = 0.03;    // turns (10.8 deg)
  double correction_capture = 0.05;  // turns (18 deg)
  double brake_s = 0.5;
  std::string log_path;
  const std::atomic<bool>* stop_flag = nullptr;
  RunObserver* observer = nullptr;  // optional (live plot)
};

// The trajectory + correction of one motor (pure: no I/O, used by go_to_zero and the tests).
class GoZeroPlan {
 public:
  GoZeroPlan(double start, double target, double duration, std::optional<JointLimits> limits, const GoZeroOptions& opt);
  // Commanded raw position at time t (s since the start), given the newest state.  Call once per tick
  // with increasing t; updates the correction and the settle state.
  double command(double t, const MotorState& latest);
  bool settled() const { return settled_; }
  double correction() const { return correction_; }
  double target() const { return target_; }

 private:
  double start_, target_, duration_;
  std::optional<JointLimits> limits_;
  GoZeroOptions opt_;
  double correction_ = 0.0;
  double last_t_ = 0.0;
  double in_tol_since_ = -1.0;
  bool settled_ = false;
};

struct GoZeroMotor {
  uint8_t id = 0;
  ZeroRecord zero;
  double start = 0.0;         // raw position before moving
  double target = 0.0;        // effective zero (raw, current frame)
  double start_offset = 0.0;  // start - target, turns in [-0.5, 0.5)
  double final_error = 0.0;   // final position - target, turns
  double correction = 0.0;
  double vel_cmd = 0.0, acc_cmd = 0.0;  // limits sent in every 0x20 frame
  bool settled = false;
};

struct GoZeroResult {
  enum class Status { Reached, NoZero, ModelMismatch, NoLimits, OutOfLimits, NoReply, NotVerified, Failed };
  Status status = Status::Failed;
  std::string detail;
  double planned_s = 0.0;
  std::vector<GoZeroMotor> motors;
  std::optional<RunReport> run;  // set once the move started
};
const char* to_string(GoZeroResult::Status s);

// Blocking.  Checks first (nothing is sent but queries): every motor verified, zero stored for its ID with
// the same model, motor inside its limits (if config [limits] has an entry and check_limits).  Then the move.
GoZeroResult go_to_zero(Adapter& bus, const std::vector<Motor*>& motors, const Config& cfg,
                        const std::string& zero_path, const GoZeroOptions& opt);

}  // namespace hts2
