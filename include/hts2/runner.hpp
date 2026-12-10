// Pipelined command loop for one or more verified motors (the 1 kHz structure).
//
// Every tick (1 / rate) one command per motor goes out in ONE write (or one write per motor with
// stagger_us); the loop never waits for replies.  The newest reply is the motor's current state.
// Latency, age and which requests were lost come from pairing replies with requests AFTER the run
// (pairing.hpp; the bus has no sequence numbers).  Loss is counted separately for the run phase and
// for the exit (brake / stop): the motors sometimes miss the first frame after a mode change.
//
// Safety, checked every tick on the newest state; any motor -> ALL motors leave the run phase:
//   |pos - start| > max_travel (off by default), outside the optional absolute position window (none by
//   default), |vel| > max_vel, |torque| > max_tqe (reported, or implied by an MIT command; off by default),
//   fault != 0, no new reply for max_stale_ticks ticks, an "ERR" line from the adapter, Ctrl-C.
// The run phase ends after `duration` (Stop::Done), or earlier when `until` returns true
// (Stop::Reached; with `until` set, reaching `duration` is Stop::Timeout).
// Exit sequence (always, also after a safety stop): BRAKE every tick until every |vel| < 0.02 turns/s
// or brake_s passed, then STOP (5 ticks), then drain, then query each motor and re-send stop one by one
// (send -> wait) until it reports mode stop (the firmware has no command watchdog: 2026-11-30).  Exceptions in the loop also try brake + stop.
//
// Optional watchdog probe (silence_s > 0): after the run phase NOTHING is sent for silence_s, then one
// query per motor shows whether the motor kept executing the last command (it has no watchdog) or not.
#pragma once

#include <atomic>
#include <chrono>
#include <cmath>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "hts2/adapter.hpp"
#include "hts2/motor.hpp"
#include "hts2/protocol.hpp"

namespace hts2 {

struct RunReport;

// Phase of a request / reply: the run phase, then the exit (brake -> stop), or the watchdog probe.
enum class Phase : uint8_t { Run = 0, Brake = 1, Stop = 2, Silence = 3 };

struct RunInfo {
  double rate = 0, duration = 0;
  std::vector<uint8_t> ids;
  std::vector<MotorState> start;  // start state of every motor (same order as ids)
};

// Watches a run while it happens (the live plot, live.hpp).  Times in s since the run phase started.
// on_begin / on_end are called by run_pipelined outside its timed loop.  on_tx / on_rx are called INSIDE
// the 1 kHz loop for every request and every reply: they must return within a microsecond or so and
// never block (no locks, no allocation, no I/O).  on_end gets nullptr + the message when the run threw.
class RunObserver {
 public:
  virtual ~RunObserver() = default;
  virtual void on_begin(const RunInfo&) {}
  virtual void on_tx(size_t /*motor*/, double /*t*/, Phase, const CommandValues&) {}
  virtual void on_rx(size_t /*motor*/, double /*t*/, Phase, const MotorState&) {}
  virtual void on_end(const RunReport* /*report*/, const std::string& /*error*/) {}
};

struct RunOptions {
  double rate = 1000;          // Hz
  double duration = 2;         // s of the run phase
  DataType type = DataType::Float;
  double max_travel = INFINITY;  // turns from the start position; INFINITY = no travel check (2026-12-01: no position limits)
  double max_vel = 0.3;            // turns / s
  int max_stale_ticks = 20;        // ticks without a new reply from a motor -> safety stop
  double brake_s = 0.5;
  double silence_s = 0;            // watchdog probe after the run phase (0 = off)
  std::string log_path;            // CSV of every reply ("" = none)
  const std::atomic<bool>* stop_flag = nullptr;
  // Per motor allowed raw position range [lo, hi] in turns (empty = no check besides max_travel).
  std::vector<std::pair<double, double>> pos_window;
  // > 0: write each motor's frame separately, motor i at tick + i * stagger_us.  Needed on the mjbots
  // fdcanusb: a motor misses a request that follows another frame on the bus too closely (README).
  // 0 = all motors in one write.
  double stagger_us = 0;
  // Checked every tick after the replies were processed (t = s since the run phase started).
  std::function<bool(double t)> until;
  // Per motor |torque| limit in Nm (empty = off; INFINITY = off for that motor), 2026-12-09.  Checked every
  // tick on the reported torque, and before sending on the torque an MIT (0x21) command implies at the newest
  // state: kp (p_ref - p) + kd (v_ref - v) + tqe.  The MIT frame itself has no torque limit, so with a large
  // kp a small error already gives a large torque.  Exceeded -> Stop::Torque (the command is not sent).
  std::vector<double> max_tqe;
  RunObserver* observer = nullptr;  // optional (live plot)
};

// Command for motor `index` at time t (s since the run phase started), given its start state and its
// newest state (a reply about two ticks old at 1 kHz).
using CommandFn = std::function<Command(size_t index, double t, const MotorState& start, const MotorState& latest)>;

struct MotorRunStats {
  uint8_t id = 0;
  MotorState start, last;
  double max_travel = 0;  // turns, largest |pos - start| during the run phase
  double max_abs_vel = 0;
  double tqe_min = 0, tqe_max = 0, tqe_sum = 0;
  uint64_t tqe_n = 0;
  std::map<uint8_t, uint64_t> modes;  // reply mode -> count (run phase)
  std::map<uint8_t, uint64_t> faults;
  // link (pipelined frames only; the sequential stop check at the end is not counted here)
  uint64_t sent = 0, received = 0;      // requests sent / replies received
  uint64_t sent_run = 0;                // requests of the run phase
  uint64_t lost_run = 0, lost_exit = 0;  // requests without a reply: run phase / brake + stop
  uint64_t lost_start = 0;              // part of lost_run in the first kStartTicks (mode switch)
  uint64_t unexpected = 0;              // replies no request fits
  std::vector<double> lost_at_s;        // send time of each lost request, s since the run started (first 50)
  std::vector<double> latency_us;       // run-phase requests
  std::map<int, uint64_t> age;          // run-phase requests; ticks, 1 = before this motor's next request
  uint64_t max_gap_ticks = 0;           // longest run of ticks without a new reply
  uint64_t lost() const { return lost_run + lost_exit; }
  // watchdog probe
  std::optional<double> silence_vel;  // turns / s averaged over the silence
  std::optional<uint8_t> silence_mode;
  // exit
  std::optional<uint8_t> final_mode;
  int stop_retries = 0;  // sequential stop re-sends needed after the pipelined stop (should be 0)
};

// The motor switches mode on the first command of a run (reply modes 0x05 / 0x06 for a few ms) and may
// miss a request meanwhile; losses in the first kStartTicks ticks are reported apart from the steady state.
constexpr int kStartTicks = 10;

// Everything that was sent and received, kept in memory for plots / analysis (times in s since the run
// phase started; negative = the start-state queries are not included, so all t >= ~0).
struct TraceRx {
  double t;
  Phase phase;
  int mode, fault;
  double pos, vel, tqe;  // turns, turns / s, Nm (raw motor values)
  double lat_us;         // NaN if no request fits (pairing.hpp)
  int age;               // ticks, 0 if unpaired
};
struct TraceTx {
  double t;
  Phase phase;
  CommandValues cmd;
};
struct MotorTrace {
  uint8_t id = 0;
  std::vector<TraceRx> rx;
  std::vector<TraceTx> tx;
  std::vector<double> lost_t;  // send time of every request without a reply
};
struct RunTrace {
  double rate = 0;
  double run_end = 0;  // s, when the run phase ended (exit starts)
  std::vector<MotorTrace> motors;
};

struct RunReport {
  enum class Stop { Done, Reached, Timeout, Interrupted, Travel, Limits, Speed, Fault, Stale, AdapterError, Torque };
  Stop stop = Stop::Done;
  std::string stop_detail;
  double rate = 0;
  uint64_t ticks = 0;  // run phase
  double seconds = 0;
  uint64_t late_sends = 0;  // tick sent > 25 % of a period late
  double max_send_delay_us = 0;
  std::vector<MotorRunStats> motors;
  std::string status_after;
  CanStatus after;
  uint64_t adapter_errors = 0;
  bool braked_to_rest = false;
  std::shared_ptr<const RunTrace> trace;  // always set by run_pipelined

  uint64_t lost_run() const;
  uint64_t lost_exit() const;
  uint64_t lost_start() const;
  // FAIL: a steady-state run request lost (after kStartTicks), adapter ERR, CAN errors.
  // WARN: lost only at the mode changes (start / exit), or late sends.
  const char* link_grade() const;
};

const char* stop_name(RunReport::Stop s);

// Motors must be verified (Motor::verify_identity) or this throws before anything is sent.
RunReport run_pipelined(Adapter& bus, std::vector<Motor*> motors, const CommandFn& command, const RunOptions& opt);

std::string format_link_report(const RunReport& r);
std::string format_motion_report(const RunReport& r);

}  // namespace hts2
