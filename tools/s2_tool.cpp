// s2_tool: read-only checks for HighTorque S2 motors (4530 / 5036), plus stop / brake.
//
//   s2_tool list                      adapter serial ports
//   s2_tool status                    adapter CAN controller state            (no CAN frame sent)
//   s2_tool adapter                   adapter settings: clock, bit rates, timing  (no CAN frame sent)
//   s2_tool scan [--max-id 126]       query 00 0B to every ID, then version + model of each one found
//   s2_tool version [--id 1,2]        firmware, hardware, model, and the identity check vs config
//   s2_tool query [--id 1,2] [--q state|temp|nomode|power] [--type float|int32|int16]
//   s2_tool query-all [--id 1,2]      every query code x every data type, raw + decoded
//                                     (checks the reply formats still marked "unverified")
//   s2_tool stop  [--id 1,2]          MODE_STOP (coast)    } identity check first: refused unless
//   s2_tool brake [--id 1,2]          MODE_BRAKE (damping) } the motor reports the model in the config
//
//   s2_tool case <name> --id 1[,2] [case parameters] [--duration 2] [--rate 1000]
//        MOVES THE MOTORS.  Pipelined loop (runner.hpp): the command every tick, safety checks every tick,
//        then brake -> stop.  Prints a motion report and a link report (loss, latency, age) at the end.
//        Values: one = all motors, or one per --id entry (e.g. --tqe 0.1,0.2).
//          brake                                   mode 0x18
//          torque      --tqe NM                    mode 0x1B   (|tqe| <= 1.0)
//          velocity    --vel R/S                   mode 0x1C   (|vel| <= 0.5)
//          vel-acc     --vel R/S --acc R/S2        mode 0x1E   (acc <= 5)
//          current     --cur A                     mode 0x1A   (|cur| <= 1.0, d = 0)
//          voltage     --volt V                    mode 0x19   (|volt| <= 1.0, d = 0)
//          pos-vel-acc --delta-deg D --vel V --acc A          mode 0x20   (|D| <= 36)
//          pos-vel-tqe --delta-deg D --vel V --max-tqe T      mode 0x1F   (|D| <= 36, T <= 1.0)
//          mit         --kp KP --kd KD [--delta-deg 0] [--vel 0] [--tqe 0]   mode 0x21   (kp <= 20, kd <= 2)
//          position    --delta-deg D               mode 0x1D   firmware max speed!  (|D| <= 10)
//          pos-vel     --delta-deg D --vel V       mode 0x1F without a torque limit (|D| <= 5)
//          sine        --amp-deg A --freq F        mode 0x20, target start + A sin(2 pi F t), amplitude ramped
//                                                  in over the first period (|A| <= 20, F <= 2 Hz, peak <= 0.3 r/s)
//                                                  vel / acc limits in the frame: 2x the peak of the sine
//          track       --amp-deg A --freq F --method pva|mit   the `sine` reference, two ways to follow it:
//                      pva: mode 0x20 with p_ref (the motor plans its own stop at every target: lags behind);
//                           [--acc A] overrides the acceleration limit in the frame (default 2x the peak)
//                      mit: mode 0x21 with p_ref(t + lead), v_ref(t + lead) and a friction feedforward
//                           --kp KP (<= 50 Nm/turn) --kd KD [--ff-tqe T (Nm, <= 0.3, x tanh(v_ref / 0.005))]
//                           [--lead-ms 0.5] (one-way bus delay)
//                      prints the tracking error p - p_ref per motor (after the first period: amplitude ramp)
//        targets are relative to the position at the start (no zero is stored for these motors yet)
//        safety: --max-vel 0.3 (r/s)  --max-stale 20 (ticks); no travel limit unless --max-travel-deg D is given
//                --brake 0.5 (s)  Ctrl-C = brake + stop
//        --silence S  (velocity / vel-acc only): after the run send NOTHING for S s, then query:
//                     shows whether the motor has a command watchdog
//        --log FILE (CSV of every reply)  --no-rt (real-time thread is on by default)
//
//   s2_tool control --mode position|velocity|torque|impedance --id 1[,2] [--profile hold|step|sine|square|file]
//                   [--amp A] [--freq F] [--center DEG] [--duration S] [mode parameters] [--log FILE]
//        --profile file --file CSV (position / impedance): replay a trajectory.  CSV: '#' comments, one header
//        line, then rows "t_s, pos_deg, vel_dps" with one pos / vel pair per motor in --id order (deg from the
//        zero); linear interpolation, first row before t = 0, last position (vel 0) after the end; --duration
//        defaults to the last t + 0.5 s.  |pos| <= 90 deg, |vel| <= 180 deg/s.  Refused unless every joint is within
//        3 deg of the first row (impedance has only the gain ramp to pull a joint in).
//        MOVES THE MOTORS.  Phase 5 controls (include/hts2/control.hpp) on the 1 kHz pipelined loop.
//        Defaults from config/control.conf (--control-config FILE); command line first.  Angles from the
//        stored zero; amp: deg (position / impedance), deg/s (velocity), Nm (torque); --center defaults to
//        where the joint is.  Prints the motion report, the control error and the link report.
//        kp <= 350 Nm/turn, kd <= 12 Nm*s/turn (2026-12-09, was 50 / 2); position / impedance runs stop when
//        |torque| > --guard-tqe (default 2 Nm; reported, or what the MIT command implies).
//
//   s2_tool kp-sweep --id 1|2 --kp 50,100,150,200 [--kd auto|LIST] [--inertia I] [--zeta 0.7] [--step-tqe 0.6]
//                    [--step-deg D]
//                    [--hold 1] [--amp-deg 5] [--freq 1] [--sine-s 3] [--gain-ramp 0.5] [--ff-tqe F]
//                    [--guard-tqe 1.5] [--max-temp 60] [--rest 1] [--keep-going] [--center DEG] [--dry-run]
//        MOVES THE MOTOR.  How large can kp be (include/hts2/sweep.hpp)?  One impedance run per kp level, in
//        the order given: a step, the step back, a sine; analysis of overshoot / settle, a fit of the
//        inertia and friction, hold noise (buzz), sine error, peak torque, temperature.  Stops at the first
//        level that is not OK.  kd auto = damping ratio --zeta on --inertia (kg m^2; default: the arm_ctrl
//        model, EMPTY end effector -- pass the real one with the tool mounted).  The step of each level asks
//        for the same spring torque kp x step = --step-tqe (Nm; 0.2 .. 5 deg), or --step-deg D at every level.
//        --dry-run prints the plan.  kp up to 1000 Nm/turn here (control: 350) to find where the joint stops being OK.
//        Every run is guarded: |torque| (reported or implied by the MIT command) > --guard-tqe -> brake + stop.
//        Results: logs/kp-sweep_<date>_<time>/ (summary.txt, summary.csv, one plot per level).
//
//   s2_tool test list | all | <name> [--id 1,2] [--out DIR]
//        MOVES THE MOTORS.  Fixed hardware tests with a PASS / WARN / FAIL verdict (tools/test_suite.hpp);
//        results (CSV, reports, summary.txt) in logs/test_<date>_<time>/ unless --out.
//
//   s2_tool set-zero --id 1[,2]       host-side zero: stop the motor, store where it is now (turn it by hand
//                                     first).  Nothing is written to the motor.  File: --zero-file, default
//                                     ~/.hightorque_s2/zero_positions.txt (also stores the model)
//   s2_tool zero [--id 1,2]           stored zero, where each motor is relative to it, limits   (queries only)
//   s2_tool go-zero --id 1[,2] [--vel 0.2] [--acc 0.5] [--tol-deg 0.72] [--settle 0.3] [--timeout 15]
//                   [--corr-rate 0.5] [--corr-max-deg 10.8] [--force] [--log FILE]
//        MOVES THE MOTORS to their zero: one synchronized minimum-jerk move (start together, arrive
//        together), then a slow host-side correction of the friction error, then brake -> stop.
//        Angles are relative to the zero folded into +-180 deg (whole turns in the reading do not matter).
//        Refuses without a stored zero of the same model, without config [limits] (unless --force), or
//        with a motor outside its limits.  Prints the plan and starts right away (no prompt; Ctrl-C =
//        brake + stop).
//
// Common: --port PATH  --config FILE (default config/motors.conf)  --type T  --brs  --timeout-ms 20
//         --adapter-timing (do not apply the config's sample points; default: apply them, RAM only)
//         --debug (print adapter lines)  --dry-run (print the frames, open nothing, send nothing)
//         --raw (print raw reply bytes)
// Default --id: every motor in the config.
//
// Only mode-0x00 queries are sent unless a command says otherwise (stop / brake).
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cstdarg>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <sstream>
#include <iostream>
#include <map>
#include <memory>
#include <random>
#include <string>
#include <thread>
#include <vector>

#include "cli.hpp"
#include "run_output.hpp"
#include "test_suite.hpp"
#include "hts2/adapter.hpp"
#include "hts2/config.hpp"
#include "hts2/control.hpp"
#include "hts2/motor.hpp"
#include "hts2/protocol.hpp"
#include "hts2/runner.hpp"
#include "hts2/sweep.hpp"
#include "hts2/zero.hpp"

#ifndef HTS2_SOURCE_DIR
#define HTS2_SOURCE_DIR "."
#endif

using namespace hts2;

namespace {

// printf to stdout and append to a report string (saved as report.txt).
std::string& say(std::string& out, const char* f, ...) __attribute__((format(printf, 2, 3)));
std::string& say(std::string& out, const char* f, ...) {
  char b[1024];
  va_list ap;
  va_start(ap, f);
  std::vsnprintf(b, sizeof(b), f, ap);
  va_end(ap);
  std::fputs(b, stdout);
  out += b;
  return out;
}
void say_str(std::string& out, const std::string& s) {
  std::cout << s;
  out += s;
}

const std::vector<std::string> kKnownOptions = {"port", "config", "type", "brs", "timeout-ms", "debug", "dry-run",
                                                "raw", "id", "q", "max-id", "adapter-timing",
                                                // case
                                                "duration", "rate", "tqe", "vel", "acc", "cur", "volt", "delta-deg",
                                                "max-tqe", "kp", "kd", "max-travel-deg", "max-vel", "max-stale",
                                                "brake", "silence", "log", "no-rt", "stagger-us", "amp-deg", "freq",
                                                "method", "ff-tqe", "lead-ms",
                                                // zero
                                                "zero-file", "tol-deg", "settle", "timeout", "corr-rate",
                                                "corr-max-deg", "force",
                                                // test
                                                "out",
                                                // control
                                                "mode", "profile", "amp", "center", "ramp", "vel-max", "damping", "no-plot",
                                                "gain-ramp", "limit-zone", "safe-vel", "control-config", "guard-tqe",
                                                "file",
                                                // kp-sweep
                                                "inertia", "zeta", "step-deg", "step-tqe", "hold", "sine-s", "max-temp", "rest",
                                                "keep-going", "noise-factor", "vel-floor", "tqe-floor", "max-overshoot",
                                                // live plot
                                                "no-live", "live-port", "no-open", "live"};

void usage() {
  std::cerr << "usage: s2_tool list|status|adapter|scan|version|query|query-all|stop|brake|live-demo [options]\n"
               "       s2_tool case <name> --id 1[,2] [parameters]   (moves motors; see the top of tools/s2_tool.cpp)\n"
               "       s2_tool test list | all | <name>             (moves motors; PASS / WARN / FAIL)\n"
               "       s2_tool control --mode ... | kp-sweep --id N --kp LIST   (moves motors; see tools/s2_tool.cpp)\n"
               "  --id 1,2  --q state|temp|nomode|power  --type float|int32|int16  --max-id 126\n"
               "  --port PATH  --config FILE  --brs  --timeout-ms 20  --debug  --dry-run  --raw\n";
}

Query parse_query(const std::string& s) {
  if (s.empty() || s == "state") return Query::State;
  if (s == "temp") return Query::StateTemp;
  if (s == "nomode") return Query::StateNoMode;
  if (s == "power") return Query::Power;
  throw std::runtime_error("unknown --q '" + s + "' (state, temp, nomode, power)");
}

const char* query_name(Query q) {
  switch (q) {
    case Query::State: return "state  0x0B";
    case Query::StateTemp: return "temp   0x0C";
    case Query::StateNoMode: return "nomode 0x0E";
    case Query::Power: return "power  0x0F";
    default: return "?";
  }
}

struct Ctx {
  std::unique_ptr<Adapter> bus;
  bool dry = false;
  bool raw = false;
  Config cfg;
  DataType type = DataType::Float;
  std::chrono::microseconds timeout{20000};
};

void print_reply(const Ctx& c, const Reply& r) {
  if (!r.parsed) {
    char b[32];
    std::snprintf(b, sizeof(b), "%x", r.frame.id);
    std::cout << "  (reply not understood) id " << b << " data " << to_hex(r.frame.data) << "\n";
    return;
  }
  std::cout << format_state(r.state);
  if (!r.matches) std::cout << "   <-- does not match the request (query / type)";
  std::cout << "\n";
  if (c.raw) {
    char b[32];
    std::snprintf(b, sizeof(b), "%x", r.frame.id);
    std::cout << "      raw: id " << b << "  " << r.frame.data.size() << " B  " << to_hex(r.frame.data) << "\n";
  }
}

void explain_no_reply(Ctx& c, int id) {
  std::string status;
  const bool off = c.bus->bus_off(&status);
  std::cout << "ID " << id << ": no reply within " << c.timeout.count() / 1000.0 << " ms   (adapter: " << status
            << (off ? "  <-- BUS-OFF" : "") << ")\n";
  if (off) {
    std::cout << "  the adapter went bus-off; restarting its CAN controller.  Check wiring / termination,\n"
                 "  and do not use --brs until the timing test passed.\n";
    c.bus->restart_can();
  }
}

// Send one command (or print it with --dry-run).  Returns the reply.
std::optional<Reply> run(Ctx& c, Motor& m, const Command& cmd) {
  if (c.dry) {
    std::cout << "  would send: " << c.bus->format_send(m.frame(cmd));
    return std::nullopt;
  }
  return m.request(cmd);
}

std::vector<int> ids_from(const cli::Args& a, const Config& cfg) {
  if (a.has("id")) return cli::parse_id_list(a.str("id"));
  std::vector<int> ids;
  for (const auto& [id, model] : cfg.models) ids.push_back(id);
  if (ids.empty()) throw std::runtime_error("no --id given and no [motors] in " + cfg.path);
  return ids;
}

int cmd_scan(Ctx& c, const cli::Args& a) {
  const int max_id = static_cast<int>(a.num("max-id", kMaxId));
  if (max_id < 1 || max_id > kMaxId) throw std::runtime_error("--max-id must be 1..126");
  std::vector<int> found;
  for (int id = 1; id <= max_id; id++) {
    Motor m(*c.bus, static_cast<uint8_t>(id), {std::chrono::milliseconds(10)});
    if (c.dry) {
      if (id <= 3 || id == max_id) run(c, m, query(c.type, Query::State));
      if (id == 4 && max_id > 4) std::cout << "  ... (same for every ID up to " << max_id << ")\n";
      continue;
    }
    auto r = m.query(c.type, Query::State);
    if (!r) continue;
    found.push_back(id);
    print_reply(c, *r);
  }
  if (c.dry) return 0;
  for (int id : found) {
    Motor m(*c.bus, static_cast<uint8_t>(id), {c.timeout});
    const auto fw = m.fw_version();
    const auto hw = m.hw_version();
    const auto model = m.model();
    std::cout << "ID " << id << ": model " << (model ? *model : "?") << ", firmware " << (fw ? fw->str() : "?")
              << ", hardware " << (hw ? hw->str() : "?") << "\n";
  }
  std::cout << found.size() << " motor(s) found (IDs 1.." << max_id << ")\n";
  return found.empty() ? 1 : 0;
}

int cmd_version(Ctx& c, const std::vector<int>& ids) {
  int bad = 0;
  for (int id : ids) {
    Motor m(*c.bus, static_cast<uint8_t>(id), {c.timeout});
    if (c.dry) {
      run(c, m, fw_version());
      run(c, m, hw_version());
      run(c, m, model());
      continue;
    }
    const auto fw = m.fw_version();
    const auto hw = m.hw_version();
    const auto model = m.model();
    if (!fw && !hw && !model) {
      explain_no_reply(c, id);
      bad++;
      continue;
    }
    const auto it = c.cfg.models.find(static_cast<uint8_t>(id));
    std::string check;
    if (it == c.cfg.models.end()) {
      check = "NOT IN CONFIG (motion commands will be refused)";
      bad++;
    } else if (model && *model == it->second) {
      check = "OK (matches config)";
    } else {
      check = "MISMATCH: config expects " + it->second + " (motion commands will be refused)";
      bad++;
    }
    std::cout << "ID " << id << ": model " << (model ? *model : "?") << ", firmware " << (fw ? fw->str() : "?")
              << ", hardware " << (hw ? hw->str() : "?") << "   identity " << check << "\n";
  }
  return bad ? 1 : 0;
}

int cmd_query(Ctx& c, const std::vector<int>& ids, Query q) {
  int bad = 0;
  for (int id : ids) {
    Motor m(*c.bus, static_cast<uint8_t>(id), {c.timeout});
    auto r = run(c, m, query(c.type, q));
    if (c.dry) continue;
    if (!r) {
      explain_no_reply(c, id);
      bad++;
      continue;
    }
    print_reply(c, *r);
    if (!r->matches) bad++;
  }
  return bad ? 1 : 0;
}

int cmd_query_all(Ctx& c, const std::vector<int>& ids) {
  int bad = 0;
  c.raw = true;
  for (int id : ids) {
    Motor m(*c.bus, static_cast<uint8_t>(id), {c.timeout});
    std::cout << "=== ID " << id << " ===\n";
    for (const Command& cmd : {fw_version(), hw_version(), model()}) {
      auto r = run(c, m, cmd);
      if (c.dry) continue;
      if (!r) {
        std::cout << "  " << to_hex(cmd.data) << ": no reply\n";
        bad++;
        continue;
      }
      std::cout << "  ";
      print_reply(c, *r);
    }
    for (Query q : {Query::State, Query::StateTemp, Query::StateNoMode, Query::Power}) {
      for (DataType t : {DataType::Float, DataType::Int32, DataType::Int16}) {
        std::cout << "  " << query_name(q) << " " << type_name(t) << ": ";
        auto r = run(c, m, query(t, q));
        if (c.dry) continue;
        if (!r) {
          if (q == Query::Power) {
            std::cout << "no reply (expected: firmware 0.6.0 does not support 0x0F)\n";
          } else {
            std::cout << "no reply\n";
            bad++;
          }
          continue;
        }
        print_reply(c, *r);
        if (!r->matches) bad++;
      }
    }
  }
  return bad ? 1 : 0;
}

int cmd_stop_brake(Ctx& c, const std::vector<int>& ids, bool brake_mode) {
  int bad = 0;
  for (int id : ids) {
    Motor m(*c.bus, static_cast<uint8_t>(id), {c.timeout});
    const auto it = c.cfg.models.find(static_cast<uint8_t>(id));
    if (it == c.cfg.models.end()) {
      std::cout << "ID " << id << ": refused, not in " << c.cfg.path << " [motors]\n";
      bad++;
      continue;
    }
    m.set_expected_model(it->second);
    const Command cmd = brake_mode ? brake(c.type) : stop(c.type);
    if (c.dry) {
      run(c, m, model());
      std::cout << "  (identity check: the model reply must be " << it->second << ", otherwise nothing more is sent)\n";
      std::cout << "  would send: " << c.bus->format_send(m.frame(cmd));
      continue;
    }
    std::string reported;
    if (!m.verify_identity(&reported)) {
      std::cout << "ID " << id << ": refused, motor reports model '" << reported << "', config expects '" << it->second
                << "'\n";
      bad++;
      continue;
    }
    auto r = m.request(cmd);
    if (!r) {
      explain_no_reply(c, id);
      bad++;
      continue;
    }
    std::cout << (brake_mode ? "brake " : "stop  ");
    print_reply(c, *r);
  }
  return bad ? 1 : 0;
}

int cmd_adapter(Ctx& c) {
  if (c.dry) {
    std::cout << "  (adapter: only conf get / can status, nothing to send on the bus)\n";
    return 0;
  }
  for (const char* key : {"clock.can_hz", "can.bitrate", "can.fd_bitrate", "can.bitrate_switch", "can.fdcan_frame",
                          "can.automatic_retransmission", "can.termination", "can.autostart"}) {
    std::cout << key << " = " << c.bus->conf_get(key) << "\n";
  }
  BitTiming nom, dat;
  c.bus->get_bit_timing(nom, dat);
  const double clk = c.bus->can_clock_hz();
  auto show = [&](const char* name, const BitTiming& t) {
    std::cout << name << ": prescaler " << t.prescaler << ", sjw " << t.sjw << ", seg1 " << t.seg1 << ", seg2 " << t.seg2;
    if (t.automatic()) {
      std::cout << "  (automatic: the adapter picks the sample point itself)\n";
    } else {
      std::printf("  -> %.0f bit/s, %d tq, sample point %.1f %%\n", t.bitrate(clk), t.quanta(), 100 * t.sample_point());
    }
  };
  show("nominal", nom);
  show("data   ", dat);
  std::string status;
  c.bus->bus_off(&status);
  std::cout << "can status: " << status << "\n";
  return 0;
}

// ---- case runner ---------------------------------------------------------------------------------
// Hard limits for the first tests.  Raise them here (on purpose, in code) when a test needs more.
constexpr double kCapTqe = 1.0;        // Nm
constexpr double kCapVel = 0.5;        // turns / s
constexpr double kCapAcc = 5.0;        // turns / s^2
constexpr double kCapCur = 1.0;        // A
constexpr double kCapVolt = 1.0;       // V (2026-12-01: 0.5 V from standstill already gave a 1.3 Nm spike on 5036)
constexpr double kCapDeltaDeg = 36.0;  // deg, modes with a speed limit
constexpr double kCapKp = 20.0;
constexpr double kCapKd = 2.0;
constexpr double kCapMaxVel = 1.0;     // turns / s, the safety threshold itself
constexpr double kCapDuration = 30.0;  // s
constexpr double kCapSilence = 2.0;    // s

// One value for all motors, or one per motor ("0.1,0.2").
std::vector<double> values(const cli::Args& a, const std::string& key, size_t n, std::optional<double> def,
                           const std::string& case_name) {
  if (!a.has(key)) {
    if (!def) throw std::runtime_error("case " + case_name + " needs --" + key);
    return std::vector<double>(n, *def);
  }
  std::vector<double> v;
  std::stringstream ss(a.str(key));
  std::string item;
  while (std::getline(ss, item, ',')) {
    char* end = nullptr;
    const double x = std::strtod(item.c_str(), &end);
    if (item.empty() || !end || *end || !std::isfinite(x)) throw std::runtime_error("--" + key + ": bad number '" + item + "'");
    v.push_back(x);
  }
  if (v.size() == 1) v.resize(n, v[0]);
  if (v.size() != n) throw std::runtime_error("--" + key + ": give one value or one per --id entry");
  return v;
}

void cap(const std::vector<double>& v, double limit, const std::string& key, bool positive_only = false) {
  for (double x : v) {
    if (std::fabs(x) > limit) {
      throw std::runtime_error("--" + key + " " + std::to_string(x) + " is above the hard limit " + std::to_string(limit) +
                               " (tools/s2_tool.cpp kCap...)");
    }
    if (positive_only && x < 0) throw std::runtime_error("--" + key + " must be >= 0");
  }
}

struct TrackStats {
  std::vector<double> skip_s;                   // per motor: ignore the amplitude ramp
  std::vector<std::vector<double>> err, lag;    // turns
  std::vector<double> last_pos, last_vel, last_tqe;
};

int cmd_case(Ctx& c, const cli::Args& a, const std::vector<int>& ids) {
  if (a.positional().size() != 2) throw std::runtime_error("usage: s2_tool case <name> --id 1[,2] [parameters]");
  const std::string name = a.positional()[1];
  const size_t n = ids.size();
  const DataType t = c.type;

  RunOptions opt;
  opt.type = t;
  opt.rate = a.num("rate", 1000);
  opt.duration = a.num("duration", 2);
  opt.max_travel = a.has("max-travel-deg") ? a.num("max-travel-deg", 0) / 360 : INFINITY;  // default: no travel limit
  opt.max_vel = a.num("max-vel", 0.3);
  opt.max_stale_ticks = static_cast<int>(a.num("max-stale", 20));
  opt.brake_s = a.num("brake", 0.5);
  opt.silence_s = a.num("silence", 0);
  opt.log_path = a.str("log");
  cli::prepare_log(opt.log_path);
  opt.stop_flag = &cli::g_stop;
  opt.stagger_us = n > 1 ? a.num("stagger-us", c.cfg.stagger_us) : 0;  // default: config [bus] stagger_us
  if (opt.stagger_us < 0 || opt.stagger_us > 0.8e6 / opt.rate / std::max<size_t>(n, 1)) {
    throw std::runtime_error("--stagger-us must fit all motors into one period");
  }
  if (opt.duration <= 0 || opt.duration > kCapDuration) throw std::runtime_error("--duration must be in (0, 30] s");
  if (opt.rate < 10 || opt.rate > 1000) throw std::runtime_error("--rate must be 10..1000 Hz");
  if (!(opt.max_travel > 0)) throw std::runtime_error("--max-travel-deg must be > 0");
  if (opt.max_vel <= 0 || opt.max_vel > kCapMaxVel) throw std::runtime_error("--max-vel must be in (0, 1] r/s");
  if (opt.silence_s < 0 || opt.silence_s > kCapSilence) throw std::runtime_error("--silence must be 0..2 s");
  if (opt.silence_s > 0 && name != "velocity" && name != "vel-acc") {
    throw std::runtime_error("--silence (watchdog probe) is only allowed for velocity / vel-acc");
  }

  CommandFn fn;
  std::string desc;
  std::shared_ptr<TrackStats> track;  // set by the track case
  auto deg_check = [&](const std::vector<double>& d, double limit) { cap(d, limit, "delta-deg"); };
  if (name == "brake") {
    fn = [t](size_t, double, const MotorState&, const MotorState&) { return brake(t); };
    desc = "brake (0x18)";
  } else if (name == "torque") {
    const auto v = values(a, "tqe", n, std::nullopt, name);
    cap(v, kCapTqe, "tqe");
    fn = [t, v](size_t i, double, const MotorState&, const MotorState&) { return torque(t, v[i]); };
    desc = "torque (0x1B), tqe " + a.str("tqe") + " Nm";
  } else if (name == "velocity" || name == "vel-acc") {
    const auto v = values(a, "vel", n, std::nullopt, name);
    cap(v, kCapVel, "vel");
    for (double x : v) {
      if (std::fabs(x) >= opt.max_vel) throw std::runtime_error("--vel must be below --max-vel");
    }
    if (name == "velocity") {
      fn = [t, v](size_t i, double, const MotorState&, const MotorState&) { return velocity(t, v[i]); };
      desc = "velocity (0x1C), vel " + a.str("vel") + " r/s";
    } else {
      const auto acc = values(a, "acc", n, std::nullopt, name);
      cap(acc, kCapAcc, "acc", true);
      fn = [t, v, acc](size_t i, double, const MotorState&, const MotorState&) { return vel_acc(t, v[i], acc[i]); };
      desc = "vel-acc (0x1E), vel " + a.str("vel") + " r/s, acc " + a.str("acc") + " r/s^2";
    }
  } else if (name == "current") {
    const auto v = values(a, "cur", n, std::nullopt, name);
    cap(v, kCapCur, "cur");
    fn = [t, v](size_t i, double, const MotorState&, const MotorState&) { return current(t, v[i]); };
    desc = "current (0x1A), q " + a.str("cur") + " A";
  } else if (name == "voltage") {
    const auto v = values(a, "volt", n, std::nullopt, name);
    cap(v, kCapVolt, "volt");
    fn = [t, v](size_t i, double, const MotorState&, const MotorState&) { return voltage(t, v[i]); };
    desc = "voltage (0x19), q " + a.str("volt") + " V";
  } else if (name == "pos-vel-acc") {
    const auto d = values(a, "delta-deg", n, std::nullopt, name);
    const auto v = values(a, "vel", n, std::nullopt, name);
    const auto acc = values(a, "acc", n, std::nullopt, name);
    deg_check(d, kCapDeltaDeg);
    cap(v, kCapVel, "vel", true);
    cap(acc, kCapAcc, "acc", true);
    fn = [t, d, v, acc](size_t i, double, const MotorState& s0, const MotorState&) {
      return pos_vel_acc(t, *s0.position + d[i] / 360, v[i], acc[i]);
    };
    desc = "pos-vel-acc (0x20), delta " + a.str("delta-deg") + " deg, vel " + a.str("vel") + ", acc " + a.str("acc");
  } else if (name == "pos-vel-tqe") {
    const auto d = values(a, "delta-deg", n, std::nullopt, name);
    const auto v = values(a, "vel", n, std::nullopt, name);
    const auto mt = values(a, "max-tqe", n, std::nullopt, name);
    deg_check(d, kCapDeltaDeg);
    cap(v, kCapVel, "vel", true);
    cap(mt, kCapTqe, "max-tqe", true);
    fn = [t, d, v, mt](size_t i, double, const MotorState& s0, const MotorState&) {
      return pos_vel_tqe(t, *s0.position + d[i] / 360, v[i], mt[i]);
    };
    desc = "pos-vel-tqe (0x1F), delta " + a.str("delta-deg") + " deg, vel " + a.str("vel") + ", max tqe " + a.str("max-tqe");
  } else if (name == "mit") {
    const auto d = values(a, "delta-deg", n, 0.0, name);
    const auto v = values(a, "vel", n, 0.0, name);
    const auto tq = values(a, "tqe", n, 0.0, name);
    const auto kp = values(a, "kp", n, std::nullopt, name);
    const auto kd = values(a, "kd", n, std::nullopt, name);
    deg_check(d, kCapDeltaDeg);
    cap(v, kCapVel, "vel");
    cap(tq, kCapTqe, "tqe");
    cap(kp, kCapKp, "kp", true);
    cap(kd, kCapKd, "kd", true);
    fn = [t, d, v, tq, kp, kd](size_t i, double, const MotorState& s0, const MotorState&) {
      return mit(t, *s0.position + d[i] / 360, v[i], tq[i], kp[i], kd[i]);
    };
    desc = "mit (0x21), kp " + a.str("kp") + ", kd " + a.str("kd") + ", delta " + a.str("delta-deg", "0") + " deg, vel " +
           a.str("vel", "0") + ", tqe " + a.str("tqe", "0");
  } else if (name == "position") {
    const auto d = values(a, "delta-deg", n, std::nullopt, name);
    deg_check(d, 10.0);
    fn = [t, d](size_t i, double, const MotorState& s0, const MotorState&) { return position(t, *s0.position + d[i] / 360); };
    desc = "position (0x1D, firmware max speed), delta " + a.str("delta-deg") + " deg";
  } else if (name == "pos-vel") {
    const auto d = values(a, "delta-deg", n, std::nullopt, name);
    const auto v = values(a, "vel", n, std::nullopt, name);
    deg_check(d, 5.0);
    cap(v, kCapVel, "vel", true);
    fn = [t, d, v](size_t i, double, const MotorState& s0, const MotorState&) {
      return pos_vel_tqe(t, *s0.position + d[i] / 360, v[i], std::nullopt);
    };
    desc = "pos-vel (0x1F, NO torque limit), delta " + a.str("delta-deg") + " deg, vel " + a.str("vel");
  } else if (name == "sine") {
    const auto amp = values(a, "amp-deg", n, std::nullopt, name);
    const auto f = values(a, "freq", n, std::nullopt, name);
    deg_check(amp, 20.0);
    cap(f, 2.0, "freq", true);
    std::vector<double> vlim, alim;
    for (size_t i = 0; i < n; i++) {
      if (f[i] <= 0) throw std::runtime_error("--freq must be > 0");
      const double w = 2 * M_PI * f[i];
      const double peak_v = std::fabs(amp[i]) / 360 * w;
      if (peak_v > 0.3) throw std::runtime_error("sine: peak velocity " + std::to_string(peak_v) + " r/s > 0.3");
      vlim.push_back(std::min(kCapVel, 2 * peak_v + 0.02));
      alim.push_back(std::min(kCapAcc, 2 * peak_v * w + 0.2));
    }
    fn = [t, amp, f, vlim, alim](size_t i, double tt, const MotorState& s0, const MotorState&) {
      const double ramp = std::min(1.0, tt * f[i]);  // amplitude 0 -> A over the first period
      const double target = *s0.position + ramp * amp[i] / 360 * std::sin(2 * M_PI * f[i] * tt);
      return pos_vel_acc(t, target, vlim[i], alim[i]);
    };
    desc = "sine (0x20), amp " + a.str("amp-deg") + " deg, freq " + a.str("freq") + " Hz";
  } else if (name == "track") {
    const auto amp = values(a, "amp-deg", n, std::nullopt, name);
    const auto f = values(a, "freq", n, std::nullopt, name);
    deg_check(amp, 20.0);
    cap(f, 2.0, "freq", true);
    for (size_t i = 0; i < n; i++) {
      if (f[i] <= 0) throw std::runtime_error("--freq must be > 0");
      const double peak_v = std::fabs(amp[i]) / 360 * 2 * M_PI * f[i];
      if (peak_v > 0.25) throw std::runtime_error("track: peak velocity " + std::to_string(peak_v) + " r/s > 0.25");
    }
    const std::string method = a.str("method", "");
    // Reference: start + r(t) A sin(w t), r ramps 0 -> 1 over the first period (velocity 0 at t = 0).
    auto ref = [amp, f](size_t i, double s0, double tt, double* vel) {
      const double A = amp[i] / 360, w = 2 * M_PI * f[i], T = 1.0 / f[i];
      const double r = tt < T ? tt / T : 1.0, dr = tt < T ? 1.0 / T : 0.0;
      if (vel) *vel = A * (dr * std::sin(w * tt) + r * w * std::cos(w * tt));
      return s0 + r * A * std::sin(w * tt);
    };
    track = std::make_shared<TrackStats>();
    track->skip_s.resize(n);
    track->err.resize(n);
    track->lag.resize(n);
    track->last_pos.assign(n, NAN);
    track->last_vel.assign(n, NAN);
    track->last_tqe.assign(n, NAN);
    for (size_t i = 0; i < n; i++) track->skip_s[i] = 1.0 / f[i];
    // Error of the newest state against the reference at the time the motor measured it: the newest
    // reply (age 1) answers the previous tick, measured about latency / 2 after that send.
    const double state_delay = 1.0 / opt.rate - 0.0003;
    auto record = [track, ref, state_delay](size_t i, double tt, const MotorState& s0, const MotorState& latest) {
      // Same reply as last tick (no new one arrived): position, velocity and torque all identical.
      // Position alone repeats while the motor sticks at a reversal.
      if (!latest.position) return;
      const double v_now = latest.velocity ? *latest.velocity : NAN, q_now = latest.torque ? *latest.torque : NAN;
      if (*latest.position == track->last_pos[i] && v_now == track->last_vel[i] && q_now == track->last_tqe[i]) return;
      track->last_pos[i] = *latest.position;
      track->last_vel[i] = v_now;
      track->last_tqe[i] = q_now;
      const double ts = tt - state_delay;
      if (ts < track->skip_s[i]) return;
      double v = 0;
      const double e = *latest.position - ref(i, *s0.position, ts, &v);
      track->err[i].push_back(e);
      if (std::fabs(v) > 1e-3) track->lag[i].push_back(v > 0 ? -e : e);  // > 0 = behind the reference
    };
    if (method == "pva") {
      std::vector<double> vlim, alim;
      std::optional<std::vector<double>> acc_over;
      if (a.has("acc")) {
        acc_over = values(a, "acc", n, std::nullopt, name);
        cap(*acc_over, kCapAcc, "acc", true);
      }
      for (size_t i = 0; i < n; i++) {
        const double w = 2 * M_PI * f[i];
        const double peak_v = std::fabs(amp[i]) / 360 * w;
        vlim.push_back(std::min(kCapVel, 2 * peak_v + 0.02));
        alim.push_back(acc_over ? (*acc_over)[i] : std::min(kCapAcc, 2 * peak_v * w + 0.2));
      }
      fn = [t, ref, record, vlim, alim](size_t i, double tt, const MotorState& s0, const MotorState& latest) {
        record(i, tt, s0, latest);
        return pos_vel_acc(t, ref(i, *s0.position, tt, nullptr), vlim[i], alim[i]);
      };
      desc = "track (0x20 pva), amp " + a.str("amp-deg") + " deg, freq " + a.str("freq") + " Hz";
    } else if (method == "mit") {
      const auto kp = values(a, "kp", n, std::nullopt, name);
      const auto kd = values(a, "kd", n, std::nullopt, name);
      const auto ff = values(a, "ff-tqe", n, 0.0, name);
      cap(kp, 50.0, "kp", true);
      cap(kd, kCapKd, "kd", true);
      cap(ff, 0.3, "ff-tqe", true);
      const double lead = a.num("lead-ms", 0.5) / 1000;
      if (lead < 0 || lead > 0.005) throw std::runtime_error("--lead-ms must be 0..5");
      fn = [t, ref, record, kp, kd, ff, lead](size_t i, double tt, const MotorState& s0, const MotorState& latest) {
        record(i, tt, s0, latest);
        double v = 0;
        const double p = ref(i, *s0.position, tt + lead, &v);
        return mit(t, p, v, ff[i] * std::tanh(v / 0.005), kp[i], kd[i]);
      };
      desc = "track (0x21 mit), amp " + a.str("amp-deg") + " deg, freq " + a.str("freq") + " Hz, kp " + a.str("kp") +
             ", kd " + a.str("kd") + ", ff " + a.str("ff-tqe", "0") + " Nm, lead " + a.str("lead-ms", "0.5") + " ms";
    } else {
      throw std::runtime_error("track needs --method pva or --method mit");
    }
  } else {
    throw std::runtime_error("unknown case '" + name +
                             "' (brake, torque, velocity, vel-acc, current, voltage, pos-vel-acc, pos-vel-tqe, mit, "
                             "position, pos-vel, sine, track)");
  }

  std::string report;
  std::string id_list;
  for (int id : ids) id_list += " " + std::to_string(id);
  const std::string travel = std::isfinite(opt.max_travel) ? "max travel " + std::to_string(360 * opt.max_travel).substr(0, 5) + " deg"
                                                             : std::string("no travel limit");
  say(report, "case %s on ID%s  |  %s, %.0f Hz, %.1f s, %s, max vel %.2f r/s%s\n", desc.c_str(), id_list.c_str(), type_name(t),
      opt.rate, opt.duration, travel.c_str(), opt.max_vel,
      opt.silence_s > 0 ? (", then " + std::to_string(opt.silence_s).substr(0, 3) + " s silence").c_str() : "");
  const std::string header = report;

  std::vector<std::unique_ptr<Motor>> owned;
  std::vector<Motor*> motors;
  for (int id : ids) {
    const auto it = c.cfg.models.find(static_cast<uint8_t>(id));
    if (it == c.cfg.models.end()) throw std::runtime_error("ID " + std::to_string(id) + " is not in " + c.cfg.path);
    owned.push_back(std::make_unique<Motor>(*c.bus, static_cast<uint8_t>(id), Motor::Options{c.timeout}));
    owned.back()->set_expected_model(it->second);
    motors.push_back(owned.back().get());
  }

  if (c.dry) {
    MotorState s0;
    s0.position = 0.0;
    for (size_t i = 0; i < n; i++) {
      std::cout << "ID " << ids[i] << ":\n";
      run(c, *motors[i], model());
      std::cout << "  (identity check: must be " << motors[i]->expected_model() << ")\n";
      run(c, *motors[i], query(t, Query::State));
      std::cout << "  (start state; targets below assume start position 0)\n";
      std::cout << "  every tick: " << c.bus->format_send(motors[i]->frame(fn(i, 0, s0, s0)));
      std::cout << "  exit:       " << c.bus->format_send(motors[i]->frame(brake(t)));
      std::cout << "              " << c.bus->format_send(motors[i]->frame(stop(t)));
    }
    return 0;
  }

  for (size_t i = 0; i < n; i++) {
    std::string reported;
    if (!motors[i]->verify_identity(&reported)) {
      std::cout << "ID " << ids[i] << ": refused, motor reports model '" << reported << "', config expects '"
                << motors[i]->expected_model() << "'\n";
      return 1;
    }
  }
  cli::install_ctrl_c();
  const auto live = out::live(a, a.str("zero-file", default_zero_file()), "case " + name,
                              {header.substr(0, header.size() - 1)});  // before make_realtime
  opt.observer = live.get();
  if (!a.has("no-rt")) cli::make_realtime(opt.rate);
  const RunReport r = run_pipelined(*c.bus, motors, fn, opt);
  say_str(report, format_motion_report(r));
  if (track) {
    say_str(report, "tracking error p - p_ref (after the first period; lag > 0 = behind the reference):\n");
    for (size_t i = 0; i < n; i++) {
      const auto& e = track->err[i];
      double ss = 0, mx = 0;
      for (double x : e) {
        ss += x * x;
        mx = std::max(mx, std::fabs(x));
      }
      double lag = 0;
      for (double x : track->lag[i]) lag += x;
      say(report, "  ID %d: rms %.3f deg, max %.3f deg, mean lag %+.3f deg  (%zu samples)\n", ids[i],
          e.empty() ? NAN : 360 * std::sqrt(ss / e.size()), 360 * mx,
          track->lag[i].empty() ? NAN : 360 * lag / track->lag[i].size(), e.size());
    }
  }
  say_str(report, format_link_report(r));
  if (!opt.log_path.empty()) std::cout << "log: " << opt.log_path << "\n";
  char result[256];
  std::snprintf(result, sizeof(result), "RESULT: %s after %.2f of %.1f s%s%s   (link: %s)",
                r.stop == RunReport::Stop::Done ? "completed" : "STOPPED EARLY", r.seconds, opt.duration,
                r.stop == RunReport::Stop::Done ? "" : " - ", r.stop == RunReport::Stop::Done ? "" : stop_name(r.stop),
                r.link_grade());
  say(report, "%s\n", result);
  if (!a.has("no-plot")) {
    out::note_plot(live.get(), out::save(out::new_dir("case-" + name), "", r, a.str("zero-file", default_zero_file()), "case " + name,
                                         {header.substr(0, header.size() - 1), result}, report));
  }
  const bool ok = r.stop == RunReport::Stop::Done && std::string(r.link_grade()) == "PASS";
  return ok ? 0 : 1;
}

// ---- zero ------------------------------------------------------------------------------------------
std::string zero_path(const cli::Args& a) { return a.str("zero-file", default_zero_file()); }

// Motors for ids, each with its expected model from the config (not verified yet).
std::vector<std::unique_ptr<Motor>> make_motors(Ctx& c, const std::vector<int>& ids) {
  std::vector<std::unique_ptr<Motor>> out;
  for (int id : ids) {
    const auto it = c.cfg.models.find(static_cast<uint8_t>(id));
    if (it == c.cfg.models.end()) throw std::runtime_error("ID " + std::to_string(id) + " is not in " + c.cfg.path);
    out.push_back(std::make_unique<Motor>(*c.bus, static_cast<uint8_t>(id), Motor::Options{c.timeout}));
    out.back()->set_expected_model(it->second);
  }
  return out;
}

bool verify_all(std::vector<std::unique_ptr<Motor>>& ms) {
  for (auto& m : ms) {
    std::string reported;
    if (!m->verify_identity(&reported)) {
      std::cout << "ID " << int(m->id()) << ": refused, motor reports model '" << reported << "', config expects '"
                << m->expected_model() << "'\n";
      return false;
    }
  }
  return true;
}

// ---- control (phase 5) -----------------------------------------------------------------------------
int cmd_control(Ctx& c, const cli::Args& a, const std::vector<int>& ids) {
  if (c.dry) throw std::runtime_error("control has no --dry-run");
  const auto mode = parse_control_mode(a.str("mode", ""));
  if (!mode) throw std::runtime_error("--mode position | velocity | torque | impedance");
  const std::string mname = to_string(*mode);
  const size_t n = ids.size();
  const std::vector<std::string> keys = {"rate", "duration", "profile", "amp", "freq", "center", "ramp", "safe-vel",
                                         "brake", "kp", "kd", "ff-tqe", "vel-max", "acc", "lead-ms",
                                         "max-tqe", "damping", "gain-ramp", "limit-zone", "guard-tqe"};
  const ControlConfig file =
      ControlConfig::load(a.str("control-config", std::string(HTS2_SOURCE_DIR) + "/config/control.conf"), keys);
  const std::map<std::string, std::string> builtin = {
      {"rate", "1000"}, {"duration", "10"}, {"profile", "hold"}, {"amp", "0"}, {"freq", "0.5"}, {"ramp", "1"},
      {"safe-vel", "180"}, {"brake", "0.5"}, {"kp", "10"}, {"kd", "0.5"}, {"ff-tqe", "0"},
      {"vel-max", "90"}, {"acc", "360"}, {"lead-ms", "0.5"}, {"max-tqe", "0.3"}, {"damping", "0"}, {"gain-ramp", "1"},
      {"limit-zone", "10"}, {"guard-tqe", "2"}};
  // Per motor value: command line (one value or one per ID) > file > built-in.
  auto text = [&](const std::string& key, size_t i) -> std::string {
    if (a.has(key)) {
      std::vector<std::string> parts;
      std::stringstream ss(a.str(key));
      for (std::string p; std::getline(ss, p, ',');) parts.push_back(p);
      if (parts.size() == 1) return parts[0];
      if (parts.size() != n) throw std::runtime_error("--" + key + ": give one value or one per --id entry");
      return parts[i];
    }
    if (const auto v = file.get(key, mname, i < n ? ids[i] : 0)) return *v;
    return builtin.at(key);
  };
  auto num = [&](const std::string& key, size_t i) {
    const std::string t = text(key, i);
    char* end = nullptr;
    const double v = std::strtod(t.c_str(), &end);
    if (end == t.c_str() || *end != '\0' || !std::isfinite(v)) throw std::runtime_error(key + ": not a number: '" + t + "'");
    return v;
  };
  auto in = [&](const std::string& key, double v, double lo, double hi) {
    if (v < lo || v > hi) {
      throw std::runtime_error(key + " = " + std::to_string(v) + " outside " + std::to_string(lo) + " .. " + std::to_string(hi));
    }
  };
  // Global values: first motor (sections [mode] / [common] / [x.<first id>]).
  ControlSpec spec;
  spec.mode = *mode;
  spec.type = c.type;
  spec.rate = num("rate", 0);
  spec.duration = num("duration", 0);
  spec.safe_vel_dps = num("safe-vel", 0);
  spec.brake_s = num("brake", 0);
  spec.stagger_us = c.cfg.stagger_us;
  spec.log_path = a.str("log");
  cli::prepare_log(spec.log_path);
  spec.stop_flag = &cli::g_stop;
  in("rate", spec.rate, 10, 1000);
  in("duration", spec.duration, 0.1, 3600);
  in("safe-vel", spec.safe_vel_dps, 1, 360);
  in("brake", spec.brake_s, 0, 2);
  const std::string profile = text("profile", 0);
  if (profile != "hold" && profile != "step" && profile != "sine" && profile != "square" && profile != "file") {
    throw std::runtime_error("profile must be hold | step | sine | square | file");
  }
  const bool pos_like = *mode == ControlMode::Position || *mode == ControlMode::Impedance;
  // --profile file: a recorded trajectory (t, then pos_deg / vel_dps per motor in --id order).
  struct Traj {
    std::vector<double> t;
    std::vector<std::vector<double>> pos, vel;  // [motor][row]
  };
  auto traj = std::make_shared<Traj>();
  if (profile == "file") {
    if (!pos_like) throw std::runtime_error("--profile file needs --mode position or impedance");
    const std::string path = a.str("file");
    std::ifstream f(path);
    if (path.empty() || !f) throw std::runtime_error("--profile file: cannot read --file '" + path + "'");
    traj->pos.resize(n);
    traj->vel.resize(n);
    bool header = true;
    for (std::string line; std::getline(f, line);) {
      if (line.empty() || line[0] == '#') continue;
      if (header) {
        header = false;
        continue;
      }
      std::vector<double> v;
      std::stringstream ss(line);
      for (std::string cell; std::getline(ss, cell, ',');) v.push_back(std::stod(cell));
      if (v.size() != 1 + 2 * n) {
        throw std::runtime_error("--file: " + std::to_string(v.size()) + " columns, need t + pos,vel for each of the " +
                                 std::to_string(n) + " motors");
      }
      if (!traj->t.empty() && !(v[0] > traj->t.back())) throw std::runtime_error("--file: t must increase");
      traj->t.push_back(v[0]);
      for (size_t i = 0; i < n; i++) {
        in("file pos (deg)", std::fabs(v[1 + 2 * i]), 0, 90);
        in("file vel (deg/s)", std::fabs(v[2 + 2 * i]), 0, 180);
        traj->pos[i].push_back(v[1 + 2 * i]);
        traj->vel[i].push_back(v[2 + 2 * i]);
      }
    }
    if (traj->t.size() < 2) throw std::runtime_error("--file: fewer than 2 rows");
    if (!a.has("duration")) spec.duration = traj->t.back() + 0.5;
  }
  std::vector<double> amp(n), freq(n), ramp(n);
  std::vector<std::optional<double>> center(n);
  for (size_t i = 0; i < n; i++) {
    MotorControlParams p;
    p.kp = num("kp", i);
    p.kd = num("kd", i);
    p.ff_tqe = num("ff-tqe", i);
    p.vel_max_dps = num("vel-max", i);
    p.acc_dps2 = num("acc", i);
    p.lead_ms = num("lead-ms", i);
    p.max_tqe = num("max-tqe", i);
    p.damping = num("damping", i);
    p.gain_ramp_s = num("gain-ramp", i);
    p.limit_zone_deg = num("limit-zone", i);
    p.guard_tqe = num("guard-tqe", i);
    in("kp", p.kp, 0, 350);
    in("kd", p.kd, 0, 12);
    in("guard-tqe", p.guard_tqe, 0.05, 5);
    in("ff-tqe", p.ff_tqe, 0, 0.3);
    in("vel-max", p.vel_max_dps, 1, 180);
    in("acc", p.acc_dps2, 1, 1800);
    in("lead-ms", p.lead_ms, 0, 5);
    in("max-tqe", p.max_tqe, 0, 1.0);
    in("damping", p.damping, 0, 2);
    in("gain-ramp", p.gain_ramp_s, 0, 10);
    in("limit-zone", p.limit_zone_deg, 0, 45);
    spec.motors.push_back(p);
    amp[i] = num("amp", i);
    freq[i] = num("freq", i);
    ramp[i] = num("ramp", i);
    in("freq", freq[i], 0.01, 2);
    in("ramp", ramp[i], 0, 30);
    if (pos_like) in("amp", std::fabs(amp[i]), 0, 90);
    if (*mode == ControlMode::Velocity) in("amp (deg/s)", std::fabs(amp[i]), 0, 90);
    if (*mode == ControlMode::Torque) in("amp (Nm)", std::fabs(amp[i]), 0, 1.0);
    if (a.has("center") || file.get("center", mname, ids[i])) center[i] = num("center", i);
  }

  auto ms = make_motors(c, ids);
  if (!verify_all(ms)) return 1;
  std::vector<Motor*> motors;
  for (auto& m : ms) motors.push_back(m.get());
  // --center defaults to where the joint is now (angle from the stored zero).
  for (size_t i = 0; i < n; i++) {
    if (center[i] || !pos_like) continue;
    const auto z = load_zero(zero_path(a), motors[i]->id());
    const auto q = motors[i]->query(c.type, Query::State);
    if (!z || !q || !q->state.position) continue;  // run_control refuses with the reason
    center[i] = 360 * wrap_turns(*q->state.position - z->position);
  }
  // --profile file: the joints must already be at the first point.  Impedance pulls the joint to the reference with
  // nothing but the gain ramp (2026-12-09: a 50 deg start error hit the 360 deg/s speed limit within 0.1 s).
  if (profile == "file") {
    for (size_t i = 0; i < n; i++) {
      const auto z = load_zero(zero_path(a), motors[i]->id());
      const auto q = motors[i]->query(c.type, Query::State);
      if (!z || !q || !q->state.position) continue;  // run_control refuses with the reason
      const double now = 360 * wrap_turns(*q->state.position - z->position), first = traj->pos[i].front();
      if (std::fabs(now - first) > 3) {
        char b[220];
        std::snprintf(b, sizeof(b), "ID %d is at %+.1f deg but the file starts at %+.1f deg: move it there first (s2_tool go-zero)",
                      ids[i], now, first);
        throw std::runtime_error(b);
      }
    }
  }

  // Profile: shape s(t) and its derivative; hold = 0 for position / impedance (stay at the center), 1 otherwise.
  auto shape = [profile, pos_like, freq, ramp](size_t i, double t, double* ds) {
    const double w = 2 * M_PI * freq[i];
    *ds = 0;
    if (profile == "hold") return pos_like ? 0.0 : 1.0;
    if (profile == "step") return t < 0.5 ? 0.0 : 1.0;
    if (profile == "square") return std::sin(w * t) >= 0 ? 1.0 : -1.0;
    const double r = ramp[i] > 0 && t < ramp[i] ? t / ramp[i] : 1.0, dr = ramp[i] > 0 && t < ramp[i] ? 1 / ramp[i] : 0.0;
    *ds = dr * std::sin(w * t) + r * w * std::cos(w * t);
    return r * std::sin(w * t);
  };
  const ControlMode m = *mode;
  const bool from_file = profile == "file";
  SetpointFn sp = [m, amp, center, shape, traj, from_file](size_t i, double t) {
    Setpoint out;
    if (from_file) {
      const auto& T = traj->t;
      if (t <= T.front()) {
        out.pos_deg = traj->pos[i].front();
        out.vel_dps = 0;
      } else if (t >= T.back()) {
        out.pos_deg = traj->pos[i].back();
        out.vel_dps = 0;
      } else {
        const size_t k = static_cast<size_t>(std::upper_bound(T.begin(), T.end(), t) - T.begin()) - 1;
        const double u = (t - T[k]) / (T[k + 1] - T[k]);
        out.pos_deg = traj->pos[i][k] + u * (traj->pos[i][k + 1] - traj->pos[i][k]);
        out.vel_dps = traj->vel[i][k] + u * (traj->vel[i][k + 1] - traj->vel[i][k]);
      }
      return out;
    }
    double ds = 0;
    const double s = shape(i, t, &ds);
    if (m == ControlMode::Velocity) {
      out.vel_dps = amp[i] * s;
    } else if (m == ControlMode::Torque) {
      out.tqe_nm = amp[i] * s;
    } else {
      out.pos_deg = center[i].value_or(0) + amp[i] * s;
      out.vel_dps = amp[i] * ds;
    }
    return out;
  };

  std::string report;
  std::vector<std::string> notes;
  say(report, "control %s, profile %s, %.0f Hz, %.1f s\n", mname.c_str(), profile.c_str(), spec.rate, spec.duration);
  for (size_t i = 0; i < n; i++) {
    const auto& p = spec.motors[i];
    std::string line;
    char b[256];
    std::snprintf(b, sizeof(b), "  ID %d: amp %g %s, freq %g Hz", ids[i], amp[i],
                  pos_like ? "deg" : m == ControlMode::Velocity ? "deg/s" : "Nm", freq[i]);
    line += b;
    if (pos_like) std::snprintf(b, sizeof(b), ", center %+.2f deg, kp %g, kd %g, ff %g Nm", center[i].value_or(NAN), p.kp, p.kd, p.ff_tqe), line += b;
    if (m == ControlMode::Position) std::snprintf(b, sizeof(b), ", vel-max %g deg/s, acc %g deg/s^2, lead %g ms", p.vel_max_dps, p.acc_dps2, p.lead_ms), line += b;
    if (m == ControlMode::Velocity) std::snprintf(b, sizeof(b), ", acc %g deg/s^2", p.acc_dps2), line += b;
    if (m == ControlMode::Torque) std::snprintf(b, sizeof(b), ", max-tqe %g Nm, damping %g, limit-zone %g deg", p.max_tqe, p.damping, p.limit_zone_deg), line += b;
    if (m == ControlMode::Impedance) std::snprintf(b, sizeof(b), ", gain-ramp %g s", p.gain_ramp_s), line += b;
    if (pos_like) std::snprintf(b, sizeof(b), ", torque guard %g Nm", p.guard_tqe), line += b;
    say(report, "%s\n", line.c_str());
    notes.push_back(line.substr(2));
  }
  say(report, "  safe-vel %g deg/s, no position limits, config %s\n", spec.safe_vel_dps, file.path.c_str());

  cli::install_ctrl_c();
  std::vector<std::string> live_details = notes;
  live_details.push_back("safe-vel " + std::to_string(static_cast<int>(spec.safe_vel_dps)) + " deg/s, no position limits");
  const auto live = out::live(a, zero_path(a), "control " + mname + ", profile " + profile, live_details);  // before make_realtime
  spec.observer = live.get();
  if (!a.has("no-rt")) cli::make_realtime(spec.rate);
  const ControlReport R = run_control(*c.bus, motors, c.cfg, zero_path(a), spec, sp);
  if (!R.refused.empty()) {
    std::printf("REFUSED (nothing was moved): %s\n", R.refused.c_str());
    if (live) live->set_note("REFUSED (nothing was moved): " + R.refused);
    return 1;
  }
  say_str(report, format_motion_report(*R.run) + format_control_report(spec, motors, R) + format_link_report(*R.run));
  if (!spec.log_path.empty()) std::cout << "log: " << spec.log_path << "\n";
  const bool done = R.run->stop == RunReport::Stop::Done;
  char result[256];
  std::snprintf(result, sizeof(result), "RESULT: %s after %.2f of %.1f s%s%s   (link: %s)", done ? "completed" : "STOPPED EARLY",
                R.run->seconds, spec.duration, done ? "" : " - ", done ? "" : stop_name(R.run->stop), R.run->link_grade());
  say(report, "%s\n", result);
  if (!a.has("no-plot")) {
    notes.push_back(result);
    out::note_plot(live.get(), out::save(out::new_dir("control-" + mname), "", *R.run, zero_path(a),
                                         "control " + mname + ", profile " + profile, notes, report));
  }
  return done && std::string(R.run->link_grade()) == "PASS" ? 0 : 1;
}

// ---- kp-sweep --------------------------------------------------------------------------------------
// Joint inertia seen by each motor (kg m^2) in the arm_ctrl model with an EMPTY end effector
// (robot_model.wrist_gains, 2026-12-09: links + estimated rotor inertia): ID 2 = J8 pitch (5036),
// ID 1 = J9 roll (4530).  Only the default for kd auto; pass --inertia with the real tool mounted.
double default_inertia(int id) { return id == 2 ? 0.0304 : id == 1 ? 0.0101 : NAN; }

int cmd_kp_sweep(Ctx& c, const cli::Args& a, const std::vector<int>& ids) {
  if (ids.size() != 1) throw std::runtime_error("kp-sweep: one motor at a time (--id 1 or --id 2)");
  const int id = ids[0];
  auto list = [&](const std::string& key) {
    std::vector<double> v;
    std::stringstream ss(a.str(key));
    for (std::string p; std::getline(ss, p, ',');) {
      char* end = nullptr;
      const double x = std::strtod(p.c_str(), &end);
      if (end == p.c_str() || *end != '\0' || !std::isfinite(x)) throw std::runtime_error("--" + key + ": not a number: '" + p + "'");
      v.push_back(x);
    }
    return v;
  };
  auto in = [](const std::string& key, double v, double lo, double hi) {
    if (!(v >= lo && v <= hi)) {
      char b[160];
      std::snprintf(b, sizeof(b), "--%s %g outside %g .. %g", key.c_str(), v, lo, hi);
      throw std::runtime_error(b);
    }
  };
  if (!a.has("kp")) throw std::runtime_error("kp-sweep needs --kp, e.g. --kp 50,100,150,200,250,300 (Nm/turn)");
  const std::vector<double> kps = list("kp");
  for (size_t k = 0; k < kps.size(); k++) {
    in("kp", kps[k], 1, 1000);  // above the control cap (350): the sweep is how the real limit is found
    if (k > 0 && kps[k] <= kps[k - 1]) throw std::runtime_error("--kp: give the levels in increasing order");
  }
  const double zeta = a.num("zeta", 0.7);
  const double inertia = a.has("inertia") ? a.num("inertia", 0) : default_inertia(id);
  in("zeta", zeta, 0.2, 1.5);
  if (!std::isfinite(inertia)) throw std::runtime_error("no default inertia for ID " + std::to_string(id) + ": give --inertia");
  in("inertia", inertia, 1e-4, 1.0);
  std::vector<double> kds;
  if (a.has("kd") && a.str("kd") != "auto") {
    kds = list("kd");
    if (kds.size() == 1) kds.assign(kps.size(), kds[0]);
    if (kds.size() != kps.size()) throw std::runtime_error("--kd: one value, or one per --kp level, or auto");
  } else {
    for (double kp : kps) kds.push_back(kd_for(kp, inertia, zeta));
  }
  for (double kd : kds) in("kd", kd, 0, 12);

  // Step per level: the same spring torque kp x step (--step-tqe), or a fixed --step-deg.
  const double step_tqe = a.num("step-tqe", 0.6);
  in("step-tqe", step_tqe, 0.05, 2);
  if (a.has("step-deg")) in("step-deg", std::fabs(a.num("step-deg", 0)), 0.1, 5);
  SweepSpec spec;
  for (size_t k = 0; k < kps.size(); k++) {
    const double from_tqe = std::clamp(step_tqe / (kps[k] / (2 * M_PI)) * 180 / M_PI, 0.2, 5.0);
    spec.levels.push_back({kps[k], kds[k], a.has("step-deg") ? a.num("step-deg", 0) : from_tqe});
  }
  spec.hold_s = a.num("hold", 1.0);
  spec.gain_ramp_s = a.num("gain-ramp", 0.5);
  spec.sine_amp_deg = a.num("amp-deg", 5);
  spec.sine_freq = a.num("freq", 1);
  spec.sine_s = a.num("sine-s", 3);
  spec.guard_tqe = a.num("guard-tqe", 1.5);
  spec.max_temp_c = a.num("max-temp", 60);
  spec.rest_s = a.num("rest", 1);
  spec.safe_vel_dps = a.num("safe-vel", 360);
  spec.brake_s = a.num("brake", 0.5);
  spec.noise_factor = a.num("noise-factor", 3);
  spec.vel_floor_dps = a.num("vel-floor", 2);
  spec.tqe_floor_nm = a.num("tqe-floor", 0.03);
  spec.max_overshoot_pct = a.num("max-overshoot", 40);
  spec.keep_going = a.has("keep-going");
  if (a.has("center")) spec.center_deg = a.num("center", 0);
  in("hold", spec.hold_s, 0.5, 5);
  in("gain-ramp", spec.gain_ramp_s, 0.1, 5);
  in("amp-deg", spec.sine_amp_deg, 0, 15);
  in("freq", spec.sine_freq, 0.1, 3);
  in("sine-s", spec.sine_s, 0, 10);
  in("sine peak speed (deg/s)", 2 * M_PI * spec.sine_freq * spec.sine_amp_deg, 0, 108);
  in("guard-tqe", spec.guard_tqe, 0.1, 5);
  in("max-temp", spec.max_temp_c, 30, 90);
  in("rest", spec.rest_s, 0, 30);
  in("safe-vel", spec.safe_vel_dps, 1, 360);
  in("brake", spec.brake_s, 0, 2);
  in("noise-factor", spec.noise_factor, 1, 100);
  in("max-overshoot", spec.max_overshoot_pct, 1, 200);
  // Friction feedforward for the sine: --ff-tqe, else config/control.conf [position.<id>] (measured 2026-12-01).
  if (a.has("ff-tqe")) {
    spec.ff_tqe = a.num("ff-tqe", 0);
  } else {
    const std::vector<std::string> keys = {"rate", "duration", "profile", "amp", "freq", "center", "ramp", "safe-vel",
                                           "brake", "kp", "kd", "ff-tqe", "vel-max", "acc", "lead-ms",
                                           "max-tqe", "damping", "gain-ramp", "limit-zone", "guard-tqe"};
    const ControlConfig file =
        ControlConfig::load(a.str("control-config", std::string(HTS2_SOURCE_DIR) + "/config/control.conf"), keys);
    if (const auto v = file.get("ff-tqe", "position", id)) spec.ff_tqe = std::stod(*v);
  }
  in("ff-tqe", spec.ff_tqe, 0, 0.3);
  spec.type = c.type;
  spec.stagger_us = c.cfg.stagger_us;

  // The plan.
  std::string report;
  say(report, "kp-sweep ID %d: %zu levels, %.1f s each + %.1f s rest; hold %.1f s, sine %.1f deg %.2f Hz %.1f s,\n", id,
      spec.levels.size(), spec.duration(), spec.rest_s, spec.hold_s, spec.sine_amp_deg, spec.sine_freq, spec.sine_s);
  say(report, "  ff %.2f Nm, torque guard %.2f Nm, max temp %.0f C, inertia %.4f kg m^2%s, zeta %.2f%s\n", spec.ff_tqe,
      spec.guard_tqe, spec.max_temp_c, inertia, a.has("inertia") ? "" : " (default: arm_ctrl model, EMPTY end effector)", zeta,
      a.has("kd") && a.str("kd") != "auto" ? " (kd given)" : " (kd auto)");
  say(report, "      kp (Nm/turn = Nm/rad)       kd     zeta  f_n (Hz)   step   step torque  sine torque (est.)\n");
  bool over_guard = false;
  for (const auto& L : spec.levels) {
    const double kp_rad = L.kp / (2 * M_PI), kd_rad = L.kd / (2 * M_PI);
    const double z = kd_rad / (2 * std::sqrt(kp_rad * inertia));
    const double lv_tqe = kp_rad * L.step_deg * M_PI / 180;
    const double w = 2 * M_PI * spec.sine_freq, A = spec.sine_amp_deg * M_PI / 180;
    const double sine_tqe = inertia * A * w * w + spec.ff_tqe;  // feedforward velocity: the spring only carries I a
    say(report, "    %7.1f = %6.2f        %7.2f   %5.2f   %7.2f   %5.2f deg  %5.2f Nm    %7.2f Nm%s\n", L.kp, kp_rad, L.kd, z,
        natural_hz(L.kp, inertia), L.step_deg, lv_tqe, sine_tqe, lv_tqe > spec.guard_tqe ? "   <- step torque above the guard" : "");
    over_guard = over_guard || lv_tqe > spec.guard_tqe;
  }
  const double total = spec.levels.size() * (spec.duration() + spec.rest_s + spec.brake_s + 0.5);
  say(report, "  total about %.0f s; stops at the first level that is not OK%s\n", total, spec.keep_going ? " (--keep-going: no)" : "");
  if (over_guard) {
    say(report, "  WARNING: at the marked levels the step alone needs more torque than --guard-tqe: the guard will stop the run\n"
                "           (lower --step-deg or raise --guard-tqe)\n");
  }
  if (c.dry) return 0;

  auto ms = make_motors(c, ids);
  if (!verify_all(ms)) return 1;
  Motor& motor = *ms[0];
  cli::install_ctrl_c();
  spec.stop_flag = &cli::g_stop;
  const std::string dir = out::new_dir("kp-sweep");
  const auto live = out::live(a, zero_path(a), "kp-sweep ID " + std::to_string(id));  // before make_realtime
  spec.observer = live.get();
  const bool plots = !a.has("no-plot");
  spec.on_level = [&](size_t k, const ControlReport& C) {
    const auto& L = spec.levels[k];
    char name[32], title[96];
    std::snprintf(name, sizeof(name), "kp%03.0f", L.kp);
    std::snprintf(title, sizeof(title), "kp-sweep ID %d: kp %.1f Nm/turn, kd %.2f Nm*s/turn", id, L.kp, L.kd);
    std::printf("level %zu/%zu: kp %.1f, kd %.2f -> run %s (%.1f s)\n", k + 1, spec.levels.size(), L.kp, L.kd,
                stop_name(C.run->stop), C.run->seconds);
    if (plots) out::note_plot(live.get(), out::save(dir, name, *C.run, zero_path(a), title, {title}, "", true));
  };
  if (!a.has("no-rt")) cli::make_realtime(spec.rate);
  const SweepReport R = run_kp_sweep(*c.bus, motor, c.cfg, zero_path(a), spec);
  if (!R.refused.empty()) {
    std::printf("REFUSED (nothing was moved): %s\n", R.refused.c_str());
    return 1;
  }
  say_str(report, format_sweep_report(spec, R, static_cast<uint8_t>(id)));
  cli::prepare_log(dir + "/summary.txt");
  std::ofstream(dir + "/summary.txt") << report;
  std::ofstream(dir + "/summary.csv") << sweep_csv(R);
  std::printf("results: %s\n", dir.c_str());
  return R.best >= 0 ? 0 : 1;
}

int cmd_set_zero(Ctx& c, const cli::Args& a, const std::vector<int>& ids) {
  if (c.dry) throw std::runtime_error("set-zero has no --dry-run (it only queries and writes the file)");
  auto ms = make_motors(c, ids);
  if (!verify_all(ms)) return 1;
  const std::string path = zero_path(a);
  int bad = 0;
  for (auto& m : ms) {
    const auto old = load_zero(path, m->id());
    m->stop(c.type);  // free to turn by hand, and no leftover mode
    std::string err;
    const auto r = set_zero_here(*m, path, c.type, 20, &err);
    if (!r) {
      std::cout << "ID " << int(m->id()) << ": NOT stored: " << err << "\n";
      bad++;
      continue;
    }
    std::printf("ID %u (%s): zero stored, raw position %+.6f r", r->id, r->model.c_str(), r->position);
    if (old) std::printf("   (previous: %+.6f r, %s, set %s)", old->position, old->model.c_str(), old->time.c_str());
    std::printf("\n");
  }
  std::cout << "file: " << path << "\n";
  return bad ? 1 : 0;
}

int cmd_zero(Ctx& c, const cli::Args& a, const std::vector<int>& ids) {
  if (c.dry) throw std::runtime_error("zero has no --dry-run (queries only)");
  const std::string path = zero_path(a);
  int bad = 0;
  for (int id : ids) {
    Motor m(*c.bus, static_cast<uint8_t>(id), {c.timeout});
    const auto rec = load_zero(path, static_cast<uint8_t>(id));
    auto r = m.query(c.type, Query::State);
    std::printf("ID %d: ", id);
    if (!rec) {
      std::printf("no zero stored");
      bad++;
    } else {
      std::printf("zero %+.6f r (%s, set %s)", rec->position, rec->model.c_str(), rec->time.c_str());
      const auto it = c.cfg.models.find(static_cast<uint8_t>(id));
      if (it == c.cfg.models.end() || it->second != rec->model) {
        std::printf("  <-- model differs from config");
        bad++;
      }
    }
    if (!r || !r->state.position) {
      std::printf(", no reply\n");
      bad++;
      continue;
    }
    std::printf(", now raw %+.6f r", *r->state.position);
    if (rec) {
      const double off = wrap_turns(*r->state.position - rec->position);
      std::printf(" = %+.2f deg from the zero", 360 * off);
      const auto lim = joint_limits(c.cfg, static_cast<uint8_t>(id));
      if (lim) {
        const bool in = off >= lim->min && off <= lim->max;
        std::printf(", limits %+.0f .. %+.0f deg: %s", 360 * lim->min, 360 * lim->max, in ? "inside" : "OUTSIDE");
        if (!in) bad++;
      } else {
        std::printf(", no limits configured");
      }
    }
    std::printf("\n");
  }
  std::cout << "file: " << path << "\n";
  return bad ? 1 : 0;
}

int cmd_go_zero(Ctx& c, const cli::Args& a, const std::vector<int>& ids) {
  if (c.dry) throw std::runtime_error("go-zero has no --dry-run");
  GoZeroOptions o;
  o.vel_max = a.num("vel", 0.2);
  o.acc = a.num("acc", 0.5);
  o.tolerance = a.num("tol-deg", 0.72) / 360;
  o.settle_s = a.num("settle", 0.3);
  o.timeout_s = a.num("timeout", 15);
  o.rate = a.num("rate", 1000);
  o.type = c.type;
  o.check_limits = !a.has("force");
  o.correction_rate = a.num("corr-rate", 0.5);
  o.correction_max = a.num("corr-max-deg", 10.8) / 360;
  o.brake_s = a.num("brake", 0.5);
  o.log_path = a.str("log");
  cli::prepare_log(o.log_path);
  o.stop_flag = &cli::g_stop;
  cap({o.vel_max}, 0.5, "vel", true);
  cap({o.acc}, kCapAcc, "acc", true);
  if (o.vel_max <= 0 || o.acc <= 0) throw std::runtime_error("--vel and --acc must be > 0");
  if (o.tolerance <= 0 || o.tolerance > 5.0 / 360) throw std::runtime_error("--tol-deg must be in (0, 5]");
  if (o.rate < 10 || o.rate > 1000) throw std::runtime_error("--rate must be 10..1000 Hz");

  auto ms = make_motors(c, ids);
  if (!verify_all(ms)) return 1;
  std::vector<Motor*> motors;
  for (auto& m : ms) motors.push_back(m.get());
  const std::string path = zero_path(a);

  // Plan preview (queries only): where each motor is relative to its zero.
  double T = 0;
  for (auto* m : motors) {
    const auto rec = load_zero(path, m->id());
    if (!rec) {
      std::printf("ID %u: no zero stored in %s: run set-zero first. Nothing was moved.\n", m->id(), path.c_str());
      return 1;
    }
    if (rec->model != m->expected_model()) {
      std::printf("ID %u: the stored zero belongs to a '%s', this motor is a '%s'. Nothing was moved.\n", m->id(),
                  rec->model.c_str(), m->expected_model().c_str());
      return 1;
    }
    auto r = m->query(c.type, Query::State);
    if (!r || !r->state.position) {
      std::printf("ID %u: no reply. Nothing was moved.\n", m->id());
      return 1;
    }
    const double off = wrap_turns(*r->state.position - rec->position);
    T = std::max(T, min_jerk_duration(off, o.vel_max, o.acc));
    std::printf("ID %u: %+.2f deg from its zero\n", m->id(), 360 * off);
  }
  std::printf("go-zero: synchronized move of about %.1f s (vel <= %.2f r/s, acc <= %.2f r/s^2), tolerance %.2f deg, "
              "%.0f Hz%s\n",
              T, o.vel_max, o.acc, 360 * o.tolerance, o.rate, o.check_limits ? "" : ", NO LIMIT CHECKS (--force)");
  cli::install_ctrl_c();
  char plan[200];
  std::snprintf(plan, sizeof(plan), "synchronized min-jerk move of about %.1f s, vel <= %.2f r/s, acc <= %.2f r/s^2, tolerance %.2f deg", T,
                o.vel_max, o.acc, 360 * o.tolerance);
  const auto live = out::live(a, path, "go-zero", {plan});  // before make_realtime
  o.observer = live.get();
  if (!a.has("no-rt")) cli::make_realtime(o.rate);

  const GoZeroResult R = go_to_zero(*c.bus, motors, c.cfg, path, o);
  if (live && !R.run) live->set_note(std::string("refused (nothing was moved): ") + to_string(R.status) + " " + R.detail);
  std::printf("result: %s%s%s   (planned %.2f s)\n", to_string(R.status), R.detail.empty() ? "" : " - ",
              R.detail.c_str(), R.planned_s);
  for (const auto& g : R.motors) {
    if (!R.run) break;  // refused before moving
    std::printf("  ID %u: start %+.2f deg -> final error %+.3f deg, correction %+.2f deg, %s\n", g.id,
                360 * g.start_offset, 360 * g.final_error, 360 * g.correction, g.settled ? "settled" : "NOT settled");
  }
  if (R.run) {
    std::string report = format_motion_report(*R.run) + format_link_report(*R.run);
    std::cout << report;
    if (!a.has("no-plot")) {
      std::vector<std::string> notes;
      char b[256];
      for (const auto& g : R.motors) {
        std::snprintf(b, sizeof(b), "ID %u: %+.2f deg -> final error %+.3f deg, %s", g.id, 360 * g.start_offset,
                      360 * g.final_error, g.settled ? "settled" : "NOT settled");
        notes.push_back(b);
      }
      std::snprintf(b, sizeof(b), "result: %s (planned %.2f s), link %s", to_string(R.status), R.planned_s, R.run->link_grade());
      notes.push_back(b);
      out::note_plot(live.get(), out::save(out::new_dir("go-zero"), "", *R.run, path, "go-zero", notes, report));
    }
  }
  return R.status == GoZeroResult::Status::Reached ? 0 : 1;
}

// ---- live-demo: the live plot page with synthetic data (no adapter, no motors) -------------------------
int cmd_live_demo(const cli::Args& a) {
  const double duration = a.num("duration", 8), rate = 1000;
  const auto live = out::live(a, "", "live-demo (synthetic data, no motors)",
                              {"MIT 0x21 sine: ID 1 +-15 deg, ID 2 +-10 deg, 0.5 Hz; kp 50 Nm/turn, kd 1 Nm s/turn, friction feedforward"});
  if (!live) return 1;
  cli::install_ctrl_c();
  RunInfo info;
  info.rate = rate;
  info.duration = duration;
  info.ids = {1, 2};
  MotorState s0;
  s0.position = 0.0;
  s0.velocity = 0.0;
  s0.torque = 0.0;
  info.start = {s0, s0};
  live->on_begin(info);
  RunReport rep;
  rep.rate = rate;
  rep.motors.resize(2);
  rep.motors[0].id = 1;
  rep.motors[1].id = 2;
  std::mt19937 rng(1);
  std::normal_distribution<double> noise(0, 1);
  const auto t0 = std::chrono::steady_clock::now();
  const double kPi = 3.14159265358979;
  auto at = [&](double t) { return t0 + std::chrono::microseconds(static_cast<long long>(t * 1e6)); };
  double t = 0;
  for (uint64_t k = 0;; k++) {
    t = k / rate;
    if (t >= duration || cli::g_stop) break;
    std::this_thread::sleep_until(at(t));
    for (size_t i = 0; i < 2; i++) {
      const double amp = (i ? 10.0 : 15.0) / 360, w = 2 * kPi * 0.5, ramp = std::min(t / 1.0, 1.0);
      CommandValues c;
      c.mode = 0x21;  // MIT: kp 50 Nm/turn, kd 1 Nm s/turn + friction feedforward
      c.kp = 50;
      c.kd = 1;
      c.pos = ramp * amp * std::sin(w * t);
      c.vel = ramp * amp * w * std::cos(w * t);
      c.tqe = (i ? 0.18 : 0.09) * (c.vel > 0 ? 1 : -1);
      live->on_tx(i, t, Phase::Run, c);
      rep.motors[i].sent++;
      rep.motors[i].sent_run++;
      MotorState s;
      s.position = c.pos - 0.002 * (i ? 1.5 : 1.0) * c.vel / (amp * w + 1e-9) * amp + 1e-5 * noise(rng);
      s.velocity = c.vel + 0.0003 * noise(rng);
      s.torque = c.kp * (c.pos - *s.position) + c.kd * (c.vel - *s.velocity) + c.tqe + 0.005 * noise(rng);
      live->on_rx(i, t + 0.0006 + 0.0001 * i, Phase::Run, s);
      rep.motors[i].received++;
      rep.motors[i].latency_us.push_back(600 + 100 * i + 30 * std::fabs(noise(rng)));
    }
    rep.ticks++;
  }
  rep.seconds = t;
  for (int k = 0; k < 100; k++) {  // "brake"
    const double tb = t + k / rate;
    std::this_thread::sleep_until(at(tb));
    for (size_t i = 0; i < 2; i++) {
      CommandValues c;
      c.mode = 0x18;
      live->on_tx(i, tb, Phase::Brake, c);
      MotorState s;
      s.position = 0.0;
      s.velocity = 0.0;
      s.torque = 0.0;
      live->on_rx(i, tb + 0.0006, Phase::Brake, s);
    }
  }
  rep.status_after = "lec=7 dlec=0 err=0 warn=0 busoff=0 pexc=0 tdc=0 (demo: no adapter)";
  rep.after = parse_can_status(rep.status_after);
  rep.braked_to_rest = true;
  for (auto& m : rep.motors) {
    m.lost_run = m.sent_run - m.received;
    m.start = m.last = s0;
    m.final_mode = 0x01;
    m.modes[0x21] = rep.ticks;
    m.age[1] = m.received;
  }
  live->on_end(&rep, "");
  std::printf("live-demo done (%.1f s of synthetic data)\n", t);
  return 0;
}

}  // namespace

int main(int argc, char** argv) {
  try {
    cli::Args a(argc, argv);
    const auto& pos = a.positional();
    if (pos.empty() || (pos.size() != 1 && pos[0] != "case" && pos[0] != "test")) {
      usage();
      return 2;
    }
    const auto unknown = a.unknown(kKnownOptions);
    if (!unknown.empty()) {
      std::cerr << "unknown option --" << unknown.front() << "\n";
      usage();
      return 2;
    }
    const std::string cmd = pos[0];
    if (cmd == "test" && (pos.size() != 2 || pos[1] == "list")) {
      if (pos.size() != 2) throw std::runtime_error("usage: s2_tool test list | all | <name> [--id 1,2] [--out DIR]");
      suite::Env env;
      return suite::run(env, "list");
    }
    if (cmd == "list") {
      for (const auto& p : Adapter::detect()) std::cout << p << "\n";
      return 0;
    }
    if (cmd == "live-demo") return cmd_live_demo(a);
    const std::vector<std::string> known_cmds = {"status", "adapter", "scan", "version", "query", "query-all", "stop", "brake", "case",
                                                "set-zero", "zero", "go-zero", "test", "control", "kp-sweep"};
    bool known = false;
    for (const auto& k : known_cmds) known = known || k == cmd;
    if (!known) {
      std::cerr << "unknown command '" << cmd << "'\n";
      usage();
      return 2;
    }

    Ctx c;
    c.cfg = load_config(a.str("config", std::string(HTS2_SOURCE_DIR) + "/config/motors.conf"));
    c.type = a.has("type") ? parse_type(a.str("type")) : c.cfg.type;
    c.dry = a.has("dry-run");
    c.raw = a.has("raw");
    c.timeout = std::chrono::microseconds(static_cast<long long>(1000 * a.num("timeout-ms", 20)));
    if (c.dry) {
      c.bus = std::make_unique<Adapter>(Adapter::Offline{});
      std::cout << "dry run: nothing is opened or sent\n";
    } else {
      c.bus = std::make_unique<Adapter>(a.str("port"));
    }
    c.bus->set_debug(a.has("debug"));
    c.bus->set_brs(a.has("brs") || c.cfg.brs);

    if (cmd == "status") {
      if (c.dry) return 0;
      std::string status;
      const bool off = c.bus->bus_off(&status);
      std::cout << status << (off ? "   <-- bus-off" : "") << "\n";
      return off ? 1 : 0;
    }
    if (cmd == "adapter") return cmd_adapter(c);
    if (!c.dry && !a.has("adapter-timing")) {
      // config [bus]: sample points (RAM) + BRS.  --adapter-timing keeps whatever the adapter has.
      Config bus_cfg = c.cfg;
      bus_cfg.brs = bus_cfg.brs || a.has("brs");
      const std::string text = apply_bus_config(*c.bus, bus_cfg);
      if (a.has("debug")) std::cerr << "bus: " << text << "\n";
    }
    if (!c.dry) {
      // Clear a bus-off left by an earlier run (the adapter does not recover by itself).
      std::string status;
      if (c.bus->bus_off(&status)) {
        std::cerr << "adapter was bus-off (" << status << "), restarting its CAN controller\n";
        c.bus->restart_can();
      }
    }
    if (cmd == "scan") return cmd_scan(c, a);
    const auto ids = ids_from(a, c.cfg);
    if (cmd == "version") return cmd_version(c, ids);
    if (cmd == "query") return cmd_query(c, ids, parse_query(a.str("q")));
    if (cmd == "query-all") return cmd_query_all(c, ids);
    if (cmd == "stop") return cmd_stop_brake(c, ids, false);
    if (cmd == "brake") return cmd_stop_brake(c, ids, true);
    if (cmd == "case") return cmd_case(c, a, ids);
    if (cmd == "set-zero") return cmd_set_zero(c, a, ids);
    if (cmd == "zero") return cmd_zero(c, a, ids);
    if (cmd == "go-zero") return cmd_go_zero(c, a, ids);
    if (cmd == "control") return cmd_control(c, a, ids);
    if (cmd == "kp-sweep") return cmd_kp_sweep(c, a, ids);
    if (cmd == "test") {
      if (c.dry) throw std::runtime_error("test has no --dry-run");
      suite::Env env;
      env.bus = c.bus.get();
      env.cfg = &c.cfg;
      env.type = c.type;
      env.timeout = c.timeout;
      env.ids = ids;
      env.zero_path = zero_path(a);
      env.out_dir = a.str("out");
      env.stop_flag = &cli::g_stop;
      cli::install_ctrl_c();
      const auto live = out::live(a, env.zero_path, "test " + pos[1]);  // before make_realtime
      env.live = live.get();
      if (!a.has("no-rt")) cli::make_realtime(1000);
      return suite::run(env, pos[1]);
    }
  } catch (const std::exception& e) {
    std::cerr << "error: " << e.what() << "\n";
    return 1;
  }
  return 2;
}
