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
//        safety: --max-travel-deg 30 (from the start)  --max-vel 0.3 (r/s)  --max-stale 20 (ticks)
//                --brake 0.5 (s)  Ctrl-C = brake + stop
//        --silence S  (velocity / vel-acc only): after the run send NOTHING for S s, then query:
//                     shows whether the motor has a command watchdog
//        --log FILE (CSV of every reply)  --no-rt (real-time thread is on by default)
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

#include <chrono>
#include <cmath>
#include <cstdio>
#include <sstream>
#include <iostream>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "cli.hpp"
#include "test_suite.hpp"
#include "hts2/adapter.hpp"
#include "hts2/config.hpp"
#include "hts2/motor.hpp"
#include "hts2/protocol.hpp"
#include "hts2/runner.hpp"
#include "hts2/zero.hpp"

#ifndef HTS2_SOURCE_DIR
#define HTS2_SOURCE_DIR "."
#endif

using namespace hts2;

namespace {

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
                                                "out"};

void usage() {
  std::cerr << "usage: s2_tool list|status|adapter|scan|version|query|query-all|stop|brake [options]\n"
               "       s2_tool case <name> --id 1[,2] [parameters]   (moves motors; see the top of tools/s2_tool.cpp)\n"
               "       s2_tool test list | all | <name>             (moves motors; PASS / WARN / FAIL)\n"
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
constexpr double kCapTravelDeg = 90.0;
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
  opt.max_travel = a.num("max-travel-deg", 30) / 360;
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
  if (opt.max_travel <= 0 || 360 * opt.max_travel > kCapTravelDeg) throw std::runtime_error("--max-travel-deg must be in (0, 90]");
  if (opt.max_vel <= 0 || opt.max_vel > kCapMaxVel) throw std::runtime_error("--max-vel must be in (0, 1] r/s");
  if (opt.silence_s < 0 || opt.silence_s > kCapSilence) throw std::runtime_error("--silence must be 0..2 s");
  if (opt.silence_s > 0 && name != "velocity" && name != "vel-acc") {
    throw std::runtime_error("--silence (watchdog probe) is only allowed for velocity / vel-acc");
  }

  CommandFn fn;
  std::string desc;
  std::shared_ptr<TrackStats> track;  // set by the track case
  char b[256];
  auto deg_check = [&](const std::vector<double>& d, double limit) {
    cap(d, limit, "delta-deg");
    for (double x : d) {
      if (std::fabs(x) / 360 >= opt.max_travel) {
        throw std::runtime_error("--delta-deg " + std::to_string(x) + " is not inside --max-travel-deg " +
                                 std::to_string(360 * opt.max_travel));
      }
    }
  };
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
      if (std::fabs(x) * (opt.duration + opt.silence_s) >= opt.max_travel) {
        std::snprintf(b, sizeof(b), "--vel %.3f for %.1f s (+ %.1f s silence) = %.1f deg would leave --max-travel-deg %.1f",
                      x, opt.duration, opt.silence_s, 360 * std::fabs(x) * (opt.duration + opt.silence_s),
                      360 * opt.max_travel);
        throw std::runtime_error(b);
      }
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

  std::printf("case %s on ID", desc.c_str());
  for (int id : ids) std::printf(" %d", id);
  std::printf("  |  %s, %.0f Hz, %.1f s, max travel %.1f deg, max vel %.2f r/s%s\n", type_name(t), opt.rate, opt.duration,
              360 * opt.max_travel, opt.max_vel,
              opt.silence_s > 0 ? (", then " + std::to_string(opt.silence_s).substr(0, 3) + " s silence").c_str() : "");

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
  if (!a.has("no-rt")) cli::make_realtime(opt.rate);
  const RunReport r = run_pipelined(*c.bus, motors, fn, opt);
  std::cout << format_motion_report(r);
  if (track) {
    std::cout << "tracking error p - p_ref (after the first period; lag > 0 = behind the reference):\n";
    for (size_t i = 0; i < n; i++) {
      const auto& e = track->err[i];
      double ss = 0, mx = 0;
      for (double x : e) {
        ss += x * x;
        mx = std::max(mx, std::fabs(x));
      }
      double lag = 0;
      for (double x : track->lag[i]) lag += x;
      std::printf("  ID %d: rms %.3f deg, max %.3f deg, mean lag %+.3f deg  (%zu samples)\n", ids[i],
                  e.empty() ? NAN : 360 * std::sqrt(ss / e.size()), 360 * mx,
                  track->lag[i].empty() ? NAN : 360 * lag / track->lag[i].size(), e.size());
    }
  }
  std::cout << format_link_report(r);
  if (!opt.log_path.empty()) std::cout << "log: " << opt.log_path << "\n";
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
  if (!a.has("no-rt")) cli::make_realtime(o.rate);

  const GoZeroResult R = go_to_zero(*c.bus, motors, c.cfg, path, o);
  std::printf("result: %s%s%s   (planned %.2f s)\n", to_string(R.status), R.detail.empty() ? "" : " - ",
              R.detail.c_str(), R.planned_s);
  for (const auto& g : R.motors) {
    if (!R.run) break;  // refused before moving
    std::printf("  ID %u: start %+.2f deg -> final error %+.3f deg, correction %+.2f deg, %s\n", g.id,
                360 * g.start_offset, 360 * g.final_error, 360 * g.correction, g.settled ? "settled" : "NOT settled");
  }
  if (R.run) std::cout << format_motion_report(*R.run) << format_link_report(*R.run);
  return R.status == GoZeroResult::Status::Reached ? 0 : 1;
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
    const std::vector<std::string> known_cmds = {"status", "adapter", "scan", "version", "query", "query-all", "stop", "brake", "case",
                                                "set-zero", "zero", "go-zero", "test"};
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
      if (!a.has("no-rt")) cli::make_realtime(1000);
      return suite::run(env, pos[1]);
    }
  } catch (const std::exception& e) {
    std::cerr << "error: " << e.what() << "\n";
    return 1;
  }
  return 2;
}
