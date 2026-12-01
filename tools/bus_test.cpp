// bus_test: CAN bus timing / bandwidth test with query-only frames (00 0B: never moves a motor).
//
//   bus_test [--id 1,2] [--duration 10] [--rate 0] [--brs] [--rt]
//            current adapter timing (no change); --rate 0 = as fast as possible (send -> wait -> send)
//   bus_test --sp 0.80,0.765 --brs ...
//            set the nearest achievable nominal / data sample points (RAM only), test, restore
//   bus_test ... --late-log
//            also list every late cycle (time, motor, gap to the previous one) to find periodic stalls
//   bus_test --pipeline --rate 1000 [--stagger-us 0] ...
//            pipelined: send every 1 / rate without waiting for replies (how a 1 kHz loop must run);
//            reports exact loss, latency and reply age in ticks per motor
//   bus_test --sweep [--duration 10]
//            every nominal x data sample point (5 x 4 at 85 MHz), BRS on, one table at the end
//
// Every cycle sends one 00 0B query to each motor in ONE write and waits for all replies
// (timeout: --timeout-ms, default 0.9 period at a fixed rate, else 5 ms).
//   missed = cycles in which a motor's reply did not arrive in time (late or lost)
//   lost   = exact: frames sent - frames received from that motor after a 30 ms drain at the end
// PASS = 0 lost, 0 missed, adapter clean (no error codes, err / warn / busoff = 0);
// WARN = 0 lost but some missed (late replies);  FAIL = anything lost or adapter errors.
//
// Before anything else every motor's model must match config/motors.conf (only S2 motors are flooded).
// The adapter's original timing is restored at the end, on errors and on Ctrl-C.  Nothing is written
// to flash (unplugging the adapter restores it too).
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <deque>
#include <iostream>
#include <map>
#include <string>
#include <vector>

#include "cli.hpp"
#include "hts2/adapter.hpp"
#include "hts2/config.hpp"
#include "hts2/motor.hpp"
#include "hts2/pairing.hpp"
#include "hts2/protocol.hpp"

#ifndef HTS2_SOURCE_DIR
#define HTS2_SOURCE_DIR "."
#endif

using namespace hts2;
using Clock = std::chrono::steady_clock;

namespace {

const std::vector<std::string> kKnown = {"id", "duration", "rate", "brs", "rt", "sp", "sweep", "timeout-ms",
                                         "port", "config", "type", "debug", "late-log",
                                         "pipeline", "stagger-us"};

struct PerMotor {
  uint64_t sent = 0, received = 0, missed = 0;
  int64_t lost() const { return static_cast<int64_t>(sent) - static_cast<int64_t>(received); }
};

struct RunResult {
  BitTiming nom, dat;
  bool brs = false;
  uint64_t cycles = 0;
  double seconds = 0;
  std::map<int, PerMotor> motors;
  std::vector<double> rtt_us;
  std::map<int, std::vector<double>> rtt_by_motor;
  struct Late {
    double t_ms;  // since the start of the run
    int id;
  };
  std::vector<Late> late;
  std::string status_after;
  CanStatus after;
  bool no_comms = false;
  uint64_t adapter_errors = 0;

  uint64_t total_lost() const {
    uint64_t s = 0;
    for (const auto& [id, m] : motors) s += m.lost() > 0 ? static_cast<uint64_t>(m.lost()) : 0;
    return s;
  }
  uint64_t total_missed() const {
    uint64_t s = 0;
    for (const auto& [id, m] : motors) s += m.missed;
    return s;
  }
  const char* grade() const {
    if (no_comms) return "FAIL (no replies)";
    if (total_lost() > 0 || !after.clean() || adapter_errors > 0) return "FAIL";
    if (total_missed() > 0) return "WARN (late)";
    return "PASS";
  }
};

double percentile(std::vector<double> v, double p) {
  if (v.empty()) return NAN;
  std::sort(v.begin(), v.end());
  const size_t i = std::min(v.size() - 1, static_cast<size_t>(p * (v.size() - 1) + 0.5));
  return v[i];
}

std::string sp_text(const BitTiming& t) {
  if (t.automatic()) return "auto";
  char b[16];
  std::snprintf(b, sizeof(b), "%.1f%%", 100 * t.sample_point());
  return b;
}

BitTiming timing_for(double clock_hz, double bitrate, double sp, int sjw_max) {
  return BitTiming::for_bitrate(clock_hz, bitrate, sp, sjw_max);
}

// Restores the adapter's original timing when it goes out of scope.
class TimingGuard {
 public:
  explicit TimingGuard(Adapter& bus) : bus_(bus) { bus_.get_bit_timing(nom_, dat_); }
  ~TimingGuard() {
    if (!changed_) return;
    try {
      bus_.set_bit_timing(nom_, dat_);
      std::cerr << "adapter timing restored (nominal " << sp_text(nom_) << ", data " << sp_text(dat_) << ")\n";
    } catch (const std::exception& e) {
      std::cerr << "WARNING: could not restore the adapter timing (" << e.what()
                << "). Unplug and replug the adapter to reset it.\n";
    }
  }
  void set(const BitTiming& nom, const BitTiming& dat) {
    changed_ = true;
    bus_.set_bit_timing(nom, dat);
  }
  const BitTiming& original_nominal() const { return nom_; }
  const BitTiming& original_data() const { return dat_; }

 private:
  Adapter& bus_;
  BitTiming nom_, dat_;
  bool changed_ = false;
};

RunResult run_once(Adapter& bus, const std::vector<int>& ids, DataType type, double rate, double duration,
                   std::chrono::microseconds timeout) {
  RunResult r;
  std::string line;
  bus.bus_off(&line);  // reading the status also resets lec / dlec
  if (parse_can_status(line).busoff == 1) bus.restart_can();
  bus.drain(std::chrono::milliseconds(20));

  std::vector<CanFrame> frames;
  std::vector<uint8_t> sources;
  for (int id : ids) {
    CanFrame f;
    f.id = send_id(type, static_cast<uint8_t>(id));
    f.data = query(type, Query::State).data;
    frames.push_back(f);
    sources.push_back(static_cast<uint8_t>(id));
  }
  std::map<int, uint64_t> sent0, recv0;
  for (int id : ids) {
    sent0[id] = bus.requests_sent(static_cast<uint8_t>(id));
    recv0[id] = bus.replies_received(static_cast<uint8_t>(id));
  }
  const uint64_t err0 = bus.adapter_errors();

  cli::Rate pacer(rate > 0 ? rate : 1000.0);
  const auto start = Clock::now();
  const auto end = start + std::chrono::microseconds(static_cast<long long>(duration * 1e6));
  uint64_t replies_total = 0;
  while (Clock::now() < end && !cli::g_stop) {
    const auto t0 = Clock::now();
    const auto replies = bus.transact(frames, frames.size(), sources, timeout);
    std::map<int, bool> got;
    for (const auto& f : replies) {
      const int src = decode_id(f.id).sender;
      got[src] = true;
      const double rtt = std::chrono::duration<double, std::micro>(f.rx_time - t0).count();
      r.rtt_us.push_back(rtt);
      r.rtt_by_motor[src].push_back(rtt);
    }
    replies_total += replies.size();
    for (int id : ids) {
      if (!got[id]) {
        r.motors[id].missed++;
        r.late.push_back({std::chrono::duration<double, std::milli>(t0 - start).count(), id});
      }
    }
    r.cycles++;
    if (r.cycles == 20 && replies_total == 0) {
      r.no_comms = true;
      break;
    }
    if (rate > 0) pacer.sleep();
  }
  r.seconds = std::chrono::duration<double>(Clock::now() - start).count();
  bus.drain(std::chrono::milliseconds(30));
  for (int id : ids) {
    r.motors[id].sent = bus.requests_sent(static_cast<uint8_t>(id)) - sent0[id];
    r.motors[id].received = bus.replies_received(static_cast<uint8_t>(id)) - recv0[id];
  }
  r.adapter_errors = bus.adapter_errors() - err0;
  bus.bus_off(&r.status_after);
  r.after = parse_can_status(r.status_after);
  return r;
}

void print_header(const std::vector<int>& ids) {
  std::printf("%-8s %-8s %-4s %8s %7s", "nominal", "data", "brs", "cycles", "Hz");
  for (int id : ids) std::printf("   ID%-2d sent/recv/lost/miss", id);
  std::printf("   RTT p50/p99/max us   adapter                                 result\n");
}

void print_row(const RunResult& r, const std::vector<int>& ids) {
  std::printf("%-8s %-8s %-4s %8llu %7.0f", sp_text(r.nom).c_str(), sp_text(r.dat).c_str(), r.brs ? "on" : "off",
              static_cast<unsigned long long>(r.cycles), r.seconds > 0 ? r.cycles / r.seconds : 0.0);
  for (int id : ids) {
    const auto it = r.motors.find(id);
    const PerMotor m = it == r.motors.end() ? PerMotor{} : it->second;
    std::printf("   %7llu/%llu/%lld/%llu", static_cast<unsigned long long>(m.sent),
                static_cast<unsigned long long>(m.received), static_cast<long long>(m.lost()),
                static_cast<unsigned long long>(m.missed));
  }
  std::printf("   %5.0f/%5.0f/%6.0f   %-38s  %s\n", percentile(r.rtt_us, 0.5), percentile(r.rtt_us, 0.99),
              percentile(r.rtt_us, 1.0), r.status_after.c_str(), r.grade());
  std::fflush(stdout);
}

// ---- pipelined mode: send at a fixed interval, never wait for replies ----------------------------
// Every tick (1 / rate) one 00 0B query per motor goes out in one write (--stagger-us: one write per
// motor, motor i at tick + i * stagger).  Replies are paired with requests after the run (pairing.hpp:
// in order, skipping requests whose reply was lost).
struct PipeResult {
  double rate = 0;
  uint64_t cycles = 0;
  double seconds = 0;
  uint64_t late_sends = 0;  // tick sent more than 25 % of a period late (host scheduling)
  double max_send_delay_us = 0;
  std::map<int, PerMotor> motors;
  std::map<int, std::vector<double>> latency_us;
  std::map<int, std::map<int, uint64_t>> age;  // reply age in ticks (1 = arrived before the next tick)
  std::map<int, uint64_t> lost, unexpected;
  // Reply gaps > 5 ms per motor: (time of the last reply before the gap, s since start; gap, ms).
  std::map<int, std::vector<std::pair<double, double>>> gaps;
  std::string status_after;
  CanStatus after;
  uint64_t adapter_errors = 0;

  uint64_t total_lost() const {
    uint64_t s = 0;
    for (const auto& [id, n] : lost) s += n;
    return s;
  }
  const char* grade() const {
    if (total_lost() > 0 || !after.clean() || adapter_errors > 0) return "FAIL";
    if (late_sends > 0) return "WARN (late sends: host scheduling)";
    return "PASS";
  }
};

PipeResult run_pipelined(Adapter& bus, const std::vector<int>& ids, DataType type, double rate, double duration,
                         double stagger_us) {
  PipeResult r;
  r.rate = rate;
  std::string line;
  bus.bus_off(&line);
  if (parse_can_status(line).busoff == 1) bus.restart_can();
  bus.drain(std::chrono::milliseconds(20));

  std::vector<CanFrame> frames;
  for (int id : ids) {
    CanFrame f;
    f.id = send_id(type, static_cast<uint8_t>(id));
    f.data = query(type, Query::State).data;
    frames.push_back(f);
  }
  const uint64_t err0 = bus.adapter_errors();

  std::map<int, std::vector<double>> sent_us, rx_us;  // timeline for the pairing after the run
  std::map<int, Clock::time_point> last_rx;
  Clock::time_point t0 = Clock::now();
  auto us = [&](Clock::time_point t) { return std::chrono::duration<double, std::micro>(t - t0).count(); };
  auto process = [&](std::vector<CanFrame>& rx) {
    for (const auto& f : rx) {
      const int id = decode_id(f.id).sender;
      auto it = rx_us.find(id);
      if (it == rx_us.end()) continue;  // not one of ours
      it->second.push_back(us(f.rx_time));
      const auto lr = last_rx.count(id) ? last_rx[id] : t0;
      const double gap_ms = std::chrono::duration<double, std::milli>(f.rx_time - lr).count();
      if (gap_ms > 5) r.gaps[id].push_back({std::chrono::duration<double>(lr - t0).count(), gap_ms});
      last_rx[id] = f.rx_time;
    }
    rx.clear();
  };
  for (int id : ids) {
    sent_us[id];
    rx_us[id];
  }

  const auto period = std::chrono::nanoseconds(static_cast<long long>(1e9 / rate));
  const auto start = Clock::now() + std::chrono::milliseconds(2);
  const auto end = start + std::chrono::microseconds(static_cast<long long>(duration * 1e6));
  std::vector<CanFrame> rx;
  for (uint64_t k = 0; !cli::g_stop; k++) {
    const auto due = start + k * period;
    if (due >= end) break;
    // Collect replies until the tick is due; spin the last 100 us for a precise send time.
    while (Clock::now() < due - std::chrono::microseconds(100)) {
      if (bus.wait_frames(rx, due - std::chrono::microseconds(100))) process(rx);
    }
    while (Clock::now() < due) {
    }
    const auto now = Clock::now();
    const double delay_us = std::chrono::duration<double, std::micro>(now - due).count();
    r.max_send_delay_us = std::max(r.max_send_delay_us, delay_us);
    if (delay_us > 0.25 * 1e6 / rate) r.late_sends++;
    if (stagger_us <= 0 || ids.size() == 1) {
      bus.write_frames(frames);
      for (int id : ids) sent_us[id].push_back(us(now));
    } else {
      // Each motor's frame in its own write, motor i at now + i * stagger_us.
      for (size_t i = 0; i < ids.size(); i++) {
        const auto at = now + std::chrono::microseconds(static_cast<long long>(i * stagger_us));
        while (Clock::now() < at - std::chrono::microseconds(100)) {  // keep reading replies meanwhile
          if (bus.wait_frames(rx, at - std::chrono::microseconds(100))) process(rx);
        }
        while (Clock::now() < at) {
        }
        bus.write_frames({frames[i]});
        sent_us[ids[i]].push_back(us(Clock::now()));
      }
    }
    r.cycles++;
  }
  r.seconds = std::chrono::duration<double>(Clock::now() - start).count();
  const auto drain_end = Clock::now() + std::chrono::milliseconds(30);
  while (Clock::now() < drain_end) {
    if (bus.wait_frames(rx, drain_end)) process(rx);
  }
  for (int id : ids) {
    const auto& snt = sent_us[id];
    const auto& rcv = rx_us[id];
    const Pairing p = pair_replies(snt, rcv, Adapter::kMinReplyUs);
    r.motors[id].sent = snt.size();
    r.motors[id].received = rcv.size();
    r.lost[id] = p.lost;
    r.unexpected[id] = p.unexpected;
    for (size_t j = 0; j < rcv.size(); j++) {
      const int64_t k = p.request_of_reply[j];
      if (k < 0) continue;
      r.latency_us[id].push_back(rcv[j] - snt[static_cast<size_t>(k)]);
      const int64_t before = std::upper_bound(snt.begin(), snt.end(), rcv[j]) - snt.begin();
      r.age[id][static_cast<int>(std::min<int64_t>(before - k, 9))]++;  // 1 = before the next request
    }
  }
  r.adapter_errors = bus.adapter_errors() - err0;
  bus.bus_off(&r.status_after);
  r.after = parse_can_status(r.status_after);
  return r;
}

void print_pipelined(const PipeResult& r, const std::vector<int>& ids) {
  std::printf("pipelined %.0f Hz: %llu ticks in %.2f s (%.1f Hz), late sends (> 25%% of a period) %llu, max send delay "
              "%.0f us\n",
              r.rate, static_cast<unsigned long long>(r.cycles), r.seconds, r.seconds > 0 ? r.cycles / r.seconds : 0.0,
              static_cast<unsigned long long>(r.late_sends), r.max_send_delay_us);
  for (int id : ids) {
    const PerMotor m = r.motors.at(id);
    const auto lat = r.latency_us.count(id) ? r.latency_us.at(id) : std::vector<double>{};
    std::printf("  ID %d  sent %llu  recv %llu  lost %lld  | latency us p50 %.0f  p99 %.0f  p99.9 %.0f  max %.0f | age",
                id, static_cast<unsigned long long>(m.sent), static_cast<unsigned long long>(m.received),
                static_cast<long long>(r.lost.count(id) ? r.lost.at(id) : 0), percentile(lat, 0.5), percentile(lat, 0.99), percentile(lat, 0.999),
                percentile(lat, 1.0));
    uint64_t n = 0;
    if (r.age.count(id)) {
      for (const auto& [a, c] : r.age.at(id)) n += c;
      for (const auto& [a, c] : r.age.at(id)) std::printf("  %d%s: %.2f%%", a, a == 9 ? "+" : "", 100.0 * c / n);
    }
    const uint64_t un = r.unexpected.count(id) ? r.unexpected.at(id) : 0;
    if (un) std::printf("  | unexpected %llu", static_cast<unsigned long long>(un));
    std::printf("\n");
    if (r.gaps.count(id)) {
      const auto& g = r.gaps.at(id);
      std::printf("        reply gaps > 5 ms: %zu  (at s, ms):", g.size());
      for (size_t i = 0; i < g.size() && i < 12; i++) std::printf(" %.3f/%.1f", g[i].first, g[i].second);
      if (g.size() > 12) std::printf(" ...");
      std::printf("\n");
    }
  }
  std::printf("  adapter: %s, adapter ERR lines %llu\n", r.status_after.c_str(),
              static_cast<unsigned long long>(r.adapter_errors));
  std::printf("  result: %s\n", r.grade());
}

// Per motor RTT and, with --late-log, every cycle in which a reply was late: time and the gap to the
// previous late cycle of the same motor (a fixed gap, e.g. a multiple of 10 ms, points at the firmware).
void print_details(const RunResult& r, const std::vector<int>& ids, bool late_log) {
  for (int id : ids) {
    const auto it = r.rtt_by_motor.find(id);
    if (it == r.rtt_by_motor.end()) continue;
    std::printf("  ID %d RTT us: p50 %.0f  p90 %.0f  p99 %.0f  p99.9 %.0f  max %.0f   late cycles %llu\n", id,
                percentile(it->second, 0.5), percentile(it->second, 0.9), percentile(it->second, 0.99),
                percentile(it->second, 0.999), percentile(it->second, 1.0),
                static_cast<unsigned long long>(r.motors.at(id).missed));
  }
  if (!late_log || r.late.empty()) return;
  std::map<int, double> prev;
  size_t both = 0;
  for (size_t i = 0; i < r.late.size(); i++) {
    if (i > 0 && r.late[i].t_ms == r.late[i - 1].t_ms) both++;
  }
  std::printf("  late cycles (t = ms since start; gap = ms since the previous late cycle of that motor); %zu cycle(s) had "
              "BOTH motors late (host side?)\n", both);
  for (size_t i = 0; i < r.late.size() && i < 200; i++) {
    const auto& e = r.late[i];
    std::printf("    t %10.1f  ID %d", e.t_ms, e.id);
    if (prev.count(e.id)) std::printf("  gap %9.1f", e.t_ms - prev[e.id]);
    std::printf("\n");
    prev[e.id] = e.t_ms;
  }
  if (r.late.size() > 200) std::printf("    ... %zu more\n", r.late.size() - 200);
}

}  // namespace

int main(int argc, char** argv) {
  try {
    cli::Args a(argc, argv);
    const auto unknown = a.unknown(kKnown);
    if (!unknown.empty() || !a.positional().empty()) {
      std::cerr << "usage: bus_test [--id 1,2] [--duration 10] [--rate 0] [--brs] [--rt] [--sp NOM,DATA | --sweep]\n"
                   "                [--timeout-ms T] [--type float|int32|int16] [--late-log] [--pipeline [--stagger-us 0]] [--port P] [--config F] [--debug]\n";
      if (!unknown.empty()) std::cerr << "unknown option --" << unknown.front() << "\n";
      return 2;
    }
    cli::install_ctrl_c();
    const Config cfg = load_config(a.str("config", std::string(HTS2_SOURCE_DIR) + "/config/motors.conf"));
    const DataType type = a.has("type") ? parse_type(a.str("type")) : cfg.type;
    std::vector<int> ids;
    if (a.has("id")) {
      ids = cli::parse_id_list(a.str("id"));
    } else {
      for (const auto& [id, m] : cfg.models) ids.push_back(id);
    }
    const double duration = a.num("duration", 10);
    const double rate = a.num("rate", 0);
    const bool sweep = a.has("sweep");
    const bool brs = a.has("brs") || sweep;
    const double period_ms = rate > 0 ? 1000.0 / rate : 0;
    const double timeout_ms = a.num("timeout-ms", rate > 0 ? 0.9 * period_ms : 5.0);
    const auto timeout = std::chrono::microseconds(static_cast<long long>(timeout_ms * 1000));
    if (a.has("rt")) cli::make_realtime(rate > 0 ? rate : 1000);

    Adapter bus(a.str("port"));
    bus.set_debug(a.has("debug"));

    // Identity: only flood motors that are S2 motors from the config.
    for (int id : ids) {
      Motor m(bus, static_cast<uint8_t>(id));
      const auto it = cfg.models.find(static_cast<uint8_t>(id));
      if (it == cfg.models.end()) throw std::runtime_error("ID " + std::to_string(id) + " is not in " + cfg.path);
      m.set_expected_model(it->second);
      std::string reported;
      if (!m.verify_identity(&reported)) {
        throw std::runtime_error("ID " + std::to_string(id) + " reports model '" + reported + "', config expects '" +
                                 it->second + "': refusing to test");
      }
    }

    const double clock = bus.can_clock_hz();
    TimingGuard guard(bus);
    std::printf("adapter %s, CAN clock %.0f Hz, original timing: nominal %s, data %s; %s frames, %s, %s\n",
                bus.path().c_str(), clock, sp_text(guard.original_nominal()).c_str(),
                sp_text(guard.original_data()).c_str(), type_name(type),
                rate > 0 ? (std::to_string(static_cast<int>(rate)) + " Hz").c_str() : "as fast as possible",
                ("timeout " + std::to_string(timeout_ms).substr(0, 4) + " ms").c_str());

    std::vector<std::pair<BitTiming, BitTiming>> plan;
    if (sweep) {
      for (double nsp : {0.70, 0.75, 0.775, 0.80, 0.825}) {
        for (double dsp : {0.65, 0.70, 0.75, 0.80}) {
          plan.push_back({timing_for(clock, 1e6, nsp, 17), timing_for(clock, 5e6, dsp, 4)});
        }
      }
      std::printf("sweep: %zu settings x %.0f s, BRS on\n", plan.size(), duration);
    } else if (a.has("sp")) {
      const std::string v = a.str("sp");
      const auto comma = v.find(',');
      if (comma == std::string::npos) throw std::runtime_error("--sp expects NOMINAL,DATA e.g. 0.80,0.765");
      plan.push_back({timing_for(clock, 1e6, std::stod(v.substr(0, comma)), 17),
                      timing_for(clock, 5e6, std::stod(v.substr(comma + 1)), 4)});
    }

    bus.set_brs(brs);
    if (cfg.retransmit) {  // config [bus] retransmit, RAM only
      const std::string want = *cfg.retransmit ? "1" : "0";
      if (bus.conf_get("can.automatic_retransmission") != want) bus.conf_set("can.automatic_retransmission", want);
    }
    const std::string retrans = bus.conf_get("can.automatic_retransmission");
    if (a.has("pipeline")) {
      if (rate <= 0) throw std::runtime_error("--pipeline needs --rate, e.g. --rate 1000");
      if (sweep) throw std::runtime_error("--pipeline cannot be combined with --sweep");
      if (!plan.empty()) guard.set(plan[0].first, plan[0].second);
      const double stagger = a.num("stagger-us", cfg.stagger_us);
      std::printf("timing: nominal %s, data %s, BRS %s, retransmit %s, stagger %.0f us\n",
                  plan.empty() ? sp_text(guard.original_nominal()).c_str() : sp_text(plan[0].first).c_str(),
                  plan.empty() ? sp_text(guard.original_data()).c_str() : sp_text(plan[0].second).c_str(),
                  brs ? "on" : "off", retrans == "1" ? "on" : retrans == "0" ? "off" : "?", stagger);
      const PipeResult r = run_pipelined(bus, ids, type, rate, duration, stagger);
      print_pipelined(r, ids);
      if (cli::g_stop) std::printf("interrupted (Ctrl-C)\n");
      return std::string(r.grade()) == "PASS" ? 0 : 1;
    }
    std::vector<RunResult> results;
    print_header(ids);
    if (plan.empty()) {
      RunResult r = run_once(bus, ids, type, rate, duration, timeout);
      r.nom = guard.original_nominal();
      r.dat = guard.original_data();
      r.brs = brs;
      print_row(r, ids);
      print_details(r, ids, a.has("late-log"));
      results.push_back(r);
    }
    for (const auto& [nom, dat] : plan) {
      if (cli::g_stop) break;
      guard.set(nom, dat);
      RunResult r = run_once(bus, ids, type, rate, duration, timeout);
      r.nom = nom;
      r.dat = dat;
      r.brs = brs;
      print_row(r, ids);
      if (!sweep) print_details(r, ids, a.has("late-log"));
      results.push_back(r);
    }
    if (cli::g_stop) std::printf("interrupted (Ctrl-C)\n");
    for (const auto& r : results) {
      if (std::string(r.grade()) != "PASS") return 1;
    }
    return 0;
  } catch (const std::exception& e) {
    std::cerr << "error: " << e.what() << "\n";
    return 1;
  }
}
