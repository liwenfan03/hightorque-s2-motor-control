#include "hts2/runner.hpp"

#include "hts2/pairing.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <deque>
#include <stdexcept>
#include <thread>

namespace hts2 {

namespace {

using Clock = std::chrono::steady_clock;

double percentile(std::vector<double> v, double p) {
  if (v.empty()) return NAN;
  std::sort(v.begin(), v.end());
  const size_t i = std::min(v.size() - 1, static_cast<size_t>(p * (v.size() - 1) + 0.5));
  return v[i];
}

}  // namespace

const char* stop_name(RunReport::Stop s) {
  switch (s) {
    case RunReport::Stop::Done: return "done";
    case RunReport::Stop::Reached: return "reached";
    case RunReport::Stop::Timeout: return "TIMEOUT";
    case RunReport::Stop::Limits: return "SAFETY: joint limits";
    case RunReport::Stop::Interrupted: return "interrupted (Ctrl-C)";
    case RunReport::Stop::Travel: return "SAFETY: max travel";
    case RunReport::Stop::Speed: return "SAFETY: max velocity";
    case RunReport::Stop::Fault: return "SAFETY: motor fault";
    case RunReport::Stop::Stale: return "SAFETY: no reply";
    case RunReport::Stop::AdapterError: return "SAFETY: adapter error";
    case RunReport::Stop::Torque: return "SAFETY: torque";
  }
  return "?";
}

uint64_t RunReport::lost_run() const {
  uint64_t s = 0;
  for (const auto& m : motors) s += m.lost_run;
  return s;
}

uint64_t RunReport::lost_exit() const {
  uint64_t s = 0;
  for (const auto& m : motors) s += m.lost_exit;
  return s;
}

uint64_t RunReport::lost_start() const {
  uint64_t s = 0;
  for (const auto& m : motors) s += m.lost_start;
  return s;
}

const char* RunReport::link_grade() const {
  if (lost_run() > lost_start() || !after.clean() || adapter_errors > 0) return "FAIL";
  if (lost_start() + lost_exit() > 0) return "WARN (lost only at a mode change: run start / exit)";
  if (late_sends > 0) return "WARN (late sends: host scheduling)";
  return "PASS";
}

RunReport run_pipelined(Adapter& bus, std::vector<Motor*> motors, const CommandFn& command, const RunOptions& opt) {
  if (motors.empty()) throw std::invalid_argument("run_pipelined: no motors");
  for (Motor* m : motors) {
    if (!m->verified()) throw std::runtime_error("run_pipelined: motor " + std::to_string(m->id()) + " is not verified");
  }
  if (opt.rate <= 0 || opt.rate > 2000) throw std::invalid_argument("rate must be in (0, 2000] Hz");
  if (!opt.pos_window.empty() && opt.pos_window.size() != motors.size()) {
    throw std::invalid_argument("pos_window needs one range per motor");
  }

  RunReport r;
  r.rate = opt.rate;
  r.motors.resize(motors.size());
  std::map<int, size_t> index;
  for (size_t i = 0; i < motors.size(); i++) {
    index[motors[i]->id()] = i;
    r.motors[i].id = motors[i]->id();
  }

  std::string line;
  bus.bus_off(&line);
  if (parse_can_status(line).busoff == 1) bus.restart_can();
  bus.drain(std::chrono::milliseconds(20));

  // Start state (sequential queries).
  for (size_t i = 0; i < motors.size(); i++) {
    auto rep = motors[i]->query(opt.type, Query::State);
    if (!rep || !rep->matches || !rep->state.position) {
      throw std::runtime_error("motor " + std::to_string(motors[i]->id()) + ": no state reply before the start");
    }
    const MotorState& s = rep->state;
    if (s.fault && *s.fault != 0) {
      throw std::runtime_error("motor " + std::to_string(s.id) + " reports fault " + std::to_string(*s.fault) +
                               " before the start");
    }
    if (s.velocity && std::fabs(*s.velocity) > 0.05) {
      throw std::runtime_error("motor " + std::to_string(s.id) + " is moving before the start");
    }
    r.motors[i].start = s;
    r.motors[i].last = s;
  }

  const uint64_t err0 = bus.adapter_errors();

  std::FILE* log = nullptr;
  if (!opt.log_path.empty()) {
    log = std::fopen(opt.log_path.c_str(), "w");
    if (!log) throw std::runtime_error("cannot write " + opt.log_path);
    std::fprintf(log, "# rate_hz=%.0f duration_s=%.3f\nt_s,phase,id,mode,fault,pos,vel,tqe,latency_us,age\n", opt.rate,
                 opt.duration);
  }

  // Timeline for the pairing after the run (pairing.hpp), per motor.
  const auto t_zero = Clock::now();
  auto us = [&](Clock::time_point t) { return std::chrono::duration<double, std::micro>(t - t_zero).count(); };
  std::vector<std::vector<double>> sent_us(motors.size()), rx_us(motors.size());
  std::vector<std::vector<bool>> sent_in_run(motors.size());
  struct Row {  // one CSV line, written after the pairing
    size_t motor, reply;
    const char* phase;
    MotorState s;
  };
  std::vector<Row> rows;  // every reply (the trace), also the CSV
  rows.reserve(static_cast<size_t>(opt.rate * (opt.duration + 2)) * motors.size());
  std::vector<std::vector<CommandValues>> sent_cmd(motors.size());
  double run_end_us = NAN;

  std::vector<uint64_t> last_reply_tick(motors.size(), 0);
  std::vector<Clock::time_point> last_rx(motors.size(), Clock::now());
  double run_start_us = 0;  // set when the run phase starts
  uint64_t tick = 0;
  const char* phase = "run";
  Phase phase_e = Phase::Run;  // the same, for the observer
  bool run_phase = true;
  RunObserver* const obs = opt.observer;

  auto process = [&](std::vector<CanFrame>& rx) {
    for (const auto& f : rx) {
      const auto it = index.find(decode_id(f.id).sender);
      if (it == index.end()) continue;
      const size_t i = it->second;
      MotorRunStats& st = r.motors[i];
      const size_t reply = rx_us[i].size();
      rx_us[i].push_back(us(f.rx_time));
      MotorState s;
      if (!parse_reply(f.id, f.data, s) || !s.position) continue;
      rows.push_back({i, reply, phase, s});
      if (obs) obs->on_rx(i, (rx_us[i].back() - run_start_us) * 1e-6, phase_e, s);
      st.last = s;
      st.max_gap_ticks = std::max(st.max_gap_ticks, tick - last_reply_tick[i]);
      last_reply_tick[i] = tick;
      last_rx[i] = f.rx_time;
      if (run_phase) {
        const double travel = std::fabs(*s.position - *st.start.position);
        st.max_travel = std::max(st.max_travel, travel);
        if (s.velocity) st.max_abs_vel = std::max(st.max_abs_vel, std::fabs(*s.velocity));
        if (s.torque) {
          if (st.tqe_n == 0) st.tqe_min = st.tqe_max = *s.torque;
          st.tqe_min = std::min(st.tqe_min, *s.torque);
          st.tqe_max = std::max(st.tqe_max, *s.torque);
          st.tqe_sum += *s.torque;
          st.tqe_n++;
        }
        if (s.mode) st.modes[*s.mode]++;
        if (s.fault) st.faults[*s.fault]++;
      }
    }
    rx.clear();
  };

  const auto period = std::chrono::nanoseconds(static_cast<long long>(1e9 / opt.rate));
  std::vector<CanFrame> rx;
  auto wait_until = [&](Clock::time_point due) {
    while (Clock::now() < due - std::chrono::microseconds(100)) {
      if (bus.wait_frames(rx, due - std::chrono::microseconds(100))) process(rx);
    }
    while (Clock::now() < due) {
    }
  };
  auto send = [&](const std::vector<Command>& cmds) {
    std::vector<CanFrame> frames;
    for (size_t i = 0; i < motors.size(); i++) frames.push_back(motors[i]->frame(cmds[i]));
    tick++;
    const auto now = Clock::now();
    auto record = [&](size_t i, Clock::time_point t) {
      sent_us[i].push_back(us(t));
      sent_in_run[i].push_back(run_phase);
      sent_cmd[i].push_back(decode_command(cmds[i]));
      if (obs) obs->on_tx(i, (sent_us[i].back() - run_start_us) * 1e-6, phase_e, sent_cmd[i].back());
    };
    if (opt.stagger_us <= 0 || motors.size() == 1) {
      bus.write_frames(frames);
      for (size_t i = 0; i < motors.size(); i++) record(i, now);
      return;
    }
    for (size_t i = 0; i < motors.size(); i++) {
      const auto at = now + std::chrono::microseconds(static_cast<long long>(i * opt.stagger_us));
      if (i > 0) wait_until(at);  // keeps reading replies meanwhile (their receive time = latency)
      bus.write_frames({frames[i]});
      record(i, Clock::now());
    }
  };

  // Pair replies with requests (offline), fill the link statistics, write the CSV.
  auto finish = [&]() {
    std::vector<Pairing> pairs(motors.size());
    for (size_t i = 0; i < motors.size(); i++) {
      MotorRunStats& st = r.motors[i];
      pairs[i] = pair_replies(sent_us[i], rx_us[i], Adapter::kMinReplyUs);
      const Pairing& p = pairs[i];
      st.sent = sent_us[i].size();
      st.received = rx_us[i].size();
      st.unexpected = p.unexpected;
      for (size_t k = 0; k < sent_us[i].size(); k++) {
        if (sent_in_run[i][k]) st.sent_run++;
        if (!p.request_answered[k]) {
          (sent_in_run[i][k] ? st.lost_run : st.lost_exit)++;
          if (sent_in_run[i][k] && sent_us[i][k] - run_start_us < kStartTicks * 1e6 / opt.rate) st.lost_start++;
          if (st.lost_at_s.size() < 50) st.lost_at_s.push_back((sent_us[i][k] - run_start_us) * 1e-6);
        }
      }
      for (size_t j = 0; j < rx_us[i].size(); j++) {
        const int64_t k = p.request_of_reply[j];
        if (k < 0 || !sent_in_run[i][static_cast<size_t>(k)]) continue;
        st.latency_us.push_back(rx_us[i][j] - sent_us[i][static_cast<size_t>(k)]);
        const auto before = std::upper_bound(sent_us[i].begin(), sent_us[i].end(), rx_us[i][j]) - sent_us[i].begin();
        st.age[static_cast<int>(std::min<int64_t>(before - k, 9))]++;
      }
    }
    // The trace (times relative to the run start).
    auto tr = std::make_shared<RunTrace>();
    tr->rate = opt.rate;
    tr->run_end = std::isfinite(run_end_us) ? (run_end_us - run_start_us) * 1e-6 : NAN;
    tr->motors.resize(motors.size());
    auto phase_of = [](const char* p) {
      const std::string s = p;
      return s == "run" ? Phase::Run : s == "brake" ? Phase::Brake : s == "stop" ? Phase::Stop : Phase::Silence;
    };
    for (size_t i = 0; i < motors.size(); i++) {
      MotorTrace& m = tr->motors[i];
      m.id = motors[i]->id();
      m.tx.reserve(sent_us[i].size());
      for (size_t k = 0; k < sent_us[i].size(); k++) {
        const double t = (sent_us[i][k] - run_start_us) * 1e-6;
        m.tx.push_back({t, sent_in_run[i][k] ? Phase::Run : Phase::Brake, sent_cmd[i][k]});
        if (!pairs[i].request_answered[k]) m.lost_t.push_back(t);
      }
    }
    for (const Row& w : rows) {
      const int64_t k = pairs[w.motor].request_of_reply[w.reply];
      const auto& snt = sent_us[w.motor];
      const double t_rx = rx_us[w.motor][w.reply];
      double lat = NAN;
      int age = 0;
      if (k >= 0) {
        lat = t_rx - snt[static_cast<size_t>(k)];
        age = static_cast<int>(std::upper_bound(snt.begin(), snt.end(), t_rx) - snt.begin() - k);
      }
      const MotorState& s = w.s;
      tr->motors[w.motor].rx.push_back({(t_rx - run_start_us) * 1e-6, phase_of(w.phase), s.mode ? *s.mode : -1,
                                        s.fault ? *s.fault : -1, *s.position, s.velocity ? *s.velocity : NAN,
                                        s.torque ? *s.torque : NAN, lat, age});
    }
    r.trace = tr;
    if (!log) return;
    std::fprintf(log, "# run phase starts at t_s=%.6f\n", run_start_us * 1e-6);
    for (const Row& w : rows) {
      const int64_t k = pairs[w.motor].request_of_reply[w.reply];
      double lat = NAN;
      long long age = 0;
      const auto& snt = sent_us[w.motor];
      const double t_rx = rx_us[w.motor][w.reply];
      if (k >= 0) {
        lat = t_rx - snt[static_cast<size_t>(k)];
        age = static_cast<long long>(std::upper_bound(snt.begin(), snt.end(), t_rx) - snt.begin()) - k;
      }
      const MotorState& s = w.s;
      std::fprintf(log, "%.6f,%s,%u,%d,%d,%.6f,%.6f,%.4f,%.0f,%lld\n", t_rx * 1e-6, w.phase, s.id,
                   s.mode ? *s.mode : -1, s.fault ? *s.fault : -1, *s.position, s.velocity ? *s.velocity : NAN,
                   s.torque ? *s.torque : NAN, lat, age);
    }
    std::fclose(log);
    log = nullptr;
  };
  auto all = [&](Command (*make)(DataType, Query)) {
    std::vector<Command> c;
    for (size_t i = 0; i < motors.size(); i++) c.push_back(make(opt.type, Query::State));
    return c;
  };

  // Brake until slow, then stop.  Used at the end and after any failure.
  auto brake_then_stop = [&](Clock::time_point from) {
    run_phase = false;
    phase = "brake";
    phase_e = Phase::Brake;
    auto due = from;
    const auto brake_end = from + std::chrono::microseconds(static_cast<long long>(opt.brake_s * 1e6));
    const uint64_t brake_start_tick = tick;
    for (;;) {
      wait_until(due);
      bool slow = tick - brake_start_tick >= 20;  // a few fresh replies first
      for (const auto& st : r.motors) {
        if (!st.last.velocity || std::fabs(*st.last.velocity) >= 0.02) slow = false;
      }
      if (slow) {
        r.braked_to_rest = true;
        break;
      }
      if (Clock::now() >= brake_end || opt.brake_s <= 0) break;
      send(all(&hts2::brake));
      due += period;
    }
    phase = "stop";
    phase_e = Phase::Stop;
    for (int k = 0; k < 5; k++) {
      wait_until(due);
      send(all(&hts2::stop));
      due += period;
    }
    const auto drain_end = Clock::now() + std::chrono::milliseconds(30);
    while (Clock::now() < drain_end) {
      if (bus.wait_frames(rx, drain_end)) process(rx);
    }
    // The motors have no command watchdog: make sure every one of them really is in stop.  If the
    // pipelined stop frames were lost (e.g. the adapter dropped input), send stop one by one and wait
    // for each reply (the reply shows the mode before the command, so query afterwards).
    for (size_t i = 0; i < motors.size(); i++) {
      for (int attempt = 0; attempt < 3; attempt++) {
        auto q = motors[i]->query(opt.type, Query::State);
        if (q && q->parsed && q->state.mode && *q->state.mode == static_cast<uint8_t>(Mode::Stop)) {
          r.motors[i].last = q->state;
          break;
        }
        r.motors[i].stop_retries++;
        motors[i]->stop(opt.type);
      }
    }
  };

  if (obs) {
    RunInfo info;
    info.rate = opt.rate;
    info.duration = opt.duration;
    for (size_t i = 0; i < motors.size(); i++) {
      info.ids.push_back(motors[i]->id());
      info.start.push_back(r.motors[i].start);
    }
    obs->on_begin(info);
  }

  try {
    const auto start = Clock::now() + std::chrono::milliseconds(2);
    run_start_us = us(start);
    const auto end = start + std::chrono::microseconds(static_cast<long long>(opt.duration * 1e6));
    auto due = start;
    for (uint64_t k = 0;; k++) {
      due = start + k * period;
      if (due >= end) {
        if (opt.until) r.stop = RunReport::Stop::Timeout;
        break;
      }
      wait_until(due);
      // Safety on the newest state.
      if (opt.stop_flag && *opt.stop_flag) {
        r.stop = RunReport::Stop::Interrupted;
        break;
      }
      if (bus.adapter_errors() > err0) {
        r.stop = RunReport::Stop::AdapterError;
        r.stop_detail = "adapter printed ERR";
        break;
      }
      bool stop = false;
      for (size_t i = 0; i < motors.size() && !stop; i++) {
        const MotorRunStats& st = r.motors[i];
        const MotorState& s = st.last;
        char b[160];
        if (s.fault && *s.fault != 0) {
          r.stop = RunReport::Stop::Fault;
          std::snprintf(b, sizeof(b), "ID %u fault %u", st.id, *s.fault);
          stop = true;
        } else if (std::fabs(*s.position - *st.start.position) > opt.max_travel) {
          r.stop = RunReport::Stop::Travel;
          std::snprintf(b, sizeof(b), "ID %u moved %.1f deg from the start (limit %.1f)", st.id,
                        360 * std::fabs(*s.position - *st.start.position), 360 * opt.max_travel);
          stop = true;
        } else if (!opt.pos_window.empty() &&
                   (*s.position < opt.pos_window[i].first || *s.position > opt.pos_window[i].second)) {
          r.stop = RunReport::Stop::Limits;
          std::snprintf(b, sizeof(b), "ID %u at %+.4f r, outside its joint limits [%+.4f, %+.4f] r", st.id, *s.position,
                        opt.pos_window[i].first, opt.pos_window[i].second);
          stop = true;
        } else if (s.velocity && std::fabs(*s.velocity) > opt.max_vel) {
          r.stop = RunReport::Stop::Speed;
          std::snprintf(b, sizeof(b), "ID %u at %.3f turns/s (limit %.3f)", st.id, *s.velocity, opt.max_vel);
          stop = true;
        } else if (i < opt.max_tqe.size() && s.torque && std::fabs(*s.torque) > opt.max_tqe[i]) {
          r.stop = RunReport::Stop::Torque;
          std::snprintf(b, sizeof(b), "ID %u reports %.2f Nm (limit %.2f)", st.id, *s.torque, opt.max_tqe[i]);
          stop = true;
        } else if (tick - last_reply_tick[i] > static_cast<uint64_t>(opt.max_stale_ticks)) {
          r.stop = RunReport::Stop::Stale;
          std::snprintf(b, sizeof(b), "ID %u: no reply for %llu ticks", st.id,
                        static_cast<unsigned long long>(tick - last_reply_tick[i]));
          stop = true;
        }
        if (stop) r.stop_detail = b;
      }
      if (stop) break;
      const double t_now = std::chrono::duration<double>(due - start).count();
      if (opt.until && opt.until(t_now)) {
        r.stop = RunReport::Stop::Reached;
        break;
      }
      const double delay_us = std::chrono::duration<double, std::micro>(Clock::now() - due).count();
      r.max_send_delay_us = std::max(r.max_send_delay_us, delay_us);
      if (delay_us > 0.25 * 1e6 / opt.rate) r.late_sends++;
      const double t = std::chrono::duration<double>(due - start).count();
      std::vector<Command> cmds;
      for (size_t i = 0; i < motors.size(); i++) cmds.push_back(command(i, t, r.motors[i].start, r.motors[i].last));
      // Torque an MIT command would give at the newest state (the frame has no torque limit of its own).
      for (size_t i = 0; i < cmds.size() && i < opt.max_tqe.size() && !stop; i++) {
        const MotorState& s = r.motors[i].last;
        if (!std::isfinite(opt.max_tqe[i]) || !s.position || !s.velocity) continue;
        const CommandValues v = decode_command(cmds[i]);
        if (v.mode != static_cast<uint8_t>(Mode::Mit)) continue;
        const double tau = v.kp * (v.pos - *s.position) + v.kd * (v.vel - *s.velocity) + (std::isnan(v.tqe) ? 0.0 : v.tqe);
        if (std::fabs(tau) > opt.max_tqe[i]) {
          char b[160];
          std::snprintf(b, sizeof(b), "ID %u: the MIT command would give %.2f Nm (limit %.2f); not sent", r.motors[i].id, tau,
                        opt.max_tqe[i]);
          r.stop = RunReport::Stop::Torque;
          r.stop_detail = b;
          stop = true;
        }
      }
      if (stop) break;
      send(cmds);
      r.ticks++;
    }
    r.seconds = std::chrono::duration<double>(Clock::now() - start).count();
    // The exit starts at the next tick, never right after the last command: a motor misses a request
    // that follows another one too closely (2026-12-01: the last run command was lost every time).
    Clock::time_point exit_from = due;
    run_end_us = us(due);

    if (opt.silence_s > 0 && r.stop == RunReport::Stop::Done) {
      // Watchdog probe: send nothing, then look where the motors are.
      run_phase = false;
      phase = "silence";
      phase_e = Phase::Silence;
      const auto drain_end = Clock::now() + std::chrono::milliseconds(20);
      while (Clock::now() < drain_end) {
        if (bus.wait_frames(rx, drain_end)) process(rx);
      }
      std::vector<double> p0;
      std::vector<Clock::time_point> t0;
      for (size_t i = 0; i < motors.size(); i++) {
        p0.push_back(*r.motors[i].last.position);
        t0.push_back(last_rx[i]);
      }
      const auto silence_end = Clock::now() + std::chrono::microseconds(static_cast<long long>(opt.silence_s * 1e6));
      while (Clock::now() < silence_end) {
        if (bus.wait_frames(rx, silence_end)) process(rx);
      }
      for (size_t i = 0; i < motors.size(); i++) {
        auto rep = motors[i]->query(opt.type, Query::State);
        if (rep && rep->parsed && rep->state.position) {
          const double dt = std::chrono::duration<double>(rep->frame.rx_time - t0[i]).count();
          r.motors[i].silence_vel = (*rep->state.position - p0[i]) / dt;
          r.motors[i].silence_mode = rep->state.mode;
          r.motors[i].last = rep->state;
        }
      }
      exit_from = Clock::now();
    }
    brake_then_stop(exit_from);
  } catch (...) {
    // Best effort: brake and stop everything, then report the original error.
    try {
      for (int k = 0; k < 3; k++) {
        send(all(&hts2::brake));
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
      }
      for (int k = 0; k < 3; k++) {
        send(all(&hts2::stop));
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
      }
    } catch (...) {
    }
    try {
      finish();  // keep the CSV of what happened
    } catch (...) {
    }
    if (log) std::fclose(log);
    if (obs) {
      std::string what = "unknown error";
      try {
        throw;
      } catch (const std::exception& e) {
        what = e.what();
      } catch (...) {
      }
      obs->on_end(nullptr, what);
    }
    throw;
  }

  finish();
  for (size_t i = 0; i < motors.size(); i++) r.motors[i].final_mode = r.motors[i].last.mode;
  r.adapter_errors = bus.adapter_errors() - err0;
  bus.bus_off(&r.status_after);
  r.after = parse_can_status(r.status_after);
  if (obs) obs->on_end(&r, "");
  return r;
}

std::string format_link_report(const RunReport& r) {
  std::string out;
  char b[256];
  std::snprintf(b, sizeof(b),
                "link: %.0f Hz pipelined, %llu ticks in %.2f s (%.1f Hz), late sends %llu, max send delay %.0f us\n",
                r.rate, static_cast<unsigned long long>(r.ticks), r.seconds, r.seconds > 0 ? r.ticks / r.seconds : 0.0,
                static_cast<unsigned long long>(r.late_sends), r.max_send_delay_us);
  out += b;
  out += "  ID   run sent  lost (start)  loss %   exit lost   latency us p50 / p99 / p99.9 / max   age 1 / 2 / 3+ %   "
         "max gap\n";
  for (const auto& m : r.motors) {
    uint64_t n = 0, a1 = 0, a2 = 0, a3 = 0;
    for (const auto& [a, c] : m.age) {
      n += c;
      (a <= 1 ? a1 : a == 2 ? a2 : a3) += c;
    }
    const double loss = m.sent_run ? 100.0 * m.lost_run / m.sent_run : 0.0;
    std::snprintf(b, sizeof(b),
                  "  %-3u %9llu %5llu (%3llu) %8.3f   %4llu / %-4llu %6.0f / %5.0f / %5.0f / %6.0f     %5.1f / %5.1f / %5.1f   "
                  "%4llu ticks%s\n",
                  m.id, static_cast<unsigned long long>(m.sent_run), static_cast<unsigned long long>(m.lost_run),
                  static_cast<unsigned long long>(m.lost_start), loss,
                  static_cast<unsigned long long>(m.lost_exit),
                  static_cast<unsigned long long>(m.sent - m.sent_run), percentile(m.latency_us, 0.5),
                  percentile(m.latency_us, 0.99), percentile(m.latency_us, 0.999), percentile(m.latency_us, 1.0),
                  n ? 100.0 * a1 / n : 0.0, n ? 100.0 * a2 / n : 0.0, n ? 100.0 * a3 / n : 0.0,
                  static_cast<unsigned long long>(m.max_gap_ticks),
                  m.unexpected ? ("  unexpected " + std::to_string(m.unexpected)).c_str() : "");
    out += b;
  }
  for (const auto& m : r.motors) {
    if (m.lost_at_s.empty()) continue;
    std::snprintf(b, sizeof(b), "  ID %u lost requests sent at (s, run start = 0):", m.id);
    out += b;
    for (size_t k = 0; k < m.lost_at_s.size() && k < 12; k++) {
      std::snprintf(b, sizeof(b), " %.3f", m.lost_at_s[k]);
      out += b;
    }
    out += m.lost_at_s.size() > 12 ? " ...\n" : "\n";
  }
  std::snprintf(b, sizeof(b), "  adapter: %s, ERR lines %llu\n  link result: %s\n", r.status_after.c_str(),
                static_cast<unsigned long long>(r.adapter_errors), r.link_grade());
  out += b;
  return out;
}

std::string format_motion_report(const RunReport& r) {
  std::string out;
  char b[320];
  std::snprintf(b, sizeof(b), "stop reason: %s%s%s\n", stop_name(r.stop), r.stop_detail.empty() ? "" : " - ",
                r.stop_detail.c_str());
  out += b;
  for (const auto& m : r.motors) {
    const double p0 = m.start.position ? *m.start.position : NAN;
    const double p1 = m.last.position ? *m.last.position : NAN;
    std::snprintf(b, sizeof(b),
                  "  ID %u: start %+.5f r, end %+.5f r (%+.2f deg), max travel %.2f deg, max |vel| %.4f r/s, "
                  "tqe mean %+.3f [%+.3f, %+.3f] Nm (start %+.3f)\n",
                  m.id, p0, p1, 360 * (p1 - p0), 360 * m.max_travel, m.max_abs_vel,
                  m.tqe_n ? m.tqe_sum / m.tqe_n : NAN, m.tqe_min, m.tqe_max,
                  m.start.torque ? *m.start.torque : NAN);
    out += b;
    out += "         reply modes:";
    for (const auto& [mode, c] : m.modes) {
      std::snprintf(b, sizeof(b), " 0x%02X %s x%llu", mode, mode_name(mode), static_cast<unsigned long long>(c));
      out += b;
    }
    out += "   faults:";
    bool any = false;
    for (const auto& [f, c] : m.faults) {
      if (f == 0) continue;
      any = true;
      std::snprintf(b, sizeof(b), " %u x%llu", f, static_cast<unsigned long long>(c));
      out += b;
    }
    out += any ? "\n" : " none\n";
    if (m.silence_vel) {
      const bool moving = std::fabs(*m.silence_vel) > 0.01;
      std::snprintf(b, sizeof(b),
                    "         watchdog probe: %.4f r/s while nothing was sent, mode 0x%02X %s => %s\n", *m.silence_vel,
                    m.silence_mode ? *m.silence_mode : 0, m.silence_mode ? mode_name(*m.silence_mode) : "?",
                    moving ? "KEPT EXECUTING the last command (no watchdog)" : "stopped by itself");
      out += b;
    }
    std::snprintf(b, sizeof(b), "         exit: brake %s, final mode 0x%02X %s%s\n",
                  r.braked_to_rest ? "reached rest" : "timed out (still moving?)", m.final_mode ? *m.final_mode : 0,
                  m.final_mode ? mode_name(*m.final_mode) : "?",
                  m.stop_retries ? "  (pipelined stop was LOST; stop re-sent one by one)" : "");
    out += b;
  }
  return out;
}

}  // namespace hts2
