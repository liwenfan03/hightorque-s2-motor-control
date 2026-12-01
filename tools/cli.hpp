// Small helpers for the command line tools (copied from the 4438 / 5047 project's cli_common.hpp).
#pragma once

#include <atomic>
#include <chrono>
#include <iostream>
#include <thread>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#if defined(__APPLE__)
#include <mach/mach.h>
#include <mach/mach_time.h>
#include <mach/thread_policy.h>
#elif defined(__linux__)
#include <pthread.h>
#include <sched.h>
#include <sys/mman.h>
#endif
#include <sys/stat.h>

namespace cli {

// --log FILE: create the parent directories and check the file can be written BEFORE anything is sent
// (the runner opens it again for writing).  Throws if it cannot.
inline void prepare_log(const std::string& path) {
  if (path.empty()) return;
  const auto slash = path.find_last_of('/');
  if (slash != std::string::npos && slash > 0) {
    const std::string dir = path.substr(0, slash);
    for (size_t i = 1; i <= dir.size(); i++) {
      if (i == dir.size() || dir[i] == '/') ::mkdir(dir.substr(0, i).c_str(), 0755);  // mkdir -p
    }
  }
  std::FILE* f = std::fopen(path.c_str(), "a");
  if (!f) throw std::runtime_error("cannot write log file " + path + " (nothing was sent)");
  std::fclose(f);
}

inline std::atomic<bool> g_stop{false};

inline void install_ctrl_c() {
  std::signal(SIGINT, [](int) { g_stop = true; });
  std::signal(SIGTERM, [](int) { g_stop = true; });
  std::signal(SIGHUP, [](int) { g_stop = true; });
  std::signal(SIGPIPE, SIG_IGN);  // `| head` must not kill us before we stop the motors
}

// "--key value" and "--flag" arguments, plus positional arguments.
class Args {
 public:
  Args(int argc, char** argv) {
    for (int i = 1; i < argc; i++) {
      std::string a = argv[i];
      if (a.rfind("--", 0) == 0) {
        std::string key = a.substr(2);
        if (i + 1 < argc && std::string(argv[i + 1]).rfind("--", 0) != 0) {
          kv_[key] = argv[++i];
        } else {
          kv_[key] = "";
        }
      } else {
        positional_.push_back(a);
      }
    }
  }
  bool has(const std::string& k) const { return kv_.count(k) > 0; }
  std::string str(const std::string& k, const std::string& def = "") const {
    auto it = kv_.find(k);
    return it == kv_.end() ? def : it->second;
  }
  double num(const std::string& k, double def) const {
    auto it = kv_.find(k);
    if (it == kv_.end() || it->second.empty()) return def;
    char* end = nullptr;
    const double v = std::strtod(it->second.c_str(), &end);
    if (!end || *end) throw std::runtime_error("--" + k + " expects a number, got '" + it->second + "'");
    return v;
  }
  const std::vector<std::string>& positional() const { return positional_; }
  // Keys given on the command line that are not in `known` (typo protection).
  std::vector<std::string> unknown(const std::vector<std::string>& known) const {
    std::vector<std::string> out;
    for (const auto& [k, v] : kv_) {
      bool found = false;
      for (const auto& n : known) found = found || n == k;
      if (!found) out.push_back(k);
    }
    return out;
  }

 private:
  std::map<std::string, std::string> kv_;
  std::vector<std::string> positional_;
};

// "1,2" -> {1, 2}
inline std::vector<int> parse_id_list(const std::string& s) {
  std::vector<int> out;
  std::stringstream ss(s);
  std::string item;
  while (std::getline(ss, item, ',')) {
    char* end = nullptr;
    const long v = std::strtol(item.c_str(), &end, 10);
    if (item.empty() || !end || *end || v < 1 || v > 126) throw std::runtime_error("bad motor id '" + item + "' (1..126)");
    out.push_back(static_cast<int>(v));
  }
  if (out.empty()) throw std::runtime_error("empty --id list");
  return out;
}

// Ask the OS to treat the calling thread as a real-time thread (--rt).
//   macOS: THREAD_TIME_CONSTRAINT_POLICY (the policy CoreAudio uses), no root needed.
//   Linux: SCHED_FIFO priority 80 + mlockall (needs root or CAP_SYS_NICE / rtprio limit).
// Returns false (with a message) if the OS refused.
inline bool make_realtime(double hz) {
#if defined(__APPLE__)
  mach_timebase_info_data_t tb;
  mach_timebase_info(&tb);
  const double ticks_per_ns = static_cast<double>(tb.denom) / tb.numer;
  const double period_ns = 1e9 / hz;
  thread_time_constraint_policy_data_t pol;
  pol.period = static_cast<uint32_t>(period_ns * ticks_per_ns);
  pol.computation = static_cast<uint32_t>(0.5 * period_ns * ticks_per_ns);  // CPU time we need per period
  pol.constraint = static_cast<uint32_t>(period_ns * ticks_per_ns);         // must be done within one period
  pol.preemptible = 1;
  const kern_return_t kr = thread_policy_set(mach_thread_self(), THREAD_TIME_CONSTRAINT_POLICY,
                                             reinterpret_cast<thread_policy_t>(&pol),
                                             THREAD_TIME_CONSTRAINT_POLICY_COUNT);
  if (kr != KERN_SUCCESS) {
    std::cerr << "warning: thread_policy_set failed (" << kr << ")\n";
    return false;
  }
  std::cerr << "real-time: macOS time-constraint policy, period " << period_ns / 1000 << " us\n";
  return true;
#elif defined(__linux__)
  (void)hz;
  if (::mlockall(MCL_CURRENT | MCL_FUTURE) != 0) std::cerr << "warning: mlockall failed\n";
  sched_param sp{};
  sp.sched_priority = 80;
  if (pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp) != 0) {
    std::cerr << "warning: SCHED_FIFO failed (run as root or set rtprio in /etc/security/limits.conf)\n";
    return false;
  }
  std::cerr << "real-time: SCHED_FIFO priority 80\n";
  return true;
#else
  (void)hz;
  std::cerr << "warning: --rt not supported on this OS\n";
  return false;
#endif
}

// Fixed-rate loop: sleep until the next period, then busy-wait the last 200 us for low jitter.
class Rate {
 public:
  explicit Rate(double hz)
      : period_(std::chrono::nanoseconds(static_cast<int64_t>(1e9 / hz))), next_(Clock::now() + period_) {}

  void sleep() {
    const auto spin = std::chrono::microseconds(200);
    if (next_ - Clock::now() > spin) std::this_thread::sleep_until(next_ - spin);
    while (Clock::now() < next_) {
    }
    next_ += period_;
    // If we fell far behind (e.g. the process was paused), do not try to catch up.
    if (Clock::now() > next_ + 10 * period_) next_ = Clock::now() + period_;
  }

 private:
  using Clock = std::chrono::steady_clock;
  std::chrono::nanoseconds period_;
  Clock::time_point next_;
};

}  // namespace cli
