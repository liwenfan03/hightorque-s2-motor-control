// s2_tool test: fixed hardware test cases with a PASS / WARN / FAIL verdict (2026-12-01).
//
//   s2_tool test list | all | <name> [--id 1,2] [--out DIR]
//
// Every test runs both motors together in the 1 kHz pipelined loop (runner.hpp) with fixed parameters
// (the safe ranges verified on 2026-12-01), goes out and comes back (the joints end near the start),
// writes <out>/<name>.csv + <name>.txt and grades three things; the verdict is the worst of them:
//   link    steady-state loss (0 = PASS, <= max(1 frame, 0.01 %) = WARN, more = FAIL), loss at the start
//           or exit (WARN), adapter ERR / CAN errors (FAIL), age 1 share, longest reply gap, late sends
//   safety  stop reason, faults, final mode stop                     (a FAIL here stops `test all`)
//   motion  per test, e.g. end error of a position move, torque = kp x error, tracking rms
// No position limits (2026-12-01): the tests start wherever the joints are (no +-30 deg check, no max travel).
#pragma once

#include <atomic>
#include <chrono>
#include <string>
#include <vector>

#include "hts2/adapter.hpp"
#include "hts2/config.hpp"
#include "hts2/live.hpp"
#include "hts2/protocol.hpp"

namespace suite {

struct Env {
  hts2::Adapter* bus = nullptr;
  const hts2::Config* cfg = nullptr;
  hts2::DataType type = hts2::DataType::Float;
  std::chrono::microseconds timeout{20000};
  std::vector<int> ids;
  std::string zero_path;
  std::string out_dir;  // "" = <source>/logs/test_<date>_<time>
  const std::atomic<bool>* stop_flag = nullptr;
  hts2::LivePlot* live = nullptr;  // optional: every test shows up on the live page
};

// which = "list", "all" or a test name.  Returns 0 if every verdict is PASS / WARN, 1 otherwise.
int run(Env& env, const std::string& which);

}  // namespace suite
