// Plots of a run (2026-12-01): one self-contained HTML page per run (inline SVG, hover crosshair,
// light / dark), stacked panels on one time axis, every motor in its own color:
//   angle (measured + command), position - command, velocity (measured + setpoint), acceleration
//   (estimated from the measured velocity), torque (measured + command), reply latency + lost requests.
// Every trace is reduced to at most kBuckets min / max buckets, so the page stays ~100-200 KB whatever the
// run length; write_trace_csv() keeps at most max_rows rows per motor.
#pragma once

#include <string>
#include <vector>

#include "hts2/runner.hpp"

namespace hts2 {

struct PlotSpec {
  std::string title;               // e.g. "control position sine"
  std::vector<std::string> notes;  // lines under the title (parameters, RESULT, link summary)
  std::vector<double> origin;      // per motor: raw turns subtracted from positions (zero or start)
  std::string origin_label;        // "from the zero" / "from the start"
};

void write_plot_html(const std::string& path, const RunTrace& trace, const PlotSpec& spec);

// Every k-th reply (k chosen so that a motor has at most max_rows rows), with the command in effect.
// Columns: t_s, phase, id, mode, angle_deg, vel_dps, tqe_nm, cmd_pos_deg, cmd_vel_dps, cmd_tqe_nm, latency_us
void write_trace_csv(const std::string& path, const RunTrace& trace, const std::vector<double>& origin,
                     size_t max_rows = 1000);

// Estimated acceleration (turns / s^2) of every reply: velocity smoothed over +-5 ms, central difference
// over +-5 ms.  Same length as m.rx; NaN where it cannot be estimated.
std::vector<double> estimate_acceleration(const MotorTrace& m);

}  // namespace hts2
