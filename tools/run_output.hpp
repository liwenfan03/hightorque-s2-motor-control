// Per-run output of the tools (2026-12-01): logs/<kind>_<date>_<time>/ with
//   plot.html   the plots (plot.hpp; ~100-200 KB whatever the run length)
//   data.csv    every k-th reply, at most 1000 rows per motor
//   report.txt  the text report printed on the terminal
// --no-plot skips it; --log FILE still writes the full-rate CSV of every reply.
#pragma once

#include <cstdio>
#include <ctime>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

#include "cli.hpp"
#include "hts2/plot.hpp"
#include "hts2/runner.hpp"
#include "hts2/zero.hpp"

#ifndef HTS2_SOURCE_DIR
#define HTS2_SOURCE_DIR "."
#endif

namespace out {

inline std::string stamp() {
  std::time_t t = std::time(nullptr);
  char b[32];
  std::strftime(b, sizeof(b), "%Y%m%d_%H%M%S", std::localtime(&t));
  return b;
}

// Angles in the plot: from the stored zero when every motor has one, else from where each one started.
inline hts2::PlotSpec plot_spec(const hts2::RunReport& r, const std::string& zero_path, const std::string& title,
                                const std::vector<std::string>& notes) {
  hts2::PlotSpec s;
  s.title = title;
  s.notes = notes;
  bool all_zero = true;
  std::vector<double> zero_eff;
  for (const auto& m : r.motors) {
    const auto z = hts2::load_zero(zero_path, m.id);
    const double p0 = m.start.position ? *m.start.position : 0.0;
    if (!z) all_zero = false;
    zero_eff.push_back(z ? hts2::effective_zero(z->position, p0) : p0);
  }
  if (all_zero) {
    s.origin = zero_eff;
    s.origin_label = "from the zero";
  } else {
    for (const auto& m : r.motors) s.origin.push_back(m.start.position ? *m.start.position : 0.0);
    s.origin_label = "from the start";
  }
  return s;
}

// Writes plot / CSV (and the report) for one run; prints where.  name = file stem ("" = plot / data / report).
inline void save(const std::string& dir, const std::string& name, const hts2::RunReport& r, const std::string& zero_path,
                 const std::string& title, const std::vector<std::string>& notes, const std::string& report_text,
                 bool quiet = false) {
  if (!r.trace) return;
  cli::prepare_log(dir + "/.keep");
  std::remove((dir + "/.keep").c_str());
  const hts2::PlotSpec spec = plot_spec(r, zero_path, title, notes);
  const std::string html = dir + "/" + (name.empty() ? "plot" : name) + ".html";
  hts2::write_plot_html(html, *r.trace, spec);
  hts2::write_trace_csv(dir + "/" + (name.empty() ? "data" : name) + ".csv", *r.trace, spec.origin);
  if (!report_text.empty()) std::ofstream(dir + "/" + (name.empty() ? "report" : name) + ".txt") << report_text;
  if (!quiet) std::cout << "plot: " << html << "\n";
}

inline std::string new_dir(const std::string& kind) { return std::string(HTS2_SOURCE_DIR) + "/logs/" + kind + "_" + stamp(); }

}  // namespace out
