// Per-run output of the tools (2026-12-01): logs/<kind>_<date>_<time>/ with
//   plot.html   the plots (plot.hpp; ~100-200 KB whatever the run length)
//   data.csv    every k-th reply, at most 1000 rows per motor
//   report.txt  the text report printed on the terminal
// --no-plot skips it; --log FILE still writes the full-rate CSV of every reply.
// While a run goes, live() shows it in a Tkinter window (tools/live_viewer.py) or the browser; --no-live: off.
#pragma once

#include <fcntl.h>
#include <signal.h>
#include <spawn.h>
#include <unistd.h>

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <fstream>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "cli.hpp"
#include "hts2/live.hpp"
#include "hts2/plot.hpp"
#include "hts2/runner.hpp"
#include "hts2/zero.hpp"

extern char** environ;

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
// Returns the path of the plot ("" if there was nothing to plot).
inline std::string save(const std::string& dir, const std::string& name, const hts2::RunReport& r, const std::string& zero_path,
                 const std::string& title, const std::vector<std::string>& notes, const std::string& report_text,
                 bool quiet = false) {
  if (!r.trace) return "";
  cli::prepare_log(dir + "/.keep");
  std::remove((dir + "/.keep").c_str());
  const hts2::PlotSpec spec = plot_spec(r, zero_path, title, notes);
  const std::string html = dir + "/" + (name.empty() ? "plot" : name) + ".html";
  hts2::write_plot_html(html, *r.trace, spec);
  hts2::write_trace_csv(dir + "/" + (name.empty() ? "data" : name) + ".csv", *r.trace, spec.origin);
  if (!report_text.empty()) std::ofstream(dir + "/" + (name.empty() ? "report" : name) + ".txt") << report_text;
  if (!quiet) std::cout << "plot: " << html << "\n";
  return html;
}

// ---- live view (live.hpp): the Tkinter window tools/live_viewer.py (default) or the browser page -------
// The window keeps ~/.hightorque_s2/live_viewer.pid = "<pid> <port>" while it is open; a new run on the
// same port reuses it (it switches to the new run by itself).
inline std::string viewer_pid_file() {
  const char* h = std::getenv("HOME");
  return std::string(h ? h : ".") + "/.hightorque_s2/live_viewer.pid";
}

inline bool viewer_running(int port) {
  std::ifstream f(viewer_pid_file());
  long pid = 0;
  int p = 0;
  if (!(f >> pid >> p) || pid <= 0) return false;
  return p == port && ::kill(static_cast<pid_t>(pid), 0) == 0;
}

// Starts the window in its own process group: Ctrl-C in the terminal stops s2_tool, not the window.
// Python: $S2_PYTHON, else python3 from PATH.  Its output goes to logs/live_viewer.log.
inline bool start_viewer(int port, const std::string& log) {
  const char* env = std::getenv("S2_PYTHON");
  const std::string py = env && *env ? env : "python3";
  const std::string script = std::string(HTS2_SOURCE_DIR) + "/tools/live_viewer.py";
  const std::string ps = std::to_string(port);
  cli::prepare_log(log);
  posix_spawn_file_actions_t fa;
  posix_spawn_file_actions_init(&fa);
  posix_spawn_file_actions_addopen(&fa, 0, "/dev/null", O_RDONLY, 0);
  posix_spawn_file_actions_addopen(&fa, 1, log.c_str(), O_WRONLY | O_CREAT | O_APPEND, 0644);
  posix_spawn_file_actions_adddup2(&fa, 1, 2);
  posix_spawnattr_t at;
  posix_spawnattr_init(&at);
  short flags = POSIX_SPAWN_SETPGROUP;
#if defined(POSIX_SPAWN_CLOEXEC_DEFAULT)
  flags |= POSIX_SPAWN_CLOEXEC_DEFAULT;  // macOS: the window gets only fds 0 / 1 / 2, never the serial port
#endif
  posix_spawnattr_setflags(&at, flags);
  posix_spawnattr_setpgroup(&at, 0);
  char* argv[] = {const_cast<char*>(py.c_str()), const_cast<char*>(script.c_str()), const_cast<char*>("--port"),
                  const_cast<char*>(ps.c_str()), nullptr};
  pid_t pid = -1;
  const int rc = posix_spawnp(&pid, py.c_str(), &fa, &at, argv, environ);
  posix_spawnattr_destroy(&at);
  posix_spawn_file_actions_destroy(&fa);
  return rc == 0;
}

// Live view for the runs of this command (nullptr with --no-live or if no local port could be opened).
// Create it BEFORE cli::make_realtime (live.hpp).
//   --live window (default): the Tkinter window      --live browser: the page in the default browser
//   --no-open: start nothing, only print how to      --live-port N (default 8765)
// details = parameter lines shown in the window (command, amplitudes, gains, ...).
inline std::unique_ptr<hts2::LivePlot> live(const cli::Args& a, const std::string& zero_path, const std::string& title,
                                            const std::vector<std::string>& details = {}) {
  if (a.has("no-live")) return nullptr;
  const std::string mode = a.str("live", "window");
  if (mode != "window" && mode != "browser") throw std::runtime_error("--live must be window or browser");
  const bool open = !a.has("no-open");
  hts2::LivePlot::Options o;
  o.port = static_cast<int>(a.num("live-port", 8765));
  o.zero_path = zero_path;
  o.open_browser = open && mode == "browser";
  auto lp = std::make_unique<hts2::LivePlot>(o);
  if (!lp->ok()) {
    std::cerr << "live view: " << lp->error() << " (continuing without it)\n";
    return nullptr;
  }
  lp->set_title(title);
  lp->set_details(details);
  const std::string port = std::to_string(lp->port());
  if (mode == "browser") {
    std::cout << "live view: " << lp->url() << (lp->page_connected() ? "  (page already open)" : open ? "  (opening in the browser)" : "")
              << "\n";
  } else if (!open) {
    std::cout << "live view: start the window with  python3 " << HTS2_SOURCE_DIR << "/tools/live_viewer.py --port " << port << "\n";
  } else if (viewer_running(lp->port())) {
    std::cout << "live view: window already open (port " << port << ")\n";
  } else {
    const std::string log = std::string(HTS2_SOURCE_DIR) + "/logs/live_viewer.log";
    if (!start_viewer(lp->port(), log)) {
      std::cout << "live view: could not start python3 (set S2_PYTHON, or use --live browser); continuing without the window\n";
    } else {
      // Wait for the window (Tk starts in ~0.5-1 s) so that it shows the run from its first tick.
      const auto until = std::chrono::steady_clock::now() + std::chrono::seconds(4);
      while (std::chrono::steady_clock::now() < until && !lp->page_connected()) std::this_thread::sleep_for(std::chrono::milliseconds(20));
      if (lp->page_connected()) {
        std::cout << "live view: window opened (port " << port << ")\n";
      } else {
        std::cout << "live view: the window did not connect within 4 s (see " << log << "); continuing\n";
      }
    }
  }
  return lp;
}

inline void note_plot(hts2::LivePlot* lp, const std::string& html) {
  if (lp && !html.empty()) lp->set_note("plot saved: " + html);
}

inline std::string new_dir(const std::string& kind) { return std::string(HTS2_SOURCE_DIR) + "/logs/" + kind + "_" + stamp(); }

}  // namespace out
