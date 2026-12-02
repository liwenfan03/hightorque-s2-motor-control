// Live plot of a run (2026-12-01): a local data server for the Tkinter window (tools/live_viewer.py,
// the default of the tools) or for the browser page it also serves.
//
// A LivePlot serves http://127.0.0.1:<port>/data (default 8765) from its own thread: per motor the kept
// samples, the newest command (mode + parameters), measured send / reply rates and link counters; at
// the end of a run the stop reason and the link report.  Clients poll it every 100 ms: the Tkinter
// window tools/live_viewer.py (started by the tools), or the page at / (open_browser opens it in the
// default browser unless a page from an earlier run is already polling).
//
// Real-time: run_pipelined calls on_tx / on_rx from the 1 kHz loop.  They only copy ~40 bytes into a
// lock-free single-producer ring (no lock, no allocation, no system call); the server thread empties the
// ring, keeps every motor at keep_hz and answers the page.  A full ring drops samples of the live view
// only (counted, shown on the page); the run, its report and plot.html never depend on the live plot.
//
// Create the LivePlot BEFORE the calling thread is made real-time (cli::make_realtime): on Linux a new
// thread inherits SCHED_FIFO.  The server thread also puts itself back to normal scheduling.
#pragma once

#include <memory>
#include <string>
#include <vector>

#include "hts2/runner.hpp"

namespace hts2 {

class LivePlot : public RunObserver {
 public:
  struct Options {
    int port = 8765;             // 0 = any free port; if this one is taken, any free port
    bool open_browser = true;    // open the page unless one is already connected
    double wait_page_s = 1.2;    // how long to wait for an already open page before opening a new one
    std::string zero_path;       // angles from the stored zero (as plot.html) when every motor has one
    double keep_hz = 500;        // samples per motor kept for the page
  };

  explicit LivePlot(const Options& opt);
  ~LivePlot() override;  // gives an open page up to 0.6 s to fetch the final state
  LivePlot(const LivePlot&) = delete;
  LivePlot& operator=(const LivePlot&) = delete;

  bool ok() const;  // false: the server could not start (error() says why); the observer calls do nothing
  const std::string& error() const;
  std::string url() const;
  int port() const;
  bool page_connected() const;  // a page fetched data within the last 2 s

  void set_title(const std::string& title);  // title of the next run
  void set_details(const std::vector<std::string>& lines);  // parameter lines of the next run
  void set_note(const std::string& note);    // a line under the current run (e.g. where plot.html went)

  void on_begin(const RunInfo& info) override;
  void on_tx(size_t motor, double t, Phase phase, const CommandValues& cmd) override;
  void on_rx(size_t motor, double t, Phase phase, const MotorState& s) override;
  void on_end(const RunReport* report, const std::string& error) override;

  struct Impl;

 private:
  std::unique_ptr<Impl> p_;
};

}  // namespace hts2
