// kp sweep for one motor (2026-12-09): how stiff can the MIT spring be before the joint buzzes or rings?
//
// Every kp level is one impedance run (MIT 0x21, control.hpp) around a fixed center:
//
//   gain ramp + hold | step +delta | hold | step back | hold | sine (amplitude ramped in) | hold
//
// delta is per level (SweepLevel::step_deg): s2_tool picks it so that every level's step asks for the same
// spring torque kp x delta (default 0.6 Nm, about 4x the static friction of the 5036): at kp 50 Nm/turn a
// 1 deg step gives only 0.14 Nm, which static friction (0.14 / 0.07 Nm) can hold.
//   (t_up = gain_ramp + hold, t_down = t_up + hold, t_sine = t_down + hold, end = t_sine + sine_s + 0.5)
//
// and the response is analysed:
//   step      overshoot, 10 % settle time, 90 % rise time, steady-state error (both steps)
//   fit       a 2nd-order model with Coulomb friction fitted to both steps:
//               I theta'' = kp (theta_ref - theta) - kd theta' - f sign(theta')   (theta_ref delayed by d)
//             -> inertia I (kg m^2, includes the rotor through the gearbox), friction f (Nm), delay d.
//             The damping ratio the gains really give is then kd / (2 sqrt(kp I)).
//   hold      noise at the end of each hold (last 0.4 s, at most half the hold): velocity RMS and high-frequency torque RMS (torque minus
//             its moving average) -> a joint that buzzes or limit-cycles shows up here
//   sine      tracking error against the reference sent one tick earlier
//   peak torque over the run, motor temperature after it (query 0x0C)
//
// A level is OK unless: the run was refused or stopped by a safety check (torque guard, speed, fault...),
// the hold noise is noise_factor x above the first level's (and above the absolute floor; the first level is the
// baseline and not judged on noise), the overshoot is
// above max_overshoot_pct, or the motor is hotter than max_temp_c.  The sweep stops at the first level that
// is not OK (unless keep_going) and between levels the motor rests (stopped) for rest_s.
//
// Units inside: turns, turns/s, Nm, kp Nm/turn, kd Nm*s/turn (the motor's units); reports in deg and SI.
#pragma once

#include <atomic>
#include <functional>
#include <optional>
#include <string>
#include <vector>

#include "hts2/control.hpp"

namespace hts2 {

struct SweepLevel {
  double kp = 0;        // Nm/turn
  double kd = 0;        // Nm*s/turn
  double step_deg = 1;  // step size of this level
};

struct SweepSpec {
  std::vector<SweepLevel> levels;
  std::optional<double> center_deg;  // from the zero; empty = where the joint is at the start of the sweep
  double hold_s = 1.0;      // each hold segment
  double gain_ramp_s = 0.5;
  double sine_amp_deg = 5, sine_freq = 1, sine_s = 3;  // sine_s = 0: no sine
  double sine_ramp_s = 0.5;
  double ff_tqe = 0;        // Nm, friction feedforward on the sine (x tanh(v_ref / 0.005 r/s))
  double guard_tqe = 1.5;   // Nm, runner max_tqe
  double safe_vel_dps = 360;
  double rest_s = 1.0;      // motor stopped between levels
  double max_temp_c = 60;
  double noise_factor = 3, vel_floor_dps = 2, tqe_floor_nm = 0.03;
  double max_overshoot_pct = 40;
  bool keep_going = false;
  double rate = 1000;
  DataType type = DataType::Float;
  double stagger_us = 200;
  double brake_s = 0.5;
  const std::atomic<bool>* stop_flag = nullptr;
  RunObserver* observer = nullptr;
  // Called after every level that ran (to save plots, print progress ...).
  std::function<void(size_t level, const ControlReport&)> on_level;

  // Segment start times and the run length of one level (s since the run started).
  double t_up() const { return gain_ramp_s + hold_s; }
  double t_down() const { return t_up() + hold_s; }
  double t_sine() const { return t_down() + hold_s; }
  double duration() const { return t_sine() + (sine_s > 0 ? sine_s + 0.5 : 0.0); }
};

struct StepResult {
  double overshoot_pct = NAN, settle_s = NAN, rise_s = NAN, ss_err_deg = NAN;
  bool ok = false;  // enough samples
};

struct FitResult {
  double inertia = NAN;   // kg m^2
  double friction = NAN;  // Nm
  double delay_ms = NAN;
  double rms_deg = NAN;   // fit residual
  double zeta = NAN;      // kd / (2 sqrt(kp I)) with the fitted I
  bool ok = false;
};

struct LevelResult {
  SweepLevel level;
  std::string verdict = "-";  // OK, NOISY, OVERSHOOT, HOT, STOPPED, REFUSED
  std::string detail;
  StepResult up, down;
  FitResult fit;
  double hold_vel_rms_dps = NAN, hold_tqe_hf_nm = NAN;
  double sine_rms_deg = NAN, sine_max_deg = NAN;
  double peak_tqe_nm = NAN;
  double temp_c = NAN;
  double seconds = 0;
};

struct SweepReport {
  std::string refused;              // non-empty: nothing moved
  double center_deg = NAN;
  std::vector<LevelResult> levels;  // the levels that ran (and the one that stopped the sweep)
  int best = -1;                    // index of the highest OK level
  double inertia = NAN;             // median fitted inertia over the OK levels
};

// Blocking.  The motor must be verified and have a stored zero.
SweepReport run_kp_sweep(Adapter& bus, Motor& motor, const Config& cfg, const std::string& zero_path,
                         const SweepSpec& spec);

std::string format_sweep_report(const SweepSpec& spec, const SweepReport& r, uint8_t id);
std::string sweep_csv(const SweepReport& r);

// ---- pure helpers (unit-tested) --------------------------------------------------------------------

// kd (Nm*s/turn) that gives damping ratio zeta with kp (Nm/turn) on inertia I (kg m^2).
double kd_for(double kp_turn, double inertia, double zeta);
// Undamped natural frequency (Hz) of kp (Nm/turn) on inertia I (kg m^2).
double natural_hz(double kp_turn, double inertia);

// One step: samples (t s, x turns) of the run; the reference jumps from `from` to `to` (turns) at t0 and
// stays until t1.
StepResult analyse_step(const std::vector<double>& t, const std::vector<double>& x, double t0, double t1, double from,
                        double to);

struct StepWindow {
  double t0, t1, from, to;  // as in analyse_step
};
// Fits I, f and the delay (0 .. 4 ms) to one or more steps: a coarse grid, then finer grids around its 3 best minima.
FitResult fit_steps(const std::vector<double>& t, const std::vector<double>& x, const std::vector<StepWindow>& steps,
                    double kp_turn, double kd_turn, double window_s = 0.6);

// Simulates the model above for one step (used by the fit and the tests).  Returns theta (turns) at the
// sample times ts (s after the step command, ascending).  The joint starts at rest at x0; the reference is
// ref_from until delay_s, then ref_to (static friction may hold the joint a little off ref_from at the start).
std::vector<double> simulate_step(const std::vector<double>& ts, double x0, double ref_from, double ref_to, double kp_turn,
                                  double kd_turn, double inertia, double friction, double delay_s);

// RMS of x minus its centered moving average over `win` samples (the high-frequency part).
double hf_rms(const std::vector<double>& x, size_t win);

}  // namespace hts2
