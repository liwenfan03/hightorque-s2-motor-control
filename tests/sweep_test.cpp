// Offline tests of the kp sweep (sweep.hpp) and the host-side torque guard (runner.hpp max_tqe).
//   1. pure helpers: kd_for / natural_hz, analyse_step on a known 2nd-order response, fit_steps on
//      synthetic steps with known inertia / friction / delay, hf_rms
//   2. end to end against a SIMULATED motor on a pseudo terminal: the fake adapter answers the text
//      protocol like ours ("OK", then "rcv ..." ~400 us later) and integrates a 1-DoF plant in real time
//        I theta'' = tau - f sign(theta')   (stick-slip),  tau = MIT law / brake damping / 0 (stop)
//      -> a two-level sweep must come out OK and fit the plant's inertia and friction; a step that asks
//      for more torque than the guard must be stopped BEFORE the frame goes out; no zero = nothing sent.
#include <fcntl.h>
#include <poll.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <random>
#include <sstream>
#include <string>
#include <thread>

#include "hts2/adapter.hpp"
#include "hts2/config.hpp"
#include "hts2/motor.hpp"
#include "hts2/protocol.hpp"
#include "hts2/sweep.hpp"
#include "hts2/zero.hpp"

using namespace hts2;

static int g_failed = 0;
static int g_passed = 0;

static void check(const char* name, bool ok) {
  if (ok) {
    g_passed++;
  } else {
    g_failed++;
    std::printf("FAIL %s\n", name);
  }
}

static bool near(double a, double b, double tol) { return std::fabs(a - b) <= tol; }

// ---- 1. pure helpers ---------------------------------------------------------------------------------
static void test_gains() {
  // arm_ctrl matched gains for J8 (5036, empty EE): kp 305.6 Nm/turn, kd 10.70 Nm*s/turn, omega 40 rad/s
  check("kd_for: arm_ctrl J8 matched gains", near(kd_for(305.6, 0.0304, 0.7), 10.70, 0.02));
  check("natural_hz: 40 rad/s", near(natural_hz(305.6, 0.0304), 40 / (2 * M_PI), 0.01));
  check("kd_for: zeta scales linearly", near(kd_for(100, 0.01, 1.4), 2 * kd_for(100, 0.01, 0.7), 1e-12));
}

static void test_analyse_step() {
  std::vector<double> ts;
  for (int k = 0; k < 1000; k++) ts.push_back(k * 1e-3);
  const double I = 0.01, kp = 100;
  {
    // frictionless, zeta 0.3: overshoot exp(-pi zeta / sqrt(1 - zeta^2)) = 37.2 %
    const auto x = simulate_step(ts, 0, 0, 0.01, kp, kd_for(kp, I, 0.3), I, 0, 0);
    const StepResult r = analyse_step(ts, x, 0, 1, 0, 0.01);
    check("analyse_step: zeta 0.3 overshoot 37 %", r.ok && near(r.overshoot_pct, 37.2, 1.5));
    check("analyse_step: zeta 0.3 settles at the target", near(r.ss_err_deg, 0, 0.01));
    // 90 % rise of an underdamped step: about (pi - acos(zeta)) / omega_d ... just bound it by the period
    const double wn = std::sqrt(kp / (2 * M_PI) / I);
    check("analyse_step: rise time below half a period", r.rise_s > 0 && r.rise_s < M_PI / wn);
    check("analyse_step: settle time ~ 4 / (zeta wn) or less", r.settle_s > 0 && r.settle_s < 4.5 / (0.3 * wn));
  }
  {
    const auto x = simulate_step(ts, 0, 0, -0.01, kp, kd_for(kp, I, 1.0), I, 0, 0);
    const StepResult r = analyse_step(ts, x, 0, 1, 0, -0.01);
    check("analyse_step: critically damped, negative step: ~no overshoot", r.ok && r.overshoot_pct < 0.5);
  }
  {
    // friction holds the joint short of the target: steady-state error = f / kp
    const double f = 0.05;
    const auto x = simulate_step(ts, 0, 0, 0.01, kp, kd_for(kp, I, 1.0), I, f, 0);
    const StepResult r = analyse_step(ts, x, 0, 1, 0, 0.01);
    const double max_err_deg = 360 * f / kp;
    check("analyse_step: friction leaves an error below f / kp", r.ok && r.ss_err_deg < 0 && -r.ss_err_deg <= max_err_deg + 1e-6);
  }
  {
    std::vector<double> few(ts.begin(), ts.begin() + 30), x(30, 0.0);
    check("analyse_step: too few samples = not ok", !analyse_step(few, x, 0, 1, 0, 0.01).ok);
  }
}

static void test_fit() {
  // Two steps (out and back) of a joint with I 0.02, f 0.1 Nm, delay 1 ms, sampled at 1 kHz.
  const double I = 0.02, f = 0.1, d = 0.001, kp = 150, kd = kd_for(kp, I, 0.5);
  const double a = 0.004;  // 1.44 deg
  std::vector<double> t, x;
  for (int k = -200; k < 0; k++) t.push_back(k * 1e-3), x.push_back(0);
  std::vector<double> t1, t2;
  for (int k = 0; k < 600; k++) t1.push_back(k * 1e-3);
  const auto x1 = simulate_step(t1, 0, 0, a, kp, kd, I, f, d);
  for (int k = 0; k < 600; k++) t.push_back(t1[k]), x.push_back(x1[k]);
  const auto x2 = simulate_step(t1, x1.back(), a, 0, kp, kd, I, f, d);
  for (int k = 0; k < 600; k++) t.push_back(0.6 + t1[k]), x.push_back(x2[k]);
  const FitResult r = fit_steps(t, x, {{0, 0.6, 0, a}, {0.6, 1.2, a, 0}}, kp, kd);
  char b[200];
  std::snprintf(b, sizeof(b), "fit_steps: I %.5f (0.02), f %.3f (0.1), delay %.2f ms (1), zeta %.2f (0.5)", r.inertia,
                r.friction, r.delay_ms, r.zeta);
  // The delay is a nuisance parameter: the model switches the reference on its 0.2 ms time step, and 0.2 ms of delay
  // trades against ~1 % of inertia.
  const bool ok = r.ok && near(r.inertia, I, 0.05 * I) && near(r.friction, f, 0.015) && near(r.delay_ms, 1, 0.5) &&
                  near(r.zeta, 0.5, 0.03);
  check(b, ok);
  check("fit_steps: residual tiny on noise-free data", r.rms_deg < 0.01);
  check("fit_steps: no samples = not ok", !fit_steps({}, {}, {{0, 1, 0, a}}, kp, kd).ok);
}

static void test_hf_rms() {
  std::vector<double> ramp, buzz;
  for (int k = 0; k < 1000; k++) {
    ramp.push_back(0.3 + 1e-4 * k);
    buzz.push_back(0.3 + 0.05 * std::sin(2 * M_PI * k / 4.0));  // 250 Hz at 1 kHz
  }
  check("hf_rms: slow ramp ~ 0", hf_rms(ramp, 15) < 1e-4);
  check("hf_rms: 250 Hz buzz of 0.05 -> ~0.035", near(hf_rms(buzz, 15), 0.05 / std::sqrt(2.0), 0.005));
  check("hf_rms: empty = NaN", std::isnan(hf_rms({}, 15)));
}

// ---- 2. simulated motor on a pseudo terminal ---------------------------------------------------------
class FakeMotor {
 public:
  struct Plant {
    double inertia = 0.03;   // kg m^2 (motor side, SI)
    double friction = 0.15;  // Nm, Coulomb (static = kinetic)
    double brake_c = 0.5;    // Nm s/rad in brake mode
    double temp_c = 36.5;
    double vel_noise = 0;    // turns/s RMS on the motor's velocity estimate (used by the MIT law and reported)
  };

  FakeMotor(uint8_t id, const std::string& model_hex, double start_turns, Plant p)
      : id_(id), model_hex_(model_hex), p_(p), th_(2 * M_PI * start_turns) {
    master_ = posix_openpt(O_RDWR | O_NOCTTY);
    if (master_ < 0 || grantpt(master_) != 0 || unlockpt(master_) != 0) return;
    slave_ = ptsname(master_);
    t0_ = Clock::now();
    thread_ = std::thread([this] { loop(); });
  }
  ~FakeMotor() {
    stop();
    if (master_ >= 0) ::close(master_);
  }
  bool ok() const { return !slave_.empty(); }
  const std::string& slave() const { return slave_; }
  void stop() {
    done_ = true;
    if (thread_.joinable()) thread_.join();
  }

  // Read after stop().
  uint8_t mode() const { return mode_; }
  double turns() const { return th_ / (2 * M_PI); }
  int motion_frames() const { return motion_frames_; }
  int mit_frames() const { return mit_frames_; }
  int other_modes() const { return other_modes_; }
  double max_mit_tqe_at_command() const { return max_cmd_tqe_; }  // MIT law at the moment a frame arrived

 private:
  using Clock = std::chrono::steady_clock;
  static constexpr double kDt = 1e-4;

  double v_meas() { return w_ / (2 * M_PI) + (p_.vel_noise > 0 ? p_.vel_noise * gauss_(rng_) : 0.0); }
  double tau_now() {
    switch (mode_) {
      case static_cast<uint8_t>(Mode::Mit):
        return kp_ * (p_ref_ - th_ / (2 * M_PI)) + kd_ * (v_ref_ - v_meas()) + tff_;
      case static_cast<uint8_t>(Mode::Brake):
        return -p_.brake_c * w_;
      default:
        return 0;
    }
  }
  // Same stick-slip model as simulate_step().
  void substep() {
    tau_ = tau_now();
    if (w_ == 0 && std::fabs(tau_) <= p_.friction) return;
    const double dir = w_ != 0 ? (w_ > 0 ? 1.0 : -1.0) : (tau_ > 0 ? 1.0 : -1.0);
    const double w1 = w_ + (tau_ - p_.friction * dir) / p_.inertia * kDt;
    w_ = (w_ != 0 && (w1 > 0) != (w_ > 0)) ? 0.0 : w1;
    th_ += w_ * kDt;
  }
  void advance() {
    const double now = std::chrono::duration<double>(Clock::now() - t0_).count();
    while (t_sim_ + kDt <= now) {
      substep();
      t_sim_ += kDt;
    }
  }
  void put(const std::string& s) {
    size_t done = 0;
    while (done < s.size()) {
      const ssize_t n = ::write(master_, s.data() + done, s.size() - done);
      if (n > 0) done += static_cast<size_t>(n);
      else if (n < 0 && errno != EAGAIN && errno != EINTR) return;
    }
  }

  void apply(const Command& c) {
    const uint8_t m = c.data.empty() ? 0 : c.data[0];
    if (m == static_cast<uint8_t>(Mode::Null)) return;
    motion_frames_++;
    if (m == static_cast<uint8_t>(Mode::Mit)) {
      const CommandValues v = decode_command(c);
      p_ref_ = v.pos, v_ref_ = v.vel, tff_ = std::isnan(v.tqe) ? 0 : v.tqe, kp_ = v.kp, kd_ = v.kd;
      mode_ = m;
      mit_frames_++;
      max_cmd_tqe_ = std::max(max_cmd_tqe_, std::fabs(tau_now()));
    } else if (m == static_cast<uint8_t>(Mode::Stop) || m == static_cast<uint8_t>(Mode::Brake)) {
      mode_ = m;
    } else {
      other_modes_++;
      mode_ = static_cast<uint8_t>(Mode::Stop);
    }
  }

  Bytes reply(DataType t, uint8_t q, uint8_t mode_before) {
    Bytes d;
    const double pos = th_ / (2 * M_PI), vel = v_meas();
    if (q == static_cast<uint8_t>(Query::Model)) return from_hex(model_hex_);
    if (q == static_cast<uint8_t>(Query::State)) {
      d = {q, mode_before, 0};
      put_value(d, t, kPosScale, pos);
      put_value(d, t, kVelScale, vel);
      put_value(d, t, kTqeScale, tau_);
    } else if (q == static_cast<uint8_t>(Query::StateTemp)) {
      d = {q, mode_before, 0};
      put_value(d, t, kTempScale, p_.temp_c);
      put_value(d, t, kPosScale, pos);
      put_value(d, t, kVelScale, vel);
      put_value(d, t, kTqeScale, tau_);
    } else {
      return d;
    }
    d.resize(round_up_dlc(d.size()), 0);
    return d;
  }

  void handle(const std::string& line) {
    const auto t_line = Clock::now();
    advance();
    if (line.rfind("can send ", 0) != 0) {
      if (line == "conf get clock.can_hz") put("85000000\r\nOK\r\n");
      else if (line == "can status") put("lec=7 dlec=7 err=0 warn=0 busoff=0 pexc=0 tdc=0\r\nOK\r\n");
      else put("OK\r\n");
      return;
    }
    std::istringstream is(line.substr(9));
    std::string id_s, hex;
    is >> id_s >> hex;
    put("OK\r\n");
    const IdInfo info = decode_id(static_cast<uint32_t>(std::stoul(id_s, nullptr, 16)));
    if (info.target != id_ || info.type_bits < 1 || info.type_bits > 3) return;
    Command c;
    c.type = static_cast<DataType>(info.type_bits);
    c.data = from_hex(hex);
    const uint8_t q = c.data.size() > 1 ? c.data[1] : 0;
    const uint8_t mode_before = mode_;
    apply(c);
    // The motor answers ~400 us later (Adapter drops replies faster than kMinReplyUs).
    while (Clock::now() - t_line < std::chrono::microseconds(400)) {
    }
    advance();
    const Bytes d = reply(c.type, q, mode_before);
    if (d.empty()) return;
    char rid[16];
    std::snprintf(rid, sizeof(rid), "%x", (static_cast<uint32_t>(c.type) << 16) | (static_cast<uint32_t>(id_) << 8));
    put(std::string("rcv ") + rid + " " + to_hex(d) + " E b F r f-1\r\n");
  }

  void loop() {
    std::string buf;
    char chunk[512];
    while (!done_) {
      pollfd pfd{master_, POLLIN, 0};
      if (::poll(&pfd, 1, 20) <= 0) {
        advance();
        continue;
      }
      const ssize_t n = ::read(master_, chunk, sizeof(chunk));
      if (n <= 0) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
        continue;
      }
      buf.append(chunk, static_cast<size_t>(n));
      size_t nl;
      while ((nl = buf.find('\n')) != std::string::npos) {
        std::string line = buf.substr(0, nl);
        buf.erase(0, nl + 1);
        if (!line.empty() && line.back() == '\r') line.pop_back();
        handle(line);
      }
    }
  }

  uint8_t id_;
  std::string model_hex_;
  Plant p_;
  int master_ = -1;
  std::string slave_;
  std::thread thread_;
  std::atomic<bool> done_{false};
  Clock::time_point t0_;
  double t_sim_ = 0;
  // plant (SI) and the command it runs
  double th_ = 0, w_ = 0, tau_ = 0;
  uint8_t mode_ = static_cast<uint8_t>(Mode::Stop);
  double p_ref_ = 0, v_ref_ = 0, tff_ = 0, kp_ = 0, kd_ = 0;
  int motion_frames_ = 0, mit_frames_ = 0, other_modes_ = 0;
  double max_cmd_tqe_ = 0;
  std::mt19937 rng_{12345};
  std::normal_distribution<double> gauss_{0.0, 1.0};
};

static const char* kModel5036 = "0707353033365F3032000000";  // 07 len "5036_02"

static std::string temp_zero_file(const char* tag, bool with_zero, double zero_turns) {
  const auto p = std::filesystem::temp_directory_path() / (std::string("hts2_sweep_test_") + tag + "_" +
                                                           std::to_string(::getpid()) + ".txt");
  std::filesystem::remove(p);
  if (with_zero) {
    ZeroRecord z;
    z.id = 2;
    z.model = "5036_02";
    z.position = zero_turns;
    z.time = "2026-12-09 00:00:00";
    std::string err;
    if (!save_zero(p.string(), z, &err)) std::printf("FAIL save_zero: %s\n", err.c_str());
  }
  return p.string();
}

static SweepSpec short_spec() {
  SweepSpec s;
  s.hold_s = 0.6;
  s.gain_ramp_s = 0.3;
  s.sine_amp_deg = 3;
  s.sine_freq = 1;
  s.sine_s = 1.6;
  s.sine_ramp_s = 0.3;
  s.rest_s = 0.2;
  s.brake_s = 0.3;
  s.guard_tqe = 2.0;
  return s;
}

static bool run_on_fake(FakeMotor& fake, const SweepSpec& spec, const std::string& zero_path, SweepReport& out) {
  try {
    Adapter a(fake.slave());
    Motor m(a, 2);
    m.set_expected_model("5036_02");
    if (!m.verify_identity()) {
      std::printf("FAIL fake motor: identity not verified\n");
      g_failed++;
      return false;
    }
    const Config cfg = parse_config("[motors]\n2 = 5036_02\n[bus]\ntype = float\n");
    out = run_kp_sweep(a, m, cfg, zero_path, spec);
    return true;
  } catch (const std::exception& e) {
    std::printf("FAIL fake motor: %s\n", e.what());
    g_failed++;
    return false;
  }
}

// True if a level stopped because the fake motor did not answer for a while: these tests run without real-time
// priority, and a busy Mac can stall a thread for ~20 ms (the runner's stale-reply stop is right to trigger).
static bool stalled(const SweepReport& r) {
  for (const auto& L : r.levels) {
    if (L.detail.find("no reply") != std::string::npos) return true;
  }
  return false;
}

struct FakeRun {
  bool ran = false;  // false: no pseudo terminal (SKIP printed) or an error (FAIL counted)
  SweepReport r;
  // the fake motor afterwards
  uint8_t mode = 0;
  double turns = 0, max_cmd_tqe = 0;
  int motion_frames = 0, mit_frames = 0, other_modes = 0;
};

// One sweep against a new fake motor (zero at 0, joint at start_turns); run again once after a scheduler stall.
static FakeRun sweep_on_fake(const char* tag, const FakeMotor::Plant& plant, double start_turns, const SweepSpec& spec,
                             bool with_zero = true) {
  FakeRun out;
  for (int attempt = 0; attempt < 2; attempt++) {
    FakeMotor fake(2, kModel5036, start_turns, plant);
    if (!fake.ok()) {
      std::printf("SKIP %s pty test (no pseudo terminal)\n", tag);
      return out;
    }
    const std::string zero = temp_zero_file(tag, with_zero, 0.0);
    SweepReport r;
    const bool ran = run_on_fake(fake, spec, zero, r);
    fake.stop();
    std::filesystem::remove(zero);
    if (!ran) return out;
    if (attempt == 0 && stalled(r)) {
      std::printf("note: %s: the fake motor stalled (no real-time priority here), running the sweep again\n", tag);
      continue;
    }
    out.ran = true;
    out.r = r;
    out.mode = fake.mode();
    out.turns = fake.turns();
    out.max_cmd_tqe = fake.max_mit_tqe_at_command();
    out.motion_frames = fake.motion_frames();
    out.mit_frames = fake.mit_frames();
    out.other_modes = fake.other_modes();
    return out;
  }
  return out;
}

static void test_sweep_end_to_end() {
  FakeMotor::Plant plant;  // I 0.03, f 0.15
  SweepSpec spec = short_spec();
  // The same spring torque per step (0.6 Nm), as s2_tool does; kd for zeta 0.7 on the true inertia.
  for (double kp : {50.0, 150.0}) spec.levels.push_back({kp, kd_for(kp, plant.inertia, 0.7), 0.6 / (kp / (2 * M_PI)) * 180 / M_PI});
  const FakeRun f = sweep_on_fake("sweep", plant, 0.01, spec);  // joint 3.6 deg from the zero
  if (!f.ran) return;
  const SweepReport& r = f.r;
  std::printf("%s", format_sweep_report(spec, r, 2).c_str());
  check("sweep: not refused", r.refused.empty());
  check("sweep: center from the zero (+3.6 deg)", near(r.center_deg, 3.6, 0.01));
  check("sweep: both levels ran", r.levels.size() == 2);
  if (r.levels.size() != 2) return;
  for (size_t k = 0; k < 2; k++) {
    const LevelResult& L = r.levels[k];
    char b[200];
    std::snprintf(b, sizeof(b), "sweep: level kp %.0f verdict OK (%s %s)", L.level.kp, L.verdict.c_str(), L.detail.c_str());
    check(b, L.verdict == "OK");
    std::snprintf(b, sizeof(b), "sweep: kp %.0f fitted inertia %.4f within 10 %% of 0.03", L.level.kp, L.fit.inertia);
    check(b, L.fit.ok && near(L.fit.inertia, plant.inertia, 0.1 * plant.inertia));
    std::snprintf(b, sizeof(b), "sweep: kp %.0f fitted friction %.3f within 0.03 of 0.15", L.level.kp, L.fit.friction);
    check(b, near(L.fit.friction, plant.friction, 0.03));
    std::snprintf(b, sizeof(b), "sweep: kp %.0f overshoot %.0f/%.0f %% below 15 %%", L.level.kp, L.up.overshoot_pct,
                  L.down.overshoot_pct);
    check(b, L.up.overshoot_pct < 15 && L.down.overshoot_pct < 15);
    std::snprintf(b, sizeof(b), "sweep: kp %.0f sine error %.3f deg rms measured and below 1.5", L.level.kp, L.sine_rms_deg);
    check(b, L.sine_rms_deg > 0 && L.sine_rms_deg < 1.5);
    check("sweep: hold is quiet (stiction, no noise in the plant)", L.hold_vel_rms_dps < 0.5 && L.hold_tqe_hf_nm < 0.01);
    check("sweep: temperature read with query 0x0C", near(L.temp_c, plant.temp_c, 0.01));
    check("sweep: peak torque ~ the step torque (0.6 Nm) and below the guard", L.peak_tqe_nm > 0.4 && L.peak_tqe_nm < spec.guard_tqe);
  }
  check("sweep: stiffer level tracks the sine better", r.levels[1].sine_rms_deg < r.levels[0].sine_rms_deg);
  check("sweep: best = the last level", r.best == 1);
  check("sweep: median inertia", near(r.inertia, plant.inertia, 0.1 * plant.inertia));
  check("sweep: motor left in stop", f.mode == static_cast<uint8_t>(Mode::Stop));
  check("sweep: only MIT / brake / stop frames", f.other_modes == 0 && f.mit_frames > 1000);
  check("sweep: joint back near the center", near(360 * f.turns, 3.6, 0.6));
  const std::string csv = sweep_csv(r);
  check("sweep: csv header + 2 rows", std::count(csv.begin(), csv.end(), '\n') == 3 && csv.find(",OK\n") != std::string::npos);
}

static void test_torque_guard() {
  FakeMotor::Plant plant;
  SweepSpec spec = short_spec();
  spec.sine_s = 0;
  spec.guard_tqe = 0.5;
  spec.levels.push_back({300, kd_for(300, plant.inertia, 0.7), 3.0});  // 3 deg x 47.7 Nm/rad = 2.5 Nm
  const FakeRun f = sweep_on_fake("guard", plant, 0.0, spec);
  if (!f.ran) return;
  const SweepReport& r = f.r;
  check("guard: one level, stopped", r.levels.size() == 1 && r.levels[0].verdict == "STOPPED");
  if (r.levels.size() != 1) return;
  const LevelResult& L = r.levels[0];
  char b[300];
  std::snprintf(b, sizeof(b), "guard: stopped by the torque guard before sending (%s)", L.detail.c_str());
  check(b, L.detail.find("SAFETY: torque") != std::string::npos && L.detail.find("not sent") != std::string::npos);
  std::snprintf(b, sizeof(b), "guard: the motor never got an MIT frame above the guard (max %.3f Nm)", f.max_cmd_tqe);
  check(b, f.max_cmd_tqe <= spec.guard_tqe + 0.05);
  check("guard: no OK level", r.best < 0);
  check("guard: motor left in stop", f.mode == static_cast<uint8_t>(Mode::Stop));
  check("guard: joint did not take the step", std::fabs(360 * f.turns) < 0.5);
}

// A noisy velocity estimate: the torque noise grows with kd, so a level with 10x the kd of the first one must be
// flagged NOISY and end the sweep.  The first level is noisy too (3.6 deg/s, above the 2 deg/s floor) but it is the
// baseline and not judged.
static void test_noisy() {
  FakeMotor::Plant plant;
  plant.vel_noise = 0.01;  // turns/s = 3.6 deg/s RMS
  SweepSpec spec = short_spec();
  spec.sine_s = 0;
  spec.levels.push_back({50, 1.0, 2});
  spec.levels.push_back({150, 10.0, 1});
  spec.levels.push_back({200, 10.0, 1});  // never reached
  const FakeRun f = sweep_on_fake("noisy", plant, 0.0, spec);
  if (!f.ran) return;
  const SweepReport& r = f.r;
  check("noisy: two levels ran, then the sweep stopped", r.levels.size() == 2);
  if (r.levels.size() != 2) return;
  char b[300];
  std::snprintf(b, sizeof(b), "noisy: baseline level OK despite %.1f deg/s velocity noise (%s %s)", r.levels[0].hold_vel_rms_dps,
                r.levels[0].verdict.c_str(), r.levels[0].detail.c_str());
  check(b, r.levels[0].verdict == "OK" && r.levels[0].hold_vel_rms_dps > 2);
  std::snprintf(b, sizeof(b), "noisy: kd 10 level NOISY (%s %s)", r.levels[1].verdict.c_str(), r.levels[1].detail.c_str());
  check(b, r.levels[1].verdict == "NOISY" && r.levels[1].hold_tqe_hf_nm > 3 * r.levels[0].hold_tqe_hf_nm);
  check("noisy: best = the baseline level", r.best == 0);
  check("noisy: motor left in stop", f.mode == static_cast<uint8_t>(Mode::Stop));
}

static void test_no_zero() {
  FakeMotor::Plant plant;
  SweepSpec spec = short_spec();
  spec.levels.push_back({50, 3, 1});
  const FakeRun f = sweep_on_fake("none", plant, 0.0, spec, false);
  if (!f.ran) return;
  check("no zero: refused", f.r.refused.find("no zero stored") != std::string::npos && f.r.levels.empty());
  check("no zero: nothing but queries went out", f.motion_frames == 0);
}

int main() {
  test_gains();
  test_analyse_step();
  test_fit();
  test_hf_rms();
  test_no_zero();
  test_torque_guard();
  test_noisy();
  test_sweep_end_to_end();
  std::printf("%d passed, %d failed\n", g_passed, g_failed);
  return g_failed ? 1 : 0;
}
