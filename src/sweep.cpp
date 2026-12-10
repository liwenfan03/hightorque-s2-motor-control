#include "hts2/sweep.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <thread>

#include "hts2/zero.hpp"

namespace hts2 {

namespace {
constexpr double kTwoPi = 2 * M_PI;
double sq(double x) { return x * x; }
double smoothstep(double u) {
  u = std::clamp(u, 0.0, 1.0);
  return u * u * (3 - 2 * u);
}
double dsmoothstep(double u) { return u <= 0 || u >= 1 ? 0.0 : 6 * u * (1 - u); }
double median(std::vector<double> v) {
  if (v.empty()) return NAN;
  std::sort(v.begin(), v.end());
  const size_t m = v.size() / 2;
  return v.size() % 2 ? v[m] : 0.5 * (v[m - 1] + v[m]);
}
}  // namespace

double kd_for(double kp_turn, double inertia, double zeta) {
  const double kp = kp_turn / kTwoPi;  // Nm/rad
  return kTwoPi * 2 * zeta * std::sqrt(kp * inertia);
}

double natural_hz(double kp_turn, double inertia) { return std::sqrt(kp_turn / kTwoPi / inertia) / kTwoPi; }

// ---- step analysis ---------------------------------------------------------------------------------
StepResult analyse_step(const std::vector<double>& t, const std::vector<double>& x, double t0, double t1, double from,
                        double to) {
  StepResult r;
  const double d = to - from;
  if (std::fabs(d) < 1e-9) return r;
  const double sgn = d > 0 ? 1 : -1;
  std::vector<size_t> idx;
  for (size_t k = 0; k < t.size() && k < x.size(); k++) {
    if (t[k] >= t0 && t[k] < t1) idx.push_back(k);
  }
  if (idx.size() < 50) return r;
  double fsum = 0;
  size_t fn = 0;
  for (size_t k : idx) {
    if (t[k] >= t1 - 0.2) fsum += x[k], fn++;
  }
  if (fn == 0) return r;
  const double fin = fsum / fn;
  double over = 0;
  for (size_t k : idx) over = std::max(over, (x[k] - to) * sgn);
  r.overshoot_pct = 100 * over / std::fabs(d);
  for (size_t k : idx) {
    if ((x[k] - from) * sgn >= 0.9 * std::fabs(d)) {
      r.rise_s = t[k] - t0;
      break;
    }
  }
  r.settle_s = 0;
  for (size_t j = 0; j < idx.size(); j++) {
    if (std::fabs(x[idx[j]] - fin) > 0.1 * std::fabs(d)) r.settle_s = (j + 1 < idx.size() ? t[idx[j + 1]] : t[idx[j]]) - t0;
  }
  r.ss_err_deg = 360 * (fin - to);
  r.ok = true;
  return r;
}

// ---- model and fit ---------------------------------------------------------------------------------
std::vector<double> simulate_step(const std::vector<double>& ts, double x0, double ref_from, double ref_to, double kp_turn,
                                  double kd_turn, double inertia, double friction, double delay_s) {
  // SI inside: rad, Nm/rad.  Semi-implicit Euler with a stick-slip friction model.
  const double kp = kp_turn / kTwoPi, kd = kd_turn / kTwoPi;
  const double dt = 2e-4;
  double th = kTwoPi * x0, w = 0, t = 0;
  const double r0 = kTwoPi * ref_from, r1 = kTwoPi * ref_to;
  std::vector<double> out;
  out.reserve(ts.size());
  for (double tq : ts) {
    while (t + 0.5 * dt < tq) {
      const double ref = t >= delay_s ? r1 : r0;
      const double tau = kp * (ref - th) - kd * w;
      if (w == 0 && std::fabs(tau) <= friction) {
        // stuck
      } else {
        const double dir = w != 0 ? (w > 0 ? 1.0 : -1.0) : (tau > 0 ? 1.0 : -1.0);
        const double w1 = w + (tau - friction * dir) / inertia * dt;
        w = (w != 0 && (w1 > 0) != (w > 0)) ? 0.0 : w1;  // friction does not reverse the motion
        th += w * dt;
      }
      t += dt;
    }
    out.push_back(th / kTwoPi);
  }
  return out;
}

FitResult fit_steps(const std::vector<double>& t, const std::vector<double>& x, const std::vector<StepWindow>& steps,
                    double kp_turn, double kd_turn, double window_s) {
  FitResult best;
  struct Seg {
    std::vector<double> ts, xs;
    double x0, from, to;
  };
  std::vector<Seg> segs;
  size_t n_total = 0;
  for (const auto& s : steps) {
    Seg g;
    g.from = s.from;
    g.to = s.to;
    double sum = 0;
    size_t n0 = 0;
    const double t_end = std::min(s.t1, s.t0 + window_s);
    for (size_t k = 0; k < t.size() && k < x.size(); k++) {
      if (t[k] >= s.t0 - 0.1 && t[k] < s.t0) sum += x[k], n0++;
      if (t[k] >= s.t0 && t[k] < t_end) {
        g.ts.push_back(t[k] - s.t0);
        g.xs.push_back(x[k]);
      }
    }
    if (n0 == 0 || g.ts.size() < 50) continue;
    g.x0 = sum / n0;
    n_total += g.ts.size();
    segs.push_back(std::move(g));
  }
  if (segs.empty()) return best;

  // Sum of squared errors; stops early once it exceeds `bound` (the best so far).
  auto cost = [&](double I, double f, double d, double bound) {
    double c = 0;
    for (const auto& g : segs) {
      const auto sim = simulate_step(g.ts, g.x0, g.from, g.to, kp_turn, kd_turn, I, f, d);
      for (size_t k = 0; k < sim.size(); k++) c += sq(sim[k] - g.xs[k]);
      if (c >= bound) return c;
    }
    return c;
  };
  struct Pt {
    double c = INFINITY, I = NAN, f = NAN, d = NAN;
  };
  // Grid over log I x f x d (d and f clipped at 0); improves `b`.
  auto search = [&](Pt& b, double lI_lo, double lI_hi, int nI, double f_lo, double f_hi, int nf, double d_lo, double d_hi,
                    int nd) {
    for (int i = 0; i < nI; i++) {
      const double I = std::exp(lI_lo + (nI > 1 ? (lI_hi - lI_lo) * i / (nI - 1) : 0.0));
      for (int j = 0; j < nf; j++) {
        const double f = std::max(0.0, f_lo + (nf > 1 ? (f_hi - f_lo) * j / (nf - 1) : 0.0));
        for (int k = 0; k < nd; k++) {
          const double d = std::max(0.0, d_lo + (nd > 1 ? (d_hi - d_lo) * k / (nd - 1) : 0.0));
          const double c = cost(I, f, d, b.c);
          if (c < b.c) b = {c, I, f, d};
        }
      }
    }
  };
  // Coarse: I 5e-4 .. 0.5 kg m^2 (~1/15 decade), f 0 .. 0.4 Nm by 0.01, delay 0 .. 4 ms by 0.5 ms; the best (f, d)
  // for every I.
  const int nI = 46, nf = 41, nd = 9;
  const double lI0 = std::log(5e-4), sI0 = (std::log(0.5) - lI0) / (nI - 1), d_max = 0.004;
  std::vector<Pt> per_I(nI);
  for (int i = 0; i < nI; i++) search(per_I[i], lI0 + i * sI0, lI0 + i * sI0, 1, 0.0, 0.4, nf, 0.0, d_max, nd);
  // The cost has a narrow diagonal valley (a smaller I with a longer delay looks almost alike), so refine the three best
  // local minima over I: first over +-1 I step, +-0.02 Nm and the whole delay range, then three rounds of a 7 x 7 x 7 grid
  // over +-1 step around the best point, the step shrinking 3x each round.
  std::vector<int> starts;
  for (int i = 0; i < nI; i++) {
    const bool lo = i == 0 || per_I[i].c <= per_I[i - 1].c, hi = i == nI - 1 || per_I[i].c <= per_I[i + 1].c;
    if (lo && hi && std::isfinite(per_I[i].c)) starts.push_back(i);
  }
  std::sort(starts.begin(), starts.end(), [&](int x, int y) { return per_I[x].c < per_I[y].c; });
  if (starts.size() > 3) starts.resize(3);
  Pt best_pt;
  for (int i : starts) {
    Pt b = per_I[i];
    search(b, std::log(b.I) - sI0, std::log(b.I) + sI0, 9, b.f - 0.02, b.f + 0.02, 9, 0.0, d_max, 9);
    double sI = sI0 / 4, sf = 0.005, sd = d_max / 8;
    for (int round = 0; round < 3; round++) {
      const Pt c = b;
      search(b, std::log(c.I) - sI, std::log(c.I) + sI, 7, c.f - sf, c.f + sf, 7, c.d - sd, c.d + sd, 7);
      sI /= 3, sf /= 3, sd /= 3;
    }
    if (b.c < best_pt.c) best_pt = b;
  }
  const double bc = best_pt.c, bI = best_pt.I, bf = best_pt.f, bd = best_pt.d;
  best.inertia = bI;
  best.friction = bf;
  best.delay_ms = 1000 * bd;
  best.rms_deg = 360 * std::sqrt(bc / n_total);
  best.zeta = (kd_turn / kTwoPi) / (2 * std::sqrt(kp_turn / kTwoPi * bI));
  best.ok = std::isfinite(bI);
  return best;
}

double hf_rms(const std::vector<double>& x, size_t win) {
  const size_t n = x.size();
  if (n == 0) return NAN;
  if (win < 2) win = 2;
  std::vector<double> pre(n + 1, 0.0);
  for (size_t k = 0; k < n; k++) pre[k + 1] = pre[k] + x[k];
  double ss = 0;
  for (size_t k = 0; k < n; k++) {
    const size_t a = k >= win / 2 ? k - win / 2 : 0;
    const size_t b = std::min(n, k + win / 2 + 1);
    const double mean = (pre[b] - pre[a]) / double(b - a);
    ss += sq(x[k] - mean);
  }
  return std::sqrt(ss / n);
}

// ---- the sweep -------------------------------------------------------------------------------------
namespace {

struct Samples {
  std::vector<double> t, x, v, q;      // replies of the run phase: s, turns, turns/s, Nm
  std::vector<double> tt, ref;         // requests of the run phase: s, commanded position (turns)
};

Samples samples_of(const RunReport& run) {
  Samples s;
  if (!run.trace || run.trace->motors.empty()) return s;
  const MotorTrace& m = run.trace->motors[0];
  for (const auto& r : m.rx) {
    if (r.phase != Phase::Run) continue;
    s.t.push_back(r.t);
    s.x.push_back(r.pos);
    s.v.push_back(r.vel);
    s.q.push_back(r.tqe);
  }
  for (const auto& c : m.tx) {
    if (c.phase != Phase::Run || std::isnan(c.cmd.pos)) continue;
    s.tt.push_back(c.t);
    s.ref.push_back(c.cmd.pos);
  }
  return s;
}

// Commanded position just before / at-or-after time t0.
double ref_before(const Samples& s, double t0) {
  double r = NAN;
  for (size_t k = 0; k < s.tt.size() && s.tt[k] < t0; k++) r = s.ref[k];
  return r;
}
double ref_after(const Samples& s, double t0) {
  for (size_t k = 0; k < s.tt.size(); k++) {
    if (s.tt[k] >= t0) return s.ref[k];
  }
  return NAN;
}

void analyse_level(const SweepSpec& spec, const RunReport& run, LevelResult& L) {
  const Samples s = samples_of(run);
  if (s.t.size() < 100) return;
  const double tu = spec.t_up(), td = spec.t_down(), tsn = spec.t_sine();
  const double from = ref_before(s, tu), to = ref_after(s, tu);
  if (std::isfinite(from) && std::isfinite(to)) {
    L.up = analyse_step(s.t, s.x, tu, td, from, to);
    L.down = analyse_step(s.t, s.x, td, tsn, to, from);
    L.fit = fit_steps(s.t, s.x, {{tu, td, from, to}, {td, tsn, to, from}}, L.level.kp, L.level.kd);
  }
  // Hold noise: the end of each hold (the last 0.4 s, at most half the hold: the step before must have settled).
  const double win = std::min(0.4, 0.5 * spec.hold_s);
  double vss = 0, hf = 0;
  size_t vn = 0;
  for (double te : {tu, td, tsn}) {
    std::vector<double> q;
    for (size_t k = 0; k < s.t.size(); k++) {
      if (s.t[k] >= te - win && s.t[k] < te) {
        vss += sq(360 * s.v[k]);
        vn++;
        q.push_back(s.q[k]);
      }
    }
    if (q.size() > 20) hf = std::max(hf, hf_rms(q, 15));
  }
  if (vn) L.hold_vel_rms_dps = std::sqrt(vss / vn);
  L.hold_tqe_hf_nm = hf;
  // Sine tracking: error against the reference sent one tick earlier.
  if (spec.sine_s > 2 * spec.sine_ramp_s) {
    const double a = tsn + spec.sine_ramp_s, b = tsn + spec.sine_s - spec.sine_ramp_s, lag = 1.0 / spec.rate;
    double ss = 0, mx = 0;
    size_t n = 0, j = 0;
    for (size_t k = 0; k < s.t.size(); k++) {
      if (s.t[k] < a || s.t[k] >= b) continue;
      while (j + 1 < s.tt.size() && s.tt[j + 1] <= s.t[k] - lag) j++;
      if (j >= s.tt.size()) break;
      const double e = 360 * (s.x[k] - s.ref[j]);
      ss += e * e;
      mx = std::max(mx, std::fabs(e));
      n++;
    }
    if (n) L.sine_rms_deg = std::sqrt(ss / n), L.sine_max_deg = mx;
  }
  double pk = 0;
  for (double q : s.q) pk = std::max(pk, std::fabs(q));
  L.peak_tqe_nm = pk;
}

}  // namespace

SweepReport run_kp_sweep(Adapter& bus, Motor& motor, const Config& cfg, const std::string& zero_path,
                         const SweepSpec& spec) {
  SweepReport R;
  if (spec.levels.empty()) throw std::invalid_argument("run_kp_sweep: no levels");
  // Center: from the zero (s2_tool set-zero).
  if (spec.center_deg) {
    R.center_deg = *spec.center_deg;
  } else {
    const auto z = load_zero(zero_path, motor.id());
    const auto q = motor.query(spec.type, Query::State);
    if (!z) {
      R.refused = "ID " + std::to_string(motor.id()) + ": no zero stored (s2_tool set-zero)";
      return R;
    }
    if (!q || !q->state.position) {
      R.refused = "ID " + std::to_string(motor.id()) + ": no reply";
      return R;
    }
    R.center_deg = 360 * wrap_turns(*q->state.position - z->position);
  }
  const double center = R.center_deg;
  const SweepSpec S = spec;
  auto setpoint = [S, center](double step_deg) -> SetpointFn {
    return [S, center, step_deg](size_t, double t) {
      Setpoint o;
      double off = 0, doff = 0;
      if (t >= S.t_up() && t < S.t_down()) {
        off = step_deg;
      } else if (S.sine_s > 0 && t >= S.t_sine() && t < S.t_sine() + S.sine_s) {
        // amplitude fades in and out smoothly: position and velocity reference start and end at 0
        const double tau = t - S.t_sine(), w = kTwoPi * S.sine_freq, r = std::max(S.sine_ramp_s, 1e-3);
        const double e1 = smoothstep(tau / r), e2 = smoothstep((S.sine_s - tau) / r);
        const double de = dsmoothstep(tau / r) / r * e2 - e1 * dsmoothstep((S.sine_s - tau) / r) / r;
        off = S.sine_amp_deg * e1 * e2 * std::sin(w * tau);
        doff = S.sine_amp_deg * (de * std::sin(w * tau) + e1 * e2 * w * std::cos(w * tau));
      }
      o.pos_deg = center + off;
      o.vel_dps = doff;
      return o;
    };
  };

  std::vector<double> inertias;
  for (size_t k = 0; k < spec.levels.size(); k++) {
    if (spec.stop_flag && *spec.stop_flag) break;
    if (k > 0 && spec.rest_s > 0) std::this_thread::sleep_for(std::chrono::duration<double>(spec.rest_s));
    LevelResult L;
    L.level = spec.levels[k];
    ControlSpec cs;
    cs.mode = ControlMode::Impedance;
    cs.rate = spec.rate;
    cs.duration = spec.duration();
    cs.type = spec.type;
    cs.stagger_us = spec.stagger_us;
    cs.safe_vel_dps = spec.safe_vel_dps;
    cs.brake_s = spec.brake_s;
    cs.stop_flag = spec.stop_flag;
    cs.observer = spec.observer;
    MotorControlParams p;
    p.kp = L.level.kp;
    p.kd = L.level.kd;
    p.ff_tqe = spec.ff_tqe;
    p.gain_ramp_s = spec.gain_ramp_s;
    p.guard_tqe = spec.guard_tqe;
    cs.motors = {p};
    const ControlReport C = run_control(bus, {&motor}, cfg, zero_path, cs, setpoint(L.level.step_deg));
    if (!C.refused.empty()) {
      L.verdict = "REFUSED";
      L.detail = C.refused;
      if (k == 0) R.refused = C.refused;
      R.levels.push_back(L);
      break;
    }
    L.seconds = C.run->seconds;
    analyse_level(spec, *C.run, L);
    if (const auto q = motor.query(spec.type, Query::StateTemp); q && q->state.temperature) L.temp_c = *q->state.temperature;

    const LevelResult* base = R.levels.empty() ? nullptr : &R.levels.front();
    const double vlim = std::max(spec.vel_floor_dps, base ? spec.noise_factor * base->hold_vel_rms_dps : 0.0);
    const double qlim = std::max(spec.tqe_floor_nm, base ? spec.noise_factor * base->hold_tqe_hf_nm : 0.0);
    const double over = std::max(L.up.overshoot_pct, L.down.overshoot_pct);
    char b[200];
    if (C.run->stop != RunReport::Stop::Done) {
      L.verdict = "STOPPED";
      L.detail = std::string(stop_name(C.run->stop)) + (C.run->stop_detail.empty() ? "" : ": " + C.run->stop_detail);
    } else if (base && (!(L.hold_vel_rms_dps <= vlim) || !(L.hold_tqe_hf_nm <= qlim))) {
      // (the first level is the baseline: its noise is reported, not judged)
      L.verdict = "NOISY";
      std::snprintf(b, sizeof(b), "hold: velocity %.2f deg/s (limit %.2f), high-frequency torque %.3f Nm (limit %.3f)",
                    L.hold_vel_rms_dps, vlim, L.hold_tqe_hf_nm, qlim);
      L.detail = b;
    } else if (over > spec.max_overshoot_pct) {
      L.verdict = "OVERSHOOT";
      std::snprintf(b, sizeof(b), "step overshoot %.0f %% (limit %.0f %%)", over, spec.max_overshoot_pct);
      L.detail = b;
    } else if (L.temp_c > spec.max_temp_c) {
      L.verdict = "HOT";
      std::snprintf(b, sizeof(b), "%.0f C after the run (limit %.0f C)", L.temp_c, spec.max_temp_c);
      L.detail = b;
    } else {
      L.verdict = "OK";
      R.best = static_cast<int>(R.levels.size());
      if (L.fit.ok) inertias.push_back(L.fit.inertia);
    }
    R.levels.push_back(L);
    if (spec.on_level) spec.on_level(k, C);
    if (L.verdict != "OK" && !spec.keep_going) break;
  }
  R.inertia = median(inertias);
  return R;
}

std::string format_sweep_report(const SweepSpec& spec, const SweepReport& r, uint8_t id) {
  std::string out;
  char b[512];
  std::snprintf(b, sizeof(b),
                "kp sweep, ID %u: center %+.2f deg, hold %.1f s, sine %.1f deg %.2f Hz %.1f s, torque guard %.2f Nm\n",
                id, r.center_deg, spec.hold_s, spec.sine_amp_deg, spec.sine_freq, spec.sine_s, spec.guard_tqe);
  out += b;
  out += "      kp        kd  step |  overshoot   settle  ss err |     I fit   f fit  zeta  fit rms |  hold vel   tqe hf | sine rms   max |  peak  temp | verdict\n";
  out += " Nm/turn Nm*s/turn   deg |   up/dn %    s       deg   |    kg m^2      Nm        deg     |     deg/s       Nm |      deg   deg |    Nm     C |\n";
  for (const auto& L : r.levels) {
    std::snprintf(b, sizeof(b),
                  " %7.1f %9.2f %5.2f | %4.0f/%-4.0f %6.3f %+7.3f | %9.5f %7.3f %5.2f %8.3f | %9.2f %8.4f | %8.3f %5.2f | %5.2f %5.1f | %s\n",
                  L.level.kp, L.level.kd, L.level.step_deg, L.up.overshoot_pct, L.down.overshoot_pct, std::max(L.up.settle_s, L.down.settle_s),
                  L.up.ss_err_deg, L.fit.inertia, L.fit.friction, L.fit.zeta, L.fit.rms_deg, L.hold_vel_rms_dps,
                  L.hold_tqe_hf_nm, L.sine_rms_deg, L.sine_max_deg, L.peak_tqe_nm, L.temp_c, L.verdict.c_str());
    out += b;
    if (!L.detail.empty()) out += "          " + L.detail + "\n";
  }
  if (r.best >= 0) {
    const auto& L = r.levels[r.best];
    std::snprintf(b, sizeof(b), "highest OK level: kp %.1f Nm/turn, kd %.2f Nm*s/turn\n", L.level.kp, L.level.kd);
    out += b;
  } else {
    out += "no level was OK\n";
  }
  if (std::isfinite(r.inertia)) {
    std::snprintf(b, sizeof(b),
                  "fitted inertia (median of the OK levels): %.5f kg m^2\n"
                  "  kd for zeta 0.7 at kp 100 / 200 / 300 Nm/turn: %.2f / %.2f / %.2f Nm*s/turn\n"
                  "  arm_ctrl wrist gains (omega 40 rad/s, zeta 0.7): kp %.1f Nm/turn, kd %.2f Nm*s/turn\n",
                  r.inertia, kd_for(100, r.inertia, 0.7), kd_for(200, r.inertia, 0.7), kd_for(300, r.inertia, 0.7),
                  r.inertia * 1600 * kTwoPi, kd_for(r.inertia * 1600 * kTwoPi, r.inertia, 0.7));
    out += b;
  }
  return out;
}

std::string sweep_csv(const SweepReport& r) {
  std::string out =
      "kp_nm_per_turn,kd_nm_s_per_turn,step_deg,overshoot_up_pct,overshoot_down_pct,settle_up_s,settle_down_s,rise_up_s,"
      "ss_err_up_deg,ss_err_down_deg,fit_inertia_kgm2,fit_friction_nm,fit_delay_ms,fit_zeta,fit_rms_deg,hold_vel_rms_dps,"
      "hold_tqe_hf_nm,sine_rms_deg,sine_max_deg,peak_tqe_nm,temp_c,verdict\n";
  char b[640];
  for (const auto& L : r.levels) {
    std::snprintf(b, sizeof(b), "%g,%g,%g,%g,%g,%g,%g,%g,%g,%g,%g,%g,%g,%g,%g,%g,%g,%g,%g,%g,%g,%s\n", L.level.kp, L.level.kd,
                  L.level.step_deg,
                  L.up.overshoot_pct, L.down.overshoot_pct, L.up.settle_s, L.down.settle_s, L.up.rise_s, L.up.ss_err_deg,
                  L.down.ss_err_deg, L.fit.inertia, L.fit.friction, L.fit.delay_ms, L.fit.zeta, L.fit.rms_deg,
                  L.hold_vel_rms_dps, L.hold_tqe_hf_nm, L.sine_rms_deg, L.sine_max_deg, L.peak_tqe_nm, L.temp_c,
                  L.verdict.c_str());
    out += b;
  }
  return out;
}

}  // namespace hts2
