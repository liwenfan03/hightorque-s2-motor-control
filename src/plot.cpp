#include "hts2/plot.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <sstream>
#include <stdexcept>

namespace hts2 {

namespace {

constexpr int kBuckets = 300;
constexpr double kW = 900, kL = 76, kR = 24, kPanelH = 120, kGap = 34, kTop = 8;

struct Series {
  std::string label;
  size_t motor;
  bool dashed;
  std::vector<double> y;  // aligned with the motor's rx
};
struct Panel {
  std::string title, unit;
  std::vector<Series> series;
};

std::string num(double v, int prec = 4) {
  if (!std::isfinite(v)) return "null";
  char b[32];
  std::snprintf(b, sizeof(b), "%.*g", prec, v);
  return b;
}
std::string px(double v) {
  char b[32];
  std::snprintf(b, sizeof(b), "%.1f", v);
  return b;
}
std::string esc(const std::string& s) {
  std::string o;
  for (char c : s) {
    if (c == '<') o += "&lt;";
    else if (c == '>') o += "&gt;";
    else if (c == '&') o += "&amp;";
    else if (c == '"') o += "&quot;";
    else o += c;
  }
  return o;
}

double nice_step(double range) {
  if (!(range > 0)) return 1;
  const double raw = range / 4, mag = std::pow(10, std::floor(std::log10(raw))), f = raw / mag;
  return (f < 1.5 ? 1 : f < 3 ? 2 : f < 7 ? 5 : 10) * mag;
}

// Command in effect at each reply (the newest command sent before it).
std::vector<const CommandValues*> commands_at(const MotorTrace& m) {
  std::vector<const CommandValues*> out(m.rx.size(), nullptr);
  size_t j = 0;
  for (size_t k = 0; k < m.rx.size(); k++) {
    while (j < m.tx.size() && m.tx[j].t <= m.rx[k].t) j++;
    if (j > 0) out[k] = &m.tx[j - 1].cmd;
  }
  return out;
}

}  // namespace

std::vector<double> estimate_acceleration(const MotorTrace& m) {
  const size_t n = m.rx.size();
  // Moving average over +-h of the velocity AND of the time stamps: the difference of two window means
  // is exact for a linear velocity even when a window is asymmetric (jitter, float edges).
  std::vector<double> vs(n, NAN), ts(n, NAN), acc(n, NAN);
  const double h = 0.005;
  size_t a = 0, b = 0;
  double sum_v = 0, sum_t = 0;
  size_t cnt = 0;
  for (size_t k = 0; k < n; k++) {
    const double t = m.rx[k].t;
    while (b < n && m.rx[b].t <= t + h) {
      if (std::isfinite(m.rx[b].vel)) sum_v += m.rx[b].vel, sum_t += m.rx[b].t, cnt++;
      b++;
    }
    while (a < b && m.rx[a].t < t - h) {
      if (std::isfinite(m.rx[a].vel)) sum_v -= m.rx[a].vel, sum_t -= m.rx[a].t, cnt--;
      a++;
    }
    if (cnt) vs[k] = sum_v / cnt, ts[k] = sum_t / cnt;
  }
  // central difference of the smoothed velocity over about +-h
  size_t lo = 0, hi = 0;
  for (size_t k = 0; k < n; k++) {
    const double t = m.rx[k].t;
    while (lo + 1 < n && m.rx[lo + 1].t <= t - h) lo++;
    while (hi + 1 < n && m.rx[hi].t < t + h) hi++;
    const double dt = ts[hi] - ts[lo];
    if (dt > h && std::isfinite(vs[hi]) && std::isfinite(vs[lo])) acc[k] = (vs[hi] - vs[lo]) / dt;
  }
  return acc;
}

void write_trace_csv(const std::string& path, const RunTrace& tr, const std::vector<double>& origin, size_t max_rows) {
  std::ofstream f(path);
  if (!f) throw std::runtime_error("cannot write " + path);
  f << "# every k-th reply per motor (at most " << max_rows << " rows each); angles from the origin of the plot\n";
  f << "t_s,phase,id,mode,angle_deg,vel_dps,tqe_nm,cmd_pos_deg,cmd_vel_dps,cmd_tqe_nm,latency_us\n";
  static const char* ph[] = {"run", "brake", "stop", "silence"};
  for (size_t i = 0; i < tr.motors.size(); i++) {
    const MotorTrace& m = tr.motors[i];
    const double o = i < origin.size() ? origin[i] : 0.0;
    const auto cmd = commands_at(m);
    const size_t k = std::max<size_t>(1, (m.rx.size() + max_rows - 1) / std::max<size_t>(max_rows, 1));
    for (size_t j = 0; j < m.rx.size(); j += k) {
      const TraceRx& r = m.rx[j];
      const CommandValues* c = cmd[j];
      char b[256];
      std::snprintf(b, sizeof(b), "%.4f,%s,%u,%d,%.3f,%.2f,%.3f,%s,%s,%s,%s\n", r.t, ph[static_cast<int>(r.phase)], m.id, r.mode,
                    360 * (r.pos - o), 360 * r.vel, r.tqe, c && std::isfinite(c->pos) ? num(360 * (c->pos - o), 6).c_str() : "",
                    c && std::isfinite(c->vel) && !c->vel_is_limit ? num(360 * c->vel, 5).c_str() : "",
                    c && std::isfinite(c->tqe) && !c->tqe_is_limit ? num(c->tqe, 4).c_str() : "",
                    std::isfinite(r.lat_us) ? num(r.lat_us, 4).c_str() : "");
      f << b;
    }
  }
}

void write_plot_html(const std::string& path, const RunTrace& tr, const PlotSpec& spec) {
  const size_t nm = tr.motors.size();
  // ---- series ----
  Panel angle{"angle " + spec.origin_label, "deg", {}}, err{"position − command", "deg", {}},
      vel{"velocity", "deg/s", {}}, acc{"acceleration (estimated from the measured velocity)", "deg/s²", {}},
      tqe{"torque", "Nm", {}}, lat{"reply latency", "µs", {}};
  size_t lost_total = 0;
  for (size_t i = 0; i < nm; i++) {
    const MotorTrace& m = tr.motors[i];
    const double o = i < spec.origin.size() ? spec.origin[i] : 0.0;
    const auto cmd = commands_at(m);
    const auto a = estimate_acceleration(m);
    const size_t n = m.rx.size();
    std::vector<double> ang(n), cp(n, NAN), e(n, NAN), v(n), cv(n, NAN), ac(n), q(n), cq(n, NAN), l(n);
    for (size_t k = 0; k < n; k++) {
      const TraceRx& r = m.rx[k];
      const CommandValues* c = cmd[k];
      ang[k] = 360 * (r.pos - o);
      v[k] = 360 * r.vel;
      ac[k] = 360 * a[k];
      q[k] = r.tqe;
      l[k] = r.lat_us;
      if (!c) continue;
      if (std::isfinite(c->pos)) {
        cp[k] = 360 * (c->pos - o);
        e[k] = ang[k] - cp[k];
      }
      if (std::isfinite(c->vel) && !c->vel_is_limit) cv[k] = 360 * c->vel;
      if (c->mode == static_cast<uint8_t>(Mode::Torque)) cq[k] = c->tqe;
      if (c->mode == static_cast<uint8_t>(Mode::Mit) && std::isfinite(r.vel)) {  // what the MIT law asks for
        cq[k] = c->kp * (c->pos - r.pos) + c->kd * (c->vel - r.vel) + c->tqe;
      }
    }
    const std::string id = "ID " + std::to_string(m.id);
    angle.series.push_back({id + " measured", i, false, ang});
    angle.series.push_back({id + " command", i, true, cp});
    err.series.push_back({id, i, false, e});
    vel.series.push_back({id + " measured", i, false, v});
    vel.series.push_back({id + " command", i, true, cv});
    acc.series.push_back({id, i, false, ac});
    tqe.series.push_back({id + " measured", i, false, q});
    tqe.series.push_back({id + " command", i, true, cq});
    lat.series.push_back({id, i, false, l});
    lost_total += m.lost_t.size();
  }
  lat.title = "reply latency, lost requests: " + std::to_string(lost_total);
  std::vector<Panel> panels;
  for (Panel* p : {&angle, &err, &vel, &acc, &tqe, &lat}) {
    std::vector<Series> keep;
    for (auto& s : p->series) {
      if (std::any_of(s.y.begin(), s.y.end(), [](double x) { return std::isfinite(x); })) keep.push_back(std::move(s));
    }
    p->series = std::move(keep);
    if (!p->series.empty()) panels.push_back(std::move(*p));
  }

  // ---- time range and buckets ----
  double t0 = INFINITY, t1 = -INFINITY;
  for (const auto& m : tr.motors) {
    if (m.rx.empty()) continue;
    t0 = std::min(t0, m.rx.front().t);
    t1 = std::max(t1, m.rx.back().t);
  }
  if (!(t1 > t0)) t0 = 0, t1 = 1;
  auto bucket_of = [&](double t) { return std::clamp(static_cast<int>((t - t0) / (t1 - t0) * kBuckets), 0, kBuckets - 1); };
  auto xpix = [&](double t) { return kL + (t - t0) / (t1 - t0) * kW; };

  struct Reduced {
    std::vector<double> mn, mx, mean, tmn, tmx;  // per bucket: min / max (and when they occurred), mean
    double run_lo = INFINITY, run_hi = -INFINITY;  // y range of the run phase (the exit may spike)
  };
  auto reduce = [&](const Series& s) {
    const std::vector<double> nan(kBuckets, NAN);
    Reduced r{nan, nan, nan, nan, nan};
    std::vector<double> sum(kBuckets, 0);
    std::vector<int> cnt(kBuckets, 0);
    const auto& rx = tr.motors[s.motor].rx;
    for (size_t k = 0; k < s.y.size(); k++) {
      const double y = s.y[k];
      if (!std::isfinite(y)) continue;
      const int b = bucket_of(rx[k].t);
      if (!cnt[b] || y < r.mn[b]) r.mn[b] = y, r.tmn[b] = rx[k].t;
      if (!cnt[b] || y > r.mx[b]) r.mx[b] = y, r.tmx[b] = rx[k].t;
      sum[b] += y;
      cnt[b]++;
      // y range from the run phase, without its last 10 ms (the acceleration estimate sees the exit brake)
      if (rx[k].phase == Phase::Run && !(std::isfinite(tr.run_end) && rx[k].t > tr.run_end - 0.01)) {
        r.run_lo = std::min(r.run_lo, y), r.run_hi = std::max(r.run_hi, y);
      }
    }
    for (int b = 0; b < kBuckets; b++) {
      if (cnt[b]) r.mean[b] = sum[b] / cnt[b];
    }
    return r;
  };

  // ---- SVG ----
  const double yb = kTop + (panels.size() - 1) * (kPanelH + kGap) + 18 + kPanelH;  // bottom of the last panel
  const double H = yb + 36;
  std::ostringstream svg, js;
  svg << "<svg id=\"chart\" viewBox=\"0 0 " << px(kL + kW + kR) << " " << px(H) << "\" role=\"img\" aria-label=\""
      << esc(spec.title) << "\">";
  js << "const D={b:" << kBuckets << ",L:" << kL << ",W:" << kW << ",t0:" << num(t0, 7) << ",t1:" << num(t1, 7) << ",p:[";
  for (size_t pi = 0; pi < panels.size(); pi++) {
    const Panel& p = panels[pi];
    const double y0 = kTop + pi * (kPanelH + kGap) + 18;  // panel top (below its title)
    std::vector<Reduced> red;
    double lo = INFINITY, hi = -INFINITY;
    for (const auto& s : p.series) {
      red.push_back(reduce(s));
      lo = std::min(lo, red.back().run_lo);
      hi = std::max(hi, red.back().run_hi);
    }
    if (!std::isfinite(lo) || !std::isfinite(hi)) {  // nothing in the run phase: use everything
      for (const auto& rr : red) {
        for (int b = 0; b < kBuckets; b++) {
          if (std::isfinite(rr.mn[b])) lo = std::min(lo, rr.mn[b]), hi = std::max(hi, rr.mx[b]);
        }
      }
    }
    if (!(hi > lo)) {
      const double c = std::isfinite(lo) ? lo : 0;
      lo = c - 1, hi = c + 1;
    }
    const double pad = 0.06 * (hi - lo);
    lo -= pad, hi += pad;
    auto ypix = [&](double v) { return y0 + (hi - v) / (hi - lo) * kPanelH; };
    // title, grid, ticks
    svg << "<text class=\"pt\" x=\"" << px(kL) << "\" y=\"" << px(y0 - 6) << "\">" << esc(p.title) << " (" << esc(p.unit)
        << ")</text>";
    const double step = nice_step(hi - lo);
    for (double v = std::ceil(lo / step) * step; v <= hi; v += step) {
      const double yy = ypix(v);
      svg << "<line class=\"grid\" x1=\"" << px(kL) << "\" x2=\"" << px(kL + kW) << "\" y1=\"" << px(yy) << "\" y2=\"" << px(yy)
          << "\"/><text class=\"tick\" x=\"" << px(kL - 6) << "\" y=\"" << px(yy + 3.5) << "\" text-anchor=\"end\">"
          << num(std::fabs(v) < step * 1e-6 ? 0.0 : v, 4) << "</text>";
    }
    if (lo < 0 && hi > 0) {
      svg << "<line class=\"base\" x1=\"" << px(kL) << "\" x2=\"" << px(kL + kW) << "\" y1=\"" << px(ypix(0)) << "\" y2=\""
          << px(ypix(0)) << "\"/>";
    }
    if (std::isfinite(tr.run_end) && tr.run_end < t1) {
      const double xe = xpix(std::max(tr.run_end, t0));
      svg << "<rect class=\"exit\" x=\"" << px(xe) << "\" y=\"" << px(y0) << "\" width=\"" << px(kL + kW - xe) << "\" height=\""
          << px(kPanelH) << "\"/>";
      if (pi == 0) {
        const bool narrow = kL + kW - xe < 130;
        svg << "<text class=\"tick\" x=\"" << px(narrow ? xe - 4 : xe + 4) << "\" y=\"" << px(y0 + kPanelH - 6) << "\" text-anchor=\""
            << (narrow ? "end" : "start") << "\">exit: brake → stop</text>";
      }
    }
    // series: per bucket its min and max, at the time each occurred (smooth lines stay smooth, spikes stay)
    svg << "<clipPath id=\"c" << pi << "\"><rect x=\"" << px(kL) << "\" y=\"" << px(y0) << "\" width=\"" << px(kW)
        << "\" height=\"" << px(kPanelH) << "\"/></clipPath><g clip-path=\"url(#c" << pi << ")\">";
    for (size_t si = 0; si < p.series.size(); si++) {
      const Series& s = p.series[si];
      const Reduced& rr = red[si];
      std::string d;
      bool pen = false;
      for (int b = 0; b < kBuckets; b++) {
        if (!std::isfinite(rr.mn[b])) {
          pen = false;
          continue;
        }
        const bool min_first = rr.tmn[b] <= rr.tmx[b];
        const double ta = min_first ? rr.tmn[b] : rr.tmx[b], tb = min_first ? rr.tmx[b] : rr.tmn[b];
        const double ya = min_first ? rr.mn[b] : rr.mx[b], yb2 = min_first ? rr.mx[b] : rr.mn[b];
        d += (pen ? "L" : "M") + px(xpix(ta)) + "," + px(ypix(ya));
        if (tb != ta) d += "L" + px(xpix(tb)) + "," + px(ypix(yb2));
        pen = true;
      }
      svg << "<path class=\"ln m" << (s.motor % 2) << (s.dashed ? " cmd" : "") << "\" d=\"" << d << "\"/>";
    }
    svg << "</g>";
    // lost requests
    if (pi + 1 == panels.size() && p.title.rfind("reply latency", 0) == 0) {
      for (const auto& m : tr.motors) {
        for (double t : m.lost_t) {
          const double x = xpix(std::clamp(t, t0, t1));
          svg << "<line class=\"lost\" x1=\"" << px(x) << "\" x2=\"" << px(x) << "\" y1=\"" << px(y0 + kPanelH - 14) << "\" y2=\""
              << px(y0 + kPanelH) << "\"/>";
        }
      }
    }
    svg << "<rect class=\"frame\" x=\"" << px(kL) << "\" y=\"" << px(y0) << "\" width=\"" << px(kW) << "\" height=\"" << px(kPanelH)
        << "\"/>";
    // tooltip data (bucket means)
    js << (pi ? "," : "") << "{n:\"" << esc(p.title) << "\",u:\"" << esc(p.unit) << "\",y0:" << px(y0) << ",s:[";
    for (size_t si = 0; si < p.series.size(); si++) {
      js << (si ? "," : "") << "{l:\"" << esc(p.series[si].label) << "\",m:" << (p.series[si].motor % 2)
         << ",d:" << (p.series[si].dashed ? 1 : 0) << ",v:[";
      for (int b = 0; b < kBuckets; b++) js << (b ? "," : "") << num(red[si].mean[b]);
      js << "]}";
    }
    js << "]}";
  }
  // time axis
  const double ts = nice_step(t1 - t0);
  for (double t = std::ceil(t0 / ts) * ts; t <= t1; t += ts) {
    svg << "<text class=\"tick\" x=\"" << px(xpix(t)) << "\" y=\"" << px(yb + 14) << "\" text-anchor=\"middle\">"
        << num(std::fabs(t) < ts * 1e-6 ? 0.0 : t, 4) << "</text>";
  }
  svg << "<text class=\"tick\" x=\"" << px(kL + kW) << "\" y=\"" << px(yb + 28) << "\" text-anchor=\"end\">time (s since the run started)</text>";
  svg << "<line id=\"xh\" class=\"xh\" x1=\"0\" x2=\"0\" y1=\"" << px(kTop) << "\" y2=\"" << px(yb) << "\" visibility=\"hidden\"/>";
  svg << "</svg>";
  js << "]};";

  // ---- page ----
  std::ofstream f(path);
  if (!f) throw std::runtime_error("cannot write " + path);
  f << R"(<!doctype html><html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>)" << esc(spec.title) << R"(</title><style>
.viz-root{color-scheme:light;--surface:#ffffff;--page:#f9f9f9;--ink:#191919;--ink2:#666666;--grid:#e7e7e7;--base:#c2c2c2;
--s0:#257de0;--s1:#f47230;--crit:#dc3c3d;--exit:rgba(11,11,11,0.05)}
@media (prefers-color-scheme:dark){:root:where(:not([data-theme="light"])) .viz-root{color-scheme:dark;--surface:#191919;
--page:#0b0b0b;--ink:#efefef;--ink2:#9c9c9c;--grid:#303030;--base:#474747;--s0:#338ced;--s1:#e76624;--exit:rgba(255,255,255,0.06)}}
:root[data-theme="dark"] .viz-root{color-scheme:dark;--surface:#191919;--page:#0b0b0b;--ink:#efefef;--ink2:#9c9c9c;--grid:#303030;
--base:#474747;--s0:#338ced;--s1:#e76624;--exit:rgba(255,255,255,0.06)}
body{margin:0;background:var(--page,#f9f9f9)}
.viz-root{background:var(--page);color:var(--ink);font:13px/1.45 -apple-system,BlinkMacSystemFont,"Segoe UI",sans-serif;padding:16px;min-height:100vh;box-sizing:border-box}
.card{background:var(--surface);border-radius:8px;padding:16px;max-width:1040px;margin:0 auto;box-shadow:0 0 0 1px rgba(11,11,11,.10)}
h1{font-size:16px;margin:0 0 4px}.note{color:var(--ink2);margin:0;font-family:ui-monospace,Menlo,monospace;font-size:12px;white-space:pre-wrap}
.legend{display:flex;flex-wrap:wrap;gap:14px;margin:10px 0 4px;color:var(--ink2)}.legend span{display:inline-flex;align-items:center;gap:6px}
.wrap{position:relative}svg{width:100%;height:auto;display:block}
.pt{fill:var(--ink);font-size:12px;font-weight:600}.tick{fill:var(--ink2);font-size:11px}
.grid{stroke:var(--grid);stroke-width:1}.base{stroke:var(--base);stroke-width:1}.frame{fill:none;stroke:var(--base);stroke-width:1}
.exit{fill:var(--exit)}.ln{fill:none;stroke-width:2;stroke-linejoin:round;stroke-linecap:round}.m0{stroke:var(--s0)}.m1{stroke:var(--s1)}
.cmd{stroke-width:1.5;stroke-dasharray:6 4}.lost{stroke:var(--crit);stroke-width:2}.xh{stroke:var(--ink2);stroke-width:1}
#tip{position:absolute;pointer-events:none;background:var(--surface);color:var(--ink);border-radius:6px;padding:8px 10px;
box-shadow:0 0 0 1px rgba(11,11,11,.12),0 4px 14px rgba(0,0,0,.12);font-size:12px;display:none;min-width:200px}
#tip b{font-weight:600}#tip .h{color:var(--ink2);margin-top:4px}
</style></head><body><div class="viz-root"><div class="card">
<h1>)" << esc(spec.title) << "</h1>";
  for (const auto& n : spec.notes) f << "<p class=\"note\">" << esc(n) << "</p>";
  f << "<div class=\"legend\">";
  for (size_t i = 0; i < nm; i++) {
    const std::string c = "var(--s" + std::to_string(i % 2) + ")";
    f << "<span><svg width=\"22\" height=\"8\"><line x1=\"1\" y1=\"4\" x2=\"21\" y2=\"4\" stroke=\"" << c
      << "\" stroke-width=\"2\"/></svg>ID " << int(tr.motors[i].id) << " measured</span>";
    f << "<span><svg width=\"22\" height=\"8\"><line x1=\"1\" y1=\"4\" x2=\"21\" y2=\"4\" stroke=\"" << c
      << "\" stroke-width=\"1.5\" stroke-dasharray=\"6 4\"/></svg>ID " << int(tr.motors[i].id) << " command</span>";
  }
  f << "<span><svg width=\"10\" height=\"12\"><line x1=\"5\" y1=\"1\" x2=\"5\" y2=\"11\" stroke=\"var(--crit)\" stroke-width=\"2\"/></svg>"
       "lost request</span><span>shaded: exit (brake → stop)</span></div>";
  f << "<div class=\"wrap\">" << svg.str() << "<div id=\"tip\"></div></div>";
  f << "<p class=\"note\">Lines: min / max of each of " << kBuckets
    << " time slices (spikes stay visible); hover shows the slice mean. Data: data.csv next to this page.</p>";
  f << "</div></div><script>" << js.str() << R"(
(()=>{const svg=document.getElementById('chart'),tip=document.getElementById('tip'),xh=document.getElementById('xh');
const col=m=>getComputedStyle(svg).getPropertyValue('--s'+m);
function key(m,d){const s=document.createElementNS('http://www.w3.org/2000/svg','svg');s.setAttribute('width','18');s.setAttribute('height','8');
const l=document.createElementNS('http://www.w3.org/2000/svg','line');l.setAttribute('x1','1');l.setAttribute('x2','17');l.setAttribute('y1','4');l.setAttribute('y2','4');
l.setAttribute('stroke',col(m));l.setAttribute('stroke-width','2');if(d)l.setAttribute('stroke-dasharray','4 3');s.appendChild(l);return s;}
svg.addEventListener('pointermove',e=>{const r=svg.getBoundingClientRect(),sc=svg.viewBox.baseVal.width/r.width,x=(e.clientX-r.left)*sc;
const b=Math.floor((x-D.L)/D.W*D.b);if(b<0||b>=D.b){tip.style.display='none';xh.setAttribute('visibility','hidden');return;}
const xc=D.L+(b+.5)/D.b*D.W;xh.setAttribute('x1',xc);xh.setAttribute('x2',xc);xh.setAttribute('visibility','visible');
tip.textContent='';const t=document.createElement('div');t.className='h';t.textContent='t = '+(D.t0+(b+.5)/D.b*(D.t1-D.t0)).toFixed(3)+' s';tip.appendChild(t);
for(const p of D.p){const h=document.createElement('div');h.className='h';h.textContent=p.n+' ('+p.u+')';tip.appendChild(h);
for(const s of p.s){const v=s.v[b];if(v===null)continue;const row=document.createElement('div');row.appendChild(key(s.m,s.d));
const val=document.createElement('b');val.textContent=' '+(+v.toPrecision(4))+' ';row.appendChild(val);row.appendChild(document.createTextNode(s.l));tip.appendChild(row);}}
tip.style.display='block';const w=tip.offsetWidth,px=e.clientX-r.left;tip.style.left=(px+16+w>r.width?px-16-w:px+16)+'px';tip.style.top=Math.max(0,e.clientY-r.top-40)+'px';});
svg.addEventListener('pointerleave',()=>{tip.style.display='none';xh.setAttribute('visibility','hidden');});})();
</script></body></html>
)";
}

}  // namespace hts2
