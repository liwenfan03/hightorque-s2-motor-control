#include "hts2/live.hpp"

#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <poll.h>
#include <spawn.h>
#include <sys/socket.h>
#include <sys/wait.h>
#include <unistd.h>
#if defined(__linux__)
#include <pthread.h>
#include <sched.h>
#endif

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <deque>
#include <mutex>
#include <random>
#include <thread>
#include <vector>

#include "hts2/zero.hpp"

extern char** environ;

namespace hts2 {

namespace {

using Clock = std::chrono::steady_clock;

int64_t now_ns() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now().time_since_epoch()).count();
}

// One request or reply as the run loop hands it over (copied into the ring, ~40 bytes).
struct Event {
  enum Kind : uint8_t { Rx = 0, Tx = 1, Begin = 2, End = 3 };
  double t = 0;
  double p = NAN;      // rx: position (turns); tx: command position (turns)
  float v = NAN, q = NAN;  // rx: velocity (turns / s), torque (Nm); tx: command velocity / torque (NaN = none)
  float kp = NAN, kd = NAN;  // tx: MIT gains (Nm / turn, Nm s / turn)
  float acc = NAN, cur = NAN;  // tx: acceleration (limit) turns / s^2, current (A) / voltage (V)
  uint8_t kind = Rx, motor = 0, phase = 0, mode = 0;
  uint8_t flags = 0;  // tx: bit 0 = vel is a limit, bit 1 = tqe is a limit
};

// Single producer (the run loop), single consumer (the server thread).  push() never blocks.
class Ring {
 public:
  explicit Ring(size_t pow2) : buf_(pow2), mask_(pow2 - 1) {}
  bool push(const Event& e) {
    const size_t h = head_.load(std::memory_order_relaxed);
    if (h - tail_.load(std::memory_order_acquire) > mask_) {
      dropped_.fetch_add(1, std::memory_order_relaxed);
      return false;
    }
    buf_[h & mask_] = e;
    head_.store(h + 1, std::memory_order_release);
    return true;
  }
  template <class F>
  size_t drain(F&& f) {
    size_t t = tail_.load(std::memory_order_relaxed);
    const size_t h = head_.load(std::memory_order_acquire);
    const size_t n = h - t;
    for (; t != h; t++) f(buf_[t & mask_]);
    tail_.store(t, std::memory_order_release);
    return n;
  }
  bool empty() const { return head_.load(std::memory_order_acquire) == tail_.load(std::memory_order_acquire); }
  uint64_t dropped() const { return dropped_.load(std::memory_order_relaxed); }

 private:
  std::vector<Event> buf_;
  size_t mask_;
  std::atomic<size_t> head_{0}, tail_{0};
  std::atomic<uint64_t> dropped_{0};
};

struct Pt {
  double t;
  float a, v, q, ca, cv, cq;  // deg (from the origin), deg / s, Nm; command the same (NaN = none)
  uint8_t ph;
};

struct MotorView {
  int id = 0;
  double origin = 0;  // raw turns
  std::vector<Pt> pts;
  uint64_t sent = 0, rx = 0, n_rx = 0;
  double last_rx = NAN, max_gap = 0;  // s, run phase
  // command in effect (raw: turns, turns / s, Nm)
  double c_pos = NAN;
  float c_vel = NAN, c_tqe = NAN, c_kp = NAN, c_kd = NAN, c_acc = NAN, c_cur = NAN;
  float c_vel_raw = NAN, c_tqe_raw = NAN;  // also when only a limit (shown as the command's parameters)
  uint8_t c_mode = 0, c_flags = 0;
  bool c_any = false;
  std::deque<double> tx_t, rx_t;  // run times of the last second: measured send / reply rates
  uint8_t last_ph = 255;
};

struct View {
  int seq = 0;
  std::string title, status = "waiting for the run", stop, link, error, summary, origin_label, final_json;
  std::vector<std::string> details;
  bool running = false, ended = false;
  double rate = 0, duration = 0, t_now = 0;
  int keep_every = 1;
  std::vector<MotorView> m;
};

struct BeginMeta {
  std::string title;
  std::vector<std::string> details;
  RunInfo info;
};
struct EndMeta {
  std::string stop, link, error, summary;
  std::string final_json;  // exact link numbers of the finished run (from the pairing), "" = none
};

struct Client {
  int fd;
  std::string buf;
  int64_t opened_ns;
};

void json_str(std::string& o, const std::string& s) {
  o += '"';
  for (unsigned char c : s) {
    if (c == '"') o += "\\\"";
    else if (c == '\\') o += "\\\\";
    else if (c == '\n') o += "\\n";
    else if (c < 0x20) {
      char b[8];
      std::snprintf(b, sizeof(b), "\\u%04x", c);
      o += b;
    } else o += static_cast<char>(c);
  }
  o += '"';
}

void json_num(std::string& o, double v, int decimals) {
  if (!std::isfinite(v)) {
    o += "null";
    return;
  }
  char b[40];
  std::snprintf(b, sizeof(b), "%.*f", decimals, v);
  o += b;
}

std::string query_param(const std::string& q, const std::string& key) {
  size_t i = 0;
  while (i <= q.size()) {
    const size_t amp = q.find('&', i);
    const std::string kv = q.substr(i, amp == std::string::npos ? std::string::npos : amp - i);
    const size_t eq = kv.find('=');
    if (kv.substr(0, eq) == key) return eq == std::string::npos ? "" : kv.substr(eq + 1);
    if (amp == std::string::npos) break;
    i = amp + 1;
  }
  return "";
}

bool send_all(int fd, const std::string& s) {
  size_t off = 0;
  const int64_t deadline = now_ns() + 500'000'000;
  while (off < s.size()) {
#if defined(MSG_NOSIGNAL)
    const ssize_t n = ::send(fd, s.data() + off, s.size() - off, MSG_NOSIGNAL);
#else
    const ssize_t n = ::send(fd, s.data() + off, s.size() - off, 0);
#endif
    if (n > 0) {
      off += static_cast<size_t>(n);
      continue;
    }
    if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR)) {
      if (now_ns() > deadline) return false;
      pollfd p{fd, POLLOUT, 0};
      ::poll(&p, 1, 50);
      continue;
    }
    return false;
  }
  return true;
}

const char* page_html();

}  // namespace

struct LivePlot::Impl {
  Options opt;
  std::string error;
  int lfd = -1;
  int port = 0;
  std::string session;
  Ring ring{1u << 15};  // 32768 events: ~8 s of two motors at 1 kHz
  std::thread th;
  std::atomic<bool> stop{false};
  std::atomic<int64_t> last_served_ns{0};
  pid_t browser = -1;

  std::mutex mu;  // everything below; never taken inside the run loop
  std::deque<BeginMeta> begins;
  std::deque<EndMeta> ends;
  std::string next_title;
  std::vector<std::string> next_details;
  std::string note;
  int note_seq = 0;
  int begun = 0;  // runs begun (on_begin calls), = seq of the current run

  View view;  // server thread only

  void push_marker(const Event& e) {
    // Outside the run loop: wait for room instead of dropping (the server empties the ring every 10 ms).
    for (int k = 0; k < 100 && !ring.push(e); k++) std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }

  void apply_begin(const BeginMeta& b) {
    View v;
    v.seq = view.seq + 1;
    v.title = b.title;
    v.details = b.details;
    v.status = "running";
    v.running = true;
    v.rate = b.info.rate;
    v.duration = b.info.duration;
    v.keep_every = std::max(1, static_cast<int>(std::lround(b.info.rate / std::max(opt.keep_hz, 1.0))));
    bool all_zero = !opt.zero_path.empty();
    std::vector<double> zero_eff;
    for (size_t i = 0; i < b.info.ids.size(); i++) {
      MotorView m;
      m.id = b.info.ids[i];
      const double p0 = i < b.info.start.size() && b.info.start[i].position ? *b.info.start[i].position : 0.0;
      std::optional<ZeroRecord> z;
      if (!opt.zero_path.empty()) z = load_zero(opt.zero_path, b.info.ids[i]);
      if (!z) all_zero = false;
      zero_eff.push_back(z ? effective_zero(z->position, p0) : p0);
      m.origin = p0;
      m.pts.reserve(static_cast<size_t>(std::max(opt.keep_hz, 1.0) * (std::min(b.info.duration, 120.0) + 3)));
      v.m.push_back(std::move(m));
    }
    if (all_zero) {
      for (size_t i = 0; i < v.m.size(); i++) v.m[i].origin = zero_eff[i];
      v.origin_label = "from the zero";
    } else {
      v.origin_label = "from the start";
    }
    view = std::move(v);
  }

  void apply_end(const EndMeta& e) {
    view.running = false;
    view.ended = true;
    view.stop = e.stop;
    view.link = e.link;
    view.error = e.error;
    view.summary = e.summary;
    view.final_json = e.final_json;
    view.status = e.error.empty() ? e.stop : "ERROR";
  }

  void on_event(const Event& e) {
    if (e.kind == Event::Begin || e.kind == Event::End) {
      std::lock_guard<std::mutex> lk(mu);
      if (e.kind == Event::Begin && !begins.empty()) {
        apply_begin(begins.front());
        begins.pop_front();
      } else if (e.kind == Event::End && !ends.empty()) {
        apply_end(ends.front());
        ends.pop_front();
      }
      return;
    }
    if (e.motor >= view.m.size()) return;
    MotorView& m = view.m[e.motor];
    if (e.kind == Event::Tx) {
      m.sent++;
      m.c_pos = e.p;
      m.c_vel_raw = e.v;
      m.c_tqe_raw = e.q;
      m.c_vel = (e.flags & 1) ? NAN : e.v;
      m.c_tqe = (e.flags & 2) ? NAN : e.q;
      m.c_kp = e.kp;
      m.c_kd = e.kd;
      m.c_acc = e.acc;
      m.c_cur = e.cur;
      m.c_mode = e.mode;
      m.c_flags = e.flags;
      m.c_any = true;
      m.tx_t.push_back(e.t);
      while (m.tx_t.size() > 1 && e.t - m.tx_t.front() > 1.0) m.tx_t.pop_front();
      return;
    }
    m.rx++;
    m.rx_t.push_back(e.t);
    while (m.rx_t.size() > 1 && e.t - m.rx_t.front() > 1.0) m.rx_t.pop_front();
    if (e.phase == static_cast<uint8_t>(Phase::Run)) {
      if (std::isfinite(m.last_rx)) m.max_gap = std::max(m.max_gap, e.t - m.last_rx);
      m.last_rx = e.t;
    }
    view.t_now = std::max(view.t_now, e.t);
    const bool keep = (m.n_rx++ % static_cast<uint64_t>(view.keep_every)) == 0 || e.phase != m.last_ph;
    if (!keep) return;
    m.last_ph = e.phase;
    float cq = m.c_tqe;
    if (m.c_mode == static_cast<uint8_t>(Mode::Mit) && std::isfinite(e.v)) {  // what the MIT law asks for (as plot.html)
      cq = static_cast<float>(m.c_kp * (m.c_pos - e.p) + m.c_kd * (m.c_vel - e.v) + m.c_tqe);
    }
    const float ca = std::isfinite(m.c_pos) ? static_cast<float>(360 * (m.c_pos - m.origin)) : NAN;
    m.pts.push_back({e.t, static_cast<float>(360 * (e.p - m.origin)), std::isfinite(e.v) ? 360 * e.v : NAN, e.q, ca,
                     std::isfinite(m.c_vel) ? 360 * m.c_vel : NAN, cq, e.phase});
  }

  std::string data_json(const std::string& q) {
    const std::string sess = query_param(q, "sess");
    const int run = std::atoi(query_param(q, "run").c_str());
    std::vector<size_t> from;
    {
      const std::string f = query_param(q, "from");
      size_t i = 0;
      while (i < f.size()) {
        const size_t c = f.find(',', i);
        from.push_back(static_cast<size_t>(std::strtoull(f.substr(i, c - i).c_str(), nullptr, 10)));
        if (c == std::string::npos) break;
        i = c + 1;
      }
    }
    const bool same = sess == session && run == view.seq && from.size() == view.m.size();
    std::string note_now;
    {
      std::lock_guard<std::mutex> lk(mu);
      if (note_seq == view.seq) note_now = note;
    }
    std::string o;
    o.reserve(4096);
    o += "{\"sess\":";
    json_str(o, session);
    o += ",\"run\":" + std::to_string(view.seq) + ",\"title\":";
    json_str(o, view.title);
    o += ",\"status\":";
    json_str(o, view.status);
    o += ",\"running\":";
    o += view.running ? "true" : "false";
    o += ",\"ended\":";
    o += view.ended ? "true" : "false";
    o += ",\"stop\":";
    json_str(o, view.stop);
    o += ",\"link\":";
    json_str(o, view.link);
    o += ",\"error\":";
    json_str(o, view.error);
    o += ",\"summary\":";
    json_str(o, view.summary);
    o += ",\"final\":";
    o += view.final_json.empty() ? "null" : view.final_json;
    o += ",\"note\":";
    json_str(o, note_now);
    o += ",\"origin\":";
    json_str(o, view.origin_label);
    o += ",\"details\":[";
    for (size_t k = 0; k < view.details.size(); k++) {
      if (k) o += ',';
      json_str(o, view.details[k]);
    }
    o += ']';
    o += ",\"rate\":";
    json_num(o, view.rate, 1);
    o += ",\"duration\":";
    json_num(o, view.duration, 3);
    o += ",\"t\":";
    json_num(o, view.t_now, 4);
    o += ",\"dropped\":" + std::to_string(ring.dropped());
    o += ",\"motors\":[";
    bool more = false;
    constexpr size_t kMaxPts = 20000;  // per motor and response; the page asks again at once
    for (size_t i = 0; i < view.m.size(); i++) {
      const MotorView& m = view.m[i];
      size_t f0 = same ? from[i] : 0;
      if (f0 > m.pts.size()) f0 = 0;
      const size_t f1 = std::min(m.pts.size(), f0 + kMaxPts);
      if (f1 < m.pts.size()) more = true;
      if (i) o += ',';
      o += "{\"id\":" + std::to_string(m.id) + ",\"sent\":" + std::to_string(m.sent) + ",\"rx\":" + std::to_string(m.rx) +
           ",\"gap_ms\":";
      json_num(o, 1000 * m.max_gap, 2);
      auto hz = [](const std::deque<double>& d) { return d.size() > 1 && d.back() > d.front() ? (d.size() - 1) / (d.back() - d.front()) : 0.0; };
      o += ",\"tx_hz\":";
      json_num(o, hz(m.tx_t), 1);
      o += ",\"rx_hz\":";
      json_num(o, hz(m.rx_t), 1);
      o += ",\"cmd\":";
      if (!m.c_any) {
        o += "null";
      } else {
        o += "{\"mode\":" + std::to_string(m.c_mode) + ",\"name\":";
        json_str(o, mode_name(m.c_mode));
        o += ",\"pos\":";
        json_num(o, 360 * (m.c_pos - m.origin), 3);
        o += ",\"vel\":";
        json_num(o, 360.0 * m.c_vel_raw, 2);
        o += ",\"acc\":";
        json_num(o, 360.0 * m.c_acc, 1);
        o += ",\"tqe\":";
        json_num(o, m.c_tqe_raw, 3);
        o += ",\"kp\":";
        json_num(o, m.c_kp, 3);
        o += ",\"kd\":";
        json_num(o, m.c_kd, 3);
        o += ",\"q\":";
        json_num(o, m.c_cur, 3);
        o += ",\"vel_limit\":";
        o += (m.c_flags & 1) ? "true" : "false";
        o += ",\"tqe_limit\":";
        o += (m.c_flags & 2) ? "true" : "false";
        o += '}';
      }
      o += ",\"from\":" + std::to_string(f0) + ",\"pts\":[";
      o.reserve(o.size() + (f1 - f0) * 64);
      for (size_t k = f0; k < f1; k++) {
        const Pt& p = m.pts[k];
        if (k > f0) o += ',';
        o += '[';
        json_num(o, p.t, 4);
        o += ',';
        json_num(o, p.a, 3);
        o += ',';
        json_num(o, p.v, 2);
        o += ',';
        json_num(o, p.q, 3);
        o += ',';
        json_num(o, p.ca, 3);
        o += ',';
        json_num(o, p.cv, 2);
        o += ',';
        json_num(o, p.cq, 3);
        o += ',' + std::to_string(p.ph) + ']';
      }
      o += "]}";
    }
    o += "],\"more\":";
    o += more ? "true" : "false";
    o += '}';
    return o;
  }

  void respond(int fd, const std::string& req) {
    const size_t sp1 = req.find(' ');
    const size_t sp2 = sp1 == std::string::npos ? std::string::npos : req.find(' ', sp1 + 1);
    std::string target = sp1 == std::string::npos ? "/" : req.substr(sp1 + 1, sp2 - sp1 - 1);
    const size_t qm = target.find('?');
    const std::string path = target.substr(0, qm);
    const std::string q = qm == std::string::npos ? "" : target.substr(qm + 1);
    std::string body, type = "text/plain", code = "200 OK";
    if (req.compare(0, 4, "GET ") != 0) {
      code = "405 Method Not Allowed";
    } else if (path == "/" || path == "/index.html") {
      body = page_html();
      type = "text/html; charset=utf-8";
    } else if (path == "/data") {
      body = data_json(q);
      type = "application/json";
      last_served_ns.store(now_ns());
    } else if (path == "/favicon.ico") {
      code = "204 No Content";
    } else {
      code = "404 Not Found";
      body = "not found";
    }
    std::string head = "HTTP/1.1 " + code + "\r\nContent-Type: " + type +
                       "\r\nCache-Control: no-store\r\nConnection: close\r\nContent-Length: " + std::to_string(body.size()) +
                       "\r\n\r\n";
    send_all(fd, head + body);
  }

  void serve() {
#if defined(__linux__)
    sched_param sp{};
    pthread_setschedparam(pthread_self(), SCHED_OTHER, &sp);  // never inherit the run loop's SCHED_FIFO
#endif
    std::vector<Client> clients;
    std::vector<pollfd> fds;
    while (!stop.load()) {
      ring.drain([this](const Event& e) { on_event(e); });
      fds.clear();
      fds.push_back({lfd, POLLIN, 0});
      for (const auto& c : clients) fds.push_back({c.fd, POLLIN, 0});
      ::poll(fds.data(), static_cast<nfds_t>(fds.size()), 10);
      ring.drain([this](const Event& e) { on_event(e); });  // replies carry the newest data
      std::vector<Client> keep;
      for (size_t k = 0; k < clients.size(); k++) {
        Client& c = clients[k];
        bool done = false;
        if (fds[k + 1].revents & (POLLIN | POLLHUP | POLLERR)) {
          char b[4096];
          const ssize_t n = ::recv(c.fd, b, sizeof(b), 0);
          if (n > 0) {
            c.buf.append(b, static_cast<size_t>(n));
            if (c.buf.find("\r\n\r\n") != std::string::npos) {
              respond(c.fd, c.buf);
              done = true;
            }
          } else if (n == 0 || (errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR)) {
            done = true;
          }
        }
        if (c.buf.size() > 16384 || now_ns() - c.opened_ns > 5'000'000'000LL) done = true;
        if (done) {
          ::close(c.fd);
        } else {
          keep.push_back(std::move(c));
        }
      }
      clients.swap(keep);
      if (fds[0].revents & POLLIN) {
        for (;;) {
          const int fd = ::accept(lfd, nullptr, nullptr);
          if (fd < 0) break;
          ::fcntl(fd, F_SETFD, FD_CLOEXEC);
          ::fcntl(fd, F_SETFL, ::fcntl(fd, F_GETFL) | O_NONBLOCK);
#if defined(SO_NOSIGPIPE)
          int one = 1;
          ::setsockopt(fd, SOL_SOCKET, SO_NOSIGPIPE, &one, sizeof(one));
#endif
          clients.push_back({fd, {}, now_ns()});
        }
      }
    }
    for (const auto& c : clients) ::close(c.fd);
  }

  bool listen_on(int p) {
    lfd = ::socket(AF_INET, SOCK_STREAM, 0);
    if (lfd < 0) return false;
    ::fcntl(lfd, F_SETFD, FD_CLOEXEC);  // never inherited by the window / browser we start
    int one = 1;
    ::setsockopt(lfd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
    sockaddr_in a{};
    a.sin_family = AF_INET;
    a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);  // this machine only
    a.sin_port = htons(static_cast<uint16_t>(p));
    if (::bind(lfd, reinterpret_cast<sockaddr*>(&a), sizeof(a)) != 0 || ::listen(lfd, 16) != 0) {
      ::close(lfd);
      lfd = -1;
      return false;
    }
    socklen_t len = sizeof(a);
    ::getsockname(lfd, reinterpret_cast<sockaddr*>(&a), &len);
    port = ntohs(a.sin_port);
    ::fcntl(lfd, F_SETFL, ::fcntl(lfd, F_GETFL) | O_NONBLOCK);
    return true;
  }
};

LivePlot::LivePlot(const Options& opt) : p_(std::make_unique<Impl>()) {
  p_->opt = opt;
  {
    std::random_device rd;
    char b[24];
    std::snprintf(b, sizeof(b), "%08x%08x", rd(), static_cast<unsigned>(now_ns()));
    p_->session = b;
  }
  if (!p_->listen_on(opt.port) && (opt.port == 0 || !p_->listen_on(0))) {
    p_->error = std::string("cannot open a local port: ") + std::strerror(errno);
    return;
  }
  p_->th = std::thread([this] { p_->serve(); });
  if (!opt.open_browser) return;
  // A page left open by an earlier run polls this port again within ~0.5 s (a background tab: ~1 s).
  const auto until = Clock::now() + std::chrono::microseconds(static_cast<long long>(opt.wait_page_s * 1e6));
  while (Clock::now() < until && !page_connected()) std::this_thread::sleep_for(std::chrono::milliseconds(20));
  if (page_connected()) return;
#if defined(__APPLE__)
  const char* opener = "open";
#else
  const char* opener = "xdg-open";
#endif
  const std::string u = url();
  posix_spawn_file_actions_t fa;
  posix_spawn_file_actions_init(&fa);
  posix_spawn_file_actions_addopen(&fa, 1, "/dev/null", O_WRONLY, 0);
  posix_spawn_file_actions_addopen(&fa, 2, "/dev/null", O_WRONLY, 0);
  posix_spawn_file_actions_addopen(&fa, 0, "/dev/null", O_RDONLY, 0);
  posix_spawnattr_t at;
  posix_spawnattr_init(&at);
#if defined(POSIX_SPAWN_CLOEXEC_DEFAULT)
  posix_spawnattr_setflags(&at, POSIX_SPAWN_CLOEXEC_DEFAULT);  // only fds 0 / 1 / 2
#endif
  char* argv[] = {const_cast<char*>(opener), const_cast<char*>(u.c_str()), nullptr};
  pid_t pid = -1;
  if (posix_spawnp(&pid, opener, &fa, &at, argv, environ) == 0) p_->browser = pid;
  posix_spawnattr_destroy(&at);
  posix_spawn_file_actions_destroy(&fa);
}

LivePlot::~LivePlot() {
  if (p_->th.joinable()) {
    // Let the server take in the last events, then give an open page one poll for the final state.
    const auto t_end = Clock::now() + std::chrono::milliseconds(300);
    while (Clock::now() < t_end) {
      bool pending = !p_->ring.empty();
      {
        std::lock_guard<std::mutex> lk(p_->mu);
        pending = pending || !p_->begins.empty() || !p_->ends.empty();
      }
      if (!pending) break;
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    if (page_connected()) {
      const int64_t t0 = now_ns() + 15'000'000;  // after the server's next ring drain
      // a background browser tab polls only about once a second
      const auto t_wait = Clock::now() + std::chrono::milliseconds(1500);
      while (Clock::now() < t_wait && p_->last_served_ns.load() < t0) std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    p_->stop = true;
    p_->th.join();
  }
  if (p_->lfd >= 0) ::close(p_->lfd);
  if (p_->browser > 0) {
    int st = 0;
    ::waitpid(p_->browser, &st, WNOHANG);
  }
}

bool LivePlot::ok() const { return p_->lfd >= 0; }
const std::string& LivePlot::error() const { return p_->error; }
int LivePlot::port() const { return p_->port; }
std::string LivePlot::url() const { return "http://127.0.0.1:" + std::to_string(p_->port) + "/"; }
bool LivePlot::page_connected() const {
  const int64_t t = p_->last_served_ns.load();
  return t > 0 && now_ns() - t < 2'000'000'000LL;
}

void LivePlot::set_title(const std::string& title) {
  std::lock_guard<std::mutex> lk(p_->mu);
  p_->next_title = title;
}

void LivePlot::set_details(const std::vector<std::string>& lines) {
  std::lock_guard<std::mutex> lk(p_->mu);
  p_->next_details = lines;
}

void LivePlot::set_note(const std::string& note) {
  std::lock_guard<std::mutex> lk(p_->mu);
  p_->note = note;
  p_->note_seq = p_->begun;
}

void LivePlot::on_begin(const RunInfo& info) {
  if (!ok()) return;
  {
    std::lock_guard<std::mutex> lk(p_->mu);
    p_->begins.push_back({p_->next_title, p_->next_details, info});
    p_->begun++;
    p_->note.clear();
  }
  Event e;
  e.kind = Event::Begin;
  p_->push_marker(e);
}

void LivePlot::on_tx(size_t motor, double t, Phase phase, const CommandValues& c) {
  if (p_->lfd < 0 || motor > 255) return;
  Event e;
  e.kind = Event::Tx;
  e.t = t;
  e.p = c.pos;
  e.v = static_cast<float>(c.vel);
  e.q = static_cast<float>(c.tqe);
  e.kp = static_cast<float>(c.kp);
  e.kd = static_cast<float>(c.kd);
  e.acc = static_cast<float>(c.acc);
  e.cur = static_cast<float>(c.q);
  e.flags = static_cast<uint8_t>((c.vel_is_limit ? 1 : 0) | (c.tqe_is_limit ? 2 : 0));
  e.motor = static_cast<uint8_t>(motor);
  e.phase = static_cast<uint8_t>(phase);
  e.mode = c.mode;
  p_->ring.push(e);
}

void LivePlot::on_rx(size_t motor, double t, Phase phase, const MotorState& s) {
  if (p_->lfd < 0 || motor > 255 || !s.position) return;
  Event e;
  e.kind = Event::Rx;
  e.t = t;
  e.p = *s.position;
  e.v = s.velocity ? static_cast<float>(*s.velocity) : NAN;
  e.q = s.torque ? static_cast<float>(*s.torque) : NAN;
  e.motor = static_cast<uint8_t>(motor);
  e.phase = static_cast<uint8_t>(phase);
  e.mode = s.mode ? *s.mode : 0;
  p_->ring.push(e);
}

void LivePlot::on_end(const RunReport* r, const std::string& error) {
  if (!ok()) return;
  EndMeta m;
  m.error = error;
  if (r) {
    m.stop = stop_name(r->stop);
    m.link = r->link_grade();
    m.summary = format_motion_report(*r) + format_link_report(*r);
    // {"loop_hz", "seconds", "ticks", "late", "max_delay_us", "motors": [{"id", "sent", "lost", "lost_start",
    //  "lost_exit", "loss_pct", "p50", "p99", "max"} (latency in us)]}
    std::string j = "{\"loop_hz\":";
    json_num(j, r->seconds > 0 ? r->ticks / r->seconds : NAN, 1);
    j += ",\"seconds\":";
    json_num(j, r->seconds, 2);
    j += ",\"ticks\":" + std::to_string(r->ticks) + ",\"late\":" + std::to_string(r->late_sends) + ",\"max_delay_us\":";
    json_num(j, r->max_send_delay_us, 0);
    j += ",\"motors\":[";
    for (size_t i = 0; i < r->motors.size(); i++) {
      const MotorRunStats& s = r->motors[i];
      std::vector<double> lat = s.latency_us;
      std::sort(lat.begin(), lat.end());
      auto pct = [&](double p) { return lat.empty() ? NAN : lat[std::min(lat.size() - 1, static_cast<size_t>(p * (lat.size() - 1) + 0.5))]; };
      if (i) j += ',';
      j += "{\"id\":" + std::to_string(s.id) + ",\"sent\":" + std::to_string(s.sent_run) + ",\"lost\":" + std::to_string(s.lost_run) +
           ",\"lost_start\":" + std::to_string(s.lost_start) + ",\"lost_exit\":" + std::to_string(s.lost_exit) + ",\"loss_pct\":";
      json_num(j, s.sent_run ? 100.0 * s.lost_run / s.sent_run : 0.0, 3);
      j += ",\"p50\":";
      json_num(j, pct(0.5), 0);
      j += ",\"p99\":";
      json_num(j, pct(0.99), 0);
      j += ",\"max\":";
      json_num(j, pct(1.0), 0);
      j += '}';
    }
    j += "]}";
    m.final_json = j;
  } else {
    m.stop = "error";
    m.summary = "the run stopped with an error: " + error;
  }
  {
    std::lock_guard<std::mutex> lk(p_->mu);
    p_->ends.push_back(std::move(m));
  }
  Event e;
  e.kind = Event::End;
  p_->push_marker(e);
}

namespace {

const char* page_html() {
  return R"HTML(<!doctype html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>S2 live plot</title>
<style>
:root{color-scheme:light;--surface:#ffffff;--page:#f9f9f9;--ink:#191919;--ink2:#666666;--grid:#e7e7e7;--base:#c2c2c2;
--s0:#257de0;--s1:#f47230;--s2:#2a9d5c;--s3:#9b59b6;--ok:#1f8a4c;--warn:#b07800;--crit:#dc3c3d;--exit:rgba(11,11,11,0.06)}
@media (prefers-color-scheme:dark){:root:not([data-theme="light"]){color-scheme:dark;--surface:#191919;--page:#0b0b0b;
--ink:#efefef;--ink2:#9c9c9c;--grid:#303030;--base:#474747;--s0:#338ced;--s1:#e76624;--s2:#3fb877;--s3:#b57edc;
--ok:#3fb877;--warn:#e0a526;--crit:#e5534b;--exit:rgba(255,255,255,0.07)}}
:root[data-theme="dark"]{color-scheme:dark;--surface:#191919;--page:#0b0b0b;--ink:#efefef;--ink2:#9c9c9c;--grid:#303030;
--base:#474747;--s0:#338ced;--s1:#e76624;--s2:#3fb877;--s3:#b57edc;--ok:#3fb877;--warn:#e0a526;--crit:#e5534b;--exit:rgba(255,255,255,0.07)}
body{margin:0;background:var(--page);color:var(--ink);font:13px/1.45 -apple-system,BlinkMacSystemFont,"Segoe UI",Helvetica,Arial,sans-serif}
main{max-width:1400px;margin:0 auto;padding:12px 16px 40px}
header{display:flex;flex-wrap:wrap;align-items:baseline;gap:6px 14px}
h1{font-size:22px;margin:0}
.tiles{display:grid;grid-template-columns:repeat(auto-fit,minmax(220px,1fr));gap:10px;margin:10px 0 6px}
.tile{background:var(--surface);border:2px solid var(--grid);border-radius:8px;padding:8px 14px}
.tile .cap{font-size:12px;font-weight:600;color:var(--ink2);letter-spacing:.04em}
.tile .val{font-size:28px;font-weight:700;line-height:1.25;font-variant-numeric:tabular-nums}
.tile .sub{font-size:12px;color:var(--ink2);white-space:pre-line}
.badge{padding:1px 9px;border-radius:10px;font-weight:600;font-size:12px;border:1px solid currentColor}
.muted{color:var(--ink2)}
.warn{color:var(--crit);font-weight:600}
.wrap{overflow-x:auto}
table{border-collapse:collapse;margin:8px 0;font-variant-numeric:tabular-nums}
td,th{padding:2px 12px 2px 0;text-align:right;white-space:nowrap}
th{color:var(--ink2);font-weight:500}
td:first-child,th:first-child{text-align:left}
.sw{display:inline-block;width:10px;height:10px;border-radius:2px;margin-right:5px;vertical-align:-1px}
.ctl{display:flex;flex-wrap:wrap;gap:6px;align-items:center;margin:4px 0}
.ctl button{font:inherit;background:var(--surface);color:var(--ink);border:1px solid var(--base);border-radius:4px;padding:1px 9px;cursor:pointer}
.ctl button.on{border-color:var(--ink);font-weight:600}
#panels{display:grid;grid-template-columns:repeat(auto-fit,minmax(420px,1fr));gap:8px;margin:8px 0}
.panel{background:var(--surface);border:1px solid var(--grid);border-radius:6px;padding:5px 0 0;min-width:0}
.panel h2{font-size:12px;font-weight:600;margin:0 0 0 12px}
canvas{display:block;width:100%;height:200px}
pre{background:var(--surface);border:1px solid var(--grid);border-radius:6px;padding:8px 12px;overflow-x:auto;font-size:12px;line-height:1.35}
</style></head><body><main>
<header><h1 id="title">S2 live plot</h1><span id="clock" class="muted"></span></header>
<div class="tiles">
<div class="tile" id="t0"><div class="cap">STATUS</div><div class="val">WAITING</div><div class="sub">for s2_tool ...</div></div>
<div class="tile" id="t1"><div class="cap">LOOP FREQUENCY</div><div class="val">&ndash;</div><div class="sub"></div></div>
<div class="tile" id="t2"><div class="cap">LINK (loss)</div><div class="val">&ndash;</div><div class="sub"></div></div>
</div>
<div id="details" class="muted" style="white-space:pre-line"></div>
<div id="conn" class="muted">waiting for s2_tool ...</div>
<div class="wrap"><table id="tbl"></table></div>
<div class="ctl"><span class="muted">window</span>
<button data-w="0" class="on">all</button><button data-w="10">10 s</button><button data-w="2">2 s</button>
<button id="pause">pause</button>
<span class="muted">solid = measured, dashed = command, grey = exit (brake / stop); hover for values</span></div>
<div id="panels"></div>
<div id="note" class="muted"></div>
<pre id="summary" hidden></pre>
</main>
<script>
'use strict';
const PANELS = [
  {key: 'a', cmd: 'ca', title: 'angle (deg)', min: 1},
  {key: 'q', cmd: 'cq', title: 'torque (Nm)', min: 0.05},
  {key: 'v', cmd: 'cv', title: 'velocity (deg/s)', min: 5},
  {key: 'e', title: 'angle − command (deg)', min: 0.05},
];
const COLORS = ['--s0', '--s1', '--s2', '--s3'];
const PL = 64, PR = 12, PT = 8, PB = 22;
let sess = '', run = -1, M = [], info = null, win = 0, paused = false, frozen = null, hoverT = null;
let lastOk = 0, everOk = false, dirty = true;

const cssv = n => getComputedStyle(document.documentElement).getPropertyValue(n).trim();
const color = i => cssv(COLORS[i % COLORS.length]);
const $ = id => document.getElementById(id);

const cvs = PANELS.map(p => {
  const d = document.createElement('div');
  d.className = 'panel';
  d.innerHTML = '<h2></h2><canvas></canvas>';
  d.querySelector('h2').textContent = p.title;
  $('panels').appendChild(d);
  const c = d.querySelector('canvas');
  c.addEventListener('mousemove', ev => {
    const r = c.getBoundingClientRect(), [x0, x1] = xrange(), f = (ev.clientX - r.left - PL) / (r.width - PL - PR);
    hoverT = f < 0 || f > 1 ? null : x0 + f * (x1 - x0);
    dirty = true;
  });
  c.addEventListener('mouseleave', () => { hoverT = null; dirty = true; });
  return c;
});
document.querySelectorAll('button[data-w]').forEach(b => b.addEventListener('click', () => {
  win = +b.dataset.w;
  document.querySelectorAll('button[data-w]').forEach(x => x.classList.toggle('on', x === b));
  frozen = paused ? null : frozen;
  if (paused) frozen = xrange(true);
  dirty = true;
}));
$('pause').addEventListener('click', () => {
  paused = !paused;
  frozen = paused ? xrange(true) : null;
  $('pause').classList.toggle('on', paused);
  $('pause').textContent = paused ? 'resume' : 'pause';
  dirty = true;
});
window.addEventListener('resize', () => { dirty = true; });
if (window.matchMedia) window.matchMedia('(prefers-color-scheme: dark)').addEventListener('change', () => { dirty = true; });

function newMotor(id) { return {id, t: [], a: [], v: [], q: [], ca: [], cv: [], cq: [], e: [], ph: [], sent: 0, rx: 0, gap: 0}; }
function reset(j) { sess = j.sess; run = j.run; M = j.motors.map(m => newMotor(m.id)); hoverT = null; frozen = null; paused = false;
  $('pause').classList.remove('on'); $('pause').textContent = 'pause'; }

async function poll() {
  let delay = 100;
  try {
    const from = M.map(m => m.t.length).join(',');
    const r = await fetch('/data?sess=' + encodeURIComponent(sess) + '&run=' + run + '&from=' + from, {cache: 'no-store'});
    if (!r.ok) throw new Error('HTTP ' + r.status);
    const j = await r.json();
    if (j.sess !== sess || j.run !== run || j.motors.length !== M.length) reset(j);
    if (j.motors.some((s, i) => s.from !== M[i].t.length)) { reset(j); run = -1; delay = 0; }  // out of step: fetch all again
    else {
      j.motors.forEach((s, i) => {
        const m = M[i];
        m.sent = s.sent; m.rx = s.rx; m.gap = s.gap_ms;
        for (const p of s.pts) {
          m.t.push(p[0]); m.a.push(p[1]); m.v.push(p[2]); m.q.push(p[3]);
          m.ca.push(p[4]); m.cv.push(p[5]); m.cq.push(p[6]); m.ph.push(p[7]);
          m.e.push(p[1] !== null && p[4] !== null ? p[1] - p[4] : null);
        }
      });
      if (j.more) delay = 0;
    }
    info = j;
    lastOk = Date.now(); everOk = true; dirty = true;
  } catch (e) {
    delay = 500;
    dirty = true;
  }
  setTimeout(poll, delay);
}

function lb(a, x) { let lo = 0, hi = a.length; while (lo < hi) { const m = (lo + hi) >> 1; if (a[m] < x) lo = m + 1; else hi = m; } return lo; }
function nice(range) {
  if (!(range > 0)) return 1;
  const raw = range / 4, mag = Math.pow(10, Math.floor(Math.log10(raw))), f = raw / mag;
  return (f < 1.5 ? 1 : f < 3 ? 2 : f < 7 ? 5 : 10) * mag;
}
function fmt(v, step) { const d = Math.max(0, Math.ceil(-Math.log10(step) - 1e-9)); const s = v.toFixed(d); return s === '-' + (0).toFixed(d) ? (0).toFixed(d) : s; }
function f(v, d) { return v === null || v === undefined || !isFinite(v) ? '–' : v.toFixed(d); }

function xrange(live) {
  if (frozen && !live) return frozen;
  let t0 = 0, t1 = 0.5;
  for (const m of M) if (m.t.length) { t0 = Math.min(t0, m.t[0]); t1 = Math.max(t1, m.t[m.t.length - 1]); }
  if (win > 0) return [Math.max(t0, t1 - win), Math.max(t1, t0 + win)];
  return [t0, t1];
}

// One series; dense parts become per-pixel min / max columns.
function trace(g, T, V, i0, i1, sx, sy, w) {
  g.beginPath();
  const dense = i1 - i0 > 2 * w;
  let pen = false, cx = null, mn = 0, mx = 0, first = 0, last = 0;
  const flush = () => {
    if (cx === null) return;
    if (pen) g.lineTo(cx, sy(first)); else { g.moveTo(cx, sy(first)); pen = true; }
    g.lineTo(cx, sy(mn)); g.lineTo(cx, sy(mx)); g.lineTo(cx, sy(last));
    cx = null;
  };
  for (let i = i0; i < i1; i++) {
    const v = V[i];
    if (v === null) { flush(); pen = false; continue; }
    const x = sx(T[i]);
    if (!dense) { if (pen) g.lineTo(x, sy(v)); else { g.moveTo(x, sy(v)); pen = true; } continue; }
    const c = Math.round(x);
    if (c !== cx) { flush(); cx = c; mn = mx = first = last = v; } else { if (v < mn) mn = v; if (v > mx) mx = v; last = v; }
  }
  flush();
  g.stroke();
}

function drawPanel(P, c, x0, x1) {
  const dpr = window.devicePixelRatio || 1, W = c.clientWidth, H = c.clientHeight;
  if (c.width !== Math.round(W * dpr) || c.height !== Math.round(H * dpr)) { c.width = Math.round(W * dpr); c.height = Math.round(H * dpr); }
  const g = c.getContext('2d');
  g.setTransform(dpr, 0, 0, dpr, 0, 0);
  g.clearRect(0, 0, W, H);
  const pw = Math.max(10, W - PL - PR), ph = H - PT - PB;
  const keys = P.cmd ? [P.key, P.cmd] : [P.key];
  let lo = Infinity, hi = -Infinity;
  for (const m of M) {
    const i0 = lb(m.t, x0), i1 = lb(m.t, x1 + 1e-9);
    for (const k of keys) { const a = m[k]; for (let i = i0; i < i1; i++) { const v = a[i]; if (v !== null) { if (v < lo) lo = v; if (v > hi) hi = v; } } }
  }
  if (!isFinite(lo)) { lo = -P.min / 2; hi = P.min / 2; }
  if (hi - lo < P.min) { const mid = (hi + lo) / 2; lo = mid - P.min / 2; hi = mid + P.min / 2; }
  const pad = (hi - lo) * 0.08; lo -= pad; hi += pad;
  const sx = t => PL + (t - x0) / (x1 - x0) * pw, sy = v => PT + (hi - v) / (hi - lo) * ph;
  // exit phase (brake / stop) of the first motor
  if (M.length) {
    const m = M[0];
    let k = -1;
    for (let i = m.ph.length - 1; i >= 0 && m.ph[i] !== 0; i--) k = i;
    if (k >= 0) { const xa = Math.max(PL, sx(m.t[k])); g.fillStyle = cssv('--exit'); g.fillRect(xa, PT, PL + pw - xa, ph); }
  }
  g.font = '11px -apple-system,BlinkMacSystemFont,"Segoe UI",Helvetica,Arial,sans-serif';
  g.lineWidth = 1;
  g.fillStyle = cssv('--ink2');
  const grid = cssv('--grid');
  const ys = nice(hi - lo);
  g.textAlign = 'right'; g.textBaseline = 'middle';
  for (let v = Math.ceil(lo / ys) * ys; v <= hi; v += ys) {
    const y = Math.round(sy(v)) + 0.5;
    g.strokeStyle = Math.abs(v) < ys / 1000 ? cssv('--base') : grid;
    g.beginPath(); g.moveTo(PL, y); g.lineTo(PL + pw, y); g.stroke();
    g.fillText(fmt(v, ys), PL - 6, y);
  }
  const xs = nice(x1 - x0);
  g.textAlign = 'center'; g.textBaseline = 'top';
  for (let t = Math.ceil(x0 / xs) * xs; t <= x1 + 1e-9; t += xs) {
    const x = Math.round(sx(t)) + 0.5;
    g.strokeStyle = grid; g.beginPath(); g.moveTo(x, PT); g.lineTo(x, PT + ph); g.stroke();
    g.fillText(fmt(t, xs) + ' s', x, PT + ph + 4);
  }
  g.strokeStyle = cssv('--base');
  g.strokeRect(PL + 0.5, PT + 0.5, pw - 1, ph - 1);
  g.save();
  g.beginPath(); g.rect(PL, PT, pw, ph); g.clip();
  g.lineJoin = 'round';
  M.forEach((m, i) => {
    const i0 = Math.max(0, lb(m.t, x0) - 1), i1 = Math.min(m.t.length, lb(m.t, x1) + 1);
    g.strokeStyle = color(i);
    if (P.cmd) { g.setLineDash([5, 4]); g.globalAlpha = 0.75; g.lineWidth = 1.5; trace(g, m.t, m[P.cmd], i0, i1, sx, sy, pw); }
    g.setLineDash([]); g.globalAlpha = 1; g.lineWidth = 1.6;
    trace(g, m.t, m[P.key], i0, i1, sx, sy, pw);
  });
  if (hoverT !== null) {
    const x = Math.round(sx(hoverT)) + 0.5;
    g.strokeStyle = cssv('--ink2'); g.setLineDash([]); g.lineWidth = 1;
    g.beginPath(); g.moveTo(x, PT); g.lineTo(x, PT + ph); g.stroke();
  }
  g.restore();
}

function table() {
  const atHover = hoverT !== null;
  let h = '<tr><th>' + (atHover ? 't = ' + hoverT.toFixed(3) + ' s' : 'latest') + '</th><th>angle deg</th><th>command</th><th>− command</th>' +
    '<th>vel deg/s</th><th>torque Nm</th><th>cmd Nm</th><th>sent</th><th>replies</th><th title="requests without a reply yet; 1-2 are normal (in flight)">sent − replies</th><th>max gap ms</th></tr>';
  M.forEach((m, i) => {
    let k = m.t.length - 1;
    if (atHover && m.t.length) { k = Math.min(m.t.length - 1, lb(m.t, hoverT)); if (k > 0 && hoverT - m.t[k - 1] < m.t[k] - hoverT) k--; }
    const g = (a, d) => k >= 0 ? f(a[k], d) : '–';
    const miss = m.sent - m.rx;
    h += '<tr><td><span class="sw" style="background:' + color(i) + '"></span>ID ' + m.id + '</td><td>' + g(m.a, 2) + '</td><td>' + g(m.ca, 2) +
      '</td><td>' + g(m.e, 3) + '</td><td>' + g(m.v, 1) + '</td><td>' + g(m.q, 3) + '</td><td>' + g(m.cq, 3) + '</td><td>' + m.sent +
      '</td><td>' + m.rx + '</td><td' + (miss > 3 ? ' class="warn"' : '') + '>' + miss + '</td><td>' + f(m.gap, 1) + '</td></tr>';
  });
  $('tbl').innerHTML = h;
}

function freqColor(hz, set, late) {
  if (!(isFinite(hz) && set > 0)) return '--ink2';
  const r = hz / set;
  return r < 0.95 ? '--crit' : (r < 0.99 || late) ? '--warn' : '--ok';
}
// The three big tiles: [value, color variable, sub line] for status, loop frequency, link.
function tiles(j, stale) {
  const dash = ['–', '--ink2', ''];
  if (!j) return [['WAITING', '--ink2', 'for s2_tool ...'], dash, dash];
  const fin = j.final, set = j.rate || 0, live = j.running && !stale;
  let st, fq, lk;
  if (j.ended) {
    if (j.error) st = ['ERROR', '--crit', j.error];
    else if (j.stop === 'done' || j.stop === 'reached') st = ['FINISHED', '--ok', fin ? j.stop + ' after ' + fin.seconds.toFixed(2) + ' s' : j.stop];
    else st = ['STOPPED EARLY', '--crit', j.stop];
  } else if (j.running && stale) st = ['CONNECTION LOST', '--warn', 's2_tool exited before the final report arrived: see the terminal'];
  else if (j.running) {
    const exiting = M.some(m => m.ph.length && m.ph[m.ph.length - 1] !== 0);
    st = exiting ? ['STOPPING', '--s0', 'exit: brake → stop']
                 : ['RUNNING', '--s0', 't = ' + j.t.toFixed(2) + ' s' + (j.duration > 0 && j.duration < 1e5 ? ' of up to ' + j.duration.toFixed(1) + ' s' : '')];
  } else st = ['WAITING', '--ink2', 'for the run to start'];
  if (fin && isFinite(fin.loop_hz)) {
    fq = [fin.loop_hz.toFixed(1) + ' Hz', freqColor(fin.loop_hz, set, fin.late),
          'average over ' + fin.ticks + ' ticks (set ' + set.toFixed(0) + ' Hz) · late sends ' + fin.late + ' · max delay ' + fin.max_delay_us.toFixed(0) + ' µs'];
  } else if (live && info.motors.some(m => isFinite(m.tx_hz))) {
    const hz = Math.min(...info.motors.filter(m => isFinite(m.tx_hz)).map(m => m.tx_hz));
    fq = [hz.toFixed(1) + ' Hz', freqColor(hz, set, 0), 'sent, last 1 s (set ' + set.toFixed(0) + ' Hz) · replies ' + info.motors.map(m => f(m.rx_hz, 1)).join(' / ') + ' Hz'];
  } else fq = set ? ['set ' + set.toFixed(0) + ' Hz', '--ink2', ''] : dash;
  if (fin) {
    const g = (j.link || '?').split(' ')[0];
    lk = [g, g === 'PASS' ? '--ok' : g === 'WARN' ? '--warn' : '--crit',
          fin.motors.map(m => 'ID ' + m.id + ': lost ' + m.lost + (m.lost_start ? ' (' + m.lost_start + ' at the start)' : '') + ', ' + m.loss_pct.toFixed(3) +
            ' %, exit ' + m.lost_exit + ', latency p99 ' + (m.p99 / 1000).toFixed(2) + ' ms').join('\n')];
  } else if (live && M.length) {
    const missing = M.reduce((s, m) => s + Math.max(0, m.sent - m.rx - 2), 0);
    const sub = 'sent − replies ' + M.map(m => m.sent - m.rx).join(' / ') + ' (1-2 = in flight) · PASS / WARN / FAIL after the run';
    lk = missing === 0 ? ['no loss so far', '--s0', sub] : ['≈ ' + missing + ' missing', '--warn', sub];
  } else if (j.running && stale) lk = ['unknown', '--warn', 'the final link result is in the terminal'];
  else lk = dash;
  return [st, fq, lk];
}

function header() {
  const stale = everOk && Date.now() - lastOk > 1500;
  tiles(info, stale).forEach(([v, c, sub], k) => {
    const t = $('t' + k), col = cssv(c);
    t.querySelector('.val').textContent = v;
    t.querySelector('.val').style.color = col;
    t.querySelector('.sub').textContent = sub;
    t.style.borderColor = c === '--ink2' ? cssv('--grid') : col;
  });
  if (!info) { $('conn').textContent = 'waiting for s2_tool ...'; return; }
  $('title').textContent = info.title || 'S2 live plot';
  document.title = (info.running && !stale ? '● ' : '') + (info.title || 'S2 live plot');
  $('clock').textContent = info.running || info.ended ? 'angles ' + info.origin : '';
  $('details').textContent = (info.details || []).join('\n');
  let c = stale ? 's2_tool has exited: showing the last run.' : 'live: polling every 100 ms.';
  if (info.dropped > 0) c += ' Live view dropped ' + info.dropped + ' samples (the run itself is not affected).';
  $('conn').textContent = c;
  $('note').textContent = info.note || '';
  const s = $('summary');
  s.hidden = !info.summary;
  s.textContent = info.summary || '';
}

function frame() {
  if (dirty) {
    dirty = false;
    const [x0, x1] = xrange();
    PANELS.forEach((P, k) => drawPanel(P, cvs[k], x0, x1));
    table();
    header();
  }
  requestAnimationFrame(frame);
}
setInterval(() => { dirty = true; }, 1000);  // the "exited" line also without new data
poll();
requestAnimationFrame(frame);
</script></body></html>
)HTML";
}

}  // namespace

}  // namespace hts2
