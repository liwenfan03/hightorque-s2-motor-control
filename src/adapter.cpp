#include "hts2/adapter.hpp"

#include <fcntl.h>
#include <glob.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/select.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <iostream>
#include <stdexcept>
#include <thread>

#include "hts2/protocol.hpp"

namespace hts2 {

namespace {

constexpr uint8_t kPad = 0x00;

std::vector<std::string> glob_paths(const char* pattern) {
  std::vector<std::string> result;
  glob_t g;
  if (glob(pattern, 0, nullptr, &g) == 0) {
    for (size_t i = 0; i < g.gl_pathc; i++) result.emplace_back(g.gl_pathv[i]);
  }
  globfree(&g);
  return result;
}

// CRC-8 (poly 0x97), as moteus fdcanusb_device.py.  Only used if the adapter asks for it.
uint8_t crc8(const std::string& s) {
  static const uint8_t table[16] = {0x00, 0x97, 0xb9, 0x2e, 0xe5, 0x72, 0x5c, 0xcb,
                                    0x5d, 0xca, 0xe4, 0x73, 0xb8, 0x2f, 0x01, 0x96};
  uint8_t crc = 0;
  for (unsigned char b : s) {
    crc = table[((crc >> 4) ^ (b >> 4)) & 0x0f] ^ static_cast<uint8_t>(crc << 4);
    crc = table[((crc >> 4) ^ (b & 0x0f)) & 0x0f] ^ static_cast<uint8_t>(crc << 4);
  }
  return crc;
}

std::vector<std::string> split(const std::string& s) {
  std::vector<std::string> out;
  size_t i = 0;
  while (i < s.size()) {
    while (i < s.size() && s[i] == ' ') i++;
    size_t j = i;
    while (j < s.size() && s[j] != ' ') j++;
    if (j > i) out.push_back(s.substr(i, j - i));
    i = j;
  }
  return out;
}

uint8_t sender_of(uint32_t id) { return decode_id(id).sender; }

}  // namespace

BitTiming BitTiming::for_bitrate(double clock_hz, double bitrate, double sp, int sjw_max) {
  const double q = clock_hz / bitrate;
  const int quanta = static_cast<int>(std::lround(q));
  if (std::fabs(q - quanta) > 1e-6) {
    throw std::runtime_error("CAN clock " + std::to_string(clock_hz) + " Hz is not a multiple of " +
                             std::to_string(bitrate) + " bit/s");
  }
  const int seg1 = static_cast<int>(std::lround(sp * quanta + 1e-9)) - 1;  // 0.70 * 85 = 59.4999...
  if (seg1 < 1 || seg1 > quanta - 2) throw std::runtime_error("sample point out of range");
  return make(1, quanta, seg1, sjw_max);
}

CanStatus parse_can_status(const std::string& line) {
  CanStatus s;
  for (const auto& f : split(line)) {
    const auto eq = f.find('=');
    if (eq == std::string::npos) continue;
    const std::string k = f.substr(0, eq);
    int v = -1;
    try {
      v = std::stoi(f.substr(eq + 1));
    } catch (const std::exception&) {
      continue;
    }
    if (k == "lec") s.lec = v;
    if (k == "dlec") s.dlec = v;
    if (k == "err") s.err = v;
    if (k == "warn") s.warn = v;
    if (k == "busoff") s.busoff = v;
    if (k == "pexc") s.pexc = v;
    if (k == "tdc") s.tdc = v;
  }
  return s;
}

std::vector<std::string> Adapter::detect() {
  std::vector<std::string> result;
  for (const char* pattern : {"/dev/serial/by-id/*fdcanusb*", "/dev/cu.usbmodem*", "/dev/ttyACM*"}) {
    for (auto& p : glob_paths(pattern)) result.push_back(p);
  }
  return result;
}

Adapter::Adapter(const std::string& path) : path_(path) {
  if (path_.empty()) {
    const auto found = detect();
    if (found.empty()) throw std::runtime_error("no CAN-FD USB adapter found (looked for /dev/cu.usbmodem*). Is it plugged in?");
    path_ = found.front();
  }
  // O_CLOEXEC: a program we start (the live window) must not inherit the port and keep it busy (2026-12-01)
  fd_ = ::open(path_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
  if (fd_ < 0) throw std::runtime_error("cannot open " + path_ + ": " + std::strerror(errno));
  ::ioctl(fd_, TIOCEXCL);  // exclusive: no second program interleaving lines
  termios tio{};
  if (::tcgetattr(fd_, &tio) != 0) {
    ::close(fd_);
    throw std::runtime_error("tcgetattr failed on " + path_);
  }
  ::cfmakeraw(&tio);
  tio.c_cflag |= CLOCAL | CREAD;
  tio.c_cc[VMIN] = 0;
  tio.c_cc[VTIME] = 0;
  ::cfsetspeed(&tio, B115200);  // USB CDC ignores the baud rate
  if (::tcsetattr(fd_, TCSANOW, &tio) != 0) {
    ::close(fd_);
    throw std::runtime_error("tcsetattr failed on " + path_);
  }
  ::tcflush(fd_, TCIOFLUSH);
}

Adapter::~Adapter() {
  if (fd_ >= 0) ::close(fd_);
}

std::string Adapter::format_send(const CanFrame& frame) const {
  char id[16];
  std::snprintf(id, sizeof(id), "%x", frame.id);
  std::vector<uint8_t> data = frame.data;
  data.resize(round_up_dlc(data.size()), kPad);
  std::string line = "can send ";
  line += id;
  line += ' ';
  line += to_hex(data);
  line += ' ';
  line += (frame.brs && brs_enabled_) ? 'B' : 'b';
  if (frame.fd) line += 'F';
  if (checksum_) {
    line += ' ';
    char buf[8];
    std::snprintf(buf, sizeof(buf), "*%02X", crc8(line));
    line += buf;
  }
  line += '\n';
  return line;
}

void Adapter::write_all(const std::string& s) {
  if (fd_ < 0) throw std::runtime_error("adapter not open");
  if (debug_) std::cerr << "> " << s;
  size_t done = 0;
  while (done < s.size()) {
    const ssize_t n = ::write(fd_, s.data() + done, s.size() - done);
    if (n > 0) {
      done += static_cast<size_t>(n);
      continue;
    }
    if (n < 0 && errno != EAGAIN && errno != EINTR) {
      throw std::runtime_error(std::string("write to adapter failed: ") + std::strerror(errno));
    }
    pollfd p{fd_, POLLOUT, 0};
    ::poll(&p, 1, 10);
  }
}

void Adapter::count_sent(const std::vector<CanFrame>& tx, Clock::time_point written) {
  for (const auto& f : tx) {
    const IdInfo i = decode_id(f.id);
    if (!i.control || i.many) continue;
    requests_[i.target]++;
    if (trace_) {
      std::fprintf(trace_, "tx %lld %u\n",
                   static_cast<long long>(std::chrono::duration_cast<std::chrono::microseconds>(written - trace_t0_).count()),
                   i.target);
    }
  }
}

bool Adapter::pump(Clock::time_point deadline) {
  if (fd_ < 0) throw std::runtime_error("adapter not open");
  const auto now = Clock::now();
  int timeout_ms = 0;
  if (deadline > now) {
    const auto us = std::chrono::duration_cast<std::chrono::microseconds>(deadline - now).count();
    timeout_ms = static_cast<int>((us + 999) / 1000);
  }
  pollfd p{fd_, POLLIN, 0};
  const int r = ::poll(&p, 1, timeout_ms);
  if (r < 0) {
    if (errno == EINTR) return true;
    throw std::runtime_error(std::string("poll failed: ") + std::strerror(errno));
  }
  if (r == 0) return false;
  if (p.revents & (POLLERR | POLLHUP | POLLNVAL)) throw std::runtime_error("adapter disconnected (" + path_ + ")");
  char buf[4096];
  for (;;) {
    const ssize_t n = ::read(fd_, buf, sizeof(buf));
    if (n <= 0) break;
    rx_buffer_.append(buf, static_cast<size_t>(n));
    if (static_cast<size_t>(n) < sizeof(buf)) break;
  }
  process_lines();
  return true;
}

bool Adapter::pump_us(Clock::time_point deadline) {
  if (fd_ < 0) throw std::runtime_error("adapter not open");
  const auto now = Clock::now();
  const long long us = deadline > now ? std::chrono::duration_cast<std::chrono::microseconds>(deadline - now).count() : 0;
  fd_set rd;
  FD_ZERO(&rd);
  FD_SET(fd_, &rd);
  timeval tv{static_cast<decltype(tv.tv_sec)>(us / 1000000), static_cast<decltype(tv.tv_usec)>(us % 1000000)};
  const int r = ::select(fd_ + 1, &rd, nullptr, nullptr, &tv);
  if (r < 0) {
    if (errno == EINTR) return true;
    throw std::runtime_error(std::string("select failed: ") + std::strerror(errno));
  }
  if (r == 0) return false;
  char buf[4096];
  for (;;) {
    const ssize_t n = ::read(fd_, buf, sizeof(buf));
    if (n > 0) {
      rx_buffer_.append(buf, static_cast<size_t>(n));
      if (static_cast<size_t>(n) < sizeof(buf)) break;
    } else {
      if (n == 0) throw std::runtime_error("adapter disconnected (" + path_ + ")");
      break;
    }
  }
  process_lines();
  return true;
}

void Adapter::process_lines() {
  size_t start = 0;
  for (size_t i = 0; i < rx_buffer_.size(); i++) {
    const char c = rx_buffer_[i];
    if (c == '\r' || c == '\n') {
      if (i > start) handle_line(rx_buffer_.substr(start, i - start));
      start = i + 1;
    }
  }
  rx_buffer_.erase(0, start);
  if (rx_buffer_.size() > 4096) rx_buffer_.clear();  // garbage without newlines
}

void Adapter::handle_line(const std::string& raw) {
  if (debug_) std::cerr << "< " << raw << "\n";
  std::string line = raw;
  if (line.size() >= 4 && line[line.size() - 3] == '*') {  // optional " *XX" checksum
    line.erase(line.size() - 3);
    while (!line.empty() && line.back() == ' ') line.pop_back();
  }
  if (line.rfind("rcv", 0) == 0) {
    const auto fields = split(line);
    if (fields.size() < 3) return;
    CanFrame f;
    f.id = static_cast<uint32_t>(std::strtoul(fields[1].c_str(), nullptr, 16));
    try {
      f.data = from_hex(fields[2]);
    } catch (const std::exception&) {
      return;
    }
    f.brs = false;
    f.fd = false;
    for (size_t i = 3; i < fields.size(); i++) {
      if (fields[i] == "B") f.brs = true;
      if (fields[i] == "F") f.fd = true;
    }
    f.rx_time = Clock::now();
    received_[sender_of(f.id)]++;
    if (trace_) {
      std::fprintf(trace_, "rx %lld %u\n",
                   static_cast<long long>(std::chrono::duration_cast<std::chrono::microseconds>(f.rx_time - trace_t0_).count()),
                   sender_of(f.id));
    }
    frames_.push_back(std::move(f));
    while (frames_.size() > 1024) frames_.pop_front();  // e.g. timed-return frames nobody reads
  } else if (line.rfind("OK", 0) == 0) {
    ok_count_++;
  } else if (line.rfind("ERR", 0) == 0) {
    err_count_++;
    err_total_++;
    last_error_ = line;
    if (line.find("checksum") != std::string::npos) checksum_ = true;
    other_lines_.push_back(line);
  } else {
    other_lines_.push_back(line);
  }
}

std::vector<CanFrame> Adapter::transact(const std::vector<CanFrame>& tx, size_t expected_replies,
                                        const std::vector<uint8_t>& reply_sources, std::chrono::microseconds timeout) {
  auto wanted = [&](const CanFrame& f) {
    if (decode_id(f.id).control) return false;  // our own frames echoed (should not happen)
    if (reply_sources.empty()) return true;
    return std::find(reply_sources.begin(), reply_sources.end(), sender_of(f.id)) != reply_sources.end();
  };
  pump(Clock::now());
  if (expected_replies > 0) {
    frames_.erase(std::remove_if(frames_.begin(), frames_.end(),
                                 [&](const CanFrame& f) {
                                   if (!wanted(f)) return false;
                                   late_[sender_of(f.id)]++;
                                   return true;
                                 }),
                  frames_.end());
  }
  std::string out;
  for (const auto& f : tx) out += format_send(f);
  ok_count_ = 0;
  err_count_ = 0;
  const auto before_write = Clock::now();
  write_all(out);
  const auto written = Clock::now();
  count_sent(tx, written);
  const auto too_early = before_write + std::chrono::microseconds(kMinReplyUs);

  std::vector<CanFrame> replies;
  const auto deadline = written + timeout;
  for (;;) {
    for (auto it = frames_.begin(); it != frames_.end() && replies.size() < expected_replies;) {
      if (wanted(*it) && it->rx_time < too_early) {
        late_[sender_of(it->id)]++;
        it = frames_.erase(it);
      } else if (wanted(*it)) {
        replies.push_back(std::move(*it));
        it = frames_.erase(it);
      } else {
        ++it;
      }
    }
    if (ok_count_ >= tx.size() && replies.size() >= expected_replies) break;
    if (err_count_ > 0) {
      if (debug_) std::cerr << "adapter error: " << last_error_ << "\n";
      break;
    }
    if (!pump(deadline)) {
      timeouts_++;
      break;
    }
  }
  return replies;
}

void Adapter::send(const CanFrame& frame, std::chrono::microseconds timeout) { transact({frame}, 0, {}, timeout); }

bool Adapter::receive(CanFrame& out, std::chrono::microseconds timeout) {
  const auto deadline = Clock::now() + timeout;
  for (;;) {
    if (!frames_.empty()) {
      out = std::move(frames_.front());
      frames_.pop_front();
      return true;
    }
    if (!pump(deadline)) return false;
  }
}

void Adapter::write_frames(const std::vector<CanFrame>& tx) {
  std::string out;
  for (const auto& f : tx) out += format_send(f);
  write_all(out);
  count_sent(tx, Clock::now());
}

bool Adapter::wait_frames(std::vector<CanFrame>& out, Clock::time_point deadline) {
  while (frames_.empty() && Clock::now() < deadline) pump_us(deadline);
  if (frames_.empty()) return false;
  for (auto& f : frames_) out.push_back(std::move(f));
  frames_.clear();
  return true;
}

void Adapter::drain(std::chrono::microseconds t) {
  const auto deadline = Clock::now() + t;
  while (pump(deadline)) {
  }
  frames_.clear();
}

std::vector<std::string> Adapter::command(const std::string& line, std::chrono::microseconds timeout,
                                          size_t value_lines) {
  if (line.rfind("can send", 0) == 0) {
    throw std::invalid_argument("Adapter::command refuses \"can send\": build frames with the protocol functions");
  }
  pump(Clock::now());
  other_lines_.clear();
  ok_count_ = 0;
  err_count_ = 0;
  write_all(line + "\n");
  const auto deadline = Clock::now() + timeout;
  auto have_values = [&] { return value_lines > 0 && other_lines_.size() >= value_lines; };
  while (ok_count_ == 0 && err_count_ == 0 && !have_values()) {
    if (!pump(deadline)) break;
  }
  if (ok_count_ == 0 && err_count_ == 0 && have_values()) {
    // Older firmware follows the value with "OK": take it now so it cannot answer the next command.
    const auto grace = Clock::now() + std::chrono::milliseconds(3);
    while (ok_count_ == 0 && err_count_ == 0) {
      if (!pump(grace)) break;
    }
  }
  auto result = other_lines_;
  other_lines_.clear();
  return result;
}

std::string Adapter::conf_get(const std::string& key) {
  for (const auto& l : command("conf get " + key, std::chrono::milliseconds(500), 1)) {
    if (l.rfind("ERR", 0) == 0) return "";
    return l;
  }
  return "";
}

void Adapter::conf_set(const std::string& key, const std::string& value) {
  const std::string line = "conf set " + key + " " + value;
  for (const auto& reply : command(line)) {
    if (reply.rfind("ERR", 0) == 0) throw std::runtime_error(line + " failed: " + reply);
  }
}

bool Adapter::bus_off(std::string* status_line) {
  for (const auto& line : command("can status", std::chrono::milliseconds(500), 1)) {
    if (line.find("busoff=") == std::string::npos) continue;
    if (status_line) *status_line = line;
    return line.find("busoff=1") != std::string::npos;
  }
  return false;
}

void Adapter::restart_can() {
  command("can off");
  command("can on");
  std::this_thread::sleep_for(std::chrono::milliseconds(50));
}

double Adapter::can_clock_hz() {
  const std::string v = conf_get("clock.can_hz");
  if (v.empty()) throw std::runtime_error("adapter did not report clock.can_hz");
  return std::stod(v);
}

void Adapter::get_bit_timing(BitTiming& nominal, BitTiming& data) {
  auto get = [&](const char* key) {
    const std::string v = conf_get(key);
    if (v.empty()) throw std::runtime_error(std::string("adapter does not know ") + key);
    return std::stoi(v);
  };
  nominal.prescaler = get("can.rate.prescaler");
  nominal.sjw = get("can.rate.sync_jump_width");
  nominal.seg1 = get("can.rate.time_seg1");
  nominal.seg2 = get("can.rate.time_seg2");
  data.prescaler = get("can.fdrate.prescaler");
  data.sjw = get("can.fdrate.sync_jump_width");
  data.seg1 = get("can.fdrate.time_seg1");
  data.seg2 = get("can.fdrate.time_seg2");
}

void Adapter::set_bit_timing(const BitTiming& nominal, const BitTiming& data) {
  auto set = [&](const char* key, int v) { conf_set(key, std::to_string(v)); };
  set("can.rate.prescaler", nominal.prescaler);
  set("can.rate.sync_jump_width", nominal.sjw);
  set("can.rate.time_seg1", nominal.seg1);
  set("can.rate.time_seg2", nominal.seg2);
  set("can.fdrate.prescaler", data.prescaler);
  set("can.fdrate.sync_jump_width", data.sjw);
  set("can.fdrate.time_seg1", data.seg1);
  set("can.fdrate.time_seg2", data.seg2);
  restart_can();
}

}  // namespace hts2
