// Transport for the mjbots-style "fdcanusb" USB CAN-FD adapter (macOS / Linux).
// Copied from the 4438 / 5047 project (hightorque::Fdcanusb, 2026-11-17) and adapted:
//   * no sample-point keys: this adapter firmware sets timing with can.rate.* / can.fdrate.*
//     (prescaler, sync_jump_width, time_seg1, time_seg2; -1 = automatic)
//   * padding to a valid DLC with 0x00 (the old protocol used 0x50 = NOP)
//   * BRS (5 Mbps data phase) is OFF unless set_brs(true): enable it only after the timing test
//   * command() refuses "can send": CAN frames only go out through send / transact / write_frames
//
// The adapter is a USB CDC serial port speaking a line based text protocol:
//   host -> adapter:  "can send 38001 000B bF\n"   (b/B = bit rate switch off/on, F = CAN-FD)
//   adapter -> host:  "OK"                          (frame queued)
//                     "rcv 30100 0B0100... E b F r f-1"   (frame received from the bus)
//                     "ERR ..."
#pragma once

#include <array>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <deque>
#include <string>
#include <vector>

namespace hts2 {

struct CanFrame {
  uint32_t id = 0;
  std::vector<uint8_t> data;
  bool brs = true;  // ask for bit rate switch (only applied if the adapter has BRS enabled)
  bool fd = true;   // CAN-FD frame
  std::chrono::steady_clock::time_point rx_time{};  // when the host parsed it (received frames only)
};

// One phase of the bit timing, in units of the adapter's CAN clock (clock.can_hz).  -1 = automatic.
struct BitTiming {
  int prescaler = -1;
  int sjw = -1;
  int seg1 = -1;  // propagation + phase 1, without the sync segment
  int seg2 = -1;
  bool automatic() const { return prescaler < 0 || seg1 < 0 || seg2 < 0; }
  int quanta() const { return 1 + seg1 + seg2; }
  double sample_point() const { return automatic() ? -1.0 : static_cast<double>(1 + seg1) / quanta(); }
  double bitrate(double clock_hz) const { return automatic() ? -1.0 : clock_hz / (prescaler * quanta()); }
  // A timing with `quanta` tq per bit and the sample point after `1 + seg1` tq; sjw = min(sjw_max, seg2).
  // Nearest achievable timing for `bitrate` at sample point `sp` with prescaler 1 (throws if the
  // clock is not a multiple of the bit rate).
  static BitTiming for_bitrate(double clock_hz, double bitrate, double sp, int sjw_max);
  static BitTiming make(int prescaler, int quanta, int seg1, int sjw_max) {
    BitTiming t;
    t.prescaler = prescaler;
    t.seg1 = seg1;
    t.seg2 = quanta - 1 - seg1;
    t.sjw = sjw_max < t.seg2 ? sjw_max : t.seg2;
    return t;
  }
};

// "can status" line, e.g. "lec=7 dlec=7 err=0 warn=0 busoff=0 pexc=0 tdc=0".
//   lec / dlec: last error code in the nominal / data phase since the last read
//               (0 none, 1 stuff, 2 form, 3 ack, 4 bit1, 5 bit0, 6 crc, 7 no change)
//   err: error passive, warn: error warning, busoff: bus-off, pexc: protocol exception
struct CanStatus {
  int lec = -1, dlec = -1, err = -1, warn = -1, busoff = -1, pexc = -1, tdc = -1;
  bool valid() const { return busoff >= 0; }
  bool clean() const {
    return valid() && (lec == 0 || lec == 7) && (dlec == 0 || dlec == 7) && err == 0 && warn == 0 && busoff == 0 &&
           pexc == 0;
  }
};
CanStatus parse_can_status(const std::string& line);

class Adapter {
 public:
  using Clock = std::chrono::steady_clock;

  // `path` empty => auto-detect the first /dev/cu.usbmodem* (macOS) or /dev/ttyACM* (Linux).
  explicit Adapter(const std::string& path = "");
  // Not connected to anything; only for building frames offline (unit tests).  Any I/O throws.
  struct Offline {};
  explicit Adapter(Offline) : path_("(offline)") {}
  ~Adapter();
  Adapter(const Adapter&) = delete;
  Adapter& operator=(const Adapter&) = delete;

  static std::vector<std::string> detect();
  const std::string& path() const { return path_; }

  // The exact line send / transact would write for `frame` (for --dry-run and tests).
  std::string format_send(const CanFrame& frame) const;

  // Send frames and wait for the adapter's "OK" for each one, plus `expected_replies` received
  // frames whose sender ID is in `reply_sources` (empty = accept any).  Returns the received frames
  // (fewer than expected on timeout).
  std::vector<CanFrame> transact(const std::vector<CanFrame>& tx, size_t expected_replies,
                                 const std::vector<uint8_t>& reply_sources, std::chrono::microseconds timeout);
  void send(const CanFrame& frame, std::chrono::microseconds timeout = std::chrono::milliseconds(50));
  bool receive(CanFrame& out, std::chrono::microseconds timeout);

  // Raw adapter command (e.g. "conf get can.termination"); returns the lines printed before "OK" /
  // "ERR" (an "ERR ..." line is included).  Refuses "can send".
  // value_lines > 0: the command answers with that many lines and may not send "OK" at all (mjbots
  // fdcanusb firmware 2025: "conf get" and "can status" print only the value); return as soon as they
  // arrived, then swallow a trailing "OK" for a few ms (older firmware sends one).  0 = wait for OK / ERR.
  std::vector<std::string> command(const std::string& line,
                                   std::chrono::microseconds timeout = std::chrono::milliseconds(500),
                                   size_t value_lines = 0);
  // "conf get KEY" -> value text ("" if the adapter does not know the key).
  std::string conf_get(const std::string& key);
  // "conf set KEY VALUE" in RAM (never "conf write"); throws on ERR.
  void conf_set(const std::string& key, const std::string& value);

  void set_debug(bool debug) { debug_ = debug; }
  void set_brs(bool enable) { brs_enabled_ = enable; }
  bool brs() const { return brs_enabled_; }

  // CAN controller state ("can status"); true = bus-off.  `status_line` gets the raw text.
  bool bus_off(std::string* status_line = nullptr);
  void restart_can();  // "can off" + "can on"

  // Bit timing (RAM only, then restart CAN).  clock.can_hz is read from the adapter.
  double can_clock_hz();
  void get_bit_timing(BitTiming& nominal, BitTiming& data);
  void set_bit_timing(const BitTiming& nominal, const BitTiming& data);

  // ---- statistics ----
  uint64_t timeouts() const { return timeouts_; }
  // Replies to an earlier request: already queued before a new request, or parsed sooner than
  // kMinReplyUs after its write.  transact() drops them.  Per sender ID.
  static constexpr int kMinReplyUs = 200;
  uint64_t late_replies(uint8_t source) const { return late_[source & 0x7F]; }
  uint64_t late_replies() const {
    uint64_t s = 0;
    for (auto v : late_) s += v;
    return s;
  }
  // Exact counts since open: control frames sent per destination ID, frames received per sender ID.
  uint64_t requests_sent(uint8_t dest) const { return requests_[dest & 0x7F]; }
  uint64_t replies_received(uint8_t source) const { return received_[source & 0x7F]; }
  uint64_t adapter_errors() const { return err_total_; }

  // ---- non-blocking use (pipelining) ----
  void write_frames(const std::vector<CanFrame>& tx);
  // Move every received CAN frame into `out`; if none is queued, wait until `deadline`.
  bool wait_frames(std::vector<CanFrame>& out, Clock::time_point deadline);
  void drain(std::chrono::microseconds t);
  // "tx <us> <dest>" / "rx <us> <source>" per frame (nullptr = off).
  void set_trace(std::FILE* f) {
    trace_ = f;
    trace_t0_ = Clock::now();
  }

 private:
  void write_all(const std::string& s);
  void count_sent(const std::vector<CanFrame>& tx, Clock::time_point written);
  bool pump(Clock::time_point deadline);     // ms resolution (poll)
  bool pump_us(Clock::time_point deadline);  // us resolution (select)
  void process_lines();
  void handle_line(const std::string& line);

  std::string path_;
  int fd_ = -1;
  bool debug_ = false;
  bool brs_enabled_ = false;
  bool checksum_ = false;

  std::string rx_buffer_;
  std::deque<CanFrame> frames_;
  std::vector<std::string> other_lines_;
  size_t ok_count_ = 0;
  size_t err_count_ = 0;
  std::string last_error_;
  uint64_t timeouts_ = 0;
  std::array<uint64_t, 128> late_{};
  std::array<uint64_t, 128> requests_{};
  std::array<uint64_t, 128> received_{};
  std::FILE* trace_ = nullptr;
  uint64_t err_total_ = 0;
  Clock::time_point trace_t0_{};
};

}  // namespace hts2
