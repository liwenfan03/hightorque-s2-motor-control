// One motor on the bus: send a command, wait for its reply, decode it.
//
// Identity guard: a Motor starts UNVERIFIED.  It sends only mode-0x00 queries (they never move a
// motor; verified 2026-11-30) until verify_identity() has read the model string (query 00 07) and it
// matched the expected model.  Anything else (stop, brake, every control mode, system commands)
// throws before a byte is written.  This keeps the tool from driving a motor that speaks another
// protocol (the old 4438 / 5047 use the same IDs) or the wrong motor type.
#pragma once

#include <chrono>
#include <cstdint>
#include <optional>
#include <string>

#include "hts2/adapter.hpp"
#include "hts2/protocol.hpp"

namespace hts2 {

struct Reply {
  CanFrame frame;      // as received
  MotorState state;    // decoded (valid if parsed)
  bool parsed = false;
  bool matches = false;  // reply query code == request query code and data type == request type
};

class Motor {
 public:
  struct Options {
    std::chrono::microseconds timeout = std::chrono::milliseconds(20);
  };

  Motor(Adapter& bus, uint8_t id, Options opt);
  Motor(Adapter& bus, uint8_t id) : Motor(bus, id, Options{}) {}

  uint8_t id() const { return id_; }
  Options& options() { return opt_; }

  // ---- identity ----
  void set_expected_model(const std::string& model) {
    expected_model_ = model;
    verified_ = false;
  }
  const std::string& expected_model() const { return expected_model_; }
  // Query the model; verified = (reply arrived and equals the expected model).  `reported` gets the
  // model string ("" if no reply).
  bool verify_identity(std::string* reported = nullptr);
  bool verified() const { return verified_; }

  // ---- generic ----
  // The CAN frame for `c` (no I/O).
  CanFrame frame(const Command& c) const;
  // Send `c`, wait for one reply from this motor.  Throws if `c` is not a query and the motor is
  // not verified.  nullopt = no reply in time.
  std::optional<Reply> request(const Command& c);

  // ---- read-only ----
  std::optional<Reply> query(DataType t, Query q = Query::State) { return request(hts2::query(t, q)); }
  std::optional<Version> fw_version();
  std::optional<Version> hw_version();
  std::optional<std::string> model();

  // ---- guarded (need verify_identity) ----
  std::optional<Reply> stop(DataType t) { return request(hts2::stop(t)); }
  std::optional<Reply> brake(DataType t) { return request(hts2::brake(t)); }

 private:
  Adapter& bus_;
  uint8_t id_;
  Options opt_;
  std::string expected_model_;
  bool verified_ = false;
};

// One line, e.g. "ID  1  mode 0x01 stop   fault 0  pos +0.44455 r  vel +0.00006 r/s  tqe -0.166 Nm".
std::string format_state(const MotorState& s);

}  // namespace hts2
