// config/motors.conf: expected model and joint limits per motor ID, bus settings.
//
//   [motors]          id = model string the motor reports (query 00 07), e.g. 1 = 4530_02
//   [limits]          id = min_deg, max_deg   (from the stored zero)
//   [bus]             type = float | int32 | int16,  brs = 0 | 1,
//                     nominal_sp = 0.80, data_sp = 0.765  (adapter sample points, set in RAM at start)
//                     retransmit = 0 | 1  (adapter automatic retransmission, set in RAM at start; unset = leave)
//                     stagger_us = 200    (pipelined loops: motor i's frame at tick + i * stagger_us)
// "#" starts a comment.  Unknown sections / keys are an error (typo protection).
#pragma once

#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <utility>

#include "hts2/protocol.hpp"

namespace hts2 {

struct Config {
  std::map<uint8_t, std::string> models;
  std::map<uint8_t, std::pair<double, double>> limits_deg;
  DataType type = DataType::Float;
  bool brs = false;
  std::optional<double> nominal_sp, data_sp;  // empty = leave the adapter timing alone
  std::optional<bool> retransmit;             // empty = leave the adapter setting alone
  double stagger_us = 0;
  std::string path;  // where it was read from ("" = built-in defaults)
};

// Throws std::runtime_error with "file:line: message" on errors.
Config parse_config(const std::string& text, const std::string& name = "(string)");
Config load_config(const std::string& path);

DataType parse_type(const std::string& s);  // throws on unknown

class Adapter;
// Apply [bus]: BRS on / off, retransmission (if given) and the sample points (RAM only, then CAN
// restart) if both are given.  Returns a one-line description, e.g. "nominal 80.0% / data 76.5%, BRS on".
std::string apply_bus_config(Adapter& bus, const Config& cfg);

}  // namespace hts2
