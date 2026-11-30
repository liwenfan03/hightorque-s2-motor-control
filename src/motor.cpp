#include "hts2/motor.hpp"

#include <cstdio>
#include <stdexcept>

namespace hts2 {

Motor::Motor(Adapter& bus, uint8_t id, Options opt) : bus_(bus), id_(id), opt_(opt) {
  if (id < kMinId || id > kMaxId) throw std::invalid_argument("motor id out of range 1..126");
}

CanFrame Motor::frame(const Command& c) const {
  CanFrame f;
  f.id = send_id(c.type, id_);
  f.data = c.data;
  f.brs = true;  // only applied if the adapter has BRS enabled
  f.fd = true;
  return f;
}

std::optional<Reply> Motor::request(const Command& c) {
  if (is_motion_or_system(c) && !verified_) {
    char b[160];
    std::snprintf(b, sizeof(b),
                  "refused: motor %u is not verified (expected model '%s'); only queries are allowed before "
                  "verify_identity() succeeds",
                  id_, expected_model_.c_str());
    throw std::runtime_error(b);
  }
  const auto replies = bus_.transact({frame(c)}, 1, {id_}, opt_.timeout);
  if (replies.empty()) return std::nullopt;
  Reply r;
  r.frame = replies.front();
  r.parsed = parse_reply(r.frame.id, r.frame.data, r.state);
  // Byte 1 of a command is the query code (system commands answer with 0x03).
  const uint8_t want_q = c.data.size() >= 2 && c.data[0] != static_cast<uint8_t>(Mode::System)
                             ? c.data[1]
                             : static_cast<uint8_t>(Query::System);
  r.matches = r.parsed && r.state.query == want_q && r.state.type == c.type;
  return r;
}

std::optional<Version> Motor::fw_version() {
  auto r = request(hts2::fw_version());
  if (!r || !r->matches || !r->state.fw_version) return std::nullopt;
  return r->state.fw_version;
}

std::optional<Version> Motor::hw_version() {
  auto r = request(hts2::hw_version());
  if (!r || !r->matches || !r->state.hw_version) return std::nullopt;
  return r->state.hw_version;
}

std::optional<std::string> Motor::model() {
  auto r = request(hts2::model());
  if (!r || !r->matches || !r->state.model) return std::nullopt;
  return r->state.model;
}

bool Motor::verify_identity(std::string* reported) {
  verified_ = false;
  const auto m = model();
  if (reported) *reported = m ? *m : "";
  verified_ = m && !expected_model_.empty() && *m == expected_model_;
  return verified_;
}

std::string format_state(const MotorState& s) {
  std::string out;
  char b[96];
  std::snprintf(b, sizeof(b), "ID %2u", s.id);
  out += b;
  if (s.mode) {
    std::snprintf(b, sizeof(b), "  mode 0x%02X %-11s", *s.mode, mode_name(*s.mode));
    out += b;
  }
  if (s.fault) {
    std::snprintf(b, sizeof(b), "  fault %u", *s.fault);
    out += b;
  }
  auto num = [&](const char* name, const std::optional<double>& v, const char* fmt) {
    if (!v) return;
    out += "  ";
    out += name;
    out += ' ';
    std::snprintf(b, sizeof(b), fmt, *v);
    out += b;
  };
  num("temp", s.temperature, "%.1f C");
  num("pos", s.position, "%+.5f r");
  num("vel", s.velocity, "%+.5f r/s");
  num("tqe", s.torque, "%+.3f Nm");
  num("bus", s.bus_voltage, "%.2f V");
  num("mos", s.mos_temp, "%.1f C");
  num("motor", s.motor_temp, "%.1f C");
  if (s.fw_version) out += "  firmware " + s.fw_version->str();
  if (s.hw_version) out += "  hardware " + s.hw_version->str();
  if (s.model) out += "  model " + *s.model;
  if (s.system_result) {
    std::snprintf(b, sizeof(b), "  system result %u (%s)", *s.system_result, *s.system_result == 0 ? "ok" : "error");
    out += b;
  }
  return out;
}

}  // namespace hts2
