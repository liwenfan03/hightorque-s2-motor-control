#include "hts2/protocol.hpp"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>
#include <stdexcept>

namespace hts2 {

namespace {

Command make(DataType t, Mode m, Query q) {
  Command c;
  c.type = t;
  c.data = {static_cast<uint8_t>(m), static_cast<uint8_t>(q)};
  return c;
}

void put_le(Bytes& out, uint32_t v, size_t n) {
  for (size_t i = 0; i < n; i++) out.push_back(static_cast<uint8_t>(v >> (8 * i)));
}

uint32_t get_le(const uint8_t* p, size_t n) {
  uint32_t v = 0;
  for (size_t i = 0; i < n; i++) v |= static_cast<uint32_t>(p[i]) << (8 * i);
  return v;
}

int64_t round_clamp(double v, int64_t lo, int64_t hi) {
  const double r = std::nearbyint(v);
  if (r <= static_cast<double>(lo)) return lo;
  if (r >= static_cast<double>(hi)) return hi;
  return static_cast<int64_t>(r);
}

}  // namespace

const char* mode_name(uint8_t mode) {
  switch (mode) {
    case 0x00: return "null";
    case 0x01: return "stop";
    case 0x02: return "cmd";
    case 0x03: return "system";
    case 0x18: return "brake";
    case 0x19: return "voltage";
    case 0x1A: return "current";
    case 0x1B: return "torque";
    case 0x1C: return "velocity";
    case 0x1D: return "position";
    case 0x1E: return "vel+acc";
    case 0x1F: return "pos+vel+tqe";
    case 0x20: return "pos+vel+acc";
    case 0x21: return "mit";
    default: return "?";
  }
}

const char* type_name(DataType t) {
  switch (t) {
    case DataType::Int16: return "int16";
    case DataType::Int32: return "int32";
    case DataType::Float: return "float";
  }
  return "?";
}

uint32_t send_id(DataType type, uint8_t motor_id) {
  if (motor_id < kMinId || motor_id > kBroadcastId) throw std::invalid_argument("motor id out of range 1..127");
  return (static_cast<uint32_t>(type) << 16) | kSendFlag | motor_id;
}

IdInfo decode_id(uint32_t can_id) {
  IdInfo i;
  i.type_bits = static_cast<uint8_t>((can_id >> 16) & 0x3);
  i.control = (can_id >> 15) & 0x1;
  i.sender = static_cast<uint8_t>((can_id >> 8) & 0x7F);
  i.many = (can_id >> 7) & 0x1;
  i.target = static_cast<uint8_t>(can_id & 0x7F);
  return i;
}

size_t value_size(DataType t) { return t == DataType::Int16 ? 2 : 4; }

void put_value(Bytes& out, DataType t, Scale s, double value) {
  if (!std::isfinite(value)) throw std::invalid_argument("value must be finite (NaN / inf are not part of this protocol)");
  switch (t) {
    case DataType::Int16:
      put_le(out, static_cast<uint16_t>(static_cast<int16_t>(round_clamp(value * s.int16, -32768, 32767))), 2);
      return;
    case DataType::Int32:
      put_le(out,
             static_cast<uint32_t>(static_cast<int32_t>(
                 round_clamp(value * s.int32, std::numeric_limits<int32_t>::min(), std::numeric_limits<int32_t>::max()))),
             4);
      return;
    case DataType::Float: {
      const float f = static_cast<float>(value);
      uint32_t bits;
      std::memcpy(&bits, &f, 4);
      put_le(out, bits, 4);
      return;
    }
  }
}

double get_value(const uint8_t* p, DataType t, Scale s) {
  switch (t) {
    case DataType::Int16: return static_cast<int16_t>(get_le(p, 2)) / s.int16;
    case DataType::Int32: return static_cast<int32_t>(get_le(p, 4)) / s.int32;
    case DataType::Float: {
      const uint32_t bits = get_le(p, 4);
      float f;
      std::memcpy(&f, &bits, 4);
      return f;
    }
  }
  return 0;
}

void put_unlimited(Bytes& out, DataType t) {
  switch (t) {
    case DataType::Int16: put_le(out, 0x7FFF, 2); return;
    case DataType::Int32: put_le(out, 0x7FFFFFFF, 4); return;
    case DataType::Float: put_value(out, t, kTqeScale, 100000.0); return;
  }
}

Command query(DataType t, Query q) { return make(t, Mode::Null, q); }
Command fw_version() { return make(DataType::Int16, Mode::Null, Query::FwVersion); }
Command hw_version() { return make(DataType::Int16, Mode::Null, Query::HwVersion); }
Command model() { return make(DataType::Int16, Mode::Null, Query::Model); }
Command stop(DataType t, Query q) { return make(t, Mode::Stop, q); }
Command brake(DataType t, Query q) { return make(t, Mode::Brake, q); }

Command voltage(DataType t, double q_volts, Query q) {
  Command c = make(t, Mode::Voltage, q);
  put_value(c.data, t, kVoltScale, 0.0);
  put_value(c.data, t, kVoltScale, q_volts);
  return c;
}

Command current(DataType t, double q_amps, Query q) {
  Command c = make(t, Mode::Current, q);
  put_value(c.data, t, kCurScale, 0.0);
  put_value(c.data, t, kCurScale, q_amps);
  return c;
}

Command torque(DataType t, double nm, Query q) {
  Command c = make(t, Mode::Torque, q);
  put_value(c.data, t, kTqeScale, nm);
  return c;
}

Command velocity(DataType t, double turns_per_s, Query q) {
  Command c = make(t, Mode::Velocity, q);
  put_value(c.data, t, kVelScale, turns_per_s);
  return c;
}

Command position(DataType t, double turns, Query q) {
  Command c = make(t, Mode::Position, q);
  put_value(c.data, t, kPosScale, turns);
  return c;
}

Command vel_acc(DataType t, double turns_per_s, double acc, Query q) {
  Command c = make(t, Mode::VelAcc, q);
  put_value(c.data, t, kVelScale, turns_per_s);
  put_value(c.data, t, kAccScale, acc);
  return c;
}

Command pos_vel_tqe(DataType t, double turns, double turns_per_s, std::optional<double> max_tqe, Query q) {
  Command c = make(t, Mode::PosVelTqe, q);
  put_value(c.data, t, kPosScale, turns);
  put_value(c.data, t, kVelScale, turns_per_s);
  if (max_tqe) {
    put_value(c.data, t, kTqeScale, *max_tqe);
  } else {
    put_unlimited(c.data, t);
  }
  return c;
}

Command pos_vel_acc(DataType t, double turns, double vel_max, double acc, Query q) {
  Command c = make(t, Mode::PosVelAcc, q);
  put_value(c.data, t, kPosScale, turns);
  put_value(c.data, t, kVelScale, vel_max);
  put_value(c.data, t, kAccScale, acc);
  return c;
}

Command mit(DataType t, double turns, double turns_per_s, double tqe, double kp, double kd, Query q) {
  Command c = make(t, Mode::Mit, q);
  put_value(c.data, t, kPosScale, turns);
  put_value(c.data, t, kVelScale, turns_per_s);
  put_value(c.data, t, kTqeScale, tqe);
  put_value(c.data, t, kPidScale, kp);
  put_value(c.data, t, kPidScale, kd);
  return c;
}

CommandValues decode_command(const Command& c) {
  CommandValues v;
  if (c.data.empty()) return v;
  v.mode = c.data[0];
  const size_t w = c.type == DataType::Int16 ? 2 : 4;
  size_t off = 2;
  auto next = [&](Scale s) -> double {
    if (off + w > c.data.size()) return NAN;
    const double x = get_value(c.data.data() + off, c.type, s);
    off += w;
    return x;
  };
  switch (static_cast<Mode>(v.mode)) {
    case Mode::Voltage: next(kVoltScale); v.q = next(kVoltScale); break;
    case Mode::Current: next(kCurScale); v.q = next(kCurScale); break;
    case Mode::Torque: v.tqe = next(kTqeScale); break;
    case Mode::Velocity: v.vel = next(kVelScale); break;
    case Mode::Position: v.pos = next(kPosScale); break;
    case Mode::VelAcc: v.vel = next(kVelScale); v.acc = next(kAccScale); break;
    case Mode::PosVelTqe:
      v.pos = next(kPosScale);
      v.vel = next(kVelScale);
      v.tqe = next(kTqeScale);
      v.vel_is_limit = v.tqe_is_limit = true;
      if (std::fabs(v.tqe) >= 300) v.tqe = NAN;  // "unlimited"
      break;
    case Mode::PosVelAcc:
      v.pos = next(kPosScale);
      v.vel = next(kVelScale);
      v.acc = next(kAccScale);
      v.vel_is_limit = true;
      break;
    case Mode::Mit:
      v.pos = next(kPosScale);
      v.vel = next(kVelScale);
      v.tqe = next(kTqeScale);
      v.kp = next(kPidScale);
      v.kd = next(kPidScale);
      break;
    default: break;
  }
  return v;
}

Command sys_reset() { return {DataType::Int16, {0x03, 0x03, 0x01}}; }
Command sys_conf_write() { return {DataType::Int16, {0x03, 0x03, 0x02}}; }
Command sys_rezero() { return {DataType::Int16, {0x03, 0x03, 0x03}}; }

Command sys_set_id(uint8_t new_id) {
  if (new_id < kMinId || new_id > kMaxId) throw std::invalid_argument("new id out of range 1..126");
  return {DataType::Int16, {0x03, 0x03, 0x04, new_id}};
}

Command sys_timed_return(Query q, uint32_t period_us) {
  Command c{DataType::Int16, {0x03, 0x00, 0x05, static_cast<uint8_t>(q)}};
  put_le(c.data, period_us, 4);
  return c;
}

bool is_motion_or_system(const Command& c) { return c.data.empty() || c.data[0] != static_cast<uint8_t>(Mode::Null); }

std::string Version::str() const {
  char b[32];
  std::snprintf(b, sizeof(b), "%u.%u.%u", major, minor, patch);
  return b;
}

bool parse_reply(uint32_t can_id, const uint8_t* d, size_t size, MotorState& out) {
  const IdInfo id = decode_id(can_id);
  out = MotorState{};
  out.id = id.sender;
  if (size == 0) return false;
  out.query = d[0];
  if (id.control || id.type_bits == 0) return false;
  out.type = static_cast<DataType>(id.type_bits);
  const DataType t = out.type;
  const size_t n = value_size(t);

  switch (d[0]) {
    case static_cast<uint8_t>(Query::FwVersion):
    case static_cast<uint8_t>(Query::HwVersion): {
      if (size < 4) return false;
      const Version v{d[3], d[2], d[1]};
      if (d[0] == static_cast<uint8_t>(Query::FwVersion)) {
        out.fw_version = v;
      } else {
        out.hw_version = v;
      }
      return true;
    }
    case static_cast<uint8_t>(Query::Model): {
      if (size < 2) return false;
      const size_t len = d[1];
      if (len == 0 || 2 + len > size) return false;
      std::string m(reinterpret_cast<const char*>(d + 2), len);
      while (!m.empty() && m.back() == '\0') m.pop_back();
      out.model = m;
      return true;
    }
    case static_cast<uint8_t>(Query::System):
      if (size < 2) return false;
      out.system_result = d[1];
      return true;
    case static_cast<uint8_t>(Query::State):
      if (size < 3 + 3 * n) return false;
      out.mode = d[1];
      out.fault = d[2];
      out.position = get_value(d + 3, t, kPosScale);
      out.velocity = get_value(d + 3 + n, t, kVelScale);
      out.torque = get_value(d + 3 + 2 * n, t, kTqeScale);
      return true;
    case static_cast<uint8_t>(Query::StateTemp):
      // Temperature width = data type width (vendor motor.c; the PDF's §4.2 tables say 1 byte).
      if (size < 3 + 4 * n) return false;
      out.mode = d[1];
      out.fault = d[2];
      out.temperature = get_value(d + 3, t, kTempScale);
      out.position = get_value(d + 3 + n, t, kPosScale);
      out.velocity = get_value(d + 3 + 2 * n, t, kVelScale);
      out.torque = get_value(d + 3 + 3 * n, t, kTqeScale);
      return true;
    case static_cast<uint8_t>(Query::StateNoMode):
      if (size < 2 + 3 * n) return false;
      out.fault = d[1];
      out.position = get_value(d + 2, t, kPosScale);
      out.velocity = get_value(d + 2 + n, t, kVelScale);
      out.torque = get_value(d + 2 + 2 * n, t, kTqeScale);
      return true;
    case static_cast<uint8_t>(Query::Power):
      // PDF §1.4.1 only (not in the vendor SDK): unverified on hardware.
      if (size < 2 + 3 * n) return false;
      out.fault = d[1];
      out.bus_voltage = get_value(d + 2, t, kVoltScale);
      out.mos_temp = get_value(d + 2 + n, t, kTempScale);
      out.motor_temp = get_value(d + 2 + 2 * n, t, kTempScale);
      return true;
    default:
      return false;
  }
}

size_t round_up_dlc(size_t size) {
  if (size <= 8) return size;
  for (size_t s : {12, 16, 20, 24, 32, 48, 64}) {
    if (size <= s) return s;
  }
  throw std::invalid_argument("CAN-FD frame longer than 64 bytes");
}

std::string to_hex(const uint8_t* data, size_t size) {
  static const char* digits = "0123456789ABCDEF";
  std::string s;
  s.reserve(size * 2);
  for (size_t i = 0; i < size; i++) {
    s += digits[data[i] >> 4];
    s += digits[data[i] & 0xF];
  }
  return s;
}

Bytes from_hex(const std::string& hex) {
  auto nib = [](char c) -> int {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
  };
  std::string h;
  for (char c : hex) {
    if (c != ' ') h += c;
  }
  if (h.size() % 2) throw std::invalid_argument("odd hex length: " + hex);
  Bytes out;
  for (size_t i = 0; i < h.size(); i += 2) {
    const int a = nib(h[i]), b = nib(h[i + 1]);
    if (a < 0 || b < 0) throw std::invalid_argument("bad hex: " + hex);
    out.push_back(static_cast<uint8_t>((a << 4) | b));
  }
  return out;
}

}  // namespace hts2
