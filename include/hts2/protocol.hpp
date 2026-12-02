// HighTorque S2 motor CAN-FD protocol (4530 / 5036, firmware 0.6.x).
//
// Sources, in order of trust:
//   1. frames captured on our motors (tests/protocol_test.cpp, "hardware" section)
//   2. vendor SDK 4.1.0, github.com/HighTorque-Robotics/motor_fdcan_h730 @ 9041aca (2026-11-07)
//   3. 《高擎S2电机 FDCAN 通信协议解析手册》 v1.0 (Feishu PDF; partly AI-generated, has errors)
// Where 2 and 3 disagree, see docs/protocol_notes.md.
//
// Pure functions only (no I/O): build frame payloads, decode replies.
//
// CAN ID (29-bit extended):
//   [17:16] data type (1 int16, 2 int32, 3 float; 0 = "int16 no header", undocumented: NEVER used)
//   [15]    1 = host -> motor control frame, 0 = motor -> host reply
//   [14:8]  sender ID (motor ID in replies, 0 = host in commands)
//   [7]     1 = one-to-many frame (then [6:0] is a mode block, not a motor ID)
//   [6:0]   destination motor ID (1..126; 127 = broadcast)
//   send:  (type << 16) | 0x8000 | id          e.g. float, motor 1 -> 0x38001
//   reply: (type << 16) | (id << 8)            e.g. float, motor 1 -> 0x30100
//
// Payload: byte 0 = mode code, byte 1 = query code (selects the reply), then little-endian
// parameters whose width (2 / 4 / 4 bytes) and scale depend on the data type.
// Reply: byte 0 = the query code, then the requested fields (same data type as the request).
#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace hts2 {

using Bytes = std::vector<uint8_t>;

enum class DataType : uint8_t { Int16 = 1, Int32 = 2, Float = 3 };

enum class Mode : uint8_t {
  Null = 0x00,       // no mode change: query only
  Stop = 0x01,       // phases open, coast
  System = 0x03,     // reset / save / rezero / set ID / timed return
  Brake = 0x18,      // phases shorted, damping brake
  Voltage = 0x19,    // dq voltage (d = 0)
  Current = 0x1A,    // dq current (d = 0)
  Torque = 0x1B,
  Velocity = 0x1C,   // accelerate at the firmware max acceleration
  Position = 0x1D,   // move at the firmware max velocity / acceleration
  VelAcc = 0x1E,     // velocity with given acceleration
  PosVelTqe = 0x1F,  // position, velocity, max torque
  PosVelAcc = 0x20,  // trapezoid: position, max velocity, acceleration
  Mit = 0x21,        // torque = (pos_d - pos) * kp + (vel_d - vel) * kd + tqe
};

enum class Query : uint8_t {
  System = 0x03,       // reply to system commands: 03 <result>, 0 = ok
  FwVersion = 0x04,    // 04 patch minor major
  HwVersion = 0x05,    // 05 patch minor major
  Model = 0x07,        // 07 len <ascii>
  State = 0x0B,        // mode fault pos vel tqe
  StateTemp = 0x0C,    // mode fault temp pos vel tqe
  StateNoMode = 0x0E,  // fault pos vel tqe
  Power = 0x0F,        // fault bus-voltage mos-temp motor-temp   (PDF only, not in the vendor SDK)
};

constexpr uint32_t kSendFlag = 0x8000;
constexpr uint8_t kMinId = 1;
constexpr uint8_t kMaxId = 126;
constexpr uint8_t kBroadcastId = 127;

const char* mode_name(uint8_t mode);
const char* type_name(DataType t);

// ---- CAN ID -----------------------------------------------------------------------------------
uint32_t send_id(DataType type, uint8_t motor_id);

struct IdInfo {
  uint8_t type_bits = 0;   // 0..3 (0 = undocumented "no header" type)
  bool control = false;    // bit 15: host -> motor
  uint8_t sender = 0;      // bits 14:8
  bool many = false;       // bit 7
  uint8_t target = 0;      // bits 6:0
};
IdInfo decode_id(uint32_t can_id);

// ---- scaling (physical value -> raw integer), vendor convert.c --------------------------------
// raw = value * scale (int16 / int32), float is sent as is.
struct Scale {
  double int16;
  double int32;
};
constexpr Scale kPosScale{1e4, 1e5};    // turns
constexpr Scale kVelScale{4000, 1e5};   // turns / s
constexpr Scale kTqeScale{100, 1000};   // Nm
constexpr Scale kAccScale{1000, 1e5};   // turns / s^2
constexpr Scale kVoltScale{10, 1000};   // V
constexpr Scale kCurScale{10, 1000};    // A
constexpr Scale kPidScale{10, 1000};    // MIT kp / kd (unit: firmware, see protocol_notes.md)
constexpr Scale kTempScale{10, 1000};   // deg C

size_t value_size(DataType t);  // 2 / 4 / 4
// Append one value: rounded to the nearest integer and clamped to the type's range (the vendor
// truncates instead, and its negative clamp is broken: see protocol_notes.md).  NaN is refused.
void put_value(Bytes& out, DataType t, Scale s, double value);
double get_value(const uint8_t* p, DataType t, Scale s);
// "No limit" value for an optional max torque (vendor: 100000.0f / 0x7FFFFFFF / 0x7FFF).
void put_unlimited(Bytes& out, DataType t);

// ---- payloads ---------------------------------------------------------------------------------
// A command = data type (CAN ID bits 17:16) + payload.  Build the CAN frame with send_id().
struct Command {
  DataType type = DataType::Float;
  Bytes data;
};

Command query(DataType t, Query q);                 // 00 <q>
Command fw_version();                                // int16 00 04
Command hw_version();                                // int16 00 05
Command model();                                     // int16 00 07
Command stop(DataType t, Query q = Query::State);    // 01 <q>
Command brake(DataType t, Query q = Query::State);   // 18 <q>
Command voltage(DataType t, double q_volts, Query q = Query::State);   // d = 0
Command current(DataType t, double q_amps, Query q = Query::State);    // d = 0
Command torque(DataType t, double nm, Query q = Query::State);
Command velocity(DataType t, double turns_per_s, Query q = Query::State);
Command position(DataType t, double turns, Query q = Query::State);
Command vel_acc(DataType t, double turns_per_s, double acc, Query q = Query::State);
// max_tqe empty = no limit.
Command pos_vel_tqe(DataType t, double turns, double turns_per_s, std::optional<double> max_tqe,
                    Query q = Query::State);
Command pos_vel_acc(DataType t, double turns, double vel_max, double acc, Query q = Query::State);
Command mit(DataType t, double turns, double turns_per_s, double tqe, double kp, double kd,
            Query q = Query::State);

// What a control frame asks for (for logs and plots).  Fields the mode does not carry are NaN.
// vel_is_limit: 0x1F / 0x20 carry a speed LIMIT, not a velocity setpoint.  tqe_is_limit: 0x1F max torque
// ("unlimited" decodes to NaN).  For MIT, tqe is the feedforward term only.
struct CommandValues {
  uint8_t mode = 0;
  double pos = NAN, vel = NAN, tqe = NAN, acc = NAN, kp = NAN, kd = NAN, q = NAN;  // q: current (A) / voltage (V)
  bool vel_is_limit = false, tqe_is_limit = false;
};
CommandValues decode_command(const Command& c);

// System commands: always int16, reply 03 <result> (except reset, which does not answer).
Command sys_reset();                                 // 03 03 01
Command sys_conf_write();                            // 03 03 02  (saves settings to motor flash)
Command sys_rezero();                                // 03 03 03  (motor-side zero)
Command sys_set_id(uint8_t new_id);                  // 03 03 04 <new id>
Command sys_timed_return(Query q, uint32_t period_us);  // 03 00 05 <q> <us, 4 B LE>; 0 / < 100 us = off

// True if the command can change what the motor does (anything but mode 0x00 queries).
bool is_motion_or_system(const Command& c);

// ---- replies ----------------------------------------------------------------------------------
struct Version {
  uint8_t major = 0, minor = 0, patch = 0;
  std::string str() const;
};

struct MotorState {
  uint8_t id = 0;               // sender
  uint8_t query = 0;            // byte 0 of the reply
  DataType type = DataType::Float;
  std::optional<uint8_t> mode;  // raw mode code (see Mode)
  std::optional<uint8_t> fault;
  std::optional<double> position;  // turns
  std::optional<double> velocity;  // turns / s
  std::optional<double> torque;    // Nm
  std::optional<double> temperature;  // deg C (0x0C)
  std::optional<double> bus_voltage;  // V (0x0F)
  std::optional<double> mos_temp;     // deg C (0x0F)
  std::optional<double> motor_temp;   // deg C (0x0F)
  std::optional<Version> fw_version;
  std::optional<Version> hw_version;
  std::optional<std::string> model;
  std::optional<uint8_t> system_result;  // 0 = ok
};

// Decode a reply frame.  Returns false (out.query set if possible) for control frames, frames of
// the undocumented type 0, unknown query codes, or frames too short for their fields.
bool parse_reply(uint32_t can_id, const uint8_t* data, size_t size, MotorState& out);
inline bool parse_reply(uint32_t can_id, const Bytes& data, MotorState& out) {
  return parse_reply(can_id, data.data(), data.size(), out);
}

// ---- misc -------------------------------------------------------------------------------------
size_t round_up_dlc(size_t size);  // valid CAN-FD lengths: 0-8, 12, 16, 20, 24, 32, 48, 64
std::string to_hex(const uint8_t* data, size_t size);
inline std::string to_hex(const Bytes& v) { return to_hex(v.data(), v.size()); }
Bytes from_hex(const std::string& hex);  // throws on bad input

}  // namespace hts2
