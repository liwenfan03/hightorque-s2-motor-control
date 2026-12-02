// Offline tests (no hardware).
//   1. frames captured on OUR motors 2026-11-30 (4530_02 = ID 1, 5036_02 = ID 2, fw 0.6.0)
//   2. examples of 《高擎S2电机 FDCAN 通信协议解析手册》 v1.0 (section numbers below)
//   3. byte arrays of the vendor SDK (motor_fdcan_h730 @ 9041aca, src/hightorque_fdcan/hightorque_fdcan.c)
//   4. the adapter text protocol against a fake adapter on a pseudo terminal
#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <thread>

#include "hts2/adapter.hpp"
#include "hts2/config.hpp"
#include "hts2/control.hpp"
#include "hts2/live.hpp"
#include "hts2/plot.hpp"
#include "hts2/motor.hpp"
#include "hts2/pairing.hpp"
#include "hts2/protocol.hpp"
#include "hts2/zero.hpp"

using namespace hts2;

static int g_failed = 0;
static int g_passed = 0;

static void check(const char* name, bool ok) {
  if (ok) {
    g_passed++;
  } else {
    g_failed++;
    std::printf("FAIL %s\n", name);
  }
}

static void check_bytes(const char* name, const Bytes& got, const std::string& want_hex) {
  const Bytes want = from_hex(want_hex);
  if (got == want) {
    g_passed++;
    return;
  }
  g_failed++;
  std::printf("FAIL %s\n  got  %s\n  want %s\n", name, to_hex(got).c_str(), to_hex(want).c_str());
}

static void check_near(const char* name, std::optional<double> got, double want, double tol = 1e-5) {
  if (got && std::fabs(*got - want) <= tol) {
    g_passed++;
    return;
  }
  g_failed++;
  if (got) {
    std::printf("FAIL %s: got %.9g want %.9g\n", name, *got, want);
  } else {
    std::printf("FAIL %s: missing, want %.9g\n", name, want);
  }
}

static void check_id(const char* name, uint32_t got, uint32_t want) {
  if (got == want) {
    g_passed++;
    return;
  }
  g_failed++;
  std::printf("FAIL %s: got 0x%x want 0x%x\n", name, got, want);
}

static MotorState parse(uint32_t id, const std::string& hex, bool* ok = nullptr) {
  MotorState s;
  const bool r = parse_reply(id, from_hex(hex), s);
  if (ok) *ok = r;
  return s;
}

// ---------------------------------------------------------------------------------------------
static void test_hardware_frames() {
  // Requests that were sent with tools ht4_probe.py and got the replies below (motors did not move).
  check_id("hw: version request id", send_id(fw_version().type, 1), 0x18001);
  check_bytes("hw: version request", fw_version().data, "0004");
  check_bytes("hw: model request", model().data, "0007");
  check_bytes("hw: hw request", hw_version().data, "0005");
  check_id("hw: state request id", send_id(DataType::Float, 2), 0x38002);
  check_bytes("hw: state request", query(DataType::Float, Query::State).data, "000B");
  check_bytes("hw: temp request", query(DataType::Float, Query::StateTemp).data, "000C");

  bool ok = false;
  MotorState s = parse(0x10100, "04000600", &ok);
  check("hw: fw version parsed", ok && s.id == 1 && s.fw_version && s.fw_version->str() == "0.6.0");
  s = parse(0x10100, "05000001", &ok);
  check("hw: hw version parsed", ok && s.hw_version && s.hw_version->str() == "1.0.0");
  s = parse(0x10100, "0707343533305F3032000000", &ok);
  check("hw: model 4530_02", ok && s.id == 1 && s.model && *s.model == "4530_02");
  s = parse(0x10200, "0707353033365F3032000000", &ok);
  check("hw: model 5036_02", ok && s.id == 2 && s.model && *s.model == "5036_02");

  s = parse(0x30100, "0B01009B9CE33EEEF58438B23D2ABE00", &ok);
  check("hw: state ID1 parsed", ok && s.id == 1 && s.type == DataType::Float && s.mode == 0x01 && s.fault == 0);
  check_near("hw: state ID1 pos", s.position, 0.44455, 1e-5);
  check_near("hw: state ID1 vel", s.velocity, 0.00006, 1e-5);
  check_near("hw: state ID1 tqe", s.torque, -0.16625, 1e-5);
  s = parse(0x30200, "0B01005BB022BE72200AB908E4113E00", &ok);
  check("hw: state ID2 parsed", ok && s.id == 2 && s.mode == 0x01);
  check_near("hw: state ID2 pos", s.position, -0.15888, 1e-5);
  check_near("hw: state ID2 tqe", s.torque, 0.14247, 1e-5);

  s = parse(0x30100, "0C0100F621DD41A49CE33E60BCF738177E32BE00", &ok);
  check("hw: temp ID1 parsed", ok && s.mode == 0x01 && s.fault == 0);
  check_near("hw: temp ID1 temperature", s.temperature, 27.64158, 1e-4);
  check_near("hw: temp ID1 pos", s.position, 0.44455, 1e-5);
  s = parse(0x30200, "0C01009A8AC54115B022BE846176B9F68E123E00", &ok);
  check_near("hw: temp ID2 temperature", s.temperature, 24.69268, 1e-4);
  check_near("hw: temp ID2 pos", s.position, -0.15887, 1e-5);

  // s2_tool query-all, 2026-11-30, ID 1 (4530_02) at rest: every query code x data type.
  s = parse(0x20100, "0B0100B2AD0000FEFFFFFF3DFFFFFF00", &ok);
  check("hw: int32 0x0B parsed", ok && s.type == DataType::Int32 && s.mode == 0x01);
  check_near("hw: int32 0x0B pos", s.position, 0.44466);
  check_near("hw: int32 0x0B vel", s.velocity, -0.00002);
  check_near("hw: int32 0x0B tqe", s.torque, -0.195);
  s = parse(0x10100, "0B01005E11FEFFEEFF000000", &ok);
  check("hw: int16 0x0B parsed", ok && s.type == DataType::Int16);
  check_near("hw: int16 0x0B pos", s.position, 0.4446);
  check_near("hw: int16 0x0B vel", s.velocity, -0.0005);
  check_near("hw: int16 0x0B tqe", s.torque, -0.18);
  // 0x0C int32: temperature is 4 bytes (vendor code), not 2 (PDF §1.4.1) or 1 (PDF §4.2)
  s = parse(0x20100, "0C0100B1720000B2AD0000E2FFFFFF40FFFFFF00", &ok);
  check("hw: int32 0x0C parsed", ok);
  check_near("hw: int32 0x0C temp (4 B)", s.temperature, 29.361);
  check_near("hw: int32 0x0C pos", s.position, 0.44466);
  check_near("hw: int32 0x0C tqe", s.torque, -0.192);
  // 0x0C int16: temperature is 2 bytes
  s = parse(0x10100, "0C010025015E110000ECFF00", &ok);
  check("hw: int16 0x0C parsed", ok);
  check_near("hw: int16 0x0C temp (2 B)", s.temperature, 29.3);
  check_near("hw: int16 0x0C pos", s.position, 0.4446);
  check_near("hw: int16 0x0C tqe", s.torque, -0.2);
  // 0x0E, all three types
  s = parse(0x30100, "0E001AABE33E2A5749B7E2DF2EBE0000", &ok);
  check("hw: float 0x0E parsed", ok && !s.mode && s.fault == 0);
  check_near("hw: float 0x0E pos", s.position, 0.44466);
  s = parse(0x20100, "0E00B2AD0000270000004AFFFFFF0000", &ok);
  check_near("hw: int32 0x0E vel", s.velocity, 0.00039);
  check_near("hw: int32 0x0E tqe", s.torque, -0.182);
  s = parse(0x10100, "0E005E110100EDFF", &ok);
  check_near("hw: int16 0x0E vel", s.velocity, 0.00025);
  check_near("hw: int16 0x0E tqe", s.torque, -0.19);
  // ID 2 (5036_02), negative position in int32 / int16
  s = parse(0x20200, "0B0100ECC1FFFFF9FFFFFF7700000000", &ok);
  check_near("hw: ID2 int32 pos", s.position, -0.15892);
  check_near("hw: ID2 int32 tqe", s.torque, 0.119);
  s = parse(0x10200, "0C01000501CBF900000B0000", &ok);
  check_near("hw: ID2 int16 temp", s.temperature, 26.1);
  check_near("hw: ID2 int16 pos", s.position, -0.1589);
  // stop (01 0B) on a motor at rest: reply = 0x0B state, mode stop
  s = parse(0x30100, "0B01001CABE33E3C88A1B8B24A3EBE00", &ok);
  check("hw: stop reply", ok && s.mode == 0x01 && s.fault == 0);

  // The OLD-protocol query that made the motors spin, decoded with the new protocol:
  // ID 0x8001 = type 0 (undocumented), 1C = velocity mode, 04 = reply fw version,
  // 00 17 = int16 0x1700 = 5888 -> 5888 / 4000 = 1.47 turns/s.
  const IdInfo old = decode_id(0x8001);
  check("hw: old query id is type 0", old.type_bits == 0 && old.control && old.target == 1);
  check("hw: old query = velocity mode", from_hex("1C0400170D")[0] == static_cast<uint8_t>(Mode::Velocity));
  check_near("hw: old query velocity", 0x1700 / kVelScale.int16, 1.472, 1e-3);
  // Reply of type 0 (0x100) is refused by the parser.
  parse(0x100, "04000600", &ok);
  check("hw: type-0 reply refused", !ok);
}

// ---------------------------------------------------------------------------------------------
static void test_pdf_examples() {
  // §1.1 table: send / reply IDs
  check_id("pdf 1.1 int16 send", send_id(DataType::Int16, 1), 0x18001);
  check_id("pdf 1.1 int32 send", send_id(DataType::Int32, 9), 0x28009);
  check_id("pdf 1.1 float send", send_id(DataType::Float, 7), 0x38007);
  check("pdf 1.1 int32 reply 0x20900", decode_id(0x20900).sender == 9 && decode_id(0x20900).type_bits == 2 &&
                                            !decode_id(0x20900).control);
  check("pdf 1.1 float reply 0x30700", decode_id(0x30700).sender == 7 && decode_id(0x30700).type_bits == 3);
  // MIT row (CAN_MIT bit 18, for CAN 2.0; we do not use it): 0x58012 -> reply 0x11200
  check("pdf 1.1 CAN_MIT id", decode_id(0x58012).target == 0x12 && decode_id(0x58012).type_bits == 1 &&
                                  ((0x58012 >> 18) & 1) == 1);

  // §1.2.1 velocity int16 0.1 turns/s: 0x18001  1C 0B 90 01
  check_bytes("pdf 1.2.1 velocity int16", velocity(DataType::Int16, 0.1).data, "1C0B9001");
  // §1.2.2 POS_VEL_TQE int32: 0.5 turns, 0.5 turns/s, 1.0 Nm
  check_bytes("pdf 1.2.2 pos_vel_tqe int32", pos_vel_tqe(DataType::Int32, 0.5, 0.5, 1.0).data,
              "1F0B50C3000050C30000E8030000");
  // §1.2.3 MIT int16: pos 0, vel 0, tqe 0, Kp 10, Kd 1   (Kp raw 100 = 64 00, Kd raw 10)
  check_bytes("pdf 1.2.3 mit int16", mit(DataType::Int16, 0, 0, 0, 10, 1).data, "210B0000000000006400" "0A00");
  // §1.2.3 MIT int32: Kp 30 -> 30 75 00 00, Kd 3 -> B8 0B 00 00
  check_bytes("pdf 1.2.3 mit int32", mit(DataType::Int32, 0, 0, 0, 30, 3).data,
              "210B" "00000000" "00000000" "00000000" "30750000" "B80B0000");

  // §1.4.2 reply 0x0B int16: 0B 1C 00 C8 00 90 01 03 00
  bool ok = false;
  MotorState s = parse(0x10100, "0B1C00C80090010300", &ok);
  check("pdf 1.4.2 parsed", ok && s.id == 1 && s.mode == 0x1C && s.fault == 0);
  check_near("pdf 1.4.2 pos", s.position, 0.02);
  check_near("pdf 1.4.2 vel", s.velocity, 0.1);
  check_near("pdf 1.4.2 tqe", s.torque, 0.03);
  // §1.4.3 reply 0x0C int16: 0C 1C 00 FA 00 C8 00 90 01 03 00 (temperature 2 bytes, 25.0 C)
  s = parse(0x10100, "0C1C00FA00C80090010300", &ok);
  check("pdf 1.4.3 parsed", ok && s.mode == 0x1C);
  check_near("pdf 1.4.3 temp", s.temperature, 25.0);
  check_near("pdf 1.4.3 pos", s.position, 0.02);
  check_near("pdf 1.4.3 tqe", s.torque, 0.03);

  // §2: stop / brake carry a query code
  check_bytes("pdf 2.1 stop int16", stop(DataType::Int16).data, "010B");
  check_bytes("pdf 2.2 brake float", brake(DataType::Float).data, "180B");

  // §3 system commands
  check_bytes("pdf 3.1 reset", sys_reset().data, "030301");
  check_bytes("pdf 3.2 save", sys_conf_write().data, "030302");
  check_bytes("pdf 3.3 rezero", sys_rezero().data, "030303");
  check_bytes("pdf 3.4 set id 2", sys_set_id(2).data, "03030402");
  check_bytes("pdf 3.5 timed return 1000 us", sys_timed_return(Query::State, 1000).data, "0300050BE8030000");
  check("pdf 3 system commands are int16", sys_reset().type == DataType::Int16 && sys_set_id(3).type == DataType::Int16);
  s = parse(0x10100, "0300", &ok);
  check("pdf 3 ack parsed", ok && s.system_result && *s.system_result == 0);

  // §5.1.1 version 04 08 01 00 -> 0.1.8 ; §5.1.3 model 07 07 35 30 33 36 5F 30 32 -> 5036_02
  s = parse(0x10200, "04080100", &ok);
  check("pdf 5.1.1 version 0.1.8", ok && s.fw_version && s.fw_version->str() == "0.1.8");
  s = parse(0x10200, "0707353033365F3032", &ok);
  check("pdf 5.1.3 model", ok && s.model && *s.model == "5036_02");

  // §4.3 0x0E int16: 0E fault pos vel tqe
  s = parse(0x10100, "0E00C80090010300", &ok);
  check("pdf 4.3 0x0E parsed", ok && !s.mode && s.fault == 0);
  check_near("pdf 4.3 0x0E pos", s.position, 0.02);
  // §1.4.1 0x0F int16 (PDF only): 0F fault busV mosT motorT ; 24.0 V = 240, 30.5 C = 305, 28.0 C = 280
  s = parse(0x10100, "0F00F00031011801", &ok);
  check("pdf 1.4.1 0x0F parsed", ok && s.fault == 0);
  check_near("pdf 1.4.1 0x0F bus V", s.bus_voltage, 24.0);
  check_near("pdf 1.4.1 0x0F mos T", s.mos_temp, 30.5);
  check_near("pdf 1.4.1 0x0F motor T", s.motor_temp, 28.0);
}

// ---------------------------------------------------------------------------------------------
static Bytes f32(float v) {
  Bytes b(4);
  std::memcpy(b.data(), &v, 4);
  return b;
}
static std::string hexf(float v) { return to_hex(f32(v)); }

static void test_vendor_arrays() {
  // hightorque_stop_float / brake_float / request_state_float
  check_bytes("vendor stop float", stop(DataType::Float).data, "010B");
  check_bytes("vendor brake int32", brake(DataType::Int32).data, "180B");
  check_bytes("vendor request_state", query(DataType::Int32, Query::State).data, "000B");
  // hightorque_dq_volt_float(d = 0, q = 0.3): 19 0B <0.0f> <0.3f>
  check_bytes("vendor volt float", voltage(DataType::Float, 0.3).data, "190B" + hexf(0.0f) + hexf(0.3f));
  // motor_dq_current int16 0.5 A -> raw 5: 1A 0B 00 00 05 00
  check_bytes("vendor current int16", current(DataType::Int16, 0.5).data, "1A0B00000500");
  // torque float 0.25 Nm
  check_bytes("vendor torque float", torque(DataType::Float, 0.25).data, "1B0B" + hexf(0.25f));
  // torque int32 -1.5 Nm -> -1500
  check_bytes("vendor torque int32 negative", torque(DataType::Int32, -1.5).data, "1B0B24FAFFFF");
  // velocity float 0.1 (vendor test_motor case 3)
  check_bytes("vendor velocity float", velocity(DataType::Float, 0.1).data, "1C0B" + hexf(0.1f));
  // position int16 0.5 turn -> 5000
  check_bytes("vendor position int16", position(DataType::Int16, 0.5).data, "1D0B8813");
  // vel_acc int16: 0.1 turns/s (400), 1.0 turns/s^2 (1000)
  check_bytes("vendor vel_acc int16", vel_acc(DataType::Int16, 0.1, 1.0).data, "1E0B9001E803");
  // pos_vel_tqe without max torque = vendor motor_pos_vel: 100000.0f / 0x7FFFFFFF / 0x7FFF
  check_bytes("vendor pos_vel float unlimited", pos_vel_tqe(DataType::Float, 0, 0, std::nullopt).data,
              "1F0B" + hexf(0.0f) + hexf(0.0f) + hexf(100000.0f));
  check_bytes("vendor pos_vel int32 unlimited", pos_vel_tqe(DataType::Int32, 0, 0, std::nullopt).data,
              "1F0B0000000000000000FFFFFF7F");
  check_bytes("vendor pos_vel int16 unlimited", pos_vel_tqe(DataType::Int16, 0, 0, std::nullopt).data, "1F0B00000000FF7F");
  // pos_vel_acc int32: 1 turn, 0.5 turns/s, 2 turns/s^2
  check_bytes("vendor pos_vel_acc int32", pos_vel_acc(DataType::Int32, 1.0, 0.5, 2.0).data,
              "200BA086010050C30000400D0300");
  // MIT float lengths: 2 + 5 * 4 = 22 bytes
  check("vendor mit float length", mit(DataType::Float, 0, 0, 0, 1, 0.1).data.size() == 22);

  // Safety helpers
  check("query is not motion", !is_motion_or_system(query(DataType::Float, Query::State)));
  check("version is not motion", !is_motion_or_system(fw_version()));
  check("stop counts as motion/system", is_motion_or_system(stop(DataType::Float)));
  check("velocity is motion", is_motion_or_system(velocity(DataType::Float, 0.0)));
  check("reset is system", is_motion_or_system(sys_reset()));

  // Rounding and clamping (vendor truncates and its negative clamp is broken; we round + clamp)
  check_bytes("round 0.00016 turns int16 -> 2", position(DataType::Int16, 0.00016).data, "1D0B0200");
  check_bytes("round 0.00014 turns int16 -> 1", position(DataType::Int16, 0.00014).data, "1D0B0100");
  check_bytes("clamp +10 turns int16", position(DataType::Int16, 10.0).data, "1D0BFF7F");
  check_bytes("clamp -10 turns int16", position(DataType::Int16, -10.0).data, "1D0B0080");
  bool threw = false;
  try {
    velocity(DataType::Float, std::nan(""));
  } catch (const std::invalid_argument&) {
    threw = true;
  }
  check("NaN refused", threw);
  threw = false;
  try {
    sys_set_id(127);
  } catch (const std::invalid_argument&) {
    threw = true;
  }
  check("set id 127 (broadcast) refused", threw);

  // Replies: control frames and truncated frames are refused
  bool ok = true;
  parse(0x38001, "0B0100", &ok);
  check("control frame refused", !ok);
  parse(0x30100, "0B0100AABB", &ok);
  check("short state refused", !ok);
  parse(0x30100, "99", &ok);
  check("unknown query refused", !ok);
  // int32 0x0C: temperature 4 bytes in the vendor code (PDF says 2: unverified)
  Bytes r = from_hex("0C0100");
  for (int32_t v : {25000, 50000, 10000, -3000}) {
    for (int i = 0; i < 4; i++) r.push_back(static_cast<uint8_t>(static_cast<uint32_t>(v) >> (8 * i)));
  }
  MotorState s;
  ok = parse_reply(0x20100, r, s);
  check("int32 0x0C parsed", ok);
  check_near("int32 0x0C temp", s.temperature, 25.0);
  check_near("int32 0x0C pos", s.position, 0.5);
  check_near("int32 0x0C vel", s.velocity, 0.1);
  check_near("int32 0x0C tqe", s.torque, -3.0);

  check("dlc 9 -> 12", round_up_dlc(9) == 12);
  check("dlc 22 -> 24", round_up_dlc(22) == 24);
  check("dlc 15 -> 16", round_up_dlc(15) == 16);
}

// ---------------------------------------------------------------------------------------------
static void test_adapter_format() {
  Adapter a{Adapter::Offline{}};
  CanFrame f;
  f.id = send_id(DataType::Int16, 1);
  f.data = fw_version().data;
  check("format: version line", a.format_send(f) == "can send 18001 0004 bF\n");
  f.id = send_id(DataType::Float, 2);
  f.data = query(DataType::Float, Query::State).data;
  check("format: state line", a.format_send(f) == "can send 38002 000B bF\n");
  // BRS only when enabled on the adapter object
  a.set_brs(true);
  check("format: brs on", a.format_send(f) == "can send 38002 000B BF\n");
  // 22-byte MIT frame padded to 24 with 0x00
  f.data = mit(DataType::Float, 0, 0, 0, 0, 0).data;
  const std::string line = a.format_send(f);
  check("format: mit padded to 24 bytes", line.find(" 210B" + std::string(40, '0') + "0000 ") != std::string::npos);
  bool threw = false;
  try {
    a.command("can send 18001 1C0B9001");
  } catch (const std::invalid_argument&) {
    threw = true;
  }
  check("command() refuses can send", threw);

  BitTiming t{1, 17, 67, 17};
  check("timing 1M sample point 0.80", std::fabs(t.sample_point() - 0.80) < 1e-9);
  check("timing 1M bitrate", std::fabs(t.bitrate(85e6) - 1e6) < 1e-3);
  BitTiming d{1, 4, 12, 4};
  check("timing 5M sample point 13/17", std::fabs(d.sample_point() - 13.0 / 17) < 1e-9);
  check("timing 5M bitrate", std::fabs(d.bitrate(85e6) - 5e6) < 1e-3);
  check("timing auto", BitTiming{}.automatic() && BitTiming{}.sample_point() < 0);
  // bus_test sweep grid at 85 MHz: nominal 85 tq, data 17 tq
  const BitTiming n80 = BitTiming::make(1, 85, 67, 17);
  check("make 1M 80%", n80.seg2 == 17 && n80.sjw == 17 && n80.quanta() == 85);
  const BitTiming n82 = BitTiming::make(1, 85, 69, 17);
  check("make 1M 82.4% sjw clipped to seg2", n82.seg2 == 15 && n82.sjw == 15);
  const BitTiming d76 = BitTiming::make(1, 17, 12, 4);
  check("make 5M 76.5%", d76.seg2 == 4 && d76.sjw == 4 && std::fabs(d76.sample_point() - 13.0 / 17) < 1e-9);
  const BitTiming d82 = BitTiming::make(1, 17, 13, 4);
  check("make 5M 82.4% sjw 3", d82.seg2 == 3 && d82.sjw == 3);
  CanStatus cs = parse_can_status("lec=7 dlec=7 err=0 warn=0 busoff=0 pexc=0 tdc=0");
  check("can status clean", cs.valid() && cs.clean() && cs.tdc == 0);
  cs = parse_can_status("lec=7 dlec=4 err=1 warn=1 busoff=1 pexc=0 tdc=0");
  check("can status bus-off", cs.busoff == 1 && cs.dlec == 4 && !cs.clean());
  check("can status garbage", !parse_can_status("OK").valid());
}

// Fake adapter on a pseudo terminal: answers "can send" with OK + a reply line in the format our
// adapter really prints ("rcv 30100 <hex> E b F r f-1"), "conf get" with a value.
static void test_adapter_pty() {
  const int master = posix_openpt(O_RDWR | O_NOCTTY);
  if (master < 0 || grantpt(master) != 0 || unlockpt(master) != 0) {
    std::printf("SKIP pty test (no pseudo terminal)\n");
    return;
  }
  const std::string slave = ptsname(master);
  std::string got_lines;
  std::thread fake([&] {
    std::string buf;
    char c;
    int lines = 0;
    while (lines < 3 && ::read(master, &c, 1) == 1) {
      if (c != '\n') {
        buf += c;
        continue;
      }
      got_lines += buf + "|";
      std::string reply;
      if (buf.rfind("can send 38001 000B", 0) == 0) {
        reply = "OK\r\nrcv 30100 0B01009B9CE33EEEF58438B23D2ABE00 E b F r f-1\r\n";
      } else if (buf == "conf get clock.can_hz") {
        reply = "85000000\r\nOK\r\n";
      } else if (buf.rfind("can send 18002", 0) == 0) {
        reply = "OK\r\nrcv 10200 0707353033365F3032000000 E b F r f-1\r\n";
      } else {
        reply = "ERR unknown\r\n";
      }
      // A real motor needs >= ~500 us; replies faster than Adapter::kMinReplyUs count as late.
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
      if (::write(master, reply.data(), reply.size()) < 0) break;
      buf.clear();
      lines++;
    }
  });
  try {
    Adapter a(slave);
    CanFrame f;
    f.id = send_id(DataType::Float, 1);
    f.data = query(DataType::Float, Query::State).data;
    auto replies = a.transact({f}, 1, {1}, std::chrono::milliseconds(500));
    check("pty: one reply", replies.size() == 1);
    MotorState s;
    check("pty: reply parsed", !replies.empty() && parse_reply(replies[0].id, replies[0].data, s) && s.id == 1 &&
                                   s.mode == 0x01);
    check("pty: fd flag", !replies.empty() && replies[0].fd && !replies[0].brs);
    check("pty: counters", a.requests_sent(1) == 1 && a.replies_received(1) == 1);
    check("pty: clock", std::fabs(a.can_clock_hz() - 85e6) < 1);
    f.id = send_id(DataType::Int16, 2);
    f.data = model().data;
    replies = a.transact({f}, 1, {2}, std::chrono::milliseconds(500));
    check("pty: model reply", replies.size() == 1 && parse_reply(replies[0].id, replies[0].data, s) && s.model &&
                                  *s.model == "5036_02");
  } catch (const std::exception& e) {
    std::printf("FAIL pty: %s\n", e.what());
    g_failed++;
  }
  fake.join();
  ::close(master);
  check("pty: lines seen by the fake adapter",
        got_lines == "can send 38001 000B bF|conf get clock.can_hz|can send 18002 0007 bF|");
}

// Identity guard: a Motor sends nothing but queries until verify_identity() matched the model.
static void test_identity_guard() {
  {
    Adapter off{Adapter::Offline{}};
    Motor m(off, 1);
    m.set_expected_model("4530_02");
    bool refused = false;
    try {
      m.stop(DataType::Float);
    } catch (const std::runtime_error& e) {
      refused = std::string(e.what()).find("refused") != std::string::npos;
    }
    check("guard: stop refused before verification (no I/O)", refused);
    bool reached_io = false;
    try {
      m.query(DataType::Float);
    } catch (const std::runtime_error& e) {
      reached_io = std::string(e.what()).find("not open") != std::string::npos;
    }
    check("guard: query allowed before verification", reached_io);
    refused = false;
    try {
      m.request(velocity(DataType::Float, 0.1));
    } catch (const std::runtime_error& e) {
      refused = std::string(e.what()).find("refused") != std::string::npos;
    }
    check("guard: velocity refused before verification", refused);
  }

  const int master = posix_openpt(O_RDWR | O_NOCTTY);
  if (master < 0 || grantpt(master) != 0 || unlockpt(master) != 0) {
    std::printf("SKIP guard pty test\n");
    return;
  }
  const std::string slave = ptsname(master);
  std::string got;
  std::thread fake([&] {
    std::string buf;
    char c;
    int lines = 0;
    while (lines < 3 && ::read(master, &c, 1) == 1) {
      if (c != '\n') {
        buf += c;
        continue;
      }
      got += buf + "|";
      std::string reply = "ERR unknown\r\n";
      if (buf.rfind("can send 18001 0007", 0) == 0) reply = "OK\r\nrcv 10100 0707343533305F3032000000 E b F r f-1\r\n";
      if (buf.rfind("can send 38001 010B", 0) == 0) reply = "OK\r\nrcv 30100 0B01009B9CE33EEEF58438B23D2ABE00 E b F r f-1\r\n";
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
      if (::write(master, reply.data(), reply.size()) < 0) break;
      buf.clear();
      lines++;
    }
  });
  try {
    Adapter a(slave);
    Motor wrong(a, 1);
    wrong.set_expected_model("5036_02");  // ID 1 is a 4530
    std::string reported;
    check("guard: wrong model not verified", !wrong.verify_identity(&reported) && reported == "4530_02");
    bool refused = false;
    try {
      wrong.stop(DataType::Float);
    } catch (const std::runtime_error&) {
      refused = true;
    }
    check("guard: stop refused after a mismatch", refused);
    Motor right(a, 1);
    right.set_expected_model("4530_02");
    check("guard: right model verified", right.verify_identity());
    auto r = right.stop(DataType::Float);
    check("guard: stop sent after verification", r && r->matches && r->state.mode == 0x01);
  } catch (const std::exception& e) {
    std::printf("FAIL guard pty: %s\n", e.what());
    g_failed++;
  }
  fake.join();
  ::close(master);
  check("guard: exactly these frames went out", got == "can send 18001 0007 bF|can send 18001 0007 bF|can send 38001 010B bF|");
}

static void test_config() {
  const Config c = parse_config(
      "# comment\n[motors]\n1 = 4530_02   # end joint\n2 = 5036_02\n[limits]\n1 = -170, 170\n2 = -90,90\n"
      "[bus]\ntype = float\nbrs = 0\n");
  check("config: models", c.models.size() == 2 && c.models.at(1) == "4530_02" && c.models.at(2) == "5036_02");
  check("config: limits", c.limits_deg.at(1).first == -170 && c.limits_deg.at(2).second == 90);
  check("config: bus", c.type == DataType::Float && !c.brs);
  for (const char* bad : {"[motor]\n1 = x\n", "[motors]\n0 = x\n", "[limits]\n1 = 5, -5\n", "[bus]\ntype = double\n",
                          "[bus]\nspeed = 1\n", "1 = x\n"}) {
    bool threw = false;
    try {
      parse_config(bad);
    } catch (const std::runtime_error&) {
      threw = true;
    }
    check((std::string("config: rejects ") + bad).c_str(), threw);
  }
  const Config sp = parse_config("[bus]\nnominal_sp = 0.80\ndata_sp = 0.765\nbrs = 1\n");
  check("config: sample points", sp.nominal_sp && *sp.nominal_sp == 0.80 && sp.data_sp && *sp.data_sp == 0.765 && sp.brs);
  bool threw_sp = false;
  try {
    parse_config("[bus]\ndata_sp = 0.3\n");
  } catch (const std::runtime_error&) {
    threw_sp = true;
  }
  check("config: rejects sample point 0.3", threw_sp);
  check("for_bitrate 0.70 @ 85 tq = 70.6%", BitTiming::for_bitrate(85e6, 1e6, 0.70, 17).seg1 == 59);
  check("for_bitrate 0.765 @ 17 tq = 76.5%", BitTiming::for_bitrate(85e6, 5e6, 0.765, 4).seg1 == 12);
  // The shipped config file parses.
  try {
    const Config f = load_config(HTS2_SOURCE_DIR "/config/motors.conf");
    check("config: shipped file", f.models.at(1) == "4530_02" && f.models.at(2) == "5036_02" &&
                                      f.limits_deg.empty() &&  // removed 2026-12-01 (user request)
                                      f.brs && f.nominal_sp && *f.nominal_sp == 0.80);
  } catch (const std::exception& e) {
    std::printf("FAIL config file: %s\n", e.what());
    g_failed++;
  }
  {
    const Config c = parse_config("[bus]\nretransmit = 0\nstagger_us = 200\n");
    check("config: retransmit 0", c.retransmit && !*c.retransmit);
    check("config: stagger_us", c.stagger_us == 200);
    check("config: retransmit unset by default", !parse_config("[bus]\nbrs = 1\n").retransmit);
    bool threw = false;
    try {
      parse_config("[bus]\nstagger_us = -5\n");
    } catch (const std::exception&) {
      threw = true;
    }
    check("config: negative stagger rejected", threw);
  }
}

static void test_zero() {
  // wrap / effective zero (same logic as the old project)
  check_near("wrap 0.7 -> -0.3", wrap_turns(0.7), -0.3);
  check_near("wrap -0.6 -> 0.4", wrap_turns(-0.6), 0.4);
  check_near("wrap 0.5 -> -0.5", wrap_turns(0.5), -0.5);
  check_near("effective zero after a lost turn", effective_zero(1.07162, 0.10), 0.07162);
  check_near("effective zero same frame", effective_zero(-0.15892, -0.10), -0.15892);
  check_near("effective zero two turns", effective_zero(0.2, 2.25), 2.2);

  // file round trip, model stored, other IDs kept
  char tmpl[] = "/tmp/hts2_zero_XXXXXX";
  const int fd = mkstemp(tmpl);
  if (fd >= 0) ::close(fd);
  const std::string path = tmpl;
  ZeroRecord a{1, "4530_02", 0.444655, "2026-11-30 10:00:00"};
  ZeroRecord b{2, "5036_02", -0.158920, "2026-11-30 10:00:01"};
  std::string err;
  check("zero: save 1", save_zero(path, a, &err));
  check("zero: save 2", save_zero(path, b, &err));
  a.position = 0.5;
  check("zero: replace 1", save_zero(path, a, &err));
  const auto r1 = load_zero(path, 1), r2 = load_zero(path, 2);
  check("zero: load 1", r1 && r1->model == "4530_02" && std::fabs(r1->position - 0.5) < 1e-9);
  check("zero: load 2 kept", r2 && r2->model == "5036_02" && std::fabs(r2->position + 0.15892) < 1e-9 &&
                                 r2->time == "2026-11-30 10:00:01");
  check("zero: missing id", !load_zero(path, 3));
  std::remove(path.c_str());
  check("zero: line format", format_zero_line(b) == "id=2 model=5036_02 position=-0.158920 time=2026-11-30 10:00:01");
  check("zero: old-format line (no model) parses with empty model",
        parse_zero_line("id=2 position=0.071289 time=x") && parse_zero_line("id=2 position=0.071289 time=x")->model.empty());

  // limits from config
  const Config cfg = parse_config("[limits]\n1 = -170, 170\n2 = -90, 90\n3 = -180, 10\n");
  const auto l1 = joint_limits(cfg, 1), l2 = joint_limits(cfg, 2);
  check("limits: ID 1 +-170", l1 && std::fabs(l1->max - 170.0 / 360) < 1e-12);
  check("limits: ID 2 +-90", l2 && std::fabs(l2->min + 0.25) < 1e-12);
  check("limits: none for ID 4", !joint_limits(cfg, 4));
  bool threw = false;
  try {
    joint_limits(cfg, 3);
  } catch (const std::runtime_error&) {
    threw = true;
  }
  check("limits: -180 refused (must be strictly inside)", threw);
  check("limits: within", within_limits(*l2, 0.1, 0.1 + 0.2) && !within_limits(*l2, 0.1, 0.1 + 0.26) &&
                              within_limits(*l2, 0.1, 0.1 + 0.255, 0.01));
  check_near("limits: clamp", clamp_to_limits(*l2, 0.1, 0.5), 0.35);

  // minimum jerk
  check_near("min_jerk 0", min_jerk(0), 0);
  check_near("min_jerk 0.5", min_jerk(0.5), 0.5);
  check_near("min_jerk 1", min_jerk(1), 1);
  check_near("min_jerk duration vel-limited", min_jerk_duration(0.25, 0.2, 10), 1.875 * 0.25 / 0.2);
  check_near("min_jerk duration acc-limited", min_jerk_duration(0.25, 10, 0.5), std::sqrt(5.7735 * 0.25 / 0.5));

  // GoZeroPlan against a simple simulated motor: follows the command with a first-order lag (time
  // constant 20 ms) but stops short by static friction (cannot move when the error < 0.004 r).
  GoZeroOptions o;
  const double start = 0.30, target = 0.05;
  const double T = min_jerk_duration(target - start, o.vel_max, o.acc);
  GoZeroPlan plan(start, target, T, l2, o);
  double pos = start, vel = 0, max_v = 0, max_step = 0, prev_cmd = start;
  const double dt = 0.001;
  bool settled = false;
  double t = 0;
  for (int k = 0; k < static_cast<int>((T + 10) / dt); k++, t += dt) {
    MotorState s;
    s.position = pos;
    s.velocity = vel;
    const double c = plan.command(t, s);
    max_step = std::max(max_step, std::fabs(c - prev_cmd));
    prev_cmd = c;
    double v = (c - pos) / 0.02;
    if (std::fabs(c - pos) < 0.004) v = 0;  // static friction
    vel = v;
    pos += v * dt;
    max_v = std::max(max_v, std::fabs(v));
    if (plan.settled()) {
      settled = true;
      break;
    }
  }
  check("plan: settles", settled);
  check("plan: final error within tolerance", std::fabs(pos - target) <= o.tolerance);
  check("plan: correction used (friction)", std::fabs(plan.correction()) > 0.001);
  check("plan: correction bounded", std::fabs(plan.correction()) <= o.correction_max + 1e-12);
  check("plan: command step per tick small (<= 1.875 vmax dt)", max_step <= 1.875 * 0.25 / T * dt * 1.01 + 1e-6);
  check("plan: done in T + a few s", t < T + 5);
  // Limits clamp the command: a target at the edge plus correction never leaves them.
  GoZeroPlan edge(0.2, 0.0, 0.0, JointLimits{-0.01, 0.01}, o);
  MotorState far;
  far.position = 0.03;
  far.velocity = 0.0;
  double c = 0;
  for (int k = 0; k < 2000; k++) c = edge.command(k * 0.001, far);
  check("plan: command clamped to limits", c >= -0.01 - 1e-12 && c <= 0.01 + 1e-12);
}

// ---- offline reply pairing (pairing.hpp) ----------------------------------------------------------
// Requests every 1000 us; reply k at sent[k] + lat[k]; `drop` = requests whose reply is missing.
static Pairing simulate(size_t n, const std::vector<double>& lat, const std::vector<size_t>& drop,
                        std::vector<double>* rx_out = nullptr) {
  std::vector<double> sent, rx;
  for (size_t k = 0; k < n; k++) sent.push_back(1000.0 * k);
  for (size_t k = 0; k < n; k++) {
    if (std::find(drop.begin(), drop.end(), k) != drop.end()) continue;
    rx.push_back(sent[k] + lat[k]);
  }
  std::sort(rx.begin(), rx.end());
  if (rx_out) *rx_out = rx;
  return pair_replies(sent, rx, 200);
}

static bool answered_exactly(const Pairing& p, size_t n, const std::vector<size_t>& drop) {
  for (size_t k = 0; k < n; k++) {
    const bool dropped = std::find(drop.begin(), drop.end(), k) != drop.end();
    if (p.request_answered[k] == dropped) return false;
  }
  return true;
}

static void test_pairing() {
  const size_t n = 200;
  {
    const Pairing p = simulate(n, std::vector<double>(n, 600), {});
    check("pairing: no loss, all paired", p.lost == 0 && p.unexpected == 0 && answered_exactly(p, n, {}));
  }
  {
    const std::vector<size_t> drop = {50};
    const Pairing p = simulate(n, std::vector<double>(n, 600), drop);
    check("pairing: one loss in the middle is located", p.lost == 1 && answered_exactly(p, n, drop));
  }
  {
    const std::vector<size_t> drop = {0, 1, 199};
    const Pairing p = simulate(n, std::vector<double>(n, 600), drop);
    check("pairing: losses at the start and at the end", p.lost == 3 && answered_exactly(p, n, drop));
  }
  {
    // True latency just above one period (age 2): must not be read as a loss.
    const std::vector<size_t> drop = {120};
    const Pairing p = simulate(n, std::vector<double>(n, 1014), drop);
    check("pairing: latency > period, one loss located", p.lost == 1 && answered_exactly(p, n, drop));
  }
  {
    // Burst loss of 30 replies (beyond the window).
    std::vector<size_t> drop;
    for (size_t k = 60; k < 90; k++) drop.push_back(k);
    const Pairing p = simulate(n, std::vector<double>(n, 650), drop);
    check("pairing: burst of 30 lost replies", p.lost == 30 && answered_exactly(p, n, drop));
  }
  {
    // USB hiccup: replies 100..102 arrive together at 102.6 ms, plus a real loss later.
    std::vector<double> lat(n, 600);
    lat[100] = 2600;
    lat[101] = 1600;
    const std::vector<size_t> drop = {150};
    const Pairing p = simulate(n, lat, drop);
    check("pairing: late batch is not a loss", p.lost == 1 && p.unexpected == 0 && answered_exactly(p, n, drop));
  }
  {
    // Jitter (500..800 us) with scattered losses.
    std::vector<double> lat(n);
    for (size_t k = 0; k < n; k++) lat[k] = 500 + (k * 37 % 300);
    const std::vector<size_t> drop = {5, 77, 78, 140};
    const Pairing p = simulate(n, lat, drop);
    check("pairing: jitter + scattered losses", p.lost == 4 && answered_exactly(p, n, drop));
  }
  {
    const Pairing p = pair_replies({0, 1000}, {}, 200);
    check("pairing: no replies", p.lost == 2 && p.request_of_reply.empty());
  }
  {
    // A reply too early for any open request (e.g. a stray answer) is unexpected, not paired.
    const Pairing p = pair_replies({0, 1000}, {50, 600, 1600}, 200);
    check("pairing: too-early reply is unexpected", p.unexpected == 1 && p.request_of_reply[0] == -1 &&
                                                        p.request_of_reply[1] == 0 && p.request_of_reply[2] == 1);
  }
}

// ---- phase 5 control helpers (control.hpp) ---------------------------------------------------------
static void test_control_helpers() {
  const double dt = 0.001;
  {
    // 20 deg step, vel-max 0.25 r/s, acc 1 r/s^2: no overshoot, speed within the limit, time ~ theory.
    SetpointShaper sh(0.0, 0.25, 1.0);
    const double target = 20.0 / 360;
    double vmax = 0, over = 0;
    int t_arrive = -1;
    for (int k = 0; k < 3000; k++) {
      sh.step(target, 0, dt);
      vmax = std::max(vmax, std::fabs(sh.v()));
      over = std::max(over, sh.p() - target);
      if (t_arrive < 0 && sh.p() == target && sh.v() == 0) t_arrive = k + 1;
    }
    // trapezoid: accel 0.25 s (0.03125 r), cruise (0.05556 - 0.0625 < 0 -> triangle): T = 2 sqrt(d / a) = 0.471 s
    const double T = 2 * std::sqrt(target / 1.0);
    check("shaper: step reaches the target exactly", sh.p() == target && sh.v() == 0);
    check("shaper: step does not overshoot", over <= 1e-9);
    check("shaper: step speed <= vel-max", vmax <= 0.25 + 1e-12);
    check("shaper: step time ~ theory (triangle 0.471 s)", t_arrive > 0 && std::fabs(t_arrive * dt - T) < 0.01);
  }
  {
    // Sine inside the limits (amp 15 deg, 0.5 Hz: peak 0.13 r/s, 0.41 r/s^2) is followed without lag.
    SetpointShaper sh(0.0, 0.25, 1.0);
    const double A = 15.0 / 360, w = 2 * M_PI * 0.5;
    double emax = 0;
    for (int k = 1; k <= 6000; k++) {
      const double t = k * dt;
      const double ramp = std::min(1.0, t / 2.0), dramp = t < 2.0 ? 0.5 : 0.0;
      sh.step(ramp * A * std::sin(w * t), A * (dramp * std::sin(w * t) + ramp * w * std::cos(w * t)), dt);
      if (t > 2.5) emax = std::max(emax, std::fabs(sh.p() - ramp * A * std::sin(w * t)));
    }
    check("shaper: sine within limits followed (< 0.05 deg)", emax * 360 < 0.05);
  }
  {
    // A target faster than vel-max is speed limited.
    SetpointShaper sh(0.0, 0.1, 1.0);
    double vmax = 0;
    for (int k = 1; k <= 2000; k++) {
      sh.step(0.5 * k * dt, 0.5, dt);
      vmax = std::max(vmax, std::fabs(sh.v()));
    }
    check("shaper: fast target limited to vel-max", vmax <= 0.1 + 1e-12);
  }
  {
    // Velocity mode braking before a limit: ramping from rest toward 0.25 r/s (acc 1), limit 30 deg away:
    // the joint stops at the limit, not past it.
    double p = 0, v = 0;
    const double limit = 30.0 / 360, acc = 1.0;
    double pmax = 0;
    for (int k = 0; k < 3000; k++) {
      double vc = std::min(0.25, limit_speed(limit - p, acc, dt));
      v += std::clamp(vc - v, -acc * dt, acc * dt);
      p += v * dt;
      pmax = std::max(pmax, p);
    }
    check("limit_speed: velocity stops before the limit", pmax <= limit + 1e-6 && std::fabs(v) < 1e-3);
    check("limit_speed: 0 at the limit", limit_speed(0, 1, dt) == 0 && limit_speed(-0.01, 1, dt) == 0);
  }
  check("outward_scale: 1 far, 0.5 mid zone, 0 at / past the limit",
        outward_scale(20, 10) == 1 && std::fabs(outward_scale(5, 10) - 0.5) < 1e-12 && outward_scale(0, 10) == 0 &&
            outward_scale(-3, 10) == 0);
  {
    const std::vector<std::string> keys = {"kp", "kd", "rate"};
    const ControlConfig c = ControlConfig::parse(
        "[common]\nrate = 1000\nkp = 1\n[common.2]\nkp = 2\n[position]\nkp = 3\n[position.2]\nkp = 4  # comment\n",
        "test", keys);
    check("control.conf: [mode.id] first", c.get("kp", "position", 2) == std::optional<std::string>("4"));
    check("control.conf: [mode] before [common.id]", c.get("kp", "position", 1) == std::optional<std::string>("3"));
    check("control.conf: [common.id] before [common]", c.get("kp", "torque", 2) == std::optional<std::string>("2"));
    check("control.conf: [common]", c.get("kp", "torque", 1) == std::optional<std::string>("1"));
    check("control.conf: missing key", !c.get("kd", "position", 1));
    bool threw = false;
    try {
      ControlConfig::parse("[position]\nkpp = 3\n", "test", keys);
    } catch (const std::exception&) {
      threw = true;
    }
    check("control.conf: unknown key rejected", threw);
    threw = false;
    try {
      ControlConfig::parse("[positon]\nkp = 3\n", "test", keys);
    } catch (const std::exception&) {
      threw = true;
    }
    check("control.conf: unknown section rejected", threw);
  }
}

// ---- logs / plots (protocol decode_command, plot.hpp) ----------------------------------------------
static void test_trace_helpers() {
  for (DataType t : {DataType::Float, DataType::Int32, DataType::Int16}) {
    const CommandValues m = decode_command(mit(t, 0.25, -0.1, 0.09, 50, 1));
    check("decode_command: MIT pos / vel / tqe / kp / kd", m.mode == 0x21 && std::fabs(m.pos - 0.25) < 1e-3 &&
                                                               std::fabs(m.vel + 0.1) < 1e-3 && std::fabs(m.tqe - 0.09) < 0.01 &&
                                                               std::fabs(m.kp - 50) < 0.1 && std::fabs(m.kd - 1) < 0.1);
    const CommandValues u = decode_command(pos_vel_tqe(t, 0.1, 0.05, std::nullopt));
    check("decode_command: 0x1F unlimited torque -> NaN, vel is a limit", std::isnan(u.tqe) && u.vel_is_limit && u.tqe_is_limit);
    const CommandValues c = decode_command(current(t, 0.2));  // int16 resolution 0.1 A
    check("decode_command: current q", std::fabs(c.q - 0.2) < 1e-3 && std::isnan(c.pos));
    const CommandValues v = decode_command(vel_acc(t, 0.05, 1.0));
    check("decode_command: vel-acc", std::fabs(v.vel - 0.05) < 1e-3 && std::fabs(v.acc - 1.0) < 1e-2 && !v.vel_is_limit);
  }
  check("decode_command: brake has no values", std::isnan(decode_command(brake(DataType::Float)).pos));
  {
    // Constant acceleration 2 turns/s^2 sampled at 1 kHz: the estimate is 2 away from the ends.
    MotorTrace m;
    for (int k = 0; k < 200; k++) {
      const double t = k * 0.001;
      m.rx.push_back({t, Phase::Run, 0x21, 0, t * t, 2 * t, 0, 600, 1});
    }
    const auto a = estimate_acceleration(m);
    double emax = 0;
    for (int k = 20; k < 180; k++) emax = std::max(emax, std::fabs(a[k] - 2));
    check("estimate_acceleration: constant 2 r/s^2", emax < 1e-6);
  }
}

// Live plot: server on a free port, events through the ring, JSON of /data, a second run resets.
static std::string http_get(int port, const std::string& target) {
  const int fd = ::socket(AF_INET, SOCK_STREAM, 0);
  sockaddr_in a{};
  a.sin_family = AF_INET;
  a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  a.sin_port = htons(static_cast<uint16_t>(port));
  if (::connect(fd, reinterpret_cast<sockaddr*>(&a), sizeof(a)) != 0) {
    ::close(fd);
    return "";
  }
  const std::string req = "GET " + target + " HTTP/1.1\r\nHost: 127.0.0.1\r\n\r\n";
  (void)!::write(fd, req.data(), req.size());
  std::string out;
  char b[8192];
  for (;;) {
    const ssize_t n = ::read(fd, b, sizeof(b));
    if (n <= 0) break;
    out.append(b, static_cast<size_t>(n));
  }
  ::close(fd);
  return out;
}

static size_t count_of(const std::string& s, const std::string& what) {
  size_t n = 0;
  for (size_t i = s.find(what); i != std::string::npos; i = s.find(what, i + 1)) n++;
  return n;
}

static void test_live_plot() {
  LivePlot::Options o;
  o.port = 0;
  o.open_browser = false;
  o.keep_hz = 500;
  LivePlot lp(o);
  check("live: server started", lp.ok() && lp.port() > 0);
  if (!lp.ok()) return;
  const std::string page = http_get(lp.port(), "/");
  check("live: page served", page.find("200 OK") != std::string::npos && page.find("<canvas") != std::string::npos &&
                                 page.find("S2 live plot") != std::string::npos);
  check("live: unknown path 404", http_get(lp.port(), "/nope").find("404") != std::string::npos);
  check("live: no page connected before a /data poll", !lp.page_connected());

  lp.set_title("unit \"test\"");
  RunInfo info;
  info.rate = 1000;
  info.duration = 1;
  info.ids = {1, 2};
  MotorState s0;
  s0.position = 0.25;  // origin = start (no zero file)
  info.start = {s0, s0};
  lp.on_begin(info);
  for (int k = 0; k < 1000; k++) {
    for (size_t i = 0; i < 2; i++) {
      CommandValues c;
      c.mode = 0x1D;
      c.pos = 0.25 + 0.001 * k / 1000;
      lp.on_tx(i, k * 1e-3, Phase::Run, c);
      MotorState s;
      s.position = 0.25 + 0.001 * k / 1000;
      s.velocity = 0.001;
      s.torque = 0.1;
      lp.on_rx(i, k * 1e-3 + 6e-4, Phase::Run, s);
    }
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  const std::string d = http_get(lp.port(), "/data?run=-1");
  check("live: page connected after a poll", lp.page_connected());
  check("live: json run 1, running", d.find("\"run\":1,") != std::string::npos && d.find("\"running\":true") != std::string::npos);
  check("live: title escaped", d.find("\"title\":\"unit \\\"test\\\"\"") != std::string::npos);
  check("live: sent / replies counted", count_of(d, "\"sent\":1000,\"rx\":1000") == 2);
  check("live: 500 Hz kept of 1 kHz", count_of(d, "],[") == 2 * (500 - 1));
  check("live: angle from the start, deg", d.find("[0.0006,0.000,0.36,0.100,0.000,null,null,0]") != std::string::npos);
  check("live: last angle 0.36 deg", d.find("[0.9986,0.359,") != std::string::npos);
  check("live: nothing dropped", d.find("\"dropped\":0") != std::string::npos);
  // incremental poll: same session + run, from = what the page has
  const size_t s1 = d.find("\"sess\":\"") + 8;
  const std::string sess = d.substr(s1, d.find('"', s1) - s1);
  const std::string inc = http_get(lp.port(), "/data?sess=" + sess + "&run=1&from=500,498");
  check("live: incremental from", inc.find("\"from\":500,\"pts\":[]") != std::string::npos &&
                                      inc.find("\"from\":498,\"pts\":[[") != std::string::npos);

  RunReport r;
  r.stop = RunReport::Stop::Done;
  r.rate = 1000;
  r.motors.resize(2);
  lp.on_end(&r, "");
  lp.set_note("plot saved: x.html");
  std::this_thread::sleep_for(std::chrono::milliseconds(60));
  const std::string e = http_get(lp.port(), "/data?run=-1");
  check("live: ended", e.find("\"ended\":true") != std::string::npos && e.find("\"stop\":\"done\"") != std::string::npos);
  check("live: summary has the link report", e.find("link result:") != std::string::npos);
  check("live: note", e.find("\"note\":\"plot saved: x.html\"") != std::string::npos);

  lp.set_title("second");
  info.ids = {2};
  info.start = {s0};
  lp.on_begin(info);
  std::this_thread::sleep_for(std::chrono::milliseconds(60));
  const std::string n2 = http_get(lp.port(), "/data?sess=" + sess + "&run=1&from=500,498");
  check("live: second run resets", n2.find("\"run\":2,") != std::string::npos && n2.find("\"id\":2,\"sent\":0") != std::string::npos &&
                                       n2.find("\"id\":1,") == std::string::npos && n2.find("\"note\":\"\"") != std::string::npos);
}

int main() {
  test_hardware_frames();
  test_pdf_examples();
  test_vendor_arrays();
  test_adapter_format();
  test_adapter_pty();
  test_identity_guard();
  test_config();
  test_zero();
  test_pairing();
  test_control_helpers();
  test_trace_helpers();
  test_live_plot();
  std::printf("%d passed, %d failed\n", g_passed, g_failed);
  return g_failed ? 1 : 0;
}
