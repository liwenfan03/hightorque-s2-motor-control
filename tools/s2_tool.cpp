// s2_tool: read-only checks for HighTorque S2 motors (4530 / 5036), plus stop / brake.
//
//   s2_tool list                      adapter serial ports
//   s2_tool status                    adapter CAN controller state            (no CAN frame sent)
//   s2_tool adapter                   adapter settings: clock, bit rates, timing  (no CAN frame sent)
//   s2_tool scan [--max-id 126]       query 00 0B to every ID, then version + model of each one found
//   s2_tool version [--id 1,2]        firmware, hardware, model, and the identity check vs config
//   s2_tool query [--id 1,2] [--q state|temp|nomode|power] [--type float|int32|int16]
//   s2_tool query-all [--id 1,2]      every query code x every data type, raw + decoded
//                                     (checks the reply formats still marked "unverified")
//   s2_tool stop  [--id 1,2]          MODE_STOP (coast)    } identity check first: refused unless
//   s2_tool brake [--id 1,2]          MODE_BRAKE (damping) } the motor reports the model in the config
//
// Common: --port PATH  --config FILE (default config/motors.conf)  --type T  --brs  --timeout-ms 20
//         --adapter-timing (do not apply the config's sample points; default: apply them, RAM only)
//         --debug (print adapter lines)  --dry-run (print the frames, open nothing, send nothing)
//         --raw (print raw reply bytes)
// Default --id: every motor in the config.
//
// Only mode-0x00 queries are sent unless a command says otherwise (stop / brake).
#include <chrono>
#include <cstdio>
#include <iostream>
#include <memory>
#include <string>
#include <vector>

#include "cli.hpp"
#include "hts2/adapter.hpp"
#include "hts2/config.hpp"
#include "hts2/motor.hpp"
#include "hts2/protocol.hpp"

#ifndef HTS2_SOURCE_DIR
#define HTS2_SOURCE_DIR "."
#endif

using namespace hts2;

namespace {

const std::vector<std::string> kKnownOptions = {"port", "config", "type", "brs", "timeout-ms", "debug", "dry-run",
                                                "raw", "id", "q", "max-id", "adapter-timing"};

void usage() {
  std::cerr << "usage: s2_tool list|status|adapter|scan|version|query|query-all|stop|brake [options]\n"
               "  --id 1,2  --q state|temp|nomode|power  --type float|int32|int16  --max-id 126\n"
               "  --port PATH  --config FILE  --brs  --timeout-ms 20  --debug  --dry-run  --raw\n";
}

Query parse_query(const std::string& s) {
  if (s.empty() || s == "state") return Query::State;
  if (s == "temp") return Query::StateTemp;
  if (s == "nomode") return Query::StateNoMode;
  if (s == "power") return Query::Power;
  throw std::runtime_error("unknown --q '" + s + "' (state, temp, nomode, power)");
}

const char* query_name(Query q) {
  switch (q) {
    case Query::State: return "state  0x0B";
    case Query::StateTemp: return "temp   0x0C";
    case Query::StateNoMode: return "nomode 0x0E";
    case Query::Power: return "power  0x0F";
    default: return "?";
  }
}

struct Ctx {
  std::unique_ptr<Adapter> bus;
  bool dry = false;
  bool raw = false;
  Config cfg;
  DataType type = DataType::Float;
  std::chrono::microseconds timeout{20000};
};

void print_reply(const Ctx& c, const Reply& r) {
  if (!r.parsed) {
    char b[32];
    std::snprintf(b, sizeof(b), "%x", r.frame.id);
    std::cout << "  (reply not understood) id " << b << " data " << to_hex(r.frame.data) << "\n";
    return;
  }
  std::cout << format_state(r.state);
  if (!r.matches) std::cout << "   <-- does not match the request (query / type)";
  std::cout << "\n";
  if (c.raw) {
    char b[32];
    std::snprintf(b, sizeof(b), "%x", r.frame.id);
    std::cout << "      raw: id " << b << "  " << r.frame.data.size() << " B  " << to_hex(r.frame.data) << "\n";
  }
}

void explain_no_reply(Ctx& c, int id) {
  std::string status;
  const bool off = c.bus->bus_off(&status);
  std::cout << "ID " << id << ": no reply within " << c.timeout.count() / 1000.0 << " ms   (adapter: " << status
            << (off ? "  <-- BUS-OFF" : "") << ")\n";
  if (off) {
    std::cout << "  the adapter went bus-off; restarting its CAN controller.  Check wiring / termination,\n"
                 "  and do not use --brs until the timing test passed.\n";
    c.bus->restart_can();
  }
}

// Send one command (or print it with --dry-run).  Returns the reply.
std::optional<Reply> run(Ctx& c, Motor& m, const Command& cmd) {
  if (c.dry) {
    std::cout << "  would send: " << c.bus->format_send(m.frame(cmd));
    return std::nullopt;
  }
  return m.request(cmd);
}

std::vector<int> ids_from(const cli::Args& a, const Config& cfg) {
  if (a.has("id")) return cli::parse_id_list(a.str("id"));
  std::vector<int> ids;
  for (const auto& [id, model] : cfg.models) ids.push_back(id);
  if (ids.empty()) throw std::runtime_error("no --id given and no [motors] in " + cfg.path);
  return ids;
}

int cmd_scan(Ctx& c, const cli::Args& a) {
  const int max_id = static_cast<int>(a.num("max-id", kMaxId));
  if (max_id < 1 || max_id > kMaxId) throw std::runtime_error("--max-id must be 1..126");
  std::vector<int> found;
  for (int id = 1; id <= max_id; id++) {
    Motor m(*c.bus, static_cast<uint8_t>(id), {std::chrono::milliseconds(10)});
    if (c.dry) {
      if (id <= 3 || id == max_id) run(c, m, query(c.type, Query::State));
      if (id == 4 && max_id > 4) std::cout << "  ... (same for every ID up to " << max_id << ")\n";
      continue;
    }
    auto r = m.query(c.type, Query::State);
    if (!r) continue;
    found.push_back(id);
    print_reply(c, *r);
  }
  if (c.dry) return 0;
  for (int id : found) {
    Motor m(*c.bus, static_cast<uint8_t>(id), {c.timeout});
    const auto fw = m.fw_version();
    const auto hw = m.hw_version();
    const auto model = m.model();
    std::cout << "ID " << id << ": model " << (model ? *model : "?") << ", firmware " << (fw ? fw->str() : "?")
              << ", hardware " << (hw ? hw->str() : "?") << "\n";
  }
  std::cout << found.size() << " motor(s) found (IDs 1.." << max_id << ")\n";
  return found.empty() ? 1 : 0;
}

int cmd_version(Ctx& c, const std::vector<int>& ids) {
  int bad = 0;
  for (int id : ids) {
    Motor m(*c.bus, static_cast<uint8_t>(id), {c.timeout});
    if (c.dry) {
      run(c, m, fw_version());
      run(c, m, hw_version());
      run(c, m, model());
      continue;
    }
    const auto fw = m.fw_version();
    const auto hw = m.hw_version();
    const auto model = m.model();
    if (!fw && !hw && !model) {
      explain_no_reply(c, id);
      bad++;
      continue;
    }
    const auto it = c.cfg.models.find(static_cast<uint8_t>(id));
    std::string check;
    if (it == c.cfg.models.end()) {
      check = "NOT IN CONFIG (motion commands will be refused)";
      bad++;
    } else if (model && *model == it->second) {
      check = "OK (matches config)";
    } else {
      check = "MISMATCH: config expects " + it->second + " (motion commands will be refused)";
      bad++;
    }
    std::cout << "ID " << id << ": model " << (model ? *model : "?") << ", firmware " << (fw ? fw->str() : "?")
              << ", hardware " << (hw ? hw->str() : "?") << "   identity " << check << "\n";
  }
  return bad ? 1 : 0;
}

int cmd_query(Ctx& c, const std::vector<int>& ids, Query q) {
  int bad = 0;
  for (int id : ids) {
    Motor m(*c.bus, static_cast<uint8_t>(id), {c.timeout});
    auto r = run(c, m, query(c.type, q));
    if (c.dry) continue;
    if (!r) {
      explain_no_reply(c, id);
      bad++;
      continue;
    }
    print_reply(c, *r);
    if (!r->matches) bad++;
  }
  return bad ? 1 : 0;
}

int cmd_query_all(Ctx& c, const std::vector<int>& ids) {
  int bad = 0;
  c.raw = true;
  for (int id : ids) {
    Motor m(*c.bus, static_cast<uint8_t>(id), {c.timeout});
    std::cout << "=== ID " << id << " ===\n";
    for (const Command& cmd : {fw_version(), hw_version(), model()}) {
      auto r = run(c, m, cmd);
      if (c.dry) continue;
      if (!r) {
        std::cout << "  " << to_hex(cmd.data) << ": no reply\n";
        bad++;
        continue;
      }
      std::cout << "  ";
      print_reply(c, *r);
    }
    for (Query q : {Query::State, Query::StateTemp, Query::StateNoMode, Query::Power}) {
      for (DataType t : {DataType::Float, DataType::Int32, DataType::Int16}) {
        std::cout << "  " << query_name(q) << " " << type_name(t) << ": ";
        auto r = run(c, m, query(t, q));
        if (c.dry) continue;
        if (!r) {
          if (q == Query::Power) {
            std::cout << "no reply (expected: firmware 0.6.0 does not support 0x0F)\n";
          } else {
            std::cout << "no reply\n";
            bad++;
          }
          continue;
        }
        print_reply(c, *r);
        if (!r->matches) bad++;
      }
    }
  }
  return bad ? 1 : 0;
}

int cmd_stop_brake(Ctx& c, const std::vector<int>& ids, bool brake_mode) {
  int bad = 0;
  for (int id : ids) {
    Motor m(*c.bus, static_cast<uint8_t>(id), {c.timeout});
    const auto it = c.cfg.models.find(static_cast<uint8_t>(id));
    if (it == c.cfg.models.end()) {
      std::cout << "ID " << id << ": refused, not in " << c.cfg.path << " [motors]\n";
      bad++;
      continue;
    }
    m.set_expected_model(it->second);
    const Command cmd = brake_mode ? brake(c.type) : stop(c.type);
    if (c.dry) {
      run(c, m, model());
      std::cout << "  (identity check: the model reply must be " << it->second << ", otherwise nothing more is sent)\n";
      std::cout << "  would send: " << c.bus->format_send(m.frame(cmd));
      continue;
    }
    std::string reported;
    if (!m.verify_identity(&reported)) {
      std::cout << "ID " << id << ": refused, motor reports model '" << reported << "', config expects '" << it->second
                << "'\n";
      bad++;
      continue;
    }
    auto r = m.request(cmd);
    if (!r) {
      explain_no_reply(c, id);
      bad++;
      continue;
    }
    std::cout << (brake_mode ? "brake " : "stop  ");
    print_reply(c, *r);
  }
  return bad ? 1 : 0;
}

int cmd_adapter(Ctx& c) {
  if (c.dry) {
    std::cout << "  (adapter: only conf get / can status, nothing to send on the bus)\n";
    return 0;
  }
  for (const char* key : {"clock.can_hz", "can.bitrate", "can.fd_bitrate", "can.bitrate_switch", "can.fdcan_frame",
                          "can.automatic_retransmission", "can.termination", "can.autostart"}) {
    std::cout << key << " = " << c.bus->conf_get(key) << "\n";
  }
  BitTiming nom, dat;
  c.bus->get_bit_timing(nom, dat);
  const double clk = c.bus->can_clock_hz();
  auto show = [&](const char* name, const BitTiming& t) {
    std::cout << name << ": prescaler " << t.prescaler << ", sjw " << t.sjw << ", seg1 " << t.seg1 << ", seg2 " << t.seg2;
    if (t.automatic()) {
      std::cout << "  (automatic: the adapter picks the sample point itself)\n";
    } else {
      std::printf("  -> %.0f bit/s, %d tq, sample point %.1f %%\n", t.bitrate(clk), t.quanta(), 100 * t.sample_point());
    }
  };
  show("nominal", nom);
  show("data   ", dat);
  std::string status;
  c.bus->bus_off(&status);
  std::cout << "can status: " << status << "\n";
  return 0;
}

}  // namespace

int main(int argc, char** argv) {
  try {
    cli::Args a(argc, argv);
    const auto& pos = a.positional();
    if (pos.size() != 1) {
      usage();
      return 2;
    }
    const auto unknown = a.unknown(kKnownOptions);
    if (!unknown.empty()) {
      std::cerr << "unknown option --" << unknown.front() << "\n";
      usage();
      return 2;
    }
    const std::string cmd = pos[0];
    if (cmd == "list") {
      for (const auto& p : Adapter::detect()) std::cout << p << "\n";
      return 0;
    }
    const std::vector<std::string> known_cmds = {"status", "adapter", "scan", "version", "query", "query-all", "stop", "brake"};
    bool known = false;
    for (const auto& k : known_cmds) known = known || k == cmd;
    if (!known) {
      std::cerr << "unknown command '" << cmd << "'\n";
      usage();
      return 2;
    }

    Ctx c;
    c.cfg = load_config(a.str("config", std::string(HTS2_SOURCE_DIR) + "/config/motors.conf"));
    c.type = a.has("type") ? parse_type(a.str("type")) : c.cfg.type;
    c.dry = a.has("dry-run");
    c.raw = a.has("raw");
    c.timeout = std::chrono::microseconds(static_cast<long long>(1000 * a.num("timeout-ms", 20)));
    if (c.dry) {
      c.bus = std::make_unique<Adapter>(Adapter::Offline{});
      std::cout << "dry run: nothing is opened or sent\n";
    } else {
      c.bus = std::make_unique<Adapter>(a.str("port"));
    }
    c.bus->set_debug(a.has("debug"));
    c.bus->set_brs(a.has("brs") || c.cfg.brs);

    if (cmd == "status") {
      if (c.dry) return 0;
      std::string status;
      const bool off = c.bus->bus_off(&status);
      std::cout << status << (off ? "   <-- bus-off" : "") << "\n";
      return off ? 1 : 0;
    }
    if (cmd == "adapter") return cmd_adapter(c);
    if (!c.dry && !a.has("adapter-timing")) {
      // config [bus]: sample points (RAM) + BRS.  --adapter-timing keeps whatever the adapter has.
      Config bus_cfg = c.cfg;
      bus_cfg.brs = bus_cfg.brs || a.has("brs");
      const std::string text = apply_bus_config(*c.bus, bus_cfg);
      if (a.has("debug")) std::cerr << "bus: " << text << "\n";
    }
    if (!c.dry) {
      // Clear a bus-off left by an earlier run (the adapter does not recover by itself).
      std::string status;
      if (c.bus->bus_off(&status)) {
        std::cerr << "adapter was bus-off (" << status << "), restarting its CAN controller\n";
        c.bus->restart_can();
      }
    }
    if (cmd == "scan") return cmd_scan(c, a);
    const auto ids = ids_from(a, c.cfg);
    if (cmd == "version") return cmd_version(c, ids);
    if (cmd == "query") return cmd_query(c, ids, parse_query(a.str("q")));
    if (cmd == "query-all") return cmd_query_all(c, ids);
    if (cmd == "stop") return cmd_stop_brake(c, ids, false);
    if (cmd == "brake") return cmd_stop_brake(c, ids, true);
  } catch (const std::exception& e) {
    std::cerr << "error: " << e.what() << "\n";
    return 1;
  }
  return 2;
}
