#include "hts2/config.hpp"

#include "hts2/adapter.hpp"

#include <cstdio>
#include <fstream>
#include <sstream>
#include <stdexcept>

namespace hts2 {

namespace {

std::string trim(const std::string& s) {
  const auto b = s.find_first_not_of(" \t\r");
  if (b == std::string::npos) return "";
  const auto e = s.find_last_not_of(" \t\r");
  return s.substr(b, e - b + 1);
}

uint8_t parse_id(const std::string& s, const std::string& where) {
  try {
    size_t used = 0;
    const int v = std::stoi(s, &used);
    if (used == s.size() && v >= kMinId && v <= kMaxId) return static_cast<uint8_t>(v);
  } catch (const std::exception&) {
  }
  throw std::runtime_error(where + ": bad motor id '" + s + "' (1..126)");
}

double parse_double(const std::string& s, const std::string& where) {
  try {
    size_t used = 0;
    const double v = std::stod(s, &used);
    if (used == s.size()) return v;
  } catch (const std::exception&) {
  }
  throw std::runtime_error(where + ": bad number '" + s + "'");
}

}  // namespace

DataType parse_type(const std::string& s) {
  if (s == "float") return DataType::Float;
  if (s == "int32") return DataType::Int32;
  if (s == "int16") return DataType::Int16;
  throw std::runtime_error("unknown data type '" + s + "' (float, int32 or int16)");
}

Config parse_config(const std::string& text, const std::string& name) {
  Config c;
  c.path = name;
  std::istringstream in(text);
  std::string line, section;
  int n = 0;
  while (std::getline(in, line)) {
    n++;
    const std::string where = name + ":" + std::to_string(n);
    const auto hash = line.find('#');
    if (hash != std::string::npos) line.erase(hash);
    line = trim(line);
    if (line.empty()) continue;
    if (line.front() == '[') {
      if (line.back() != ']') throw std::runtime_error(where + ": bad section header");
      section = trim(line.substr(1, line.size() - 2));
      if (section != "motors" && section != "limits" && section != "bus") {
        throw std::runtime_error(where + ": unknown section [" + section + "]");
      }
      continue;
    }
    const auto eq = line.find('=');
    if (eq == std::string::npos) throw std::runtime_error(where + ": expected key = value");
    const std::string key = trim(line.substr(0, eq));
    const std::string value = trim(line.substr(eq + 1));
    if (section == "motors") {
      if (value.empty()) throw std::runtime_error(where + ": empty model");
      c.models[parse_id(key, where)] = value;
    } else if (section == "limits") {
      const auto comma = value.find(',');
      if (comma == std::string::npos) throw std::runtime_error(where + ": expected min_deg, max_deg");
      const double lo = parse_double(trim(value.substr(0, comma)), where);
      const double hi = parse_double(trim(value.substr(comma + 1)), where);
      if (!(lo < hi)) throw std::runtime_error(where + ": min must be < max");
      c.limits_deg[parse_id(key, where)] = {lo, hi};
    } else if (section == "bus") {
      if (key == "type") {
        try {
          c.type = parse_type(value);
        } catch (const std::exception& e) {
          throw std::runtime_error(where + ": " + e.what());
        }
      } else if (key == "nominal_sp" || key == "data_sp") {
        const double v = parse_double(value, where);
        if (v <= 0.5 || v >= 0.95) throw std::runtime_error(where + ": sample point must be between 0.5 and 0.95");
        (key == "nominal_sp" ? c.nominal_sp : c.data_sp) = v;
      } else if (key == "brs") {
        if (value != "0" && value != "1") throw std::runtime_error(where + ": brs must be 0 or 1");
        c.brs = value == "1";
      } else if (key == "retransmit") {
        if (value != "0" && value != "1") throw std::runtime_error(where + ": retransmit must be 0 or 1");
        c.retransmit = value == "1";
      } else if (key == "stagger_us") {
        const double v = parse_double(value, where);
        if (v < 0 || v > 1000) throw std::runtime_error(where + ": stagger_us must be between 0 and 1000");
        c.stagger_us = v;
      } else {
        throw std::runtime_error(where + ": unknown key '" + key + "' in [bus]");
      }
    } else {
      throw std::runtime_error(where + ": key outside a section");
    }
  }
  return c;
}

std::string apply_bus_config(Adapter& bus, const Config& cfg) {
  bus.set_brs(cfg.brs);
  std::string text;
  std::string retrans;
  if (cfg.retransmit) {
    const std::string want = *cfg.retransmit ? "1" : "0";
    if (bus.conf_get("can.automatic_retransmission") != want) bus.conf_set("can.automatic_retransmission", want);
    retrans = *cfg.retransmit ? ", retransmit on" : ", retransmit off";
  }
  if (cfg.nominal_sp && cfg.data_sp) {
    const double clk = bus.can_clock_hz();
    const BitTiming nom = BitTiming::for_bitrate(clk, 1e6, *cfg.nominal_sp, 17);
    const BitTiming dat = BitTiming::for_bitrate(clk, 5e6, *cfg.data_sp, 4);
    BitTiming cur_n, cur_d;
    bus.get_bit_timing(cur_n, cur_d);
    auto same = [](const BitTiming& a, const BitTiming& b) {
      return a.prescaler == b.prescaler && a.sjw == b.sjw && a.seg1 == b.seg1 && a.seg2 == b.seg2;
    };
    if (!same(nom, cur_n) || !same(dat, cur_d)) bus.set_bit_timing(nom, dat);  // RAM only
    char b[64];
    std::snprintf(b, sizeof(b), "nominal %.1f%% / data %.1f%%", 100 * nom.sample_point(), 100 * dat.sample_point());
    text = b;
  } else {
    text = "adapter timing unchanged";
  }
  return text + (cfg.brs ? ", BRS on" : ", BRS off") + retrans;
}

Config load_config(const std::string& path) {
  std::ifstream f(path);
  if (!f) throw std::runtime_error("cannot read config " + path);
  std::stringstream ss;
  ss << f.rdbuf();
  return parse_config(ss.str(), path);
}

}  // namespace hts2
