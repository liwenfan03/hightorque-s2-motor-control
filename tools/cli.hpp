// Small helpers for the command line tools (copied from the 4438 / 5047 project's cli_common.hpp).
#pragma once

#include <atomic>
#include <csignal>
#include <cstdlib>
#include <map>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace cli {

inline std::atomic<bool> g_stop{false};

inline void install_ctrl_c() {
  std::signal(SIGINT, [](int) { g_stop = true; });
  std::signal(SIGTERM, [](int) { g_stop = true; });
  std::signal(SIGHUP, [](int) { g_stop = true; });
  std::signal(SIGPIPE, SIG_IGN);  // `| head` must not kill us before we stop the motors
}

// "--key value" and "--flag" arguments, plus positional arguments.
class Args {
 public:
  Args(int argc, char** argv) {
    for (int i = 1; i < argc; i++) {
      std::string a = argv[i];
      if (a.rfind("--", 0) == 0) {
        std::string key = a.substr(2);
        if (i + 1 < argc && std::string(argv[i + 1]).rfind("--", 0) != 0) {
          kv_[key] = argv[++i];
        } else {
          kv_[key] = "";
        }
      } else {
        positional_.push_back(a);
      }
    }
  }
  bool has(const std::string& k) const { return kv_.count(k) > 0; }
  std::string str(const std::string& k, const std::string& def = "") const {
    auto it = kv_.find(k);
    return it == kv_.end() ? def : it->second;
  }
  double num(const std::string& k, double def) const {
    auto it = kv_.find(k);
    if (it == kv_.end() || it->second.empty()) return def;
    char* end = nullptr;
    const double v = std::strtod(it->second.c_str(), &end);
    if (!end || *end) throw std::runtime_error("--" + k + " expects a number, got '" + it->second + "'");
    return v;
  }
  const std::vector<std::string>& positional() const { return positional_; }
  // Keys given on the command line that are not in `known` (typo protection).
  std::vector<std::string> unknown(const std::vector<std::string>& known) const {
    std::vector<std::string> out;
    for (const auto& [k, v] : kv_) {
      bool found = false;
      for (const auto& n : known) found = found || n == k;
      if (!found) out.push_back(k);
    }
    return out;
  }

 private:
  std::map<std::string, std::string> kv_;
  std::vector<std::string> positional_;
};

// "1,2" -> {1, 2}
inline std::vector<int> parse_id_list(const std::string& s) {
  std::vector<int> out;
  std::stringstream ss(s);
  std::string item;
  while (std::getline(ss, item, ',')) {
    char* end = nullptr;
    const long v = std::strtol(item.c_str(), &end, 10);
    if (item.empty() || !end || *end || v < 1 || v > 126) throw std::runtime_error("bad motor id '" + item + "' (1..126)");
    out.push_back(static_cast<int>(v));
  }
  if (out.empty()) throw std::runtime_error("empty --id list");
  return out;
}

}  // namespace cli
