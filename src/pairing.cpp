#include "hts2/pairing.hpp"

namespace hts2 {

Pairing pair_replies(const std::vector<double>& sent_us, const std::vector<double>& rx_us, double min_latency_us,
                     size_t window) {
  const size_t n = sent_us.size(), m = rx_us.size();
  Pairing p;
  p.request_of_reply.assign(m, -1);
  p.request_answered.assign(n, false);
  if (window == 0) window = 1;

  // Could replies j, j+1, ... (up to `window`) answer requests k, k+1, ... (no further loss assumed;
  // a further loss only makes the real pairing more causal than this test)?
  auto causal = [&](size_t j, size_t k) {
    for (size_t t = 0; t < window && j + t < m; t++) {
      if (k + t >= n) return false;
      if (rx_us[j + t] - sent_us[k + t] < min_latency_us) return false;
    }
    return true;
  };

  size_t skips_left = n > m ? n - m : 0;
  size_t i = 0;
  for (size_t j = 0; j < m; j++) {
    while (skips_left > 0 && i + 1 < n && causal(j, i + 1)) {
      i++;  // request i - 1 lost
      skips_left--;
    }
    if (i >= n || rx_us[j] - sent_us[i] < min_latency_us) {
      p.unexpected++;  // too early for the oldest open request: not an answer to any of them
      continue;
    }
    p.request_of_reply[j] = static_cast<int64_t>(i);
    p.request_answered[i] = true;
    i++;
  }
  for (size_t k = 0; k < n; k++) {
    if (!p.request_answered[k]) p.lost++;
  }
  return p;
}

}  // namespace hts2
