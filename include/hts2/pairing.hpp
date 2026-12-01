// Pair the replies of one motor with its requests AFTER a pipelined run (2026-12-01).
//
// The bus carries no sequence number: a reply says which motor sent it, not which request it answers.
// The motor answers in order, so pairing is FIFO, except that a request whose reply was lost must be
// skipped.  Pairing on the fly (oldest open request) cannot tell a lost reply from a late one: after one
// loss every later reply is paired with the request one tick older, latency and age read one period too
// high for the rest of the run.  Offline, the number of lost replies is known (requests - replies) and
// the whole timeline is visible, so:
//
//   reply j normally answers the oldest open request i.  It skips request i (= i was lost) when, for the
//   next `window` replies, every reply would still come >= min_latency_us after its request with the
//   skip applied (causal), and skips are left (at most requests - replies in total).
//
// A late batch (USB hiccup: several replies arrive together) is not mistaken for a loss: skipping would
// make the last replies of the batch arrive before their requests.  The rule can be fooled only by a
// latency above (period + min_latency_us) sustained over the whole window while replies are missing.
// Nothing here affects control: the loop always uses the newest reply as the motor state.
#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

namespace hts2 {

struct Pairing {
  std::vector<int64_t> request_of_reply;  // per reply: index into the requests, -1 = no request fits
  std::vector<bool> request_answered;     // per request
  uint64_t lost = 0;                      // requests without a reply
  uint64_t unexpected = 0;                // replies without a request
};

// sent_us / rx_us: times in microseconds on one clock, each non-decreasing.
Pairing pair_replies(const std::vector<double>& sent_us, const std::vector<double>& rx_us, double min_latency_us,
                     size_t window = 20);

}  // namespace hts2
