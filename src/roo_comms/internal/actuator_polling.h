#pragma once

#include "roo_comms/hub/hub_events.h"

namespace roo_comms {
namespace radio {
namespace detail {

/// Checks the hub's millisecond timing bounds. Disabled polling ignores jitter.
inline bool ValidPolling(const HubOptions& options) {
  const roo_time::Duration interval = options.poll_interval;
  return interval == roo_time::Duration() ||
         (interval >= roo_time::Seconds(2) && interval <= roo_time::Hours(24) &&
          interval.inMicros() % 1000 == 0 && options.poll_jitter_percent <= 50);
}

/// Maps a 32-bit draw to [0, T) initially and [T-J, T+J] thereafter.
/// T is the validated interval in milliseconds. Round J down to whole ms.
inline roo_time::Duration PollDelay(const HubOptions& options, bool initial,
                                    uint32_t draw) {
  const uint64_t interval = options.poll_interval.inMillis();
  const uint64_t jitter = interval * options.poll_jitter_percent / 100;
  const uint64_t first = initial ? 0 : interval - jitter;
  const uint64_t width = initial ? interval : 2 * jitter + 1;
  return roo_time::Millis(first + ((draw * width) >> 32));
}

}  // namespace detail
}  // namespace radio
}  // namespace roo_comms
