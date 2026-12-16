#pragma once

#include <stdint.h>

#include "roo_time.h"

namespace roo_comms {
namespace radio {
namespace detail {

/// Converts v1 Unix milliseconds to a clock sample. Zero and values outside
/// the signed microsecond range supply no time, even on a valid receipt.
inline roo_time::WallTime DecodeUtc(uint64_t millis) {
  if (millis == 0 || millis > INT64_MAX / 1000) {
    return roo_time::WallTime::Unset();
  }
  return roo_time::WallTime::SinceEpoch(roo_time::Millis(millis));
}

/// Encodes a trusted instant for v1 wire and storage records. Discard
/// submillisecond precision and reserve zero for an unavailable clock.
inline uint64_t EncodeUtc(roo_time::WallTime utc) {
  if (!utc.isSet() || utc <= roo_time::WallTime::Epoch()) return 0;
  return utc.sinceEpoch().inMillis();
}

/// Disables restart recovery if the deadline cannot be represented.
inline roo_time::WallTime RecoveryExpiry(roo_time::WallTime utc,
                                         roo_time::Duration remaining) {
  if (EncodeUtc(utc) == 0 || remaining <= roo_time::Duration() ||
      remaining > roo_time::Duration::Max() - utc.sinceEpoch()) {
    return roo_time::WallTime::Unset();
  }
  return utc + remaining;
}

}  // namespace detail
}  // namespace radio
}  // namespace roo_comms
