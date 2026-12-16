#pragma once

#include <stdint.h>

#include "roo_time.h"

namespace roo_comms {
namespace radio {

/// Returns a deterministic timestamp relative to the test's boot time.
inline roo_time::Uptime At(int64_t millis) {
  return roo_time::Uptime::Start() + roo_time::Millis(millis);
}

}  // namespace radio
}  // namespace roo_comms
