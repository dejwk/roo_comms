#pragma once

#include "roo_comms/internal/protocol_time.h"
#include "roo_comms/messages.h"
#include "roo_time.h"

namespace roo_comms {

/// Tracks a binary condition on a monotonic clock. Use zero
/// hold for level inputs and the enrolled interval for motion or vibration.
/// Supply elapsed sleep time as part of the clock if retaining this object.
class BinaryReports {
 public:
  /// Configures the retrigger interval and periodic refresh cadence.
  explicit BinaryReports(roo_time::Duration hold = {},
                         roo_time::Duration refresh = roo_time::Minutes(5))
      : hold_(hold), refresh_(refresh) {}

  /// Emits one explicit snapshot for startup, changes and periodic recovery.
  /// For a latched input, pass true for each detection event.
  bool sample(roo_time::Uptime now, bool asserted, State& state) {
    if (asserted) until_ = radio::detail::Deadline(now, hold_);
    bool active = hold_ <= roo_time::Duration() ? asserted : now < until_;
    if (sent_ && active == active_ && now < refresh_at_) return false;
    sent_ = true;
    active_ = active;
    refresh_at_ = radio::detail::Deadline(now, refresh_);
    state.mutable_binary_sensor()->set_active(active);
    return true;
  }

  /// Returns the next required wake for a refresh or hold expiry.
  roo_time::Uptime deadline() const {
    return active_ && hold_ > roo_time::Duration() && until_ < refresh_at_
               ? until_
               : refresh_at_;
  }

 private:
  roo_time::Duration hold_;
  roo_time::Duration refresh_;
  roo_time::Uptime refresh_at_;
  roo_time::Uptime until_;
  bool sent_ = false;
  bool active_ = false;
};

}  // namespace roo_comms
