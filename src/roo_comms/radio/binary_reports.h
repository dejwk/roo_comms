#pragma once
#include "roo_comms/radio/codec.h"
namespace roo_comms {
namespace radio {

/// Tracks a binary condition on a monotonic millisecond clock. Use zero
/// hold for level inputs and the enrolled interval for motion or vibration.
/// Supply elapsed sleep time as part of the clock if retaining this object.
class BinaryReports {
 public:
  /// Configures the retrigger interval and periodic refresh cadence.
  explicit BinaryReports(uint32_t hold_ms = 0, uint32_t refresh_ms = 300000)
      : hold_ms_(hold_ms), refresh_ms_(refresh_ms) {}

  /// Emits one explicit snapshot for startup, changes and periodic recovery.
  /// For a latched input, pass true for each detection event.
  bool sample(uint64_t now, bool asserted, State& state) {
    if (asserted) until_ = now + hold_ms_;
    bool active = hold_ms_ == 0 ? asserted : now < until_;
    if (sent_ && active == active_ && now < refresh_at_) return false;
    sent_ = true;
    active_ = active;
    refresh_at_ = now + refresh_ms_;
    state.mutable_binary_sensor()->set_active(active);
    return true;
  }

  /// Returns the next required wake for a refresh or hold expiry.
  uint64_t deadline() const {
    return active_ && hold_ms_ != 0 && until_ < refresh_at_ ? until_
                                                            : refresh_at_;
  }

 private:
  uint32_t hold_ms_;
  uint32_t refresh_ms_;
  uint64_t refresh_at_ = 0;
  uint64_t until_ = 0;
  bool sent_ = false;
  bool active_ = false;
};

}  // namespace radio
}  // namespace roo_comms
