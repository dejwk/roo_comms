#pragma once

#include "roo_comms/device/device_events.h"
#include "roo_comms/device/state_signaler.h"
#include "roo_time.h"

namespace roo_comms {
namespace radio {

class PairingStore;
class TerminalStation;

namespace detail {

/// Returns the local pairing state. A missed probe leaves enrollment intact.
DeviceState StationState(const TerminalStation& station,
                         const PairingStore& store);

/// Tracks the state presented to the application and its optional indicator.
/// The owner schedules the next update, so a sleeping sensor can share its
/// existing report timer.
class PairingState {
 public:
  /// Borrows @p signaler for the lifetime of the owner. Null disables LEDs.
  explicit PairingState(StateSignaler* signaler) : signaler_(signaler) {}

  /// Returns the last state reached after any enrollment indication.
  DeviceState current() const { return current_; }

  /// Returns the same optional output for device-specific report feedback.
  StateSignaler* signaler() const { return signaler_; }

  /// Starts the success indication for a newly installed enrollment.
  void enrolled(roo_time::Uptime now);

  /// Returns true on a state change. Delay Ready until the success indication
  /// ends. A new pairing window, loss of pairing or error interrupts it.
  bool transition(DeviceState next, roo_time::Uptime now);

  /// Returns when to retry Ready, or Uptime::Max() when idle.
  roo_time::Uptime deadline() const { return paired_until_; }

 private:
  StateSignaler* signaler_;
  DeviceState current_ = DeviceState::Startup;
  roo_time::Uptime paired_until_ = roo_time::Uptime::Max();
};

}  // namespace detail
}  // namespace radio
}  // namespace roo_comms
