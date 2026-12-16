#pragma once

#include "roo_comms/messages.h"
#include "roo_time.h"

namespace roo_comms {

/// Ready invites the application to take a fresh sample. Error indicates a
/// storage or radio startup failure. Incompatible keeps the old credentials
/// disabled until the owner pairs again or explicitly calls forget().
enum class DeviceState {
  Startup,
  Unpaired,
  Pairing,
  Ready,
  Incompatible,
  Error
};

/// Local device callbacks on the station task. Defer reentrant mutations.
class DeviceEvents {
 public:
  virtual ~DeviceEvents() = default;

  /// Samples common power information for a local State.
  virtual PowerState powerState() { return {}; }

  /// Supplies available meter readings before the endpoint sets the switch.
  virtual void plugMeasurements(roo::comms::SmartPlugState&) {}

  /// Supplies available measurements before replying to a custom device read.
  virtual void customMeasurements(roo::comms::CustomState&) {}

  /// Receives authenticated UTC, local monotonic receipt time and the time
  /// elapsed since the matching transmission attempt.
  virtual void hubTime(roo_time::WallTime utc, roo_time::Uptime received_at,
                       roo_time::Duration elapsed) {}

  /// Applies and, on restart, reconciles the local relay output state.
  virtual bool apply(uint32_t) { return false; }

  /// Announces the opening or closing of the pairing window.
  virtual void pairingChanged(bool active) {}

  /// Announces transitions such as receipt, timeout and pairing loss.
  virtual void statusChanged(RadioStatus status) {}

  /// Signals that all enqueued frames completed locally.
  virtual void transmitDrained() {}

  /// Reports that credentials were installed.
  virtual void enrolled(const Address&) {}

  /// Reports a successful local removal of an existing pairing.
  virtual void unpaired() {}
};

}  // namespace roo_comms
