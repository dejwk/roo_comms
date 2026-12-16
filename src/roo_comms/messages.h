#pragma once

#include <array>

#include "comms.pb.h"

namespace roo_comms {

using Descriptor = roo::comms::PairingDescriptor;
using State = roo::comms::State;
using Command = roo::comms::Command;

/// Physical device address in ESP-NOW byte order.
using Address = std::array<uint8_t, 6>;

constexpr uint8_t kPower = 1;
constexpr uint8_t kActuator = 2;

/// Number of individually addressable binary outputs, or zero for sensors.
unsigned OutputCount(const Descriptor& descriptor);

/// Common framing and typed capabilities for one enrollment. An unknown
/// role keeps its numeric ID and has no typed descriptor.
struct Profile {
  Descriptor descriptor;
  uint32_t role = 0;
  uint8_t flags = 0;

  /// Whether this build understands the application semantics of the role.
  bool supported() const;
};

/// Optional power sample. Unknown source is represented by present = false.
struct PowerState {
  bool present = false;
  bool on_battery = false;
  uint16_t battery_mv = 0xffff;
  uint8_t battery_percent = 127;
};

/// Authenticated snapshot. has_ack distinguishes an initial zero from absence.
struct Snapshot {
  PowerState power;
  bool has_ack = false;
  uint32_t ack_id = 0;
  State state;
};

/// Result of a tracked read or remaining output goal.
enum class Outcome { Satisfied, Mismatch, Superseded, Unconfirmed, LocalError };

/// Current radio operation or the last completed one.
enum class RadioStatus {
  Idle,
  Pending,
  Recognized,
  PairingLost,
  Unconfirmed,
  LocalError,
  CommandCompleted
};

/// Requests a receipt for a report when no other check or renewal is pending.
enum class Check { None, IfDue, Now };

/// Default time between membership checks, measured from the last attempt.
constexpr roo_time::Duration kDefaultCheckInterval = roo_time::Minutes(5);

/// Default time allowed for a report, probe or command to complete.
constexpr roo_time::Duration kDefaultBudget = roo_time::Millis(550);

/// Default lifetime of a pairing generation before scheduled rotation.
constexpr roo_time::Duration kDefaultRotationInterval =
    roo_time::Hours(24 * 90);

}  // namespace roo_comms
