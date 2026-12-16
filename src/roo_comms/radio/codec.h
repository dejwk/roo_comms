#pragma once
#include "comms.pb.h"
#include "roo_comms/radio/crypto.h"

namespace roo_comms {
namespace radio {
using Descriptor = roo::comms::PairingDescriptor;
using State = roo::comms::State;
using Command = roo::comms::Command;
using Body = Bytes<208>;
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

/// Validates a complete descriptor and the independent Discover flags.
bool DecodeProfile(const uint8_t* data, size_t size, uint8_t flags,
                   Profile& profile);

/// Writes one Command, including its encrypted zero padding.
bool EncodeCommand(const Profile& profile, const Command& cmd, Body& body,
                   size_t& size);

/// Requires exactly one known operation with no unknown fields.
bool DecodeCommand(const Profile& profile, const Body& body, size_t size,
                   Command& cmd);

/// Writes common fields, one typed snapshot and minimal padding.
bool EncodeState(const Profile& profile, const Snapshot& sample, Body& body,
                 size_t& size);

/// Checks framing, capabilities and values before exposing a snapshot.
bool DecodeState(const Profile& profile, const Body& body, size_t size,
                 Snapshot& sample);

}  // namespace radio
}  // namespace roo_comms
