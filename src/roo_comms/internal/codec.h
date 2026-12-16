#pragma once

#include "roo_comms/internal/crypto.h"
#include "roo_comms/messages.h"

namespace roo_comms {
namespace radio {

using Body = Bytes<208>;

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
