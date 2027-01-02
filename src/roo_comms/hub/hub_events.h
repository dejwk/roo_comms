#pragma once

#include <array>

#include "roo_comms/config.h"
#include "roo_comms/messages.h"
#include "roo_time.h"

namespace roo_comms {

/// Public selection token. Retain the exact bytes for approval, including
/// unrecognized additions. A new transaction nonce alone preserves this token.
struct PairingSelection {
  Address device{};
  bool replacement = false;
  uint8_t pin_profile = 0;
  uint8_t capabilities = 0;
  uint8_t size = 0;
  std::array<uint8_t, 64> descriptor{};
};

/// Identifies a command across enrollment changes and key rotations.
struct CommandId {
  std::array<uint8_t, 8> pairing{};
  uint32_t generation = 0;
  uint32_t sequence = 0;

  /// True if the hub accepted the initial send.
  bool valid() const { return sequence != 0; }

  /// Matches the exact command, even when a sequence number is reused.
  bool operator==(const CommandId& other) const {
    return pairing == other.pairing && generation == other.generation &&
           sequence == other.sequence;
  }
};

/// Application hooks. Run on the caller's task and defer reentrant station
/// mutations.
class HubEvents {
 public:
  virtual ~HubEvents() = default;

  /// Displays @p profile. Keep a copy of @p selection per device for approve().
  virtual void candidate(const PairingSelection& selection,
                         const Profile& profile) {}

  /// Clears any partially entered PIN for a stale, expired or disallowed
  /// selection.
  virtual void selectionCleared(const Address&) {}

  /// Delivers the complete authenticated snapshot, including power and the
  /// optional acknowledgment, for one sequence in the current generation.
  virtual void state(const Address&, uint32_t sequence, const Snapshot&) {}

  /// Receives each committed power observation, including from unknown roles.
  virtual void powerStateReceived(const Address&, uint32_t generation,
                                  uint32_t sequence, const PowerState&) {}

  /// Builds a read-only background command for a direct HubStation user.
  /// Return false to stop polling this enrollment until reattachment. Hub
  /// uses its device adapter instead. Do not reenter the station here.
  virtual bool makePollCommand(const Address& device, Command& out) const {
    return false;
  }

  /// Reports one result with the remaining goal mask and any mismatched bits.
  virtual void commandFinished(const Address&, CommandId id, Outcome,
                               uint32_t remaining, uint32_t different) {}

  /// Announces the initial catalog and each committed membership change.
  virtual void devicesChanged() {}

  /// Reports that credentials were installed.
  virtual void enrolled(const Address&) {}
};

/// Admission, key maintenance and background polling settings for a hub.
struct HubOptions {
  uint8_t minimum_pin = ROO_COMMS_HUB_MIN_PIN_DIGITS;

  /// Nonnegative key lifetime. Zero disables calendar rotation only.
  roo_time::Duration rotation_interval = kDefaultRotationInterval;

  /// Mean interval between background actuator reads. Zero disables polling.
  /// Use whole milliseconds from 2 seconds through 24 hours. Each actuator
  /// starts at a random offset. Manual refreshes leave this schedule intact.
  roo_time::Duration poll_interval = {};

  /// Randomize each repeat delay by up to this percentage in either direction.
  /// Accepts 0 through 50 when polling is enabled. Invalid timing fails
  /// begin().
  uint8_t poll_jitter_percent = 20;
};

}  // namespace roo_comms
