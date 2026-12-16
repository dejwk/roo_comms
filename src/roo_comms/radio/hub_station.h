#pragma once
#include <memory>
#include <vector>

#include "registry.h"
#include "station.h"

namespace roo_comms {
namespace radio {
/// Public selection token. Retain the exact bytes for approval, including
/// unrecognized additions. A new transaction nonce alone preserves this token.
struct Selection {
  uint8_t pin_profile = 0;
  uint8_t capabilities = 0;
  uint8_t size = 0;
  Bytes<64> descriptor{};
};

/// Application hooks. Run on the caller's task and defer reentrant station
/// mutations.
class HubEvents {
 public:
  virtual ~HubEvents() = default;

  /// Presents the MAC, descriptor, and replacement status for explicit
  /// approval.
  virtual void candidate(const Address&, const Profile&, const Selection&,
                         bool) {}

  /// Clears any partially entered PIN for a stale, expired or disallowed
  /// selection.
  virtual void selectionCleared(const Address&) {}

  /// Reports a new supported snapshot. A null acknowledgment indicates a
  /// sensor.
  virtual void state(const Address&, uint32_t sequence, const uint32_t* ack_id,
                     const PowerState&, const State&) {}

  /// Receives each committed power observation, including from unknown roles.
  virtual void powerStateReceived(const Address&, uint32_t generation,
                                  uint32_t sequence, const PowerState&) {}

  /// Reports one result with the remaining goal mask and any mismatched bits.
  virtual void commandFinished(const Address&, uint32_t id, Outcome,
                               uint32_t remaining, uint32_t different) {}

  /// Announces the initial catalog and each committed membership change.
  virtual void devicesChanged() {}

  /// Reports that credentials were installed.
  virtual void enrolled(const Address&) {}
};

/// Admission and key maintenance settings for a hub.
struct HubOptions {
  uint8_t minimum_pin = ROO_COMMS_HUB_MIN_PIN_DIGITS;
  uint32_t rotation_days = 90;
};

/// Manages admission, commands and report delivery for a hub.
class HubStation final : public Station {
 public:
  /// Uses the loaded hub @p registry and legal channel range on @p link.
  /// @p events receives authenticated reports and admission requests.
  HubStation(Registry& registry, Link& link, HubEvents& events,
             HubOptions options = {});
  ~HubStation() override;

  bool begin() override;
  void cancel() override;

  /// Returns the endpoint for an enrolled MAC, or nullptr.
  const Endpoint* endpoint(const Address& device) const;

  /// Returns the latest durable actuator bitmap for @p device, if known.
  /// This can predate a restart or rotation. Never use it as a fresh receipt.
  std::optional<uint32_t> lastOutputs(const Address& device) const;

  /// Opens the hub admission window after user interaction.
  bool openPairing();

  /// Approves the displayed candidate. Replacement needs explicit consent.
  bool approve(const Address& device, const Selection& displayed,
               const char* digits, size_t length, bool replace = false);

  /// Returns the assigned Command ID for @p device or zero on local failure.
  uint32_t command(const Address& device, const Command& message,
                   uint16_t budget_ms = 550);

  /// Waits for the initial local transmission, up to 100 ms within the
  /// command budget. Returns the command ID on success or zero on failure.
  /// A timeout leaves delivery uncertain. Retries and the actuator's response
  /// are asynchronous. Observe commandFinished() for the remote outcome.
  uint32_t commandAndWait(const Address& device, const Command& message,
                          uint16_t budget_ms = 550);

  /// Removes an enrollment and any active approval for it.
  bool remove(Address device);

  /// Resets terminal memberships while retaining repeaters and recovery
  /// identity.
  bool reset();

 private:
  void onTimer(uint64_t now) override;
  uint64_t deadline() const override;

  struct Peer;
  struct Approval;
  struct Candidate;

  uint32_t startCommand(const Address& device, const Command& message,
                        uint16_t budget_ms, bool wait);

  Peer* lookup(const Address& device) const;
  uint8_t channel() const override { return registry_.identity().channel; }
  bool storageReady() const override { return registry_.ready(); }
  bool attach(const Entry& entry);
  void retire(const Address& device);

  void commission(uint64_t now, uint64_t utc, const Address& from,
                  const Address& dest, uint8_t channel, const Packet& packet,
                  const Commission& message) override;

  void data(uint64_t now, uint64_t utc, const Packet& packet) override;

  Registry& registry_;
  HubEvents& events_;
  HubOptions options_;
  std::vector<std::unique_ptr<Peer>> peers_;
  std::vector<std::unique_ptr<Candidate>> candidates_;
  AbsenceResponder absence_;
};

}  // namespace radio
}  // namespace roo_comms
