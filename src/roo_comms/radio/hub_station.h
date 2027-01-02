#pragma once

#include <memory>
#include <optional>
#include <vector>

#include "registry.h"
#include "roo_comms/hub/hub_events.h"
#include "roo_time.h"
#include "station.h"

namespace roo_comms {
namespace radio {

/// Manages admission, commands and report delivery for a hub.
class HubStation final : public Station {
 public:
  /// Uses the loaded hub @p registry and legal channel range on @p link.
  /// @p events receives authenticated reports and admission requests.
  HubStation(Registry& registry, Link& link, HubEvents& events,
             HubOptions options = {});
  ~HubStation() override;

  /// Restores enrolled peers and selects the channel in the loaded registry.
  bool begin() override;

  /// Closes admission and clears every pending selection and PIN.
  void cancel() override;

  /// Returns the endpoint for an enrolled MAC, or nullptr.
  const Endpoint* endpoint(const Address& device) const;

  /// Returns the latest durable actuator bitmap for @p device, if known.
  /// This can predate a restart or rotation. Never use it as a fresh receipt.
  std::optional<uint32_t> lastOutputs(const Address& device) const;

  /// Opens the hub admission window after user interaction.
  bool openPairing();

  /// Approves the displayed candidate. Replacement needs explicit consent.
  bool approve(const PairingSelection& displayed, const char* digits,
               size_t length, bool replace = false);

  /// Returns an ID for @p device. A local failure returns an invalid ID.
  CommandId command(const Address& device, const Command& message,
                    roo_time::Duration budget = kDefaultBudget);

  /// Waits for the initial local transmission, up to 100 ms within the
  /// command budget. Returns an invalid ID on local failure.
  /// A timeout leaves delivery uncertain. Retries and the actuator's response
  /// are asynchronous. Observe commandFinished() for the remote outcome.
  CommandId commandAndWait(const Address& device, const Command& message,
                           roo_time::Duration budget = kDefaultBudget);

  /// Removes an enrollment and any active approval for it.
  bool remove(Address device);

  /// Resets terminal memberships while retaining repeaters and recovery
  /// identity.
  bool reset();

 private:
  void onTimer(roo_time::Uptime now) override;
  roo_time::Uptime deadline() const override;

  struct Peer;
  struct Approval;
  struct Candidate;

  CommandId startCommand(const Address& device, const Command& message,
                         roo_time::Duration budget, bool wait);

  Peer* lookup(const Address& device) const;
  uint8_t channel() const override { return registry_.identity().channel; }
  bool storageReady() const override { return registry_.ready(); }
  bool attach(const Entry& entry);
  void retire(const Address& device);

  bool recoverEnrollment(roo_time::Uptime now, roo_time::WallTime utc,
                         const Address& from, const Packet& p, Packet& out);

  void sendReady(const Commission& m, uint8_t channel);

  void discover(Candidate* cand, const Packet& p, const Commission& m);

  void commission(roo_time::Uptime now, roo_time::WallTime utc,
                  const Address& from, const Address& dest, uint8_t channel,
                  const Packet& packet, const Commission& message) override;

  void data(roo_time::Uptime now, roo_time::WallTime utc,
            const Packet& packet) override;

  Registry& registry_;
  HubEvents& events_;
  HubOptions options_;
  std::vector<std::unique_ptr<Peer>> peers_;
  std::vector<std::unique_ptr<Candidate>> candidates_;
  AbsenceResponder absence_;
};

}  // namespace radio
}  // namespace roo_comms
