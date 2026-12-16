#pragma once

#include <vector>

#include "blobs.h"
#include "roo_comms/internal/endpoint.h"
#include "roo_comms/internal/pairing.h"
#include "roo_time.h"

namespace roo_comms {
namespace radio {

/// Hub recovery record, persisted independently from the membership catalog.
struct Identity {
  Network network{};
  Bytes<32> seed{};
  uint8_t channel = 0;
};

/// Active enrollment and exact receipt for recovery of a lost final pairing
/// message.
struct Entry : Pairing {
  Bytes<32> proof_hash{};
  Bytes<164> final{};
  Bytes<8> expires{};
};

/// Owns the authoritative membership catalog. Serialize all access on one task.
/// After HubStation::begin(), mutate the catalog only through the station.
/// If storage is reloaded, restart the station before resuming dispatch.
class Registry {
 public:
  /// Binds to a private namespace in @p blobs.
  explicit Registry(Blobs& blobs) : blobs_(blobs) {}

  Registry(const Registry&) = delete;
  Registry& operator=(const Registry&) = delete;

  /// Loads and checks every active record. Specify the externally known origin
  /// of the head records. A raw restore or unknown origin disables the
  /// registry.
  Read load(StorageSource source);

  /// Creates a new installation in empty storage. Requires a legal radio
  /// channel.
  bool createHub(uint8_t channel);

  /// True only when an authoritative catalog was successfully loaded or
  /// committed.
  bool ready() const { return ready_; }

  /// Returns the separately stored hub recovery identity.
  const Identity& identity() const { return identity_; }

  /// Returns the current catalog. Reacquire references after catalog mutations.
  const std::vector<Entry>& entries() const { return entries_; }

  /// Finds the current member by pairing ID.
  const Entry* find(const Bytes<8>& id) const;

  /// Finds the current enrollment at a station MAC.
  const Entry* device(const Address& mac) const;

  /// Atomically installs an approved replacement and a fresh counter journal.
  bool install(Entry entry, bool replace,
               roo_time::WallTime utc = roo_time::WallTime::Unset());

  /// Retires a pairing. It can subsequently receive signed absence.
  bool remove(const Address& mac);

  /// Atomically retires terminal memberships while keeping enrolled repeaters.
  bool reset();

  /// Loads a member journal, suspending the registry on an inconsistent record.
  bool restore(const Bytes<8>& id, Journal& out);

  /// Commits journal state only while its pairing is still active.
  bool save(const Bytes<8>& id, const Journal& state);

  /// Stores a final enrollment and the verified proof fingerprint with trusted
  /// UTC expiry.
  static bool Cache(Entry& entry, const Packet& proof, const Packet& final,
                    roo_time::WallTime expires);

  /// Replays a cached enrollment only for an active member, matching proof and
  /// trustworthy UTC.
  bool recover(const Address& from, const Packet& proof, roo_time::WallTime utc,
               Packet& final) const;

 private:
  bool publish(const std::vector<Entry>& entries);
  Blobs& blobs_;
  Identity identity_{};
  std::vector<Entry> entries_;
  bool ready_ = false;
};

}  // namespace radio
}  // namespace roo_comms
