#pragma once

#include "blobs.h"
#include "roo_comms/internal/endpoint.h"
#include "roo_comms/internal/pairing.h"

namespace roo_comms {
namespace radio {

/// A terminal or repeater's single local pairing. Serialize access on one task.
class PairingStore {
 public:
  /// Stores the pairing and journal in the caller-owned @p blobs.
  explicit PairingStore(Blobs& blobs) : blobs_(blobs) {}

  PairingStore(const PairingStore&) = delete;
  PairingStore& operator=(const PairingStore&) = delete;

  /// Restores the pairing and its journal. Empty storage is ready to pair.
  Read load(StorageSource source);

  /// A failed load or write disables the store until a successful load.
  bool ready() const { return ready_; }

  /// Returns null when disabled or unpaired. Reacquire after changes.
  const Pairing* current() const {
    return ready_ && journal_.initialized == 1 ? &pairing_ : nullptr;
  }

  /// Last committed journal for current(). Only valid while paired.
  const Journal& journal() const { return journal_; }

  /// Atomically replaces the local pairing with fresh credentials and counters.
  bool install(Pairing pairing);

  /// Retires the local pairing without changing the device PIN. Requires a
  /// successful load. An already empty store needs no write.
  bool forget();

  /// Rejects writes from an endpoint whose pairing was replaced.
  bool save(const Bytes<8>& id, const Journal& state);

 private:
  Blobs& blobs_;
  Pairing pairing_{};
  Journal journal_{};
  bool ready_ = false;
};

}  // namespace radio
}  // namespace roo_comms
