#include "pairing_store.h"

#include <cstring>
#include <vector>

#include "roo_comms/internal/storage_internal.h"

namespace roo_comms {
namespace radio {

Read PairingStore::load(StorageSource source) {
  ready_ = false;
  pairing_ = {};
  journal_ = {};
  if (source != StorageSource::CurrentInstallation) return Read::Error;
  std::vector<uint8_t> data;
  const Read result = blobs_.read(detail::kBook, data);
  if (result == Read::Error) return Read::Error;
  if (result == Read::Ok) {
    if (data.empty() || data[0] != detail::kBookVersion ||
        (data.size() != 1 && data.size() != 1 + detail::kEntrySize)) {
      return Read::Error;
    }
    if (data.size() > 1) {
      memcpy(&pairing_, data.data() + 1, sizeof(pairing_));
      if (!detail::ValidPairing(pairing_) ||
          !detail::ReadJournal(blobs_, pairing_, journal_) ||
          journal_.staged != 0) {
        return Read::Error;
      }
    }
  }
  ready_ = true;
  return Read::Ok;
}

bool PairingStore::install(Pairing pairing) {
  if (!ready_ || !detail::ValidPairing(pairing)) return false;
  const Pairing* old = current();
  if (old != nullptr &&
      (old->device != pairing.device ||
       old->credentials.member.id == pairing.credentials.member.id)) {
    return false;
  }
  const Journal fresh =
      detail::PrepareJournal(pairing, old, roo_time::WallTime::Unset());
  Bytes<1 + detail::kEntrySize> data{};
  data[0] = detail::kBookVersion;
  memcpy(data.data() + 1, &pairing, sizeof(pairing));
  if (!detail::WriteJournal(blobs_, pairing, fresh) ||
      !blobs_.put(detail::kBook, data.data(), data.size())) {
    ready_ = false;
    return false;
  }
  pairing_ = pairing;
  journal_ = fresh;
  return true;
}

bool PairingStore::forget() {
  if (!ready_) return false;
  if (current() == nullptr) return true;
  // Commit an empty catalog first. A reset during cleanup must never select
  // an old journal, and a failed commit must leave both slots intact.
  if (!blobs_.put(detail::kBook, &detail::kBookVersion, 1)) {
    ready_ = false;
    return false;
  }
  const Address device = pairing_.device;
  pairing_ = {};
  journal_ = {};
  detail::EraseJournals(blobs_, device);
  return true;
}

bool PairingStore::save(const Bytes<8>& id, const Journal& state) {
  if (current() == nullptr || pairing_.credentials.member.id != id) {
    return false;
  }
  if (state.staged != 0 || !detail::WriteJournal(blobs_, pairing_, state)) {
    ready_ = false;
    return false;
  }
  journal_ = state;
  return true;
}

}  // namespace radio
}  // namespace roo_comms
