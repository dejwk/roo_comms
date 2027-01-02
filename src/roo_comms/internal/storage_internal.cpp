#include "roo_comms/internal/storage_internal.h"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstring>
#include <type_traits>
#include <vector>

#include "roo_comms/internal/protocol_time.h"

namespace roo_comms {
namespace radio {

namespace detail {

namespace {

static_assert(std::is_trivially_copyable<Pairing>::value &&
                  sizeof(Pairing) == 192 &&
                  offsetof(Pairing, descriptor) == 14 &&
                  offsetof(Pairing, credentials) == 79 &&
                  offsetof(Pairing, bank) == 191,
              "Preserve the v1 pairing layout");

static_assert(offsetof(Journal, outputs) == 104 &&
                  offsetof(Journal, lost) == 108,
              "Preserve the v1 journal offsets");
#if __BYTE_ORDER__ != __ORDER_LITTLE_ENDIAN__
#error "Persisted v1 records require a little-endian target."
#endif

// Two journal slots per MAC let replacement initialize counters before
// publishing new keys.
std::array<char, 14> JournalKey(const Address& device, uint8_t bank) {
  constexpr char digits[] = "0123456789abcdef";
  std::array<char, 14> key{};
  key[0] = bank == 0 ? 'a' : 'b';
  for (size_t i = 0; i < device.size(); ++i) {
    key[1 + i * 2] = digits[device[i] >> 4];
    key[2 + i * 2] = digits[device[i] & 15];
  }
  return key;
}

bool ValidJournal(const Journal& j) {
  return j.initialized == 1 && j.lost <= 1 && j.staged <= 1 &&
         j.confirming <= 1 && j.answered_attempt <= 2 &&
         j.last_checked <= j.last_state && j.observed <= 1 && j.unused == 0;
}

}  // namespace

bool ValidPairing(const Pairing& e) {
  Profile p;
  return e.channel >= 1 && e.channel <= 14 && e.bank <= 1 && e.profile(p);
}

Journal PrepareJournal(Pairing& pairing, const Pairing* previous,
                       roo_time::WallTime utc) {
  pairing.bank = previous == nullptr ? 0 : 1 - previous->bank;
  Journal fresh{};
  fresh.initialized = 1;
  fresh.installed_utc = EncodeUtc(utc);
  auto& root = pairing.credentials.member.root;
  fresh.root = root;
  crypto::Wipe(root.data(), root.size());
  return fresh;
}

bool ReadJournal(Blobs& blobs, const Pairing& pairing, Journal& out) {
  const auto key = JournalKey(pairing.device, pairing.bank);
  const auto& id = pairing.credentials.member.id;
  std::vector<uint8_t> data;
  if (blobs.read(key.data(), data) != Read::Ok ||
      data.size() != id.size() + sizeof(Journal) ||
      !std::equal(id.begin(), id.end(), data.begin())) {
    return false;
  }
  memcpy(&out, data.data() + id.size(), sizeof(out));
  return ValidJournal(out);
}

bool WriteJournal(Blobs& blobs, const Pairing& pairing, const Journal& state) {
  if (!ValidJournal(state)) return false;
  const auto key = JournalKey(pairing.device, pairing.bank);
  const auto& id = pairing.credentials.member.id;
  Bytes<8 + sizeof(Journal)> data{};
  std::copy(id.begin(), id.end(), data.begin());
  memcpy(data.data() + id.size(), &state, sizeof(state));
  return blobs.put(key.data(), data.data(), data.size());
}

void EraseJournals(Blobs& blobs, const Address& device) {
  for (uint8_t bank : {0, 1}) {
    blobs.erase(JournalKey(device, bank).data());
  }
}

}  // namespace detail
}  // namespace radio
}  // namespace roo_comms
