#include "registry.h"

#include <algorithm>
#include <cstring>
#include <type_traits>

#include "roo_comms/internal/protocol_time.h"
#include "roo_comms/internal/storage_internal.h"

namespace roo_comms {
namespace radio {

namespace {

static_assert(std::is_trivially_copyable<Entry>::value &&
                  sizeof(Entry) == detail::kEntrySize,
              "Preserve the v1 catalog layout");
constexpr char kIdentity[] = "identity1";

bool Matches(const Identity& identity, const Entry& entry) {
  return entry.credentials.network.id == identity.network.id &&
         entry.credentials.network.forwarding == identity.network.forwarding &&
         entry.channel == identity.channel;
}

}  // namespace

const Entry* Registry::find(const Bytes<8>& id) const {
  for (const auto& e : entries_) {
    if (e.credentials.member.id == id) return &e;
  }
  return nullptr;
}

const Entry* Registry::device(const Address& mac) const {
  for (const auto& e : entries_) {
    if (e.device == mac) return &e;
  }
  return nullptr;
}

Read Registry::load(StorageSource source) {
  ready_ = false;
  identity_ = {};
  entries_.clear();
  if (source != StorageSource::CurrentInstallation) return Read::Error;
  std::vector<uint8_t> data;
  Read result = blobs_.read(kIdentity, data);
  if (result != Read::Ok) return result;
  if (data.size() != sizeof(identity_)) return Read::Error;
  memcpy(&identity_, data.data(), data.size());
  if (identity_.channel < 1 || identity_.channel > 14) return Read::Error;
  if (blobs_.read(detail::kBook, data) != Read::Ok || data.empty() ||
      data[0] != detail::kBookVersion ||
      (data.size() - 1) % sizeof(Entry) != 0) {
    return Read::Error;
  }
  for (size_t pos = 1; pos < data.size(); pos += sizeof(Entry)) {
    Entry e;
    memcpy(&e, data.data() + pos, sizeof(e));
    Journal journal;
    if (!detail::ValidPairing(e) || !Matches(identity_, e) ||
        device(e.device) != nullptr ||
        find(e.credentials.member.id) != nullptr ||
        !detail::ReadJournal(blobs_, e, journal) || journal.confirming != 0) {
      entries_.clear();
      return Read::Error;
    }
    entries_.push_back(e);
  }
  ready_ = true;
  return Read::Ok;
}

bool Registry::createHub(uint8_t channel) {
  if (channel == 0 || channel > 14 ||
      load(StorageSource::CurrentInstallation) != Read::Missing) {
    return false;
  }
  std::vector<uint8_t> book;
  Read r = blobs_.read(detail::kBook, book);
  if (r == Read::Error ||
      (r == Read::Ok && book != std::vector<uint8_t>{detail::kBookVersion})) {
    return false;
  }
  Identity id{};
  id.channel = channel;
  if (!detail::Random(id.network.id.data(), 8) ||
      !detail::Random(id.network.forwarding.data(), 32) ||
      !detail::Random(id.seed.data(), 32)) {
    return false;
  }
  uint8_t version = detail::kBookVersion;
  if (!blobs_.put(detail::kBook, &version, 1) ||
      !blobs_.put(kIdentity, &id, sizeof(id))) {
    return false;
  }
  return load(StorageSource::CurrentInstallation) == Read::Ok;
}

bool Registry::publish(const std::vector<Entry>& entries) {
  std::vector<uint8_t> bytes(1 + sizeof(Entry) * entries.size());
  bytes[0] = detail::kBookVersion;
  if (!entries.empty()) {
    memcpy(bytes.data() + 1, entries.data(), bytes.size() - 1);
  }
  if (!blobs_.put(detail::kBook, bytes.data(), bytes.size())) {
    ready_ = false;
    return false;
  }
  entries_ = entries;
  return true;
}

bool Registry::install(Entry e, bool replace, roo_time::WallTime utc) {
  if (!ready_ || !detail::ValidPairing(e) || !Matches(identity_, e) ||
      find(e.credentials.member.id) != nullptr) {
    return false;
  }
  const Entry* old = device(e.device);
  if (old != nullptr && !replace) return false;
  const Journal fresh = detail::PrepareJournal(e, old, utc);
  if (!detail::WriteJournal(blobs_, e, fresh)) {
    ready_ = false;
    return false;
  }
  std::vector<Entry> updated = entries_;
  if (old == nullptr) {
    updated.push_back(e);
  } else {
    updated[old - entries_.data()] = e;
  }
  return publish(updated);
}

bool Registry::remove(const Address& mac) {
  if (!ready_) return false;
  const Entry* found = device(mac);
  if (found == nullptr) return false;
  Address retired = found->device;
  std::vector<Entry> updated = entries_;
  updated.erase(updated.begin() + (found - entries_.data()));
  if (!publish(updated)) return false;
  detail::EraseJournals(blobs_, retired);
  return true;
}

bool Registry::reset() {
  if (!ready_) return false;
  std::vector<Entry> retained;
  std::vector<Address> retired;
  for (const auto& entry : entries_) {
    Profile profile;
    if (!DecodeProfile(entry.descriptor.data(), entry.descriptor_size,
                       entry.capabilities, profile)) {
      return false;
    }
    if (profile.descriptor.has_repeater()) {
      retained.push_back(entry);
    } else {
      retired.push_back(entry.device);
    }
  }
  if (!publish(retained)) return false;
  for (const auto& device : retired) {
    detail::EraseJournals(blobs_, device);
  }
  return true;
}

bool Registry::restore(const Bytes<8>& id, Journal& out) {
  const Entry* e = find(id);
  if (!ready_ || e == nullptr) return false;
  ready_ = detail::ReadJournal(blobs_, *e, out) && out.confirming == 0;
  return ready_;
}

bool Registry::save(const Bytes<8>& id, const Journal& j) {
  const Entry* e = find(id);
  if (!ready_ || e == nullptr) return false;
  ready_ = j.confirming == 0 && detail::WriteJournal(blobs_, *e, j);
  return ready_;
}

bool Registry::Cache(Entry& e, const Packet& proof, const Packet& final,
                     roo_time::WallTime expires) {
  if (proof.size != 76 || final.size != 164 ||
      !crypto::Hash(proof.bytes.data(), proof.size, e.proof_hash)) {
    return false;
  }
  std::copy_n(final.bytes.begin(), 164, e.final.begin());
  const uint64_t millis = detail::EncodeUtc(expires);
  for (unsigned i = 0; i < 8; ++i) e.expires[i] = millis >> (56 - 8 * i);
  return true;
}

bool Registry::recover(const Address& from, const Packet& proof,
                       roo_time::WallTime utc, Packet& final) const {
  const Entry* e = device(from);
  Commission m;
  if (!ready_ || e == nullptr || detail::EncodeUtc(utc) == 0 ||
      !Decode(proof, m) || m.step != Step::DeviceProof || m.device != from) {
    return false;
  }
  uint64_t end = 0;
  for (uint8_t v : e->expires) end = (end << 8) | v;
  const roo_time::WallTime expiry = detail::DecodeUtc(end);
  if (!expiry.isSet() || utc >= expiry || expiry - utc > roo_time::Minutes(2)) {
    return false;
  }
  Bytes<32> digest;
  if (!crypto::Hash(proof.bytes.data(), proof.size, digest) ||
      digest != e->proof_hash) {
    return false;
  }
  final.size = 164;
  std::copy(e->final.begin(), e->final.end(), final.bytes.begin());
  return true;
}

}  // namespace radio
}  // namespace roo_comms
