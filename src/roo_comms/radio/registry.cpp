#include "registry.h"

#include <algorithm>
#include <cstring>
#include <type_traits>

#include "roo_prefs/transaction.h"
namespace roo_comms {
namespace radio {
namespace {
static_assert(sizeof(Entry) ==
                  sizeof(Address) * 2 + 2 + 64 + 1 + 112 + 1 + 32 + 164 + 8,
              "Catalog format requires byte-aligned fields");
constexpr char kBook[] = "members1";
constexpr char kIdentity[] = "identity1";
// Two journal slots per MAC let replacement initialize counters before
// publishing new keys.
Bytes<14> JournalKey(const Entry& e) {
  constexpr char digits[] = "0123456789abcdef";
  Bytes<14> key{};
  key[0] = e.bank == 0 ? 'a' : 'b';
  for (size_t i = 0; i < 6; ++i) {
    key[1 + i * 2] = digits[e.device[i] >> 4];
    key[2 + i * 2] = digits[e.device[i] & 15];
  }
  return key;
}

bool ValidEntry(const Entry& e) {
  Profile p;
  return e.channel >= 1 && e.channel <= 14 && e.bank <= 1 &&
         DecodeProfile(e.descriptor.data(), e.descriptor_size, e.capabilities,
                       p);
}
}  // namespace
Read PreferenceBlobs::read(const char* key, std::vector<uint8_t>& out) {
  roo_prefs::Transaction t(collection_,
                           roo_prefs::Transaction::Mode::kReadOnly);
  if (!t.active()) {
    return t.beginResult() == roo_prefs::Store::BeginResult::kNotFound
               ? Read::Missing
               : Read::Error;
  }
  size_t len = 0;
  auto result = t.store().readBytesLength(key, &len);
  if (result == roo_prefs::ReadResult::kNotFound) return Read::Missing;
  if (result != roo_prefs::ReadResult::kOk || len == 0) return Read::Error;
  out.resize(len);
  size_t read = 0;
  return t.store().readBytes(key, out.data(), len, &read) ==
                     roo_prefs::ReadResult::kOk &&
                 read == len
             ? Read::Ok
             : Read::Error;
}

bool PreferenceBlobs::put(const char* key, const void* data, size_t size) {
  roo_prefs::Transaction t(collection_);
  return t.active() &&
         t.store().writeBytes(key, data, size) == roo_prefs::WriteResult::kOk;
}

void PreferenceBlobs::erase(const char* key) {
  roo_prefs::Transaction t(collection_);
  if (t.active()) t.store().clear(key);
}

Read WitnessedBlobs::read(const char* key, std::vector<uint8_t>& out) {
  std::vector<uint8_t> head;
  const Read result = heads_.read(key, head);
  if (result != Read::Ok) return result;
  Bytes<32> hash;
  if (head.size() != 33 || head[0] > 1 ||
      banks_[head[0]]->read(key, out) != Read::Ok ||
      !crypto::Hash(out.data(), out.size(), hash) ||
      !std::equal(hash.begin(), hash.end(), head.begin() + 1)) {
    return Read::Error;
  }
  return Read::Ok;
}

bool WitnessedBlobs::put(const char* key, const void* data, size_t size) {
  std::vector<uint8_t> head;
  auto result = heads_.read(key, head);
  if (result == Read::Error ||
      (result == Read::Ok && (head.size() != 33 || head[0] > 1))) {
    return false;
  }
  uint8_t bank = result == Read::Missing ? 0 : 1 - head[0];
  Bytes<32> hash;
  if (!crypto::Hash(static_cast<const uint8_t*>(data), size, hash) ||
      !banks_[bank]->put(key, data, size)) {
    return false;
  }
  head.resize(33);
  head[0] = bank;
  std::copy(hash.begin(), hash.end(), head.begin() + 1);
  return heads_.put(key, head.data(), head.size());
}

void WitnessedBlobs::erase(const char* key) {
  heads_.erase(key);
  banks_[0]->erase(key);
  banks_[1]->erase(key);
}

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

Read Registry::load(bool hub, Source source) {
  hub_ = hub;
  ready_ = false;
  entries_.clear();
  if (source != Source::CurrentInstallation) return Read::Error;
  std::vector<uint8_t> data;
  if (hub) {
    Read r = blobs_.read(kIdentity, data);
    if (r != Read::Ok) return r;
    if (data.size() != sizeof(identity_)) return Read::Error;
    memcpy(&identity_, data.data(), data.size());
    if (identity_.channel < 1 || identity_.channel > 14) return Read::Error;
  }
  Read r = blobs_.read(kBook, data);
  if (!hub && r == Read::Missing) {
    ready_ = true;
    return Read::Ok;
  }
  if (r != Read::Ok || data.empty() || data[0] != 1 ||
      (data.size() - 1) % sizeof(Entry) != 0) {
    return Read::Error;
  }
  for (size_t pos = 1; pos < data.size(); pos += sizeof(Entry)) {
    Entry e;
    memcpy(&e, data.data() + pos, sizeof(e));
    if (!ValidEntry(e) || device(e.device) != nullptr ||
        find(e.credentials.member.id) != nullptr ||
        (hub &&
         (identity_.network.id != e.credentials.network.id ||
          identity_.network.forwarding != e.credentials.network.forwarding ||
          e.channel != identity_.channel)) ||
        (!hub && !entries_.empty())) {
      return Read::Error;
    }
    entries_.push_back(e);
  }
  ready_ = true;
  Journal journal;
  for (const auto& e : entries_) {
    if (!restore(e.credentials.member.id, journal)) return Read::Error;
  }
  return Read::Ok;
}

bool Registry::createHub(uint8_t channel) {
  if (channel == 0 || channel > 14 ||
      load(true, Registry::Source::CurrentInstallation) != Read::Missing) {
    return false;
  }
  std::vector<uint8_t> book;
  Read r = blobs_.read(kBook, book);
  if (r == Read::Error || (r == Read::Ok && book != std::vector<uint8_t>{1})) {
    return false;
  }
  Identity id{};
  id.channel = channel;
  if (!detail::Random(id.network.id.data(), 8) ||
      !detail::Random(id.network.forwarding.data(), 32) ||
      !detail::Random(id.seed.data(), 32)) {
    return false;
  }
  uint8_t version = 1;
  if (!blobs_.put(kBook, &version, 1) ||
      !blobs_.put(kIdentity, &id, sizeof(id))) {
    return false;
  }
  return load(true, Registry::Source::CurrentInstallation) == Read::Ok;
}

bool Registry::publish(const std::vector<Entry>& entries) {
  std::vector<uint8_t> bytes(1 + sizeof(Entry) * entries.size());
  bytes[0] = 1;
  if (!entries.empty()) {
    memcpy(bytes.data() + 1, entries.data(), bytes.size() - 1);
  }
  if (!blobs_.put(kBook, bytes.data(), bytes.size())) {
    ready_ = false;
    return false;
  }
  entries_ = entries;
  return true;
}

bool Registry::updateJournal(const Entry& e, const Journal& state) {
  Bytes<8 + sizeof(Journal)> data{};
  std::copy(e.credentials.member.id.begin(), e.credentials.member.id.end(),
            data.begin());
  memcpy(data.data() + 8, &state, sizeof(state));
  auto key = JournalKey(e);
  if (!blobs_.put(reinterpret_cast<const char*>(key.data()), data.data(),
                  data.size())) {
    ready_ = false;
    return false;
  }
  return true;
}

bool Registry::install(Entry e, bool replace, uint64_t utc) {
  if (!ready_ || !ValidEntry(e) || find(e.credentials.member.id) != nullptr ||
      (hub_ &&
       (e.credentials.network.id != identity_.network.id ||
        e.credentials.network.forwarding != identity_.network.forwarding ||
        e.channel != identity_.channel))) {
    return false;
  }
  const Entry* old = device(e.device);
  if ((old != nullptr && !replace) ||
      (!hub_ && old == nullptr && !entries_.empty())) {
    return false;
  }
  std::vector<Entry> updated = entries_;
  size_t idx = old == nullptr ? entries_.size()
                              : static_cast<size_t>(old - entries_.data());
  e.bank = old == nullptr ? 0 : 1 - old->bank;
  Journal fresh;
  fresh.initialized = 1;
  fresh.installed_utc = utc;
  fresh.root = e.credentials.member.root;
  crypto::Wipe(e.credentials.member.root.data(), 32);
  if (!updateJournal(e, fresh)) return false;
  if (idx == updated.size()) {
    updated.push_back(e);
  } else {
    updated[idx] = e;
  }
  return publish(updated);
}

bool Registry::remove(const Address& mac) {
  if (!ready_) return false;
  const Entry* found = device(mac);
  if (found == nullptr) return false;
  Entry old = *found;
  std::vector<Entry> updated = entries_;
  updated.erase(updated.begin() + (found - entries_.data()));
  if (!publish(updated)) return false;
  for (uint8_t bank : {0, 1}) {
    old.bank = bank;
    auto key = JournalKey(old);
    blobs_.erase(reinterpret_cast<const char*>(key.data()));
  }
  return true;
}

bool Registry::reset() {
  if (!ready_ || !hub_) return false;
  std::vector<Entry> retained, retired;
  for (const auto& entry : entries_) {
    Profile profile;
    if (!DecodeProfile(entry.descriptor.data(), entry.descriptor_size,
                       entry.capabilities, profile)) {
      return false;
    }
    (profile.descriptor.has_repeater() ? retained : retired).push_back(entry);
  }
  if (!publish(retained)) return false;
  for (auto& e : retired) {
    for (uint8_t bank : {0, 1}) {
      e.bank = bank;
      auto key = JournalKey(e);
      blobs_.erase(reinterpret_cast<const char*>(key.data()));
    }
  }
  return true;
}

bool Registry::restore(const Bytes<8>& id, Journal& out) {
  const Entry* e = find(id);
  if (!ready_ || e == nullptr) return false;
  auto key = JournalKey(*e);
  std::vector<uint8_t> data;
  if (blobs_.read(reinterpret_cast<const char*>(key.data()), data) !=
          Read::Ok ||
      data.size() != 8 + sizeof(Journal) ||
      !std::equal(id.begin(), id.end(), data.begin())) {
    ready_ = false;
    return false;
  }
  memcpy(&out, data.data() + 8, sizeof(out));
  if (out.initialized != 1 || out.lost > 1 || out.staged > 1 ||
      out.confirming > 1 || out.answered_attempt > 2 ||
      out.last_checked > out.last_state ||
      (hub_ ? out.confirming != 0 : out.staged != 0)) {
    ready_ = false;
    return false;
  }
  return true;
}

bool Registry::save(const Bytes<8>& id, const Journal& j) {
  const Entry* e = find(id);
  return ready_ && e != nullptr && updateJournal(*e, j);
}

bool Registry::Cache(Entry& e, const Packet& proof, const Packet& final,
                     uint64_t expires) {
  if (proof.size != 76 || final.size != 164 ||
      !crypto::Hash(proof.bytes.data(), proof.size, e.proof_hash)) {
    return false;
  }
  std::copy_n(final.bytes.begin(), 164, e.final.begin());
  for (unsigned i = 0; i < 8; ++i) e.expires[i] = expires >> (56 - 8 * i);
  return true;
}

bool Registry::recover(const Address& from, const Packet& proof, uint64_t utc,
                       Packet& final) const {
  const Entry* e = device(from);
  Commission m;
  if (!ready_ || !hub_ || e == nullptr || utc == 0 || !Decode(proof, m) ||
      m.step != Step::DeviceProof || m.device != from) {
    return false;
  }
  uint64_t end = 0;
  for (uint8_t v : e->expires) end = (end << 8) | v;
  if (utc >= end || end - utc > 120000) return false;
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
