#include "blobs.h"

#include <algorithm>

#include "roo_comms/internal/crypto.h"
#include "roo_prefs/transaction.h"

namespace roo_comms {
namespace radio {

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

Blobs& DefaultDeviceStorage() {
  static PreferenceBlobs primary("roo-v1-device");
  static PreferenceBlobs alternate("roo-v1-device-b");
  static PreferenceBlobs heads("roo-v1-device-h");
  static WitnessedBlobs storage(primary, alternate, heads);
  return storage;
}

}  // namespace radio
}  // namespace roo_comms
