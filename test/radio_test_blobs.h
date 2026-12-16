#pragma once

#include <map>
#include <string>

#include "roo_comms/radio/blobs.h"

namespace roo_comms {
namespace radio {

namespace testing {

struct MemoryBlobs : Blobs {
  std::map<std::string, std::vector<uint8_t>> values;
  std::string fail;
  Read read(const char* key, std::vector<uint8_t>& out) override {
    auto it = values.find(key);
    if (it == values.end()) return Read::Missing;
    out = it->second;
    return Read::Ok;
  }

  bool put(const char* key, const void* bytes, size_t size) override {
    if (key == fail) return false;
    const uint8_t* p = static_cast<const uint8_t*>(bytes);
    values[key] = {p, p + size};
    return true;
  }

  void erase(const char* key) override { values.erase(key); }
};

}  // namespace testing
}  // namespace radio
}  // namespace roo_comms
