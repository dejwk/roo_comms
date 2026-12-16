#pragma once

#include "codec.h"
#include "enrollment.h"

namespace roo_comms {
namespace radio {
/// One enrollment. After installation the member root lives in its journal.
struct Pairing {
  /// Decodes the stored descriptor and checks its advertised capabilities.
  bool profile(Profile& role) const {
    return descriptor_size <= descriptor.size() &&
           DecodeProfile(descriptor.data(), descriptor_size, capabilities,
                         role);
  }

  Address device{};
  Address hub{};
  uint8_t channel = 0;
  uint8_t capabilities = 0;
  Bytes<64> descriptor{};
  uint8_t descriptor_size = 0;
  Credentials credentials{};
  uint8_t bank = 0;
};

}  // namespace radio
}  // namespace roo_comms
