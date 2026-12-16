#pragma once

#include <algorithm>

#include "roo_comms/internal/codec.h"
#include "roo_comms/internal/enrollment.h"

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

  /// Checks the firmware's advertised hardware and framing against the
  /// original Discover before allowing this installation to control outputs.
  bool matches(const Descriptor& hardware, uint8_t flags) const {
    Bytes<64> encoded;
    size_t size;
    return capabilities == flags &&
           roo_pb::Serialize(hardware, encoded.data(), encoded.size(), size) ==
               roo_pb::Status::kOk &&
           size == descriptor_size &&
           std::equal(encoded.begin(), encoded.begin() + size,
                      descriptor.begin());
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
