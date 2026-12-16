#include "roo_comms/messages.h"

namespace roo_comms {

unsigned OutputCount(const Descriptor& d) {
  if (d.has_smart_plug()) return 1;
  if (d.has_custom()) return d.custom().port_count();
  return d.has_relay() ? d.relay().port_count() : 0;
}

bool Profile::supported() const {
  if (role == static_cast<uint32_t>(Descriptor::RoleCase::kCustom)) {
    return descriptor.has_custom() && descriptor.custom().type() >= 1024 &&
           OutputCount(descriptor) <= 8 &&
           ((flags & kActuator) != 0) == (OutputCount(descriptor) != 0);
  }
  return role >= 2 && role <= 6 &&
         (!descriptor.has_binary_sensor() ||
          static_cast<uint32_t>(descriptor.binary_sensor().type()) <= 6);
}

}  // namespace roo_comms
