#include "roo_comms/repeater.h"

namespace roo_comms {

Repeater::Repeater(roo_scheduler::SchedulingService& scheduler, int button_gpio,
                   DeviceEvents& events, radio::Blobs* storage)
    : storage_(storage == nullptr ? radio::DefaultDeviceStorage() : *storage),
      store_(storage_),
      link_(scheduler),
      station_(store_, link_, events, {kDefaultCheckIntervalMs, true}),
      pairing_(scheduler, button_gpio, memory_) {
  descriptor_.mutable_repeater();
}

bool Repeater::begin(Mode mode) {
  pairing_.begin(storage_);
  if (!link_.begin(mode) ||
      store_.load(radio::StorageSource::CurrentInstallation) !=
          radio::Read::Ok ||
      !station_.begin(descriptor_)) {
    return false;
  }
  pairing_.listen(station_, descriptor_);
  return true;
}

}  // namespace roo_comms
