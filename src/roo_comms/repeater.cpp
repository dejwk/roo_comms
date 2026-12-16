#include "roo_comms/repeater.h"

namespace roo_comms {

Repeater::Repeater(roo_scheduler::SchedulingService& scheduler, int button_gpio,
                   DeviceEvents& events, radio::Blobs* storage,
                   StateSignaler* signaler)
    : storage_(storage == nullptr ? radio::DefaultDeviceStorage() : *storage),
      store_(storage_),
      link_(scheduler),
      indicator_(signaler == nullptr
                     ? nullptr
                     : std::make_unique<radio::detail::RepeaterIndicator>(
                           scheduler, store_, events, *signaler)),
      station_(store_, link_, indicator_ == nullptr ? events : *indicator_,
               {kDefaultCheckInterval, true}),
      pairing_(scheduler, button_gpio, memory_) {
  descriptor_.mutable_repeater();
}

bool Repeater::begin(Mode mode) {
  pairing_.begin(storage_);
  if (!link_.begin(mode) ||
      store_.load(radio::StorageSource::CurrentInstallation) !=
          radio::Read::Ok ||
      !station_.begin(descriptor_)) {
    if (indicator_ != nullptr) indicator_->failed();
    return false;
  }
  if (indicator_ != nullptr) indicator_->start(station_);
  pairing_.listen(station_, descriptor_);
  return true;
}

}  // namespace roo_comms
