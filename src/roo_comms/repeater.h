#pragma once

#include <memory>

#include "roo_comms/device/state_signaler.h"
#include "roo_comms/internal/repeater_indicator.h"
#include "roo_comms/radio/esp_now_link.h"
#include "roo_comms/radio/local_pairing.h"
#include "roo_comms/radio/repeater_station.h"

namespace roo_comms {

/// Powered, button-operated repeater. Forwards only when enrolled as a
/// repeater. Pair it within direct range of the hub before moving it.
class Repeater final {
 public:
  /// Binds the active-low @p button_gpio and delivers callbacks to @p events.
  /// Supply @p storage for a custom store or null for default NVS. The optional
  /// @p signaler shows pairing, enrollment, readiness and lost membership.
  /// Keep all dependencies, including @p scheduler, alive for this repeater.
  Repeater(roo_scheduler::SchedulingService& scheduler, int button_gpio,
           DeviceEvents& events, radio::Blobs* storage = nullptr,
           StateSignaler* signaler = nullptr);

  /// Starts local pairing, ESP-NOW and periodic membership checks.
  /// Call once before running the scheduler, using the hub's @p mode.
  bool begin(Mode mode = kLongRangeMode);

  /// Returns the local MAC after successful startup.
  Address address() const { return link_.address(); }

  /// Retires the enrollment and stops forwarding. Preserves the local PIN.
  bool forget() { return station_.forget(); }

 private:
  radio::Blobs& storage_;
  radio::PairingStore store_;
  radio::EspNowLink link_;
  std::unique_ptr<radio::detail::RepeaterIndicator> indicator_;
  radio::RepeaterStation station_;
  Descriptor descriptor_;
  radio::PairingMemory memory_{};
  radio::LocalPairing pairing_;
};

}  // namespace roo_comms
