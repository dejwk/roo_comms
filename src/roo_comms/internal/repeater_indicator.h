#pragma once

#include "roo_comms/internal/pairing_state.h"
#include "roo_scheduler.h"

namespace roo_comms {
namespace radio {
namespace detail {

/// Forwards repeater events to the application and schedules LED transitions
/// separately from the station's forwarding and membership alarms.
class RepeaterIndicator final : public DeviceEvents {
 public:
  /// Drives @p signaler from @p store and station events on @p scheduler.
  /// Forward callbacks to @p events. All arguments must outlive the indicator.
  RepeaterIndicator(roo_scheduler::Scheduler& scheduler,
                    const PairingStore& store, DeviceEvents& events,
                    StateSignaler& signaler);

  ~RepeaterIndicator() override;

  /// Shows the restored state of @p station after successful startup.
  void start(const TerminalStation& station);

  /// Clears any indication if radio or storage startup failed.
  void failed();

 private:
  void refresh();
  void pairingChanged(bool active) override;
  void statusChanged(RadioStatus status) override;
  void enrolled(const Address& device) override;
  void unpaired() override;

  void transmitDrained() override { events_.transmitDrained(); }

  void hubTime(roo_time::WallTime utc, roo_time::Uptime now,
               roo_time::Duration elapsed) override {
    events_.hubTime(utc, now, elapsed);
  }

  const PairingStore& store_;
  const TerminalStation* station_ = nullptr;
  DeviceEvents& events_;
  PairingState state_;
  roo_scheduler::SingletonTask refresh_;
};

}  // namespace detail
}  // namespace radio
}  // namespace roo_comms
