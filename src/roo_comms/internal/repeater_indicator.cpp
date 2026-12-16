#include "roo_comms/internal/repeater_indicator.h"

#include "roo_comms/radio/terminal_station.h"

namespace roo_comms {
namespace radio {
namespace detail {

RepeaterIndicator::RepeaterIndicator(roo_scheduler::Scheduler& scheduler,
                                     const PairingStore& store,
                                     DeviceEvents& events,
                                     StateSignaler& signaler)
    : store_(store),
      events_(events),
      state_(&signaler),
      refresh_(scheduler, [this] { refresh(); }) {}

RepeaterIndicator::~RepeaterIndicator() {
  refresh_.shutdown();
  if (station_ != nullptr) state_.signaler()->turnOff();
}

void RepeaterIndicator::start(const TerminalStation& station) {
  station_ = &station;
  refresh_.scheduleNow();
}

void RepeaterIndicator::failed() {
  refresh_.cancel();
  station_ = nullptr;
  state_.transition(DeviceState::Error, roo_time::Uptime::Now());
}

// The station closes the pairing window before announcing enrollment.
// Read the final state after both callbacks and respect the success animation.
void RepeaterIndicator::refresh() {
  if (station_ == nullptr) return;
  state_.transition(StationState(*station_, store_), roo_time::Uptime::Now());
  if (state_.deadline() != roo_time::Uptime::Max()) {
    refresh_.scheduleOn(state_.deadline());
  }
}

void RepeaterIndicator::pairingChanged(bool active) {
  events_.pairingChanged(active);
  refresh_.scheduleNow();
}

void RepeaterIndicator::statusChanged(RadioStatus status) {
  events_.statusChanged(status);
  if (status == RadioStatus::PairingLost || status == RadioStatus::LocalError) {
    refresh_.scheduleNow();
  }
}

void RepeaterIndicator::enrolled(const Address& device) {
  events_.enrolled(device);
  state_.enrolled(roo_time::Uptime::Now());
  refresh_.scheduleNow();
}

void RepeaterIndicator::unpaired() {
  events_.unpaired();
  refresh_.scheduleNow();
}

}  // namespace detail
}  // namespace radio
}  // namespace roo_comms
