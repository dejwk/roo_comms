#include "roo_comms/internal/pairing_state.h"

#include "roo_comms/internal/protocol_time.h"
#include "roo_comms/radio/terminal_station.h"

namespace roo_comms {
namespace radio {
namespace detail {

DeviceState StationState(const TerminalStation& station,
                         const PairingStore& store) {
  if (!store.ready()) return DeviceState::Error;
  if (station.pairing()) return DeviceState::Pairing;
  if (!station.hasPairing() || store.journal().lost != 0) {
    return DeviceState::Unpaired;
  }
  return station.endpoint() == nullptr ? DeviceState::Incompatible
                                       : DeviceState::Ready;
}

void PairingState::enrolled(roo_time::Uptime now) {
  if (signaler_ == nullptr) return;
  signaler_->signalPaired();
  paired_until_ = Deadline(now, signaler_->pairedDuration());
}

bool PairingState::transition(DeviceState next, roo_time::Uptime now) {
  const bool paired = paired_until_ != roo_time::Uptime::Max();
  if (paired && next == DeviceState::Ready && now < paired_until_) return false;
  const bool changed = current_ != next;
  if (!changed && !paired) return false;

  // Restore the steady indication even if enrollment completed between
  // two observations of the same state.
  paired_until_ = roo_time::Uptime::Max();
  current_ = next;
  if (signaler_ == nullptr) return changed;
  switch (next) {
    case DeviceState::Pairing:
      signaler_->signalPairing();
      break;
    case DeviceState::Unpaired:
    case DeviceState::Incompatible:
      signaler_->signalUnpaired();
      break;
    case DeviceState::Ready:
      signaler_->signalReady();
      break;
    case DeviceState::Startup:
    case DeviceState::Error:
      signaler_->turnOff();
      break;
  }
  return changed;
}

}  // namespace detail
}  // namespace radio
}  // namespace roo_comms
