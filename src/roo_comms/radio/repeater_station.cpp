#include "repeater_station.h"

#include <algorithm>

namespace roo_comms {
namespace radio {

void RepeaterStation::unbind() {
  repeater_.reset();
  TerminalStation::unbind();
}

bool RepeaterStation::bind(const Pairing& entry, const Profile& role,
                           const Journal& journal) {
  repeater_.reset();
  if (!TerminalStation::bind(entry, role, journal)) return false;
  if (role.descriptor.has_repeater() && journal.lost == 0) {
    repeater_ = std::make_unique<ForwardingQueue>(entry.credentials.network);
  }
  return true;
}

void RepeaterStation::data(roo_time::Uptime now, roo_time::WallTime utc,
                           const Packet& packet) {
  if (repeater_ != nullptr) repeater_->receive(now, packet);
  TerminalStation::data(now, utc, packet);
  if (endpoint() != nullptr &&
      endpoint()->status() == RadioStatus::PairingLost) {
    repeater_.reset();
  }
}

roo_time::Uptime RepeaterStation::deadline() const {
  roo_time::Uptime due = TerminalStation::deadline();
  if (active() && repeater_ != nullptr) {
    due = std::min(due, repeater_->nextPoll());
  }
  return due;
}

void RepeaterStation::onTimer(roo_time::Uptime now) {
  TerminalStation::onTimer(now);
  if (!active()) return;
  Packet out;
  while (repeater_ != nullptr && repeater_->poll(now, out)) {
    link_.send(kBroadcast, out);
  }
}

}  // namespace radio
}  // namespace roo_comms
