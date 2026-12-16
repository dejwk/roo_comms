#include "repeater_station.h"

#include <algorithm>

namespace roo_comms {
namespace radio {
bool RepeaterStation::begin() {
  repeater_.reset();
  return TerminalStation::begin();
}

bool RepeaterStation::bind(const Entry& entry, const Profile& role,
                           const Journal& journal) {
  repeater_.reset();
  if (!TerminalStation::bind(entry, role, journal)) return false;
  if (role.descriptor.has_repeater() && journal.lost == 0) {
    repeater_ = std::make_unique<Repeater>(entry.credentials.network);
  }
  return true;
}

void RepeaterStation::data(uint64_t now, uint64_t utc, const Packet& packet) {
  if (repeater_ != nullptr) repeater_->receive(now, packet);
  TerminalStation::data(now, utc, packet);
  if (endpoint() != nullptr && endpoint()->status() == Status::PairingLost) {
    repeater_.reset();
  }
}

uint64_t RepeaterStation::deadline() const {
  uint64_t due = TerminalStation::deadline();
  if (registry_.ready() && repeater_ != nullptr) {
    due = std::min(due, repeater_->nextPoll());
  }
  return due;
}

void RepeaterStation::onTimer(uint64_t now) {
  TerminalStation::onTimer(now);
  if (!registry_.ready()) return;
  Packet out;
  while (repeater_ != nullptr && repeater_->poll(now, out)) {
    link_.send(kBroadcast, out);
  }
}

}  // namespace radio
}  // namespace roo_comms
