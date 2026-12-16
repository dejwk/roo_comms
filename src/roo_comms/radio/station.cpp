#include "station.h"

#include <algorithm>

#include "roo_comms/internal/pairing.h"

namespace roo_comms {
namespace radio {

void Link::received(roo_time::Uptime now, roo_time::WallTime utc,
                    const Address& source, const Address& dest, uint8_t channel,
                    const Packet& packet) {
  if (station_ == nullptr) return;
  station_->receive(now, utc, source, dest, channel, packet);
  station_->update();
}

void Link::timerExpired(roo_time::Uptime now) {
  if (station_ == nullptr) return;
  station_->onTimer(now);
  station_->update();
}

void Link::transmitDrained() {
  if (station_ != nullptr) station_->transmitDrained();
}

Station::~Station() {
  if (link_.station_ == this) {
    link_.station_ = nullptr;
    link_.setTimer(roo_time::Uptime::Max());
  }
}

// Recompute once after each local request, packet or timer event.
void Station::update() {
  if (link_.station_ != this) return;
  link_.setTimer(deadline());
  notifyChanges();
}

bool Station::DescriptorOf(const Commission& d, Profile& role) {
  return d.step == Step::Discover && d.size >= 4 &&
         DecodeProfile(d.fields.data() + 2, d.size - 2, d.fields[1], role);
}

void Station::Attempt::Describe(Pairing& entry, const Commission& d,
                                const Address& hub, uint8_t channel) {
  entry.device = d.device;
  entry.hub = hub;
  entry.channel = channel;
  entry.capabilities = d.fields[1];
  entry.descriptor_size = d.size - 2;
  std::copy_n(d.fields.begin() + 2, entry.descriptor_size,
              entry.descriptor.begin());
}

bool Station::legal(uint8_t ch) const {
  return ch >= link_.first() && ch < link_.first() + link_.count();
}

bool Station::initialize() {
  if (link_.station_ != nullptr) {
    if (link_.station_ != this) return false;
    link_.station_ = nullptr;
    link_.setTimer(roo_time::Uptime::Max());
    cancel();
  }
  if (!storageReady() || link_.first() < 1 || link_.count() == 0 ||
      link_.first() + link_.count() > 15) {
    return false;
  }
  own_ = link_.address();
  return true;
}

// Dispatch events only after the station has successfully restored its peers.
bool Station::activate(uint8_t channel) {
  if (!legal(channel) || !link_.tune(channel)) return false;
  link_.station_ = this;
  update();
  return true;
}

bool Station::sendEndpoint(Endpoint& endpoint, const Packet& packet) {
  if (link_.send(kBroadcast, packet)) return true;
  endpoint.sendFailed(packet);
  return false;
}

void Station::receive(roo_time::Uptime now, roo_time::WallTime utc,
                      const Address& from, const Address& dest, uint8_t channel,
                      const Packet& p) {
  if (!storageReady() || !legal(channel)) return;
  Commission m;
  if (Decode(p, m)) {
    commission(now, utc, from, dest, channel, p, m);
    return;
  }
  if (dest != kBroadcast || p.size < 40 || p.size > 248) return;
  if (channel == this->channel()) data(now, utc, p);
}

}  // namespace radio
}  // namespace roo_comms
