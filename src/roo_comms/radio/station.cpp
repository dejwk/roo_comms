#include "station.h"

#include <algorithm>

namespace roo_comms {
namespace radio {
bool Station::DescriptorOf(const Commission& d, Profile& role) {
  return d.step == Step::Discover && d.size >= 4 &&
         DecodeProfile(d.fields.data() + 2, d.size - 2, d.fields[1], role);
}

Station::Station(Registry& registry, Link& link, uint8_t first, uint8_t count)
    : registry_(registry), link_(link), first_(first), count_(count) {}

Station::Attempt::Attempt(Station& s, const Commission& d, const Address& hub,
                          uint8_t channel, bool replacing)
    : station(s), replace(replacing) {
  entry.device = d.device;
  entry.hub = hub;
  entry.channel = channel;
  entry.capabilities = d.fields[1];
  entry.descriptor_size = d.size - 2;
  std::copy_n(d.fields.begin() + 2, entry.descriptor_size,
              entry.descriptor.begin());
}

bool Station::Attempt::install(const Credentials& c, uint64_t utc) {
  entry.credentials = c;
  if (!station.registry_.install(entry, replace, utc)) return false;
  installed = station.attach(*station.registry_.device(entry.device));
  return installed;
}

bool Station::legal(uint8_t ch) const {
  return ch >= first_ && ch < first_ + count_;
}

bool Station::attach(const Entry& entry) {
  Profile role;
  Journal journal;
  if (!DecodeProfile(entry.descriptor.data(), entry.descriptor_size,
                     entry.capabilities, role) ||
      !registry_.restore(entry.credentials.member.id, journal)) {
    return false;
  }
  return bind(entry, role, journal);
}

bool Station::initialize() {
  if (!registry_.ready() || first_ < 1 || count_ == 0 || first_ + count_ > 15) {
    return false;
  }
  own_ = link_.address();
  return true;
}

bool Station::sendEndpoint(Endpoint& endpoint, const Packet& packet) {
  if (link_.send(kBroadcast, packet)) return true;
  endpoint.sendFailed(packet);
  return false;
}

void Station::receive(uint64_t now, uint64_t utc, const Address& from,
                      const Address& dest, uint8_t channel, const Packet& p) {
  if (!registry_.ready() || !legal(channel)) return;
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
