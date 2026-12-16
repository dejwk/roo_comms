#include "roo_comms/internal/forwarding_queue.h"

#include <algorithm>

#include "roo_comms/internal/frame_internal.h"
#include "roo_comms/internal/spake.h"

namespace roo_comms {
namespace radio {

bool ForwardingQueue::receive(roo_time::Uptime now, const Packet& p) {
  Header h;
  Bytes<16> digest;
  if (!Inspect(network_, p, h) || h.hop == 3 ||
      !Fingerprint(network_, p, digest)) {
    return false;
  }
  for (auto& q : queued_) {
    if (q.packet.size != 0 && seen_[q.entry].expires <= now) q.packet.size = 0;
  }
  size_t free_entry = kSeenCapacity;
  for (size_t i = 0; i < kSeenCapacity; ++i) {
    if (seen_[i].expires <= now) {
      free_entry = i;
      continue;
    }
    if (seen_[i].digest != digest) continue;
    for (auto& q : queued_) {
      if (q.packet.size != 0 && q.entry == i &&
          (q.packet.bytes[2] & 15) > h.hop) {
        q.packet = p;
        break;
      }
    }
    return false;
  }
  if (free_entry == kSeenCapacity) return false;
  for (auto& q : queued_) {
    if (q.packet.size != 0) continue;
    uint8_t sample;
    if (!detail::Random(&sample, 1)) return false;
    q.packet = p;
    q.entry = free_entry;
    q.due = now + roo_time::Millis(3 + sample % 13);
    seen_[free_entry] = {digest, now + roo_time::Seconds(2)};
    return true;
  }
  return false;
}

roo_time::Uptime ForwardingQueue::nextPoll() const {
  roo_time::Uptime due = roo_time::Uptime::Max();
  for (const auto& q : queued_) {
    if (q.packet.size != 0) due = std::min(due, q.due);
  }
  return due;
}

bool ForwardingQueue::poll(roo_time::Uptime now, Packet& out) {
  for (auto& q : queued_) {
    if (q.packet.size == 0 || q.due > now) continue;
    if (seen_[q.entry].expires <= now ||
        (used_ == kForwardsPerSecond &&
         now - forwards_[next_] < roo_time::Seconds(1))) {
      q.packet.size = 0;
      continue;
    }
    out = q.packet;
    q.packet.size = 0;
    if (!detail::ForwardAuthenticated(network_, out)) continue;
    forwards_[next_] = now;
    next_ = (next_ + 1) % kForwardsPerSecond;
    if (used_ < kForwardsPerSecond) ++used_;
    return true;
  }
  return false;
}

}  // namespace radio
}  // namespace roo_comms
