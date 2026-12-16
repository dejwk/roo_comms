#pragma once

#include "roo_comms/internal/frame.h"
#include "roo_time.h"

namespace roo_comms {
namespace radio {

/// Bounded, opportunistic forwarding queue. Drive receive and poll on the same
/// task.
class ForwardingQueue {
 public:
  /// Creates a repeater with only its enrolled network forwarding credentials.
  explicit ForwardingQueue(const Network& network) : network_(network) {}

  /// Queues an eligible attempt, or improves the pending copy with a shorter
  /// path.
  bool receive(roo_time::Uptime now, const Packet& packet);

  /// Emits one due broadcast. Poll until false to drain ready transmissions.
  bool poll(roo_time::Uptime now, Packet& out);

  /// Next poll() deadline, or roo_time::Uptime::Max() when idle.
  roo_time::Uptime nextPoll() const;

 private:
  struct Seen {
    Bytes<16> digest{};
    roo_time::Uptime expires;
  };

  struct Queued {
    Packet packet;
    roo_time::Uptime due;
    size_t entry = 0;
  };

  static constexpr size_t kSeenCapacity = 64;
  static constexpr size_t kQueueCapacity = 8;
  static constexpr size_t kForwardsPerSecond = 32;

  Network network_;
  Seen seen_[kSeenCapacity]{};
  Queued queued_[kQueueCapacity]{};
  roo_time::Uptime forwards_[kForwardsPerSecond]{};
  size_t next_ = 0;
  size_t used_ = 0;
};

}  // namespace radio
}  // namespace roo_comms
