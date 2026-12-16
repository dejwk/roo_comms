#pragma once

#include "roo_comms/internal/frame.h"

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
  bool receive(uint64_t now, const Packet& packet);

  /// Emits one due broadcast. Poll until false to drain ready transmissions.
  bool poll(uint64_t now, Packet& out);

  /// Earliest monotonic millisecond requiring poll(), or UINT64_MAX when idle.
  uint64_t nextPoll() const;

 private:
  struct Seen {
    Bytes<16> digest{};
    uint64_t expires = 0;
  };

  struct Queued {
    Packet packet;
    uint64_t due = 0;
    size_t entry = 0;
  };

  static constexpr size_t kSeenCapacity = 64;
  static constexpr size_t kQueueCapacity = 8;
  static constexpr size_t kForwardsPerSecond = 32;

  Network network_;
  Seen seen_[kSeenCapacity]{};
  Queued queued_[kQueueCapacity]{};
  uint64_t forwards_[kForwardsPerSecond]{};
  size_t next_ = 0;
  size_t used_ = 0;
};

}  // namespace radio
}  // namespace roo_comms
