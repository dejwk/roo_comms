#pragma once
#include "frame.h"
namespace roo_comms {
namespace radio {
/// Bounded, opportunistic forwarding queue. Drive receive and poll on the same
/// task.
class Repeater {
 public:
  /// Creates a repeater with only its enrolled network forwarding credentials.
  explicit Repeater(const Network& network) : network_(network) {}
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
  Network network_;
  Seen seen_[64]{};
  Queued queued_[8]{};
  uint64_t forwards_[32]{};
  size_t next_ = 0;
  size_t used_ = 0;
};
}  // namespace radio
}  // namespace roo_comms
