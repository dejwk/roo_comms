#pragma once

#include "roo_comms/internal/forwarding_queue.h"
#include "terminal_station.h"

namespace roo_comms {
namespace radio {

/// A terminal that forwards eligible broadcasts only while enrolled as a
/// repeater.
class RepeaterStation final : public TerminalStation {
 public:
  using TerminalStation::TerminalStation;

 private:
  void onTimer(uint64_t now) override;
  uint64_t deadline() const override;

  void unbind() override;
  bool bind(const Pairing& entry, const Profile& role,
            const Journal& journal) override;
  void data(uint64_t now, uint64_t utc, const Packet& packet) override;
  std::unique_ptr<ForwardingQueue> repeater_;
};

}  // namespace radio
}  // namespace roo_comms
