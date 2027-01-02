#pragma once

#include <memory>

#include "roo_comms/internal/forwarding_queue.h"
#include "roo_time.h"
#include "terminal_station.h"

namespace roo_comms {
namespace radio {

/// A terminal that forwards eligible broadcasts only while enrolled as a
/// repeater.
class RepeaterStation final : public TerminalStation {
 public:
  using TerminalStation::TerminalStation;

 private:
  void onTimer(roo_time::Uptime now) override;
  roo_time::Uptime deadline() const override;

  void unbind() override;
  bool bind(const Pairing& entry, const Profile& role,
            const Journal& journal) override;
  void data(roo_time::Uptime now, roo_time::WallTime utc,
            const Packet& packet) override;
  std::unique_ptr<ForwardingQueue> repeater_;
};

}  // namespace radio
}  // namespace roo_comms
