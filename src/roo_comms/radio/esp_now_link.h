#pragma once
#include <functional>

#include "roo_scheduler.h"
#include "roo_threads/mutex.h"
#include "station.h"
namespace roo_comms {
namespace radio {
/// Owns the global long-range ESP-NOW receiver for a secure station.
/// Keep alive for the lifetime of the radio. All protocol events are dispatched
/// by the supplied scheduler.
class EspNowLink : public Link {
 public:
  /// Queues Wi-Fi callbacks and protocol timers on @p scheduler.
  explicit EspNowLink(roo_scheduler::Scheduler& scheduler);

  /// Starts ESP-NOW and reads the regulatory channel range. The optional
  /// @p wake hook runs on the Wi-Fi task for accepted packets and TX drain.
  bool begin(std::function<void()> wake = {});

  /// Packet with physical addressing and channel metadata.
  struct Received {
    Address source;
    Address dest;
    uint8_t channel;
    Packet packet;
  };
  /// Pops one packet with its physical metadata on the application task.
  bool receive(Received& packet);
  Address address() const override { return own_; }
  uint64_t now() const override { return roo_time::Uptime::Now().inMillis(); }
  bool tune(uint8_t channel) override;
  bool send(const Address& target, const Packet& packet) override;
  /// True after all queued ESP-NOW transmissions have completed locally.
  bool idle();
  /// First legal Wi-Fi channel in the current country configuration.
  uint8_t first() const override { return first_; }
  /// Number of consecutive legal channels.
  uint8_t count() const override { return count_; }

 protected:
  /// Delivers a queued frame. Override for a trusted UTC source or a bench
  /// filter.
  virtual void onFrame(uint64_t now, const Received& frame);

 private:
  void setTimer(uint64_t due) override;
  void dispatch();

  roo_scheduler::SingletonTask incoming_;
  roo_scheduler::SingletonTask drained_;
  roo_scheduler::SingletonTask timer_;
  uint64_t due_ = UINT64_MAX;
  Address own_{};
  uint8_t first_ = 0;
  uint8_t count_ = 0;
  roo::mutex mutex_;
  Received queue_[8];
  size_t head_ = 0;
  size_t queued_ = 0;
};
}  // namespace radio
}  // namespace roo_comms
