#pragma once

#include <array>

#include "roo_comms/mode.h"
#include "roo_scheduler.h"
#include "roo_threads/mutex.h"
#include "roo_time.h"
#include "station.h"

namespace roo_comms {
namespace radio {

/// Owns the global ESP-NOW receiver for one secure station.
/// Construct and destroy on the scheduler task. The scheduler must outlive
/// the link, and the link must outlive the station.
class EspNowLink : public Link {
 public:
  /// Binds the radio callbacks and alarms to @p scheduler.
  explicit EspNowLink(roo_scheduler::Scheduler& scheduler);
  ~EspNowLink() override;

  /// Starts ESP-NOW and reads the regulatory channel range. Returns false if
  /// another link already owns the radio or this link has a different mode.
  /// Use the same @p mode on all participants.
  bool begin(Mode mode = kLongRangeMode);

  /// Returns the local station MAC after startup.
  Address address() const override { return own_; }

  /// Returns the current uptime.
  roo_time::Uptime now() const override;

  /// Returns the lowest permitted channel.
  uint8_t first() const override { return first_; }

  /// Returns the number of consecutive permitted channels.
  uint8_t count() const override { return count_; }

  /// Selects a permitted channel. Rejects channels outside the local range.
  bool tune(uint8_t channel) override;

  /// Enqueues a packet for @p target and returns immediately.
  bool send(const Address& target, const Packet& packet) override;

  /// Waits for local completion for at most @p timeout.
  bool sendAndWait(const Address& target, const Packet& packet,
                   roo_time::Duration timeout) override;

  /// True after all queued ESP-NOW transmissions have completed locally.
  bool idle();

  /// Counts local broadcast failures, including failed sends in a batch.
  uint32_t broadcastFailures();

 protected:
  struct Received {
    Address source;
    Address dest;
    uint8_t channel;
    Packet packet;
  };

  /// Delivers a frame on the scheduler task. Override for a trusted UTC
  /// source or a bench filter.
  virtual void onFrame(roo_time::Uptime now, const Received& frame);

 private:
  void setTimer(roo_time::Uptime due) override;
  void dispatch();

  Mode mode_ = kLongRangeMode;
  Address own_{};
  uint8_t first_ = 0;
  uint8_t count_ = 0;
  roo_time::Uptime due_ = roo_time::Uptime::Max();
  roo::mutex mutex_;
  std::array<Received, 8> queue_;
  size_t head_ = 0;
  size_t queued_ = 0;
  roo_scheduler::SingletonTask incoming_;
  roo_scheduler::SingletonTask drained_;
  roo_scheduler::SingletonTask timer_;
};

}  // namespace radio
}  // namespace roo_comms
