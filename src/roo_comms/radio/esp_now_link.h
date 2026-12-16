#pragma once
#include <functional>

#include "roo_threads/mutex.h"
#include "station.h"
namespace roo_comms {
namespace radio {
/// Owns the global long-range ESP-NOW receiver for a secure station.
/// Keep alive for the lifetime of the radio. Call service on the station task.
class EspNowLink final : public Link {
 public:
  /// Initializes long-range station mode and reads the regulatory channel
  /// range. The optional callback runs on the Wi-Fi task for accepted packets
  /// and when the asynchronous transmit queue drains. Only wake the station
  /// task here. It must also run service() at Station::nextPoll().
  bool begin(std::function<void()> wake = {});
  struct Received {
    Address source;
    Address dest;
    uint8_t channel;
    Packet packet;
  };
  /// Pops one packet with its physical metadata on the application task.
  bool receive(Received& packet);
  /// Drains the bounded RX queue on the application task, then services
  /// scheduled work.
  void service(Station& station, uint64_t now, uint64_t utc = 0);
  Address address() const override { return own_; }
  bool tune(uint8_t channel) override;
  bool send(const Address& target, const Packet& packet) override;
  /// True after all queued ESP-NOW transmissions have completed locally.
  bool idle();
  /// First legal Wi-Fi channel in the current country configuration.
  uint8_t first() const { return first_; }
  /// Number of consecutive legal channels.
  uint8_t count() const { return count_; }

 private:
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
