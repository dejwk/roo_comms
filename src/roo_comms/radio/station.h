#pragma once

#include "roo_comms/internal/endpoint.h"
#include "roo_time.h"

namespace roo_comms {
namespace radio {

class Station;
struct Pairing;

/// Radio and one-shot timer for one station. Dispatch incoming events on the
/// station task. The link must outlive the station.
class Link {
 public:
  virtual ~Link() = default;

  /// Returns the active station MAC.
  virtual Address address() const = 0;

  /// Monotonic milliseconds in the same time base as the alarm.
  virtual uint64_t now() const = 0;

  /// First permitted channel in the current country configuration.
  virtual uint8_t first() const = 0;

  /// Number of consecutive permitted channels.
  virtual uint8_t count() const = 0;

  /// Selects one locally permitted channel.
  virtual bool tune(uint8_t channel) = 0;

  /// Enqueues a direct unicast or broadcast on the currently selected channel.
  virtual bool send(const Address& target, const Packet& packet) = 0;

  /// Waits up to @p timeout_ms for local radio completion. A link without
  /// completion feedback rejects the request. Never dispatch station events
  /// or run the scheduler while waiting.
  virtual bool sendAndWait(const Address&, const Packet&, uint16_t timeout_ms) {
    return false;
  }

 protected:
  /// Delivers a received frame with monotonic time and optional trusted UTC.
  /// Supply WallTime::Unset() when no trusted UTC source is available.
  void received(uint64_t now, roo_time::WallTime utc, const Address& source,
                const Address& dest, uint8_t channel, const Packet& packet);

  /// Fires the one-shot alarm on the station task.
  void timerExpired(uint64_t now);

  /// Signals completion of the last pending local transmission.
  void transmitDrained();

 private:
  friend class Station;
  // Replace the alarm at an absolute monotonic millisecond, or cancel it
  // for UINT64_MAX. Never invoke timerExpired inline.
  virtual void setTimer(uint64_t due) = 0;
  Station* station_ = nullptr;
};

/// Common radio framing and event dispatch for one scheduler task.
/// Construct a TerminalStation, RepeaterStation or HubStation for the role.
class Station {
 public:
  virtual ~Station();

  /// Restores the role's enrolled endpoints and selects their channel.
  /// Restarting abandons any pending pairing. A link can have one owner.
  virtual bool begin() = 0;

  /// Cancels pending commissioning and restores the enrolled channel.
  virtual void cancel() = 0;

  /// Returns whether the local commissioning window is open.
  bool pairing() const { return window_ != 0; }

 private:
  friend class Link;
  void receive(uint64_t now, roo_time::WallTime utc, const Address& source,
               const Address& dest, uint8_t channel, const Packet& packet);
  virtual void transmitDrained() {}
  virtual void notifyChanges() {}

 protected:
  void update();
  virtual uint64_t deadline() const = 0;
  virtual void onTimer(uint64_t now) = 0;

  explicit Station(Link& link) : link_(link) {}

  struct Attempt : EnrollmentStore {
    static void Describe(Pairing& entry, const Commission& discovery,
                         const Address& hub, uint8_t channel);
    Enrollment session;
    bool installed = false;
  };

  static constexpr Address kBroadcast = {255, 255, 255, 255, 255, 255};
  static bool DescriptorOf(const Commission& message, Profile& role);
  bool initialize();
  bool activate(uint8_t channel);
  bool legal(uint8_t channel) const;
  bool sendEndpoint(Endpoint& endpoint, const Packet& packet);
  bool active() const { return link_.station_ == this && storageReady(); }
  virtual bool storageReady() const = 0;
  virtual uint8_t channel() const = 0;
  virtual void commission(uint64_t now, roo_time::WallTime utc,
                          const Address& from, const Address& dest,
                          uint8_t channel, const Packet& packet,
                          const Commission& message) = 0;
  virtual void data(uint64_t now, roo_time::WallTime utc,
                    const Packet& packet) = 0;

  Link& link_;
  Address own_{};
  uint64_t window_ = 0;
};

}  // namespace radio
}  // namespace roo_comms
