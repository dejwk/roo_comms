#pragma once
#include <memory>
#include <vector>

#include "registry.h"

namespace roo_comms {
namespace radio {
class Station;

/// Radio and one-shot timer for one station. Dispatch incoming events on the
/// station task. The link must outlive the station.
class Link {
 public:
  virtual ~Link() = default;

  /// Returns the active station MAC.
  virtual Address address() const = 0;

  /// Selects one locally permitted channel.
  virtual bool tune(uint8_t channel) = 0;

  /// Enqueues a direct unicast or broadcast on the currently selected channel.
  virtual bool send(const Address& target, const Packet& packet) = 0;

 protected:
  /// Delivers a received frame with monotonic time and optional trusted UTC,
  /// both in milliseconds. Use zero when UTC is unavailable.
  void received(uint64_t now, uint64_t utc, const Address& source,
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

/// Common radio framing and enrollment storage for one scheduler task.
/// Construct a TerminalStation, RepeaterStation or HubStation for the role.
class Station {
 public:
  virtual ~Station();

  /// Restores the role's enrolled endpoints and selects their channel.
  virtual bool begin() = 0;

  /// Cancels pending commissioning and restores the enrolled channel.
  virtual void cancel() = 0;

  /// Returns whether the local commissioning window is open.
  bool pairing() const { return window_ != 0; }

  /// Exposes operation status and last recognition time for the specified
  /// device.
  virtual const Endpoint* endpoint(const Address& device) const = 0;

 private:
  friend class Link;
  void receive(uint64_t now, uint64_t utc, const Address& source,
               const Address& dest, uint8_t channel, const Packet& packet);
  virtual void transmitDrained() {}
  virtual void notifyChanges() {}

 protected:
  void update();
  virtual uint64_t deadline() const = 0;
  virtual void onTimer(uint64_t now) = 0;

  Station(Registry& registry, Link& link, uint8_t first, uint8_t count);

  // The role supplies the commit policy for the negotiated credentials.
  struct Attempt : EnrollmentStore {
    Attempt(Station& station, const Commission& discovery, const Address& hub,
            uint8_t channel, bool replace);

    bool install(const Credentials& credentials, uint64_t utc);

    Station& station;
    Entry entry{};
    bool replace;
    bool installed = false;
    Enrollment session;
  };

  static constexpr Address kBroadcast = {255, 255, 255, 255, 255, 255};
  static bool DescriptorOf(const Commission& message, Profile& role);
  bool initialize();
  bool activate(uint8_t channel);
  bool legal(uint8_t channel) const;
  bool attach(const Entry& entry);
  bool sendEndpoint(Endpoint& endpoint, const Packet& packet);
  virtual bool bind(const Entry& entry, const Profile& role,
                    const Journal& journal) = 0;
  virtual uint8_t channel() const = 0;
  virtual void commission(uint64_t now, uint64_t utc, const Address& from,
                          const Address& dest, uint8_t channel,
                          const Packet& packet, const Commission& message) = 0;
  virtual void data(uint64_t now, uint64_t utc, const Packet& packet) = 0;

  Registry& registry_;
  Link& link_;
  uint8_t first_;
  uint8_t count_;
  Address own_{};
  uint64_t window_ = 0;
};

}  // namespace radio
}  // namespace roo_comms
