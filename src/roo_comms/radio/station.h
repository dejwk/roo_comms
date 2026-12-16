#pragma once
#include <memory>
#include <vector>

#include "registry.h"

namespace roo_comms {
namespace radio {
/// Local ESP-NOW operations used by the single-task protocol driver.
class Link {
 public:
  virtual ~Link() = default;

  /// Returns the active station MAC.
  virtual Address address() const = 0;

  /// Selects one locally permitted channel.
  virtual bool tune(uint8_t channel) = 0;

  /// Enqueues a direct unicast or broadcast on the currently selected channel.
  virtual bool send(const Address& target, const Packet& packet) = 0;
};

/// Common radio framing and enrollment storage for one scheduler task.
/// Construct a TerminalStation, RepeaterStation or HubStation for the role.
class Station {
 public:
  virtual ~Station() = default;

  /// Restores the role's enrolled endpoints and selects their channel.
  virtual bool begin() = 0;

  /// Cancels pending commissioning and restores the enrolled channel.
  virtual void cancel() = 0;

  /// Returns whether the local commissioning window is open.
  bool pairing() const { return window_ != 0; }

  /// Services timeouts, retries, discovery and forwarding on monotonic
  /// milliseconds.
  virtual void poll(uint64_t now) = 0;

  /// Earliest monotonic millisecond requiring poll(), or UINT64_MAX when idle.
  /// Recompute after each operation, including receives and local requests.
  /// A time at or before now means more work is ready immediately.
  virtual uint64_t nextPoll() const = 0;

  /// Supplies exact radio metadata. UTC milliseconds may be zero when
  /// unavailable.
  void receive(uint64_t now, uint64_t utc, const Address& source,
               const Address& dest, uint8_t channel, const Packet& packet);

  /// Exposes operation status and last recognition time for the specified
  /// device.
  virtual const Endpoint* endpoint(const Address& device) const = 0;

 protected:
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
