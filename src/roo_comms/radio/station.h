#pragma once
#include <memory>
#include <vector>

#include "registry.h"
#include "repeater.h"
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

/// Public selection token. Retain the exact bytes for approval, including
/// unrecognized additions. A new transaction nonce alone preserves this token.
struct Selection {
  uint8_t pin_profile = 0;
  uint8_t capabilities = 0;
  uint8_t size = 0;
  Bytes<64> descriptor{};
};

/// Application hooks. Run on the caller's task and defer reentrant station
/// mutations.
class StationEvents {
 public:
  virtual ~StationEvents() = default;

  /// Presents the MAC, descriptor, and replacement status for explicit
  /// approval.
  virtual void candidate(const Address&, const Profile&, const Selection&,
                         bool) {}

  /// Clears any partially entered PIN for a stale, expired or disallowed
  /// selection.
  virtual void selectionCleared(const Address&) {}

  /// Reports a new supported snapshot. A null acknowledgment indicates a
  /// sensor.
  virtual void state(const Address&, uint32_t sequence, const uint32_t* ack_id,
                     const PowerState&, const State&) {}

  /// Samples common power information for a local State.
  virtual PowerState powerState() { return {}; }

  /// Supplies available meter readings before the endpoint sets the switch.
  virtual void plugMeasurements(roo::comms::SmartPlugState&) {}

  /// Receives each committed power observation, including from unknown roles.
  virtual void powerStateReceived(const Address&, uint32_t generation,
                                  uint32_t sequence, const PowerState&) {}

  /// Reports one result with the remaining goal mask and any mismatched bits.
  virtual void commandFinished(const Address&, uint32_t id, Outcome,
                               uint32_t remaining, uint32_t different) {}

  /// Receives authenticated UTC, local monotonic receipt time and elapsed
  /// milliseconds.
  virtual void hubTime(uint64_t utc, uint64_t received_at, uint64_t elapsed) {}

  /// Applies and, on restart, reconciles the local relay output state.
  virtual bool apply(uint32_t) { return false; }

  /// Reports that credentials were installed.
  virtual void enrolled(const Address&) {}
};

/// Single-task radio driver for a hub, terminal or paired repeater.
class Station {
 public:
  /// Uses an already loaded registry and the local regulatory channel range.
  /// The terminal's @p check_interval_ms sets the cadence for Check::IfDue and
  /// Endpoint::checkDue(). Zero selects manual checks only.
  Station(bool hub, Registry& registry, Link& link, StationEvents& events,
          uint8_t first, uint8_t count,
          uint32_t check_interval_ms = kDefaultCheckIntervalMs,
          uint8_t minimum_pin = ROO_COMMS_HUB_MIN_PIN_DIGITS,
          uint32_t rotation_days = 90);
  ~Station();

  /// Loads enrolled endpoints and restores any local actuator target.
  bool begin();

  /// Opens the hub admission window after user interaction.
  bool openHub(uint64_t now);

  /// Begins discovery after a local button press. Supply the device's
  /// saved digits and common capability flags.
  bool openDevice(uint64_t now, const Descriptor& descriptor,
                  const char* digits, size_t length, uint8_t capabilities = 0);

  /// Approves the displayed candidate. Replacement needs explicit consent.
  bool approve(uint64_t now, const Address& device, const Selection& displayed,
               const char* digits, size_t length, bool replace = false);

  /// Cancels pending commissioning, restoring the enrolled channel.
  void cancel();

  /// Returns whether the local commissioning window is open.
  bool pairing() const { return window_ != 0; }

  /// Services timeouts, retries, discovery and forwarding on monotonic
  /// milliseconds.
  void poll(uint64_t now);

  /// Earliest monotonic millisecond requiring poll(), or UINT64_MAX when idle.
  /// Recompute after each operation, including receives and local requests.
  /// A time at or before now means more work is ready immediately.
  uint64_t nextPoll() const;

  /// Supplies exact radio metadata. UTC milliseconds may be zero when
  /// unavailable.
  void receive(uint64_t now, uint64_t utc, const Address& source,
               const Address& dest, uint8_t channel, const Packet& packet);

  /// Publishes an enrolled device's fresh reading immediately.
  bool publishState(uint64_t now, const State& data, Check check = Check::IfDue,
                    uint16_t budget_ms = 550);

  /// Persists an actuator target and sends fresh State.
  bool setLocalOutputs(uint64_t now, uint32_t outputs,
                       Check mode = Check::IfDue);

  /// Initiates a standalone membership check.
  bool probe(uint64_t now, uint16_t budget_ms = 550);

  /// Returns the assigned Command ID for @p device or zero on local failure.
  uint32_t command(uint64_t now, const Address& device, const Command& message,
                   uint16_t budget_ms = 550);

  /// Exposes operation status and last recognition time for the specified
  /// device.
  const Endpoint* endpoint(const Address& device) const;

  /// Consumes the retained checkpoint after a scheduled deep-sleep timer wake.
  /// Call once after begin(), before any radio traffic from this terminal.
  void resumeChecks(uint64_t now, uint64_t asleep_ms, SleepSchedule& retained);

  /// Removes an enrollment and any active approval for it.
  bool remove(const Address& device);

  /// Resets terminal memberships while retaining repeaters and recovery
  /// identity.
  bool reset();

 private:
  struct Peer;
  struct Candidate;
  struct Attempt;
  bool attach(const Entry& entry);
  Peer* lookup(const Address& device) const;
  bool sendEndpoint(Peer& peer, const Packet& p);
  void commission(uint64_t now, uint64_t utc, const Address& from,
                  const Address& dest, uint8_t channel, const Packet& p,
                  const Commission& m);
  void scan(uint64_t now);
  void restoreChannel();
  bool legal(uint8_t channel) const;
  bool hub_;
  Registry& registry_;
  Link& link_;
  StationEvents& events_;
  uint8_t first_;
  uint8_t count_;
  uint32_t check_interval_ms_;
  uint64_t window_ = 0;
  uint64_t scan_due_ = 0;
  uint8_t scanned_ = 0;
  uint8_t tuned_ = 0;
  bool selected_ = false;
  Pin pin_{};
  uint8_t minimum_pin_;
  uint32_t rotation_days_;
  Discovery discovery_;
  Packet discover_;
  Address own_{};
  std::vector<std::unique_ptr<Peer>> peers_;
  std::vector<std::unique_ptr<Candidate>> candidates_;
  std::unique_ptr<Attempt> local_;
  std::unique_ptr<Repeater> repeater_;
  AbsenceResponder absence_;
};
}  // namespace radio
}  // namespace roo_comms
