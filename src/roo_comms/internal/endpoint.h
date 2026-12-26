#pragma once

#include <memory>
#include <optional>

#include "roo_comms/internal/codec.h"
#include "roo_comms/internal/enrollment.h"
#include "roo_time.h"

namespace roo_comms {
namespace radio {

/// Replay and application state stored atomically for one pairing.
struct Journal {
  Bytes<32> root{};
  Bytes<32> secret{};
  uint64_t installed_utc = 0;
  uint32_t generation = 0;
  uint32_t answered = 0;
  uint8_t answered_attempt = 0;
  uint8_t staged = 0;
  uint8_t confirming = 0;
  uint8_t initialized = 0;
  uint32_t reserved = 0;
  uint32_t last_state = 0;
  uint32_t last_checked = 0;
  uint32_t last_probe = 0;
  uint32_t ack_id = 0;
  // The v1 little-endian output word has eight usable bits. Older hubs
  // wrote zero to all four bytes, so absence differs from observing OFF.
  uint8_t outputs = 0;
  uint8_t observed = 0;
  uint16_t unused = 0;
  uint8_t lost = 0;
};

/// Saves one complete journal atomically under the currently enrolled
/// credentials.
class JournalStore {
 public:
  virtual ~JournalStore() = default;

  /// Returns true only after durable commit. A failed operation must be
  /// recovered before reuse.
  virtual bool save(const Journal& journal) = 0;
};

/// Local renewal progress, independent of the last membership result.
enum class RotationStatus {
  Idle,
  Due,
  Offered,
  Confirming,
  Emergency,
  Exhausted
};

/// Single-use RTC checkpoint. Capture only after the last send before sleep.
/// Never restore a backup of this structure.
struct SleepSchedule {
  Bytes<8> pairing{};
  uint32_t generation = 0;
  uint32_t maintenance_ms = 0;
  uint32_t remaining_ms = 0;
  uint32_t interval_ms = 0;
  uint32_t cursor = 0;
  uint32_t reserved = 0;
  Bytes<32> checksum{};
};

/// Application callbacks run on the scheduler task after authentication and
/// durable acceptance.
class Delivery {
 public:
  virtual ~Delivery() = default;

  /// Receives each newly committed snapshot, including its common fields.
  virtual void deliver(uint32_t sequence, const Snapshot& sample) {}

  /// Supplies a previously sampled power reading for the local terminal.
  virtual PowerState powerState() { return {}; }

  /// Adds available meter readings. The endpoint supplies the switch value.
  virtual void plugMeasurements(roo::comms::SmartPlugState& state) {}

  /// Supplies custom telemetry. The endpoint owns the output bitmap.
  virtual void customMeasurements(roo::comms::CustomState& state) {}

  /// Reports a committed power sample, including on unsupported terminals.
  virtual void powerStateReceived(uint32_t generation, uint32_t sequence,
                                  const PowerState& power) {}

  /// Reports the outcome and remaining and mismatched port masks once per ID.
  virtual void commandFinished(uint32_t id, Outcome outcome, uint32_t remaining,
                               uint32_t different) {}

  /// Reports a nonzero UTC sample with its monotonic arrival and round trip.
  virtual void hubTime(roo_time::WallTime utc, roo_time::Uptime received_at,
                       roo_time::Duration elapsed) {}

  /// Applies the durable relay target. False leaves the command eligible for
  /// reconciliation on retry.
  virtual bool apply(uint32_t outputs) = 0;
};

/// Maintains one side of an enrolled pairing. Serialize calls on one task.
/// Construct once per restored pairing. The caller broadcasts emitted packets.
class Endpoint {
 public:
  /// Restores credentials and durable counters. The supplied store and sink
  /// must outlive the endpoint. Set @p check_interval to zero to disable
  /// scheduled checks while keeping explicit requests available. Supply the
  /// monotonic time of attachment in @p installed_at for clockless rotation.
  Endpoint(bool hub, const Credentials& credentials, const Profile& profile,
           const Journal& restored, JournalStore& store, Delivery& sink,
           roo_time::Duration check_interval = kDefaultCheckInterval,
           roo_time::Duration rotation_interval = kDefaultRotationInterval,
           roo_time::Uptime installed_at = roo_time::Uptime::Start());

  /// Constructs a known role without optional power reporting.
  Endpoint(bool hub, const Credentials& credentials,
           const Descriptor& descriptor, const Journal& restored,
           JournalStore& store, Delivery& sink,
           roo_time::Duration check_interval = kDefaultCheckInterval,
           roo_time::Duration rotation_interval = kDefaultRotationInterval,
           roo_time::Uptime installed_at = roo_time::Uptime::Start());
  ~Endpoint();

  Endpoint(const Endpoint&) = delete;
  Endpoint& operator=(const Endpoint&) = delete;

  /// Restores the saved output target on a relay after reboot.
  bool restoreOutputs();

  /// Reports whether a terminal is due for a scheduled report check or probe.
  bool checkDue(roo_time::Uptime now) const;

  /// Publishes a fresh sample immediately, optionally requesting membership
  /// confirmation.
  bool publishState(roo_time::Uptime now, const State& message, Check check,
                    Packet& out, roo_time::Duration budget = kDefaultBudget);

  /// Persists an actuator target and publishes it with the unchanged Command
  /// cursor.
  bool setLocalOutputs(roo_time::Uptime now, uint32_t outputs, Check check,
                       Packet& out);

  /// Opens a standalone device membership check.
  bool probe(roo_time::Uptime now, Packet& out,
             roo_time::Duration budget = kDefaultBudget);

  /// Starts a hub read or write, returning the assigned ID or zero on failure.
  uint32_t command(roo_time::Uptime now, const Command& request, Packet& out,
                   roo_time::Duration budget = kDefaultBudget);

  /// Services retry times and deadlines. True supplies a packet to broadcast.
  bool poll(roo_time::Uptime now, Packet& out);

  /// Next poll() deadline, or roo_time::Uptime::Max() when idle.
  roo_time::Uptime nextPoll() const;

  /// Authenticates incoming data, commits accepted state, and optionally emits
  /// a reply.
  bool receive(roo_time::Uptime now, const Packet& packet, Packet& reply,
               roo_time::WallTime utc = roo_time::WallTime::Unset());

  /// Returns the last committed output bits, including historical observations
  /// from an earlier boot or generation. No value means no observation yet.
  std::optional<uint32_t> lastOutputs() const {
    if (journal_.observed == 0) return std::nullopt;
    return journal_.outputs;
  }

  /// True while any read or write goal is still outstanding.
  bool hasPendingCommands() const;

  /// Reports the current or most recently completed operation.
  RadioStatus status() const { return status_; }

  /// True while the terminal owes an immediate probe or awaits its receipt.
  bool probePending(roo_time::Uptime now) const {
    if (status_ == RadioStatus::Pending) {
      return pending_ == Kind::MembershipProbe;
    }
    return maintenance() && nextPoll() <= now;
  }

  /// Monotonic time of the last positive membership check in this boot.
  roo_time::Uptime recognizedAt() const { return recognized_at_; }

  /// Current local key generation, scoped to this pairing ID.
  uint32_t generation() const { return journal_.generation; }

  /// Exposes renewal progress and remaining sender availability.
  RotationStatus rotationStatus() const;

  /// Captures the sender cursor and check interval immediately before
  /// sleep.
  SleepSchedule sleepSchedule(roo_time::Uptime now) const;

  /// Consumes the RTC checkpoint exactly once before the first send after a
  /// scheduled timer wake. Cold boots must discard RTC memory.
  void resumeChecks(roo_time::Uptime now, roo_time::Duration asleep,
                    SleepSchedule& retained);

  /// Signals failure to enqueue a freshly produced packet.
  void sendFailed(const Packet& packet);

 private:
  friend class HubStation;
  friend class TerminalStation;

  // Typed stations instantiate only their own side of the protocol.
  template <bool Hub>
  bool pollFor(roo_time::Uptime now, Packet& out);

  template <bool Hub>
  bool receiveFor(roo_time::Uptime now, const Packet& packet, Packet& reply,
                  roo_time::WallTime utc);

  bool persist(const Journal& next);

  struct Goal {
    roo_time::Uptime start;
    roo_time::Duration budget;
    uint32_t id = 0;
    uint32_t desired = 0;
    uint32_t wire = 0;
    uint8_t remaining = 0;
    uint8_t attempts = 0;
  };
  bool next(uint32_t& number, bool maintenance = false);
  roo_time::Uptime scheduledCheck() const;
  bool maintenance() const;
  bool successor(const uint8_t* secret, Journal& state) const;
  bool recognize(roo_time::Uptime now, roo_time::WallTime utc, const Header& h,
                 const Packet& p, Packet& reply);
  bool sendCommand(Goal& goal, Packet& out);
  void finish(Goal& goal, Outcome outcome, uint32_t different = 0);
  void finishAll(Outcome outcome);
  void expire(roo_time::Uptime now);
  void resolve(const Snapshot& sample);
  bool check(roo_time::Uptime now, Packet& out);
  bool remember(roo_time::Uptime now, const Packet& out);
  bool complete(roo_time::Uptime now, const Packet& packet, Header h);
  bool acceptCommand(roo_time::Uptime now, const Header& h, const Body& body,
                     size_t size, Packet& reply);
  bool acceptSnapshot(const Header& h, const Body& body, size_t size,
                      Journal& state);

  bool acceptReport(roo_time::Uptime now, const Header& h, const Body& body,
                    const Packet& p, Packet& reply, roo_time::WallTime utc,
                    Journal& state);
  bool duplicate(const Header& h, roo_time::Uptime now);
  bool applied_ = false;
  bool startup_report_ = false;
  bool hub_;
  Credentials credentials_;
  MemberCipher cipher_;
  Profile profile_;
  Journal journal_;
  JournalStore& store_;
  Delivery& sink_;
  uint32_t cursor_ = 0;
  bool can_resume_ = true;
  bool failed_ = false;
  roo_time::Uptime installed_at_;
  roo_time::Duration rotation_interval_;
  roo_time::Uptime maintenance_at_;
  roo_time::Uptime publish_outputs_at_ = roo_time::Uptime::Max();
  roo_time::Duration check_interval_;
  roo_time::Uptime next_check_;
  uint8_t signature_checks_ = 0;
  roo_time::Uptime recognized_at_;
  RadioStatus status_ = RadioStatus::Idle;
  Kind pending_ = Kind::MembershipProbe;
  uint32_t sequence_ = 0;
  roo_time::Uptime start_;
  roo_time::Duration budget_ = kDefaultBudget;
  uint8_t attempts_ = 0;

  struct Attempt {
    Bytes<16> digest{};
    uint32_t wire = 0;
    roo_time::Uptime sent;
  };
  Attempt attempts_sent_[3]{};
  std::unique_ptr<Goal[]> goals_;
  size_t capacity_ = 0;

  struct ReplyHistory {
    uint32_t sequence = 0;
    roo_time::Uptime last[3];
    uint8_t sent = 0;
  };
  ReplyHistory history_[3]{};
};

/// Signs authoritative absence with a per-hub rolling budget. Use only after a
/// successful registry lookup.
class AbsenceResponder {
 public:
  /// Accepts up to four distinct checks per second and suppresses duplicate
  /// attempts for two seconds.
  bool answer(roo_time::Uptime now, const Network& network,
              const Bytes<32>& seed, const Packet& request, Packet& reply);

 private:
  struct Recent {
    Bytes<16> digest{};
    roo_time::Uptime time;
    bool used = false;
  };
  Recent recent_[8]{};
};

}  // namespace radio
}  // namespace roo_comms
