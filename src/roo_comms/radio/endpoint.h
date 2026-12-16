#pragma once
#include <memory>
#include <optional>

#include "codec.h"
#include "enrollment.h"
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

/// Result of a tracked read or remaining output goal.
enum class Outcome { Satisfied, Mismatch, Superseded, Unconfirmed, LocalError };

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

enum class Status {
  Idle,
  Pending,
  Recognized,
  PairingLost,
  Unconfirmed,
  LocalError,
  CommandCompleted
};

enum class Check { None, IfDue, Now };

/// Default time between membership checks, measured from the last attempt.
constexpr uint32_t kDefaultCheckIntervalMs = 5 * 60 * 1000;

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
  virtual void hubTime(uint64_t utc, uint64_t received_at, uint64_t elapsed) {}

  /// Applies the durable relay target. False leaves the command eligible for
  /// reconciliation on retry.
  virtual bool apply(uint32_t outputs) = 0;
};

/// Maintains one side of an enrolled pairing. Serialize calls on one task.
/// Construct once per restored pairing. The caller broadcasts emitted packets.
class Endpoint {
 public:
  /// Restores credentials and durable counters. The supplied store and sink
  /// must outlive the endpoint. Set @p check_interval_ms to zero to disable
  /// scheduled checks while keeping explicit requests available. Supply the
  /// monotonic time of attachment in @p installed_at for clockless rotation.
  Endpoint(bool hub, const Credentials& credentials, const Profile& profile,
           const Journal& restored, JournalStore& store, Delivery& sink,
           uint32_t check_interval_ms = kDefaultCheckIntervalMs,
           uint32_t rotation_days = 90, uint64_t installed_at = 0);

  /// Constructs a known role without optional power reporting.
  Endpoint(bool hub, const Credentials& credentials,
           const Descriptor& descriptor, const Journal& restored,
           JournalStore& store, Delivery& sink,
           uint32_t check_interval_ms = kDefaultCheckIntervalMs,
           uint32_t rotation_days = 90, uint64_t installed_at = 0);
  ~Endpoint();

  Endpoint(const Endpoint&) = delete;
  Endpoint& operator=(const Endpoint&) = delete;

  /// Restores the saved output target on a relay after reboot.
  bool restoreOutputs();

  /// Reports whether a terminal is due for a scheduled report check or probe.
  bool checkDue(uint64_t now) const;

  /// Publishes a fresh sample immediately, optionally requesting membership
  /// confirmation.
  bool publishState(uint64_t now, const State& message, Check check,
                    Packet& out, uint16_t budget_ms = 550);

  /// Persists an actuator target and publishes it with the unchanged Command
  /// cursor.
  bool setLocalOutputs(uint64_t now, uint32_t outputs, Check check,
                       Packet& out);

  /// Opens a standalone device membership check.
  bool probe(uint64_t now, Packet& out, uint16_t budget_ms = 550);

  /// Starts a hub read or write, returning the assigned ID or zero on failure.
  uint32_t command(uint64_t now, const Command& request, Packet& out,
                   uint16_t budget_ms = 550);

  /// Services retry times and deadlines. True supplies a packet to broadcast.
  bool poll(uint64_t now, Packet& out);

  /// Earliest monotonic millisecond requiring poll(), or UINT64_MAX when idle.
  uint64_t nextPoll() const;

  /// Authenticates incoming data, commits accepted state, and optionally emits
  /// a reply.
  bool receive(uint64_t now, const Packet& packet, Packet& reply,
               uint64_t utc = 0);

  /// Returns the last committed output bits, including historical observations
  /// from an earlier boot or generation. No value means no observation yet.
  std::optional<uint32_t> lastOutputs() const {
    if (journal_.observed == 0) return std::nullopt;
    return journal_.outputs;
  }

  /// True while any read or write goal is still outstanding.
  bool hasPendingCommands() const;

  /// Reports the current or most recently completed operation.
  Status status() const { return status_; }

  /// True while the terminal owes an immediate probe or awaits its receipt.
  bool probePending(uint64_t now) const {
    if (status_ == Status::Pending) return pending_ == Kind::MembershipProbe;
    return maintenance() && nextPoll() <= now;
  }

  /// Monotonic time of the last positive membership check in this boot.
  uint64_t recognizedAt() const { return recognized_at_; }

  /// Current local key generation, scoped to this pairing ID.
  uint32_t generation() const { return journal_.generation; }

  /// Exposes renewal progress and remaining sender availability.
  RotationStatus rotationStatus() const;

  /// Captures the sender cursor and check interval immediately before
  /// sleep.
  SleepSchedule sleepSchedule(uint64_t now) const;

  /// Consumes the RTC checkpoint exactly once before the first send after a
  /// scheduled timer wake. Cold boots must discard RTC memory.
  void resumeChecks(uint64_t now, uint64_t asleep_ms, SleepSchedule& retained);

  /// Signals failure to enqueue a freshly produced packet.
  void sendFailed(const Packet& packet);

 private:
  friend class HubStation;
  friend class TerminalStation;

  // Typed stations instantiate only their own side of the protocol.
  template <bool Hub>
  bool pollFor(uint64_t now, Packet& out);

  template <bool Hub>
  bool receiveFor(uint64_t now, const Packet& packet, Packet& reply,
                  uint64_t utc);

  bool persist(const Journal& next);
  struct Goal {
    uint64_t start = 0;
    uint32_t id = 0;
    uint16_t budget = 0;
    uint8_t remaining = 0;
    uint32_t desired = 0;
    uint8_t attempts = 0;
    uint32_t wire = 0;
  };
  bool next(uint32_t& number, bool maintenance = false);
  uint64_t scheduledCheck() const;
  bool maintenance() const;
  bool successor(const uint8_t* secret, Journal& state) const;
  bool recognize(uint64_t now, uint64_t utc, const Header& h, const Packet& p,
                 Packet& reply);
  bool sendCommand(Goal& goal, Packet& out);
  void finish(Goal& goal, Outcome outcome, uint32_t different = 0);
  void finishAll(Outcome outcome);
  void expire(uint64_t now);
  void resolve(const Snapshot& sample);
  bool check(uint64_t now, Packet& out);
  bool remember(uint64_t now, const Packet& out);
  bool complete(uint64_t now, const Packet& packet, Header h);
  bool acceptCommand(uint64_t now, const Header& h, const Body& body,
                     size_t size, Packet& reply);
  bool acceptSnapshot(const Header& h, const Body& body, size_t size,
                      Journal& state);

  bool acceptReport(uint64_t now, const Header& h, const Body& body,
                    const Packet& p, Packet& reply, uint64_t utc,
                    Journal& state);
  bool duplicate(const Header& h, uint64_t now);
  bool applied_ = false;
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
  uint64_t installed_at_ = 0;
  uint64_t rotation_ms_;
  uint64_t maintenance_at_ = 0;
  uint64_t publish_outputs_at_ = UINT64_MAX;
  uint32_t check_interval_ms_;
  uint64_t next_check_ = 0;
  uint8_t signature_checks_ = 0;
  uint64_t recognized_at_ = 0;
  Status status_ = Status::Idle;
  Kind pending_ = Kind::MembershipProbe;
  uint32_t sequence_ = 0;
  uint64_t start_ = 0;
  uint16_t budget_ms_ = 550;
  uint8_t attempts_ = 0;
  struct Attempt {
    Bytes<16> digest{};
    uint32_t wire = 0;
    uint64_t sent = 0;
  };
  Attempt attempts_sent_[3]{};
  std::unique_ptr<Goal[]> goals_;
  size_t capacity_ = 0;
  struct ReplyHistory {
    uint32_t sequence = 0;
    uint64_t last[3]{};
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
  bool answer(uint64_t now, const Network& network, const Bytes<32>& seed,
              const Packet& request, Packet& reply);

 private:
  struct Recent {
    Bytes<16> digest{};
    uint64_t time = 0;
    bool used = false;
  };
  Recent recent_[8]{};
};
}  // namespace radio
}  // namespace roo_comms
