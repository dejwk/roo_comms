#pragma once
#include "comms.pb.h"
#include "enrollment.h"
namespace roo_comms {
namespace radio {
using Descriptor = roo::comms::PairingDescriptor;
using Data = roo::comms::DataMessage;
/// Replay and application state stored atomically for one pairing.
struct Journal {
  uint32_t reserved[6]{};
  uint32_t accepted[6]{};
  uint32_t last_checked_notification = 0;
  uint32_t outputs = 0;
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
enum class Status {
  Idle,
  Pending,
  Recognized,
  PairingLost,
  Unconfirmed,
  LocalError,
  RelayCompleted
};
enum class Check { None, IfDue, Now };

/// Default time between membership checks, measured from the last attempt.
constexpr uint32_t kDefaultCheckIntervalMs = 5 * 60 * 1000;

/// Single-use RTC checkpoint. Capture only after the last send before sleep.
/// Never restore a backup of this structure.
struct SleepSchedule {
  Bytes<8> pairing{};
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
  /// Receives a freshly authenticated notification or the result of a command.
  virtual void deliver(const Data& message) = 0;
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
  /// scheduled checks while keeping explicit requests available.
  Endpoint(bool hub, const Credentials& credentials,
           const Descriptor& descriptor, const Journal& restored,
           JournalStore& store, Delivery& sink,
           uint32_t check_interval_ms = kDefaultCheckIntervalMs);
  Endpoint(const Endpoint&) = delete;
  Endpoint& operator=(const Endpoint&) = delete;
  /// Restores the saved output target on a relay after reboot.
  bool restoreOutputs();
  /// Reports whether a terminal is due for a scheduled report check or probe.
  /// Poll the endpoint first to expire any pending exchange.
  bool checkDue(uint64_t now) const;

  /// Publishes a fresh sample immediately, optionally requesting membership
  /// confirmation.
  bool report(uint64_t now, const Data& message, Check check, Packet& out,
              uint16_t budget_ms = 550);
  /// Opens a standalone device membership check.
  bool probe(uint64_t now, Packet& out, uint16_t budget_ms = 550);
  /// Starts a hub read or write for an actuator.
  bool command(uint64_t now, const Data& request, Packet& out,
               uint16_t budget_ms = 550);
  /// Services retry times and deadlines. True supplies a packet to broadcast.
  bool poll(uint64_t now, Packet& out);
  /// Authenticates incoming data, commits accepted state, and optionally emits
  /// a reply.
  bool receive(uint64_t now, const Packet& packet, Packet& reply);
  /// Reports the current or most recently completed operation.
  Status status() const { return status_; }
  /// Monotonic time of the last positive membership check in this boot.
  uint64_t recognizedAt() const { return recognized_at_; }
  /// Captures the notification cursor and check interval immediately before
  /// sleep.
  SleepSchedule sleepSchedule(uint64_t now) const;

  /// Consumes the RTC checkpoint exactly once before the first send after a
  /// scheduled timer wake. Cold boots must discard RTC memory.
  void resumeChecks(uint64_t now, uint64_t asleep_ms, SleepSchedule& retained);

  /// Signals failure to enqueue a freshly produced packet.
  void sendFailed(const Packet& packet);

 private:
  bool persist(const Journal& next);
  bool next(Kind kind, uint32_t& number);
  bool begin(uint64_t now, Kind kind, const uint8_t* body, size_t size,
             Packet& out, uint16_t budget_ms = 550);
  bool transmit(uint8_t attempt, Packet& out);
  bool complete(uint64_t now, const Packet& packet, const Header& h);
  bool allowed(Kind kind, const Data& msg) const;
  bool ack(const Header& request, const Bytes<16>& digest, const Data* result,
           Packet& reply);
  bool applied_ = false;
  bool hub_;
  Credentials credentials_;
  MemberCipher cipher_;
  Descriptor descriptor_;
  Journal journal_;
  JournalStore& store_;
  Delivery& sink_;
  uint32_t cursor_[6]{};
  bool can_resume_ = true;
  bool failed_ = false;
  uint32_t check_interval_ms_;
  uint64_t next_check_ = 0;
  uint8_t signature_checks_ = 0;
  uint64_t recognized_at_ = 0;
  Status status_ = Status::Idle;
  Kind pending_ = Kind::Probe;
  uint32_t sequence_ = 0;
  uint64_t start_ = 0;
  uint16_t budget_ms_ = 550;
  uint8_t attempts_ = 0;
  Bytes<16> digests_[3]{};
  Bytes<12> retry_body_{};
  size_t retry_size_ = 0;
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
