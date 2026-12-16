#pragma once

#include "roo_comms/internal/spake.h"
#include "roo_time.h"

namespace roo_comms {
namespace radio {

/// Credentials installed as one record after mutual confirmation.
struct Credentials {
  Network network{};
  Member member{};
  Bytes<32> signing_key{};
};

/// Commits enrollment before sending the final reply or activating new keys.
class EnrollmentStore {
 public:
  virtual ~EnrollmentStore() = default;

  /// Atomically replace the approved device entry and save its verified proof
  /// and reply for bounded restart recovery. Return false on storage or
  /// pairing-ID conflict.
  virtual bool commit(const Credentials& credentials, const Packet& proof,
                      const Packet& enrollment) = 0;
};

/// One direct, explicitly selected enrollment. Drive from one scheduler task
/// using the same monotonic clock.
class Enrollment {
 public:
  ~Enrollment() { cancel(); }
  /// Starts inactive until select() or approve() supplies a transaction.
  Enrollment() = default;
  Enrollment(const Enrollment&) = delete;
  Enrollment& operator=(const Enrollment&) = delete;

  /// True while the exchange can still progress.
  bool active() const { return active_; }

  /// Drop an outstanding session and erase ephemeral secrets.
  void cancel();

  /// Starts the selected device's unicast discovery and human approval wait.
  bool select(roo_time::Uptime now, roo_time::Uptime window_end,
              const Address& device, const Address& hub,
              const Bytes<8>& network, uint8_t channel, const Packet& discovery,
              const Pin& pin);

  /// Starts an explicitly approved hub exchange. The caller has checked source
  /// MAC, descriptor, role and replacement consent.
  bool approve(roo_time::Uptime now, roo_time::Uptime window_end,
               const Address& hub, uint8_t channel, const Packet& discovery,
               const Pin& pin, const Credentials& proposed);

  /// Emits the current outbound packet immediately and at one-second intervals
  /// while waiting.
  bool poll(roo_time::Uptime now, Packet& wire);

  /// Next poll() deadline, or roo_time::Uptime::Max() when idle.
  roo_time::Uptime nextPoll() const;

  /// Processes unicast from the selected peer, returning a reply if ready.
  /// Commit must outlive the call.
  bool receive(roo_time::Uptime now, const Address& from, const Packet& wire,
               EnrollmentStore& store, Packet& reply);

 private:
  friend class HubStation;
  friend class TerminalStation;

  // Typed stations instantiate only their own side of the protocol.
  template <bool Hub>
  bool receiveFor(roo_time::Uptime now, const Address& from, const Packet& wire,
                  EnrollmentStore& store, Packet& reply);

  bool start(bool hub, roo_time::Uptime now, roo_time::Uptime end,
             const Address& addr, uint8_t channel, const Packet& discover,
             const Pin& pin);
  bool advance(roo_time::Uptime now, const Commission& message);
  bool exchangeKeys(const Packet& request);
  bool acceptInvite(roo_time::Uptime now, const Commission& m,
                    const Packet& wire, Commission& next);

  void acceptEnrollment(const Commission& m, const Packet& wire,
                        EnrollmentStore& store);

  bool finishApproval(const Commission& m, const Packet& wire,
                      EnrollmentStore& store, Packet& reply);

  bool makeEnrollment(Packet& packet);
  Address hub_{};
  Address device_{};
  uint8_t channel_ = 0;
  bool hub_role_ = false;
  bool active_ = false;
  roo_time::Uptime window_end_;
  roo_time::Uptime deadline_;
  roo_time::Uptime next_send_;
  Step expected_ = Step::Ready;
  Bytes<16> nonce_{};
  Bytes<16> hub_nonce_{};
  Bytes<65> share_{};
  Bytes<16> enroll_key_{};
  Credentials credentials_{};
  detail::Scalars scalars_;
  detail::Proofs proofs_;
  Packet discovery_;
  Packet invite_;
  Packet previous_;
  Packet outgoing_;
};

}  // namespace radio
}  // namespace roo_comms
