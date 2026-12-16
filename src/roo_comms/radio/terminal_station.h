#pragma once
#include <memory>

#include "pairing_store.h"
#include "station.h"

namespace roo_comms {
namespace radio {
/// Local device callbacks on the station task. Defer reentrant mutations.
class TerminalEvents {
 public:
  virtual ~TerminalEvents() = default;

  /// Samples common power information for a local State.
  virtual PowerState powerState() { return {}; }

  /// Supplies available meter readings before the endpoint sets the switch.
  virtual void plugMeasurements(roo::comms::SmartPlugState&) {}

  /// Supplies available measurements before replying to a custom device read.
  virtual void customMeasurements(roo::comms::CustomState&) {}

  /// Receives authenticated UTC, local monotonic receipt time and elapsed
  /// milliseconds.
  virtual void hubTime(uint64_t utc, uint64_t received_at, uint64_t elapsed) {}

  /// Applies and, on restart, reconciles the local relay output state.
  virtual bool apply(uint32_t) { return false; }

  /// Announces the opening or closing of the pairing window.
  virtual void pairingChanged(bool active) {}

  /// Announces transitions such as receipt, timeout and pairing loss.
  virtual void statusChanged(Status status) {}

  /// Signals that all enqueued frames completed locally.
  virtual void transmitDrained() {}

  /// Reports that credentials were installed.
  virtual void enrolled(const Address&) {}

  /// Reports a successful local removal of an existing pairing.
  virtual void unpaired() {}
};

/// Membership check policy for a terminal or repeater.
struct TerminalOptions {
  /// Zero disables routine checks. Explicit checks and key maintenance remain.
  uint32_t check_interval_ms = kDefaultCheckIntervalMs;

  /// Powered devices can probe even when they have no readings to publish.
  bool periodic_probes = false;
};

/// Drives discovery, local reporting and commands for one paired terminal.
class TerminalStation : public Station, private JournalStore, private Delivery {
 public:
  /// Uses the loaded local pairing @p store and legal channel range on @p link.
  /// @p events supplies local device actions. By default routine checks
  /// accompany reports and never wake the station on their own.
  TerminalStation(PairingStore& store, Link& link, TerminalEvents& events,
                  TerminalOptions options = {});
  ~TerminalStation() override;

  /// Restores the stored role for applications that already checked it.
  bool begin() override;

  /// Restores only enrollments matching @p hardware and @p flags. A mismatch
  /// keeps local pairing and forget available with no active endpoint.
  bool begin(const Descriptor& hardware, uint8_t flags = 0);

  /// Returns true for any stored enrollment, including a disabled one.
  bool hasPairing() const { return store_.current() != nullptr; }

  /// Closes discovery and returns to the enrolled channel.
  void cancel() override;

  /// Cancels discovery and retires the local pairing, preserving the PIN.
  /// Does not contact the hub. A failed commit stops traffic until recovery.
  bool forget();

  /// Returns the local endpoint or nullptr when unpaired.
  const Endpoint* endpoint() const { return endpoint_.get(); }

  /// Begins discovery after a local button press. Supply the device's
  /// saved digits and common capability flags.
  bool openPairing(const Descriptor& descriptor, const char* digits,
                   size_t length, uint8_t capabilities = 0);

  /// Publishes an enrolled device's fresh reading immediately.
  bool publishState(const State& data, Check check = Check::IfDue,
                    uint16_t budget_ms = 550);

  /// Persists an actuator target and sends fresh State.
  bool setLocalOutputs(uint32_t outputs, Check mode = Check::IfDue);

  /// Initiates a standalone membership check.
  bool probe(uint16_t budget_ms = 550);

  /// Consumes the retained checkpoint after a scheduled deep-sleep timer wake.
  /// Call once after begin(), before any radio traffic from this terminal.
  void resumeChecks(uint64_t asleep_ms, SleepSchedule& retained);

 protected:
  void onTimer(uint64_t now) override;
  uint64_t deadline() const override;

  bool storageReady() const override;
  virtual void unbind();
  virtual bool bind(const Pairing& entry, const Profile& role,
                    const Journal& journal);

  void commission(uint64_t now, uint64_t utc, const Address& from,
                  const Address& dest, uint8_t channel, const Packet& packet,
                  const Commission& message) override;

  void data(uint64_t now, uint64_t utc, const Packet& packet) override;

 private:
  void transmitDrained() override { events_.transmitDrained(); }
  void notifyChanges() override;
  bool pairing_active_ = false;
  Status last_status_ = Status::Idle;

  struct Join;
  bool attach();
  void scan(uint64_t now);
  uint8_t channel() const override;
  bool save(const Journal& journal) override;
  PowerState powerState() override { return events_.powerState(); }
  void plugMeasurements(roo::comms::SmartPlugState& sample) override {
    events_.plugMeasurements(sample);
  }

  void customMeasurements(roo::comms::CustomState& sample) override {
    events_.customMeasurements(sample);
  }

  void hubTime(uint64_t utc, uint64_t now, uint64_t elapsed) override {
    events_.hubTime(utc, now, elapsed);
  }

  bool apply(uint32_t state) override { return events_.apply(state); }

  PairingStore& store_;
  Bytes<8> pairing_id_{};
  TerminalEvents& events_;
  TerminalOptions options_;
  uint64_t scan_due_ = 0;
  uint8_t scanned_ = 0;
  uint8_t tuned_ = 0;
  Pin pin_{};
  Discovery discovery_;
  Packet discover_;
  std::unique_ptr<Endpoint> endpoint_;
  std::unique_ptr<Join> local_;
};

}  // namespace radio
}  // namespace roo_comms
