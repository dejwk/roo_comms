#pragma once

#include <memory>

#include "pairing_store.h"
#include "roo_comms/device/device_events.h"
#include "roo_time.h"
#include "station.h"

namespace roo_comms {
namespace radio {

/// Membership check policy for a terminal or repeater.
struct TerminalOptions {
  /// Time between checks, up to UINT32_MAX ms. Zero disables routine checks.
  roo_time::Duration check_interval = kDefaultCheckInterval;

  /// Powered devices can probe even when they have no readings to publish.
  bool periodic_probes = false;
};

/// Drives discovery, local reporting and commands for one paired terminal.
class TerminalStation : public Station, private JournalStore, private Delivery {
 public:
  /// Uses the loaded local pairing @p store and legal channel range on @p link.
  /// @p events supplies local device actions. By default routine checks
  /// accompany reports and never wake the station on their own.
  TerminalStation(PairingStore& store, Link& link, DeviceEvents& events,
                  TerminalOptions options = {});
  ~TerminalStation() override;

  /// Restores the stored role for applications that already checked it.
  /// After applying saved outputs, schedules one actuator snapshot on the
  /// enrolled channel. An earlier State publication satisfies this request.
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
                    roo_time::Duration budget = kDefaultBudget);

  /// Persists an actuator target and sends fresh State.
  bool setLocalOutputs(uint32_t outputs, Check mode = Check::IfDue);

  /// Initiates a standalone membership check.
  bool probe(roo_time::Duration budget = kDefaultBudget);

  /// Consumes the retained checkpoint after a scheduled deep-sleep timer wake.
  /// Call once after begin(), before any radio traffic from this terminal.
  void resumeChecks(roo_time::Duration asleep, SleepSchedule& retained);

 protected:
  void onTimer(roo_time::Uptime now) override;
  roo_time::Uptime deadline() const override;

  bool storageReady() const override;
  virtual void unbind();
  virtual bool bind(const Pairing& entry, const Profile& role,
                    const Journal& journal);

  void commission(roo_time::Uptime now, roo_time::WallTime utc,
                  const Address& from, const Address& dest, uint8_t channel,
                  const Packet& packet, const Commission& message) override;

  void data(roo_time::Uptime now, roo_time::WallTime utc,
            const Packet& packet) override;

 private:
  void transmitDrained() override { events_.transmitDrained(); }
  void notifyChanges() override;
  bool pairing_active_ = false;
  RadioStatus last_status_ = RadioStatus::Idle;

  struct Join;
  bool attach();
  void scan(roo_time::Uptime now);
  uint8_t channel() const override;
  bool save(const Journal& journal) override;
  PowerState powerState() override { return events_.powerState(); }
  void plugMeasurements(roo::comms::SmartPlugState& sample) override {
    events_.plugMeasurements(sample);
  }

  void customMeasurements(roo::comms::CustomState& sample) override {
    events_.customMeasurements(sample);
  }

  void hubTime(roo_time::WallTime utc, roo_time::Uptime now,
               roo_time::Duration elapsed) override {
    events_.hubTime(utc, now, elapsed);
  }

  bool apply(uint32_t state) override { return events_.apply(state); }

  PairingStore& store_;
  Bytes<8> pairing_id_{};
  DeviceEvents& events_;
  TerminalOptions options_;
  roo_time::Uptime scan_due_;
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
