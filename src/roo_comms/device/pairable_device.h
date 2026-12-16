#pragma once

#include <functional>
#include <memory>

#include "roo_comms/device/state_signaler.h"
#include "roo_comms/radio/esp_now_link.h"
#include "roo_comms/radio/local_pairing.h"
#include "roo_scheduler.h"
#include "roo_time.h"

namespace roo_comms {

/// Ready invites the application to take a fresh sample. Error indicates a
/// storage or radio startup failure. Incompatible keeps the old credentials
/// disabled until the owner pairs again or explicitly calls forget().
enum class DeviceState {
  Startup,
  Unpaired,
  Pairing,
  Ready,
  Incompatible,
  Error
};

/// Sent means local completion without a requested receipt. Only Confirmed
/// proves hub reception. Failed includes a negative local completion in the
/// same broadcast batch when reception could not be proved.
/// Interrupted means pairing changed during a report.
enum class ReportResult { Sent, Confirmed, Unconfirmed, Failed, Interrupted };

/// Optional device behavior. Actuators always keep the radio on.
struct DeviceOptions {
  /// Supplies output control and measurements. Must outlive this device.
  DeviceEvents* events = nullptr;

  /// Include the common power sample in each report.
  bool reports_power = false;

  /// Keep a sensor listening and check membership between reports.
  bool always_on = false;

  /// Time between checks, up to UINT32_MAX ms. Zero disables routine checks.
  roo_time::Duration check_interval = kDefaultCheckInterval;

  /// ESP-NOW mode shared with the hub and any repeaters.
  Mode mode = kLongRangeMode;
};

/// Scheduler-driven secure ESP-NOW terminal. Keep one instance alive for the
/// lifetime of the radio. Call application methods on the scheduler task.
class PairableDevice final : private DeviceEvents {
 public:
  using Options = DeviceOptions;

  /// Place in trusted RTC memory. Never restore this from a backup.
  struct Memory {
    radio::PairingMemory pairing{};
    radio::SleepSchedule schedule{};
    int64_t sleep_start_us = 0;
    int64_t due_us = 0;
  };

  /// Binds active-low @p button_gpio and retained @p memory to @p scheduler.
  /// Optional @p signaler and @p storage must outlive the device. By default
  /// use the three witnessed roo-v1-device NVS collections.
  PairableDevice(roo_scheduler::SchedulingService& scheduler, int button_gpio,
                 Memory& memory, StateSignaler* signaler = nullptr,
                 radio::Blobs* storage = nullptr);

  /// Starts button handling and enrollment once, before enabling Wi-Fi.
  /// Keep @p descriptor alive and unchanged. @p on_state runs on the scheduler
  /// after transitions, including initial readiness. Routine sampling starts
  /// with Wi-Fi off. Use @p options to supply long-lived hardware callbacks
  /// and configure checks. Actuators require DeviceEvents::apply().
  void begin(const Descriptor& descriptor,
             std::function<void(DeviceState)> on_state, Options options = {});

  /// Forgets this installation on the scheduler task, preserving the PIN.
  /// Interrupts a pending report. Remove the hub entry separately.
  bool forget();

  /// Persists and applies a local actuator change, then publishes its state.
  /// False can mean publication or application failed after the durable
  /// target changed. Retry with an absolute target.
  bool setLocalOutputs(uint32_t outputs, Check check = Check::IfDue);

  /// Returns the last state delivered to the application.
  DeviceState state() const { return state_; }

  /// Takes one sample for transmission, consuming @p reading during the call.
  /// Requires Ready, no outstanding report, a positive @p budget and a
  /// nonempty @p done. Returns false if any condition or radio startup fails.
  /// Otherwise invokes @p done once on the scheduler after processing, local
  /// transmit drain and LED feedback, or on timeout or interruption.
  bool publishState(const State& reading,
                    std::function<void(ReportResult)> done,
                    Check check = Check::IfDue,
                    roo_time::Duration budget = kDefaultBudget);

  /// For sleeping sensors only. Sleeps until @p duration elapses or the pairing
  /// button changes. Call after completion or startup failure. A short tap
  /// resumes the original sleep interval. Returns false if busy or unable to
  /// arm the wake sources.
  bool sleepFor(roo_time::Duration duration);

 private:
  void wake();
  void service();
  void serviceBeforeRadio();
  void serviceReport(roo_time::Uptime now, bool holding);
  bool reportReady(roo_time::Uptime now);
  bool startRadio();
  PowerState powerState() override;
  void plugMeasurements(roo::comms::SmartPlugState& sample) override;
  void customMeasurements(roo::comms::CustomState& sample) override;
  void hubTime(roo_time::WallTime utc, roo_time::Uptime now,
               roo_time::Duration elapsed) override;
  bool apply(uint32_t outputs) override;
  void enrolled(const Address& device) override;
  void unpaired() override;
  void statusChanged(RadioStatus status) override;
  void pairingChanged(bool active) override;
  void transmitDrained() override;
  void transition(DeviceState state);
  void finish(ReportResult result);
  void armTimer();

  Memory& memory_;
  StateSignaler* signaler_;
  radio::Blobs& storage_;
  radio::PairingStore store_;
  radio::EspNowLink link_;
  std::unique_ptr<radio::TerminalStation> station_;
  const Descriptor* descriptor_ = nullptr;
  Options options_{};
  uint8_t flags_ = 0;
  DeviceState state_ = DeviceState::Startup;
  std::function<void(DeviceState)> on_state_;
  std::function<void(ReportResult)> done_;
  ReportResult result_ = ReportResult::Failed;
  uint32_t failures_before_ = 0;
  bool awaiting_receipt_ = false;
  bool drained_ = false;
  bool flashed_ = false;
  bool button_wake_ = false;
  roo_time::Uptime paired_until_ = roo_time::Uptime::Max();
  roo_time::Uptime report_deadline_ = roo_time::Uptime::Max();
  roo_time::Uptime feedback_until_ = roo_time::Uptime::Max();
  roo_scheduler::SingletonTask work_;
  roo_scheduler::SingletonTask timer_;
  radio::LocalPairing pairing_;
};

}  // namespace roo_comms
