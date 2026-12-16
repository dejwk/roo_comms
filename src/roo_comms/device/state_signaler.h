#pragma once

#include "roo_blink/monochrome/blinker.h"
#include "roo_blink/rgb/blinker.h"
#include "roo_scheduler.h"

namespace roo_comms {

/// Displays device or repeater state on the scheduler task. Keep the
/// signaler alive for the lifetime of the device or repeater.
class StateSignaler {
 public:
  virtual ~StateSignaler() = default;

  /// Stops ongoing indications and disables the output.
  virtual void turnOff() = 0;

  /// Restores the normal indication between pairing and reports.
  virtual void signalReady() { turnOff(); }

  /// Marks a newly completed enrollment.
  virtual void signalPaired() = 0;

  /// Indicates that the device needs pairing.
  virtual void signalUnpaired() = 0;

  /// Indicates an open commissioning window.
  virtual void signalPairing() = 0;

  /// Time to reserve for the enrollment indication before signaling Ready.
  virtual roo_time::Duration pairedDuration() const { return {}; }

  /// Starts optional report feedback and returns the hold time before
  /// turnOff().
  virtual roo_time::Duration signalReport(bool success) { return {}; }
};

/// RGB LED-based signaler for pairing state.
class RgbLedSignaler : public StateSignaler {
 public:
  /// Animates @p led using @p scheduler.
  RgbLedSignaler(roo_blink::RgbLed& led, roo_scheduler::Scheduler& scheduler);

  void turnOff() override;

  void signalPaired() override;

  roo_time::Duration pairedDuration() const override;

  void signalUnpaired() override;

  void signalPairing() override;

  roo_time::Duration signalReport(bool success) override;

 private:
  roo_blink::RgbBlinker blinker_;
};

/// Monochrome LED-based signaler for pairing state.
class MonochromeLedSignaler : public StateSignaler {
 public:
  /// Animates @p led using @p scheduler and the selected intensity.
  MonochromeLedSignaler(roo_blink::Led& led,
                        roo_scheduler::Scheduler& scheduler,
                        uint16_t normal_mode_intensity = 0);

  void turnOff() override;

  void signalReady() override;

  void signalPaired() override;

  roo_time::Duration pairedDuration() const override;

  void signalUnpaired() override;

  void signalPairing() override;

 private:
  roo_blink::Led& led_;
  roo_blink::Blinker blinker_;

  // The intensity of light in 'normal' mode (paired, active).
  uint16_t normal_mode_intensity_;
};

}  // namespace roo_comms
