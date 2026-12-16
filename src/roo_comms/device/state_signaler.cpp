#include "roo_comms/device/state_signaler.h"

namespace roo_comms {
namespace {

using roo_time::Millis;
constexpr auto kRgbPeriod = Millis(400);
constexpr int kRgbPulses = 3;
constexpr auto kMonoPeriod = Millis(1000);
constexpr int kMonoPulses = 2;
}  // namespace

RgbLedSignaler::RgbLedSignaler(roo_blink::RgbLed& led,
                               roo_scheduler::Scheduler& scheduler)
    : blinker_(led, scheduler) {}

void RgbLedSignaler::turnOff() { blinker_.turnOff(); }

void RgbLedSignaler::signalPaired() {
  blinker_.repeat(
      roo_blink::RgbBlink(kRgbPeriod, roo_blink::Color(0, 255, 0), 50),
      kRgbPulses);
}

roo_time::Duration RgbLedSignaler::pairedDuration() const {
  return kRgbPeriod * kRgbPulses;
}

roo_time::Duration RgbLedSignaler::signalReport(bool success) {
  blinker_.setColor(success ? roo_blink::Color(255, 255, 255)
                            : roo_blink::Color(255, 0, 0));
  return Millis(2);
}

void RgbLedSignaler::signalUnpaired() {
  blinker_.loop(
      roo_blink::RgbBlink(Millis(500), roo_blink::Color(255, 0, 255), 20));
}

void RgbLedSignaler::signalPairing() {
  blinker_.loop(
      roo_blink::RgbBlink(Millis(200), roo_blink::Color(0, 0, 255), 50));
}

MonochromeLedSignaler::MonochromeLedSignaler(
    roo_blink::Led& led, roo_scheduler::Scheduler& scheduler,
    uint16_t normal_mode_intensity)
    : led_(led),
      blinker_(led, scheduler),
      normal_mode_intensity_(normal_mode_intensity) {}

void MonochromeLedSignaler::turnOff() { blinker_.turnOff(); }

void MonochromeLedSignaler::signalReady() {
  blinker_.set(normal_mode_intensity_);
}

void MonochromeLedSignaler::signalPaired() {
  blinker_.repeat(roo_blink::Blink(kMonoPeriod, 50, 30, 30), kMonoPulses,
                  normal_mode_intensity_);
}

roo_time::Duration MonochromeLedSignaler::pairedDuration() const {
  return kMonoPeriod * kMonoPulses;
}

void MonochromeLedSignaler::signalUnpaired() {
  blinker_.loop(roo_blink::Blink(Millis(2000), 35, 0, 0));
}

void MonochromeLedSignaler::signalPairing() {
  blinker_.loop(roo_blink::Blink(Millis(500), 50, 0, 100));
}

}  // namespace roo_comms
