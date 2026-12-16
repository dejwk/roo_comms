#include <gtest/gtest.h>

#include "roo_comms/device/pairable_device.h"
#include "roo_comms/device/state_signaler.h"
namespace roo_comms {
namespace {
struct Pixel : roo_blink::RgbLed {
  void setColor(roo_blink::Color c) override { color = c; }
  roo_blink::Color color;
};

// Verifies canceling an animation restores the configured powered idle level.
TEST(RadioSignaler, PoweredIdle) {
  struct Light : roo_blink::Led {
    uint16_t level = 0;
    void setLevel(uint16_t value) override { level = value; }
    bool fade(uint16_t, roo_time::Duration) override { return false; }
  } led;
  roo_scheduler::SchedulingService scheduler;
  MonochromeLedSignaler signaler(led, scheduler, 0x8000);
  signaler.signalPairing();
  signaler.signalReady();
  scheduler.executeEligibleTasks();
  EXPECT_EQ(led.level, 0x8000);
  EXPECT_EQ(scheduler.getNearestExecutionTime(), roo_time::Uptime::Max());
  signaler.turnOff();
  EXPECT_EQ(led.level, 0);
}

// Verifies both device APIs can share the same RGB signaler and that a report
// replaces a repeating animation without a stale transition.
TEST(RadioSignaler, ReportOverridesPairing) {
  roo_scheduler::SchedulingService scheduler;
  Pixel led;
  RgbLedSignaler signaler(led, scheduler);
  PairableDevice::StateSignaler& shared = signaler;
  EXPECT_EQ(shared.pairedDuration().inMillis(), 1200);
  shared.signalPairing();
  EXPECT_EQ(shared.signalReport(true).inMillis(), 2);
  scheduler.executeEligibleTasks();
  EXPECT_EQ(led.color.r(), 255);
  EXPECT_EQ(led.color.g(), 255);
  EXPECT_EQ(led.color.b(), 255);
  shared.signalReport(false);
  EXPECT_EQ(led.color.r(), 255);
  EXPECT_EQ(led.color.g(), 0);
  EXPECT_EQ(led.color.b(), 0);
  shared.turnOff();
  EXPECT_EQ(led.color.r(), 0);
}
}  // namespace
}  // namespace roo_comms
