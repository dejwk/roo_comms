#include <gtest/gtest.h>

#include "roo_comms/device/state_signaler.h"
#include "roo_comms/internal/pairing_state.h"
#include "test/radio_test_time.h"

namespace roo_comms {
namespace {

using radio::At;
using radio::detail::PairingState;

struct Indicators : StateSignaler {
  int ready = 0;
  int paired = 0;
  int pairing = 0;
  int unpaired = 0;
  int off = 0;

  void signalReady() override { ++ready; }
  void signalPaired() override { ++paired; }
  void signalPairing() override { ++pairing; }
  void signalUnpaired() override { ++unpaired; }
  void turnOff() override { ++off; }

  roo_time::Duration pairedDuration() const override {
    return roo_time::Millis(400);
  }
};

// Verifies ordinary status changes cannot truncate or restart the success LED.
TEST(RadioSignaler, EnrollmentHold) {
  Indicators led;
  PairingState state(&led);
  EXPECT_TRUE(state.transition(DeviceState::Pairing, At(10)));
  state.enrolled(At(20));
  EXPECT_EQ(led.paired, 1);
  EXPECT_EQ(state.deadline(), At(420));
  EXPECT_FALSE(state.transition(DeviceState::Ready, At(419)));
  EXPECT_EQ(led.ready, 0);
  EXPECT_TRUE(state.transition(DeviceState::Ready, At(420)));
  EXPECT_EQ(state.current(), DeviceState::Ready);
  EXPECT_EQ(state.deadline(), roo_time::Uptime::Max());
  EXPECT_FALSE(state.transition(DeviceState::Ready, At(421)));
  EXPECT_EQ(led.ready, 1);
}

// Verifies a new pairing window, local removal and errors take priority over
// a success indication, even when the previous window just closed.
TEST(RadioSignaler, EnrollmentInterrupted) {
  Indicators led;
  PairingState state(&led);
  ASSERT_TRUE(state.transition(DeviceState::Pairing, At(0)));
  state.enrolled(At(1));
  EXPECT_FALSE(state.transition(DeviceState::Pairing, At(2)));
  EXPECT_EQ(led.pairing, 2);
  EXPECT_EQ(state.deadline(), roo_time::Uptime::Max());
  state.enrolled(At(3));
  EXPECT_TRUE(state.transition(DeviceState::Unpaired, At(4)));
  EXPECT_EQ(led.unpaired, 1);
  EXPECT_EQ(state.deadline(), roo_time::Uptime::Max());
  EXPECT_TRUE(state.transition(DeviceState::Error, At(5)));
  EXPECT_EQ(led.off, 1);
  EXPECT_EQ(led.ready, 0);
}

// Verifies headless devices can start immediately after enrollment.
TEST(RadioSignaler, NoIndicator) {
  PairingState state(nullptr);
  ASSERT_TRUE(state.transition(DeviceState::Pairing, At(0)));
  state.enrolled(At(1));
  EXPECT_TRUE(state.transition(DeviceState::Ready, At(1)));
  EXPECT_EQ(state.deadline(), roo_time::Uptime::Max());
}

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

// Verifies an RGB report replaces a repeating animation without a stale
// transition.
TEST(RadioSignaler, ReportOverridesPairing) {
  roo_scheduler::SchedulingService scheduler;
  Pixel led;
  RgbLedSignaler signaler(led, scheduler);
  StateSignaler& shared = signaler;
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
