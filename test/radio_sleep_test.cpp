#include <gtest/gtest.h>

#include "roo_comms/radio/sleep.h"

namespace roo_comms {
namespace radio {

namespace {

// Verifies that a button wake invalidates a coincident timer checkpoint.
TEST(RadioSleep, TimerOnly) {
  constexpr uint32_t timer = uint32_t{1} << ESP_SLEEP_WAKEUP_TIMER;
  constexpr uint32_t button = uint32_t{1} << ESP_SLEEP_WAKEUP_GPIO;
  EXPECT_TRUE(detail::TimerOnly(timer));
  EXPECT_FALSE(detail::TimerOnly(0));
  EXPECT_FALSE(detail::TimerOnly(button));
  EXPECT_FALSE(detail::TimerOnly(timer | button));
}

}  // namespace
}  // namespace radio
}  // namespace roo_comms
