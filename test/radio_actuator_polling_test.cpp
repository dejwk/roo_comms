#include <gtest/gtest.h>

#include "roo_comms/internal/actuator_polling.h"
#include "roo_comms/internal/protocol_time.h"

namespace roo_comms {
namespace radio {
namespace detail {
namespace {

using roo_time::Hours;
using roo_time::Micros;
using roo_time::Millis;
using roo_time::Seconds;
using roo_time::Uptime;

// Verifies opt-in timing accepts only bounded, integral millisecond delays.
TEST(ActuatorPolling, TimingBounds) {
  HubOptions options;
  options.poll_jitter_percent = 255;
  EXPECT_TRUE(ValidPolling(options));
  options.poll_interval = Seconds(2);
  EXPECT_FALSE(ValidPolling(options));
  options.poll_jitter_percent = 50;
  EXPECT_TRUE(ValidPolling(options));
  EXPECT_EQ(PollDelay(options, false, 0), Seconds(1));
  options.poll_interval = Hours(24);
  EXPECT_TRUE(ValidPolling(options));
  EXPECT_EQ(PollDelay(options, false, UINT32_MAX), Hours(36));
  options.poll_jitter_percent = 51;
  EXPECT_FALSE(ValidPolling(options));
  options.poll_jitter_percent = 0;
  for (const roo_time::Duration interval :
       {Millis(-1), Millis(1999), Seconds(2) + Micros(1),
        Hours(24) + Millis(1)}) {
    options.poll_interval = interval;
    EXPECT_FALSE(ValidPolling(options));
  }
}

// Verifies initial spreading even without jitter, inclusive repeat bounds,
// and truncation of fractional milliseconds in the jitter radius.
TEST(ActuatorPolling, DelayDistribution) {
  HubOptions options;
  options.poll_interval = Millis(60003);
  EXPECT_EQ(PollDelay(options, false, 0), Millis(48003));
  EXPECT_EQ(PollDelay(options, false, 1u << 31), options.poll_interval);
  EXPECT_EQ(PollDelay(options, false, UINT32_MAX), Millis(72003));
  EXPECT_EQ(Deadline(Uptime::Max() - Seconds(1), PollDelay(options, false, 0)),
            Uptime::Max());

  options.poll_jitter_percent = 0;
  EXPECT_EQ(PollDelay(options, true, 0), Millis(0));
  EXPECT_EQ(PollDelay(options, true, UINT32_MAX), Millis(60002));
  EXPECT_EQ(PollDelay(options, false, 0), options.poll_interval);
  EXPECT_EQ(PollDelay(options, false, UINT32_MAX), options.poll_interval);
}

}  // namespace
}  // namespace detail
}  // namespace radio
}  // namespace roo_comms
