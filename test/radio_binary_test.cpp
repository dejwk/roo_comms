#include <gtest/gtest.h>

#include "roo_comms/device/binary_reports.h"

namespace roo_comms {
namespace radio {

namespace {

// Verifies explicit false, contact edges, recovery and combined triggers.
TEST(BinaryReports, Level) {
  BinaryReports contact;
  State state;
  ASSERT_TRUE(contact.sample(0, false, state));
  EXPECT_TRUE(state.binary_sensor().has_active());
  EXPECT_FALSE(state.binary_sensor().active());
  EXPECT_FALSE(contact.sample(100, false, state));
  EXPECT_TRUE(contact.sample(101, true, state));
  EXPECT_TRUE(contact.sample(300101, true, state));
  EXPECT_TRUE(contact.sample(600101, false, state));
  EXPECT_FALSE(contact.sample(600101, false, state));
}

// Verifies that retriggering extends a motion interval without a new edge.
TEST(BinaryReports, Retrigger) {
  BinaryReports motion(2000);
  State state;
  EXPECT_TRUE(motion.sample(42, true, state));
  EXPECT_FALSE(motion.sample(2041, true, state));
  EXPECT_EQ(motion.deadline(), 4041u);
  EXPECT_FALSE(motion.sample(2042, false, state));
  EXPECT_TRUE(motion.sample(4041, false, state));
  EXPECT_FALSE(state.binary_sensor().active());
}

}  // namespace
}  // namespace radio
}  // namespace roo_comms
