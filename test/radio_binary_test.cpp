#include <gtest/gtest.h>

#include "roo_comms/device/binary_reports.h"
#include "test/radio_test_time.h"

namespace roo_comms {
namespace radio {

namespace {

// Verifies explicit false, contact edges, recovery and combined triggers.
TEST(BinaryReports, Level) {
  BinaryReports contact;
  State state;
  ASSERT_TRUE(contact.sample(At(0), false, state));
  EXPECT_TRUE(state.binary_sensor().has_active());
  EXPECT_FALSE(state.binary_sensor().active());
  EXPECT_FALSE(contact.sample(At(100), false, state));
  EXPECT_TRUE(contact.sample(At(101), true, state));
  EXPECT_TRUE(contact.sample(At(300101), true, state));
  EXPECT_TRUE(contact.sample(At(600101), false, state));
  EXPECT_FALSE(contact.sample(At(600101), false, state));
}

// Verifies that retriggering extends a motion interval without a new edge.
TEST(BinaryReports, Retrigger) {
  BinaryReports motion(roo_time::Seconds(2));
  State state;
  EXPECT_TRUE(motion.sample(At(42), true, state));
  EXPECT_FALSE(motion.sample(At(2041), true, state));
  EXPECT_EQ(motion.deadline(), At(4041));
  EXPECT_FALSE(motion.sample(At(2042), false, state));
  EXPECT_TRUE(motion.sample(At(4041), false, state));
  EXPECT_FALSE(state.binary_sensor().active());
}

}  // namespace
}  // namespace radio
}  // namespace roo_comms
