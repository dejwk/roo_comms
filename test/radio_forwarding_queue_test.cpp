#include <gtest/gtest.h>

#include "roo_comms/internal/forwarding_queue.h"
#include "test/radio_test_time.h"

namespace roo_comms {
namespace radio {

namespace {

// Verifies three serial hops, diamond duplicate suppression and a lower-hop
// copy improving reach.
TEST(ForwardingQueue, BranchAndChain) {
  Network n{};
  Member m{};
  Packet p;
  Packet a;
  Packet b;
  Packet c;
  Packet unused;
  Header h{Kind::MembershipProbe, 0, 1, false, m.id, 7};
  ASSERT_TRUE(Seal(n, m, h, nullptr, 0, nullptr, p));
  ForwardingQueue left(n);
  ForwardingQueue right(n);
  ForwardingQueue shed(n);
  ForwardingQueue door(n);
  ASSERT_TRUE(left.receive(At(0), p));
  EXPECT_GE(left.nextPoll(), At(3));
  EXPECT_LE(left.nextPoll(), At(15));
  ASSERT_TRUE(right.receive(At(0), p));
  EXPECT_FALSE(left.poll(At(2), a));
  ASSERT_TRUE(left.poll(At(15), a));
  EXPECT_EQ(left.nextPoll(), roo_time::Uptime::Max());
  ASSERT_TRUE(right.poll(At(15), b));
  ASSERT_TRUE(shed.receive(At(15), a));
  EXPECT_FALSE(shed.receive(At(16), b));
  ASSERT_TRUE(shed.poll(At(30), b));
  ASSERT_TRUE(door.receive(At(30), b));
  ASSERT_TRUE(door.poll(At(45), c));
  EXPECT_EQ(c.bytes[2], 0x13);
  ForwardingQueue next(n);
  EXPECT_FALSE(next.receive(At(45), c));
  ASSERT_TRUE(next.receive(At(46), b));
  EXPECT_FALSE(next.receive(At(47), p));
  ASSERT_TRUE(next.poll(At(75), c));
  EXPECT_EQ(c.bytes[2], 0x11);
  EXPECT_FALSE(next.receive(At(90), p));
  EXPECT_FALSE(next.poll(At(100), unused));
}

// Verifies cache expiry, queue and rolling transmit limits.
TEST(ForwardingQueue, Budgets) {
  Network n{};
  Member m{};
  ForwardingQueue r(n);
  Packet p;
  Packet out;
  uint32_t seq = 0;
  for (int batch = 0; batch < 5; ++batch) {
    for (int i = 0; i < 9; ++i) {
      Header h{Kind::MembershipProbe, 0, 0, false, m.id, ++seq};
      ASSERT_TRUE(Seal(n, m, h, nullptr, 0, nullptr, p));
      EXPECT_EQ(r.receive(At(20 * batch), p), i < 8);
    }
    int sent = 0;
    while (r.poll(At(20 * batch + 15), out)) ++sent;
    EXPECT_EQ(sent, batch < 4 ? 8 : 0);
  }
  ASSERT_TRUE(r.receive(At(2100), p));
  EXPECT_TRUE(r.poll(At(2115), out));
}

}  // namespace
}  // namespace radio
}  // namespace roo_comms
