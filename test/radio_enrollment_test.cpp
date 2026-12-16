#include <gtest/gtest.h>

#include "roo_comms/internal/enrollment.h"
#include "test/radio_test_time.h"

namespace roo_comms {
namespace radio {

namespace {

struct MemoryEnrollment : EnrollmentStore {
  int count = 0;
  Credentials credentials;
  Packet proof;
  Packet final;
  bool commit(const Credentials& c, const Packet& p, const Packet& f) override {
    ++count;
    credentials = c;
    proof = p;
    final = f;
    return true;
  }
};

// Verifies approval survives keypad delay, lost messages reuse exact bytes, and
// only matching cases install keys.
TEST(Enrollment, LossAndConfirmation) {
  for (bool match : {true, false}) {
    MemoryEnrollment hub_store;
    MemoryEnrollment device_store;
    Enrollment hub;
    Enrollment device;
    Address a{1};
    Address b{2};
    Pin pin;
    ASSERT_TRUE(ParseCode("000042", 6, pin));
    Pin entered = pin;
    if (!match) ++entered.digits[5];
    Commission d{Step::Discover, b, {}};
    d.size = 4;
    d.fields[0] = 6;
    d.fields[2] = 0x22;
    Packet discover;
    Packet invite;
    Packet request;
    Packet proof;
    Packet confirmation;
    Packet final;
    Packet again;
    ASSERT_TRUE(Encode(d, discover));
    Credentials c{};
    c.member.root[0] = 89;
    c.network.id[1] = 42;
    ASSERT_TRUE(
        device.select(At(0), At(120000), b, a, c.network.id, 6, discover, pin));
    EXPECT_TRUE(device.poll(At(30000), again));
    ASSERT_TRUE(hub.approve(At(31000), At(120000), a, 6, discover, entered, c));
    ASSERT_TRUE(hub.poll(At(31000), invite));
    EXPECT_EQ(hub.nextPoll(), At(32000));
    ASSERT_TRUE(hub.poll(At(32000), again));
    EXPECT_EQ(invite.bytes, again.bytes);
    EXPECT_FALSE(device.receive(At(32001), b, invite, device_store, again));
    ASSERT_TRUE(device.receive(At(32001), a, invite, device_store, request));
    ASSERT_TRUE(hub.receive(At(32002), b, request, hub_store, proof));
    ASSERT_TRUE(hub.receive(At(32003), b, request, hub_store, again));
    EXPECT_EQ(proof.bytes, again.bytes);
    EXPECT_EQ(device.receive(At(32004), a, proof, device_store, confirmation),
              match);
    if (match) {
      ASSERT_TRUE(hub.receive(At(32005), b, confirmation, hub_store, final));
      ASSERT_TRUE(device.poll(At(33005), again));
      EXPECT_EQ(again.bytes, hub_store.proof.bytes);
      EXPECT_FALSE(
          device.receive(At(33006), a, hub_store.final, device_store, again));
      EXPECT_EQ(device_store.credentials.member.root, c.member.root);
    }
    EXPECT_EQ(hub_store.count, match ? 1 : 0);
    EXPECT_EQ(device_store.count, match ? 1 : 0);
  }
}

}  // namespace
}  // namespace radio
}  // namespace roo_comms
