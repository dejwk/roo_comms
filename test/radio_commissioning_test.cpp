#include <gtest/gtest.h>

#include "roo_comms/radio/commissioning.h"
namespace roo_comms {
namespace radio {
namespace {
// Verifies every step length and rejects trailing, truncated and oversized
// packets.
TEST(Commissioning, Wire) {
  const size_t sizes[] = {15, 65, 96, 81, 48, 48, 136};
  for (int i = 0; i < 7; ++i) {
    Commission in{};
    in.step = static_cast<Step>(i);
    in.size = sizes[i];
    in.transaction[0] = 91;
    in.device[1] = 87;
    in.fields[0] = 64;
    Packet p;
    ASSERT_TRUE(Encode(in, p));
    EXPECT_EQ(p.size, 28 + sizes[i]);
    Commission out;
    ASSERT_TRUE(Decode(p, out));
    EXPECT_EQ(out.device, in.device);
    EXPECT_EQ(out.transaction, in.transaction);
    EXPECT_EQ(out.fields[0], 64);
    ++p.size;
    EXPECT_FALSE(Decode(p, out));
    p.size -= 2;
    EXPECT_FALSE(Decode(p, out));
  }
}

// Verifies the ten digits from the specification recover the original key
// bytes.
TEST(Commissioning, PairingKeyExample) {
  Bytes<4> key;
  ASSERT_TRUE(ParseCode("0019088743", 10, key));
  EXPECT_EQ(key, (Bytes<4>{0x01, 0x23, 0x45, 0x67}));
  EXPECT_FALSE(ParseCode("001 908 8743", 12, key));
}

// Verifies leading zeroes, both numeric boundaries, and source-bound discovery.
TEST(Commissioning, CodeAndDiscovery) {
  Bytes<4> pin;
  EXPECT_TRUE(ParseCode("0000000000", 10, pin));
  EXPECT_EQ(pin, Bytes<4>{});
  EXPECT_TRUE(ParseCode("4294967295", 10, pin));
  EXPECT_EQ(pin[0], 255);
  EXPECT_FALSE(ParseCode("4294967296", 10, pin));
  EXPECT_FALSE(ParseCode("0000000+21", 10, pin));
  EXPECT_FALSE(ParseCode("1", 1, pin));
  Discovery d;
  Commission ready{};
  ready.step = Step::Ready;
  ready.size = 15;
  ready.fields[14] = 1;
  Address a{};
  Bytes<8> network;
  uint8_t channel;
  EXPECT_FALSE(d.selected(a, network, channel));
  EXPECT_FALSE(d.observe(ready, a, 2, ready.device, ready.transaction));
  ASSERT_TRUE(d.observe(ready, a, 1, ready.device, ready.transaction));
  ASSERT_TRUE(d.observe(ready, a, 1, ready.device, ready.transaction));
  EXPECT_TRUE(d.selected(a, network, channel));
  a[0] = 1;
  EXPECT_FALSE(d.observe(ready, a, 1, ready.device, ready.transaction));
  EXPECT_FALSE(d.ambiguous());
  ready.fields[0] = 1;
  EXPECT_FALSE(d.observe(ready, a, 1, ready.device, ready.transaction));
  EXPECT_TRUE(d.ambiguous());
  EXPECT_FALSE(d.selected(a, network, channel));
}
}  // namespace
}  // namespace radio
}  // namespace roo_comms
