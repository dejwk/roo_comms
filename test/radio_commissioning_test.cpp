#include <gtest/gtest.h>

#include "roo_comms/internal/commissioning.h"

namespace roo_comms {
namespace radio {

namespace {

// Verifies every step length and rejects trailing, truncated and oversized
// packets.
TEST(Commissioning, Wire) {
  const size_t sizes[] = {15, 66, 96, 81, 48, 48, 136};
  for (int i = 0; i < 7; ++i) {
    Commission in{};
    in.step = static_cast<Step>(i);
    in.size = sizes[i];
    in.transaction[0] = 91;
    in.device[1] = 87;
    in.fields[0] = 6;
    in.fields[2] = 0x82;
    in.fields[3] = 1;
    in.fields[4] = 61;
    in.fields[5] = 10;
    in.fields[6] = 59;
    Packet p;
    ASSERT_TRUE(Encode(in, p));
    EXPECT_EQ(p.size, 28 + sizes[i]);
    Commission out;
    ASSERT_TRUE(Decode(p, out));
    EXPECT_EQ(out.device, in.device);
    EXPECT_EQ(out.transaction, in.transaction);
    EXPECT_EQ(out.fields[0], 6);
    ++p.size;
    EXPECT_FALSE(Decode(p, out));
    p.size -= 2;
    EXPECT_FALSE(Decode(p, out));
  }
}

// Verifies all PIN profiles and every capability byte on a minimum Discover.
TEST(Commissioning, Profiles) {
  Commission d{Step::Discover, {}, {}};
  d.size = 4;
  d.fields[2] = 34;
  Packet p;
  Pin pin;
  for (unsigned width = 4; width <= 10; ++width) {
    ASSERT_TRUE(ParseCode("0000000000", width, pin));
    EXPECT_EQ(pin.length, width);
    EXPECT_EQ(pin.digits[0], '0');
    EXPECT_TRUE(ParseCode("9999999999", width, pin));
    d.fields[0] = width;
    for (unsigned flags = 0; flags < 256; ++flags) {
      d.fields[1] = flags;
      EXPECT_EQ(Encode(d, p), flags == 0);
    }
  }
  EXPECT_FALSE(ParseCode("0000000+21", 10, pin));
  EXPECT_FALSE(ParseCode("1", 1, pin));
}

// Verifies source-bound discovery and refusal of ambiguous hubs.
TEST(Commissioning, CodeAndDiscovery) {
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
