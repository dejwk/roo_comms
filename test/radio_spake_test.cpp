#include <gtest/gtest.h>

#include <algorithm>

#include "roo_comms/internal/spake.h"

namespace roo_comms {
namespace radio {

namespace {

template <size_t N>
Bytes<N> Unhex(const char (&input)[N * 2 + 1]) {
  Bytes<N> out;
  auto digit = [](char c) { return c <= '9' ? c - '0' : c - 'a' + 10; };
  for (size_t i = 0; i < N; ++i) {
    out[i] = digit(input[i * 2]) * 16 + digit(input[i * 2 + 1]);
  }
  return out;
}

// Verifies the 100-iteration PIN vector with leading zeros after P-256
// reduction.
TEST(Spake, LeadingZeros) {
  Pin pin;
  ASSERT_TRUE(ParseCode("004271", 6, pin));
  detail::Scalars scalars;
  ASSERT_TRUE(detail::Start(pin, {2, 0, 0, 0, 0, 1}, scalars));
  EXPECT_EQ(
      scalars.password,
      Unhex<32>(
          "2ba4e3539ddd7dd6d41618ba93cfdc28cf787e653dfa93e59a960a03d08f82fc"));
}

// Verifies both roles against the first P-256 vector in RFC 9382 Appendix B.
TEST(Spake, PublishedVector) {
  detail::Scalars a;
  detail::Scalars b;
  a.password = b.password = Unhex<32>(
      "2ee57912099d31560b3a44b1184b9b4866e904c49d12ac5042c97dca461b1a5f");
  a.ephemeral = Unhex<32>(
      "43dd0fd7215bdcb482879fca3220c6a968e66d70b1356cac18bb26c84a78d729");
  b.ephemeral = Unhex<32>(
      "dcb60106f276b02606d8ef0a328c02e4b629f84f89786af5befb0bc75b6e66be");
  Bytes<65> pa;
  Bytes<65> pb;
  ASSERT_TRUE(detail::Share(true, a, pa));
  ASSERT_TRUE(detail::Share(false, b, pb));
  EXPECT_EQ(
      pa,
      Unhex<65>(
          "04a56fa807caaa53a4d28dbb9853b9815c61a411118a6fe516a8798434751470f901"
          "0153ac33d0d5f2047ffdb1a3e42c9b4e6be662766e1eeb4116988ede5f912c"));
  EXPECT_EQ(
      pb,
      Unhex<65>(
          "0406557e482bd03097ad0cbaa5df82115460d951e3451962f1eaf4367a420676d098"
          "57ccbc522686c83d1852abfa8ed6e4a1155cf8f1543ceca528afb591a1e0b7"));
  Address server;
  Address client;
  std::copy_n("server", 6, server.begin());
  std::copy_n("client", 6, client.begin());
  for (bool hub : {true, false}) {
    detail::Proofs p;
    ASSERT_TRUE(
        detail::Confirm(hub, hub ? a : b, server, client, pa, pb, nullptr, p));
    EXPECT_EQ(p.key, Unhex<16>("0e0672dc86f8e45565d338b0540abe69"));
    EXPECT_EQ(p.hub, Unhex<32>("58ad4aa88e0b60d5061eb6b5dd93e80d9c4f00d127c65b3"
                               "b35b1b5281fee38f0"));
    EXPECT_EQ(p.device, Unhex<32>("d3e2e547f1ae04f2dbdbf0fc4b79f8ecff2dff314b5d"
                                  "32fe9fcef2fb26dc459b"));
  }
  pb.fill(0);
  detail::Proofs p;
  EXPECT_FALSE(detail::Confirm(true, a, server, client, pa, pb, nullptr, p));
}

}  // namespace
}  // namespace radio
}  // namespace roo_comms
