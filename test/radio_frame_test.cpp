#include <gtest/gtest.h>

#include <algorithm>
#include <string>

#include "roo_comms/radio/frame.h"
namespace roo_comms {
namespace radio {
namespace {
const char* const request_wire[] = {
    "524f4f430100010100000000000000000000005146d0342e6759931d223675589f09f457e4"
    "2f4d77b1982e64dd78",
    "524f4f430100030000000000000000000000005160045bfe44ea644e71d591932b3f369ced"
    "1902f6f795f9f1f9db",
    "524f4f4301000500000000000000000000000051a12ed71192180b458b14115234acb22a79"
    "5b4cfae05be302"};
const char* const reply_wire[] = {
    "524f4f4301000200000000000000000000000007f232ad0077e16264d3b398a87cf2983dd1"
    "e64c39c16df119",
    "524f4f4301000400000000000000000000000007bb132bd8b418ecb642691edf2827121495"
    "55de550af00cdc47fc",
    "524f4f4301000200000000000000000000000007097f981d47449ca30377c0005ef5fe4111"
    "96d81d03afac66"};
const char* const absence_wire =
    "524f4f430100060000000000000000000000005167aafd6eac48232a9d1c8019f2c6ac617a"
    "ed8258e0fd1360c5f9a9b5b177562ebe423518c01cd92befd4aa5d63dd82d79d3385186d8a"
    "611a05b63023129f2500de597fb984dc0b3e";
std::string Hex(const Packet& p) {
  constexpr char digits[] = "0123456789abcdef";
  std::string result;
  for (size_t i = 0; i < p.size; ++i) {
    result += digits[p.bytes[i] >> 4];
    result += digits[p.bytes[i] & 15];
  }
  return result;
}
// Verifies independent wire fixtures including nonce, response binding, both
// tags and signature.
TEST(RadioFrame, WireFixtures) {
  Network n{};
  Member m{};
  Bytes<32> seed{};
  Bytes<32> pub;
  ASSERT_TRUE(crypto::PublicKey(seed, pub));
  const uint8_t bodies[][2] = {{0x2a, 0}, {0x32, 0}, {0, 0}};
  const Kind kinds[] = {Kind::Notification, Kind::RelayRequest, Kind::Probe};
  for (int i = 0; i < 3; ++i) {
    Header h{kinds[i], 0, 0, i == 0, m.id, 81};
    Packet req;
    ASSERT_TRUE(Seal(n, m, h, bodies[i], i == 2 ? 0 : 2, nullptr, req));
    EXPECT_EQ(Hex(req), request_wire[i]);
    Bytes<16> digest;
    ASSERT_TRUE(Fingerprint(n, req, digest));
    Bytes<206> plain;
    Header parsed;
    ASSERT_TRUE(Open(n, m, req, nullptr, parsed, plain));
    if (i < 2) {
      EXPECT_EQ(plain[0], bodies[i][0]);
    }
    Packet reply;
    const uint8_t state[] = {0x3a, 0};
    h.kind = i == 1 ? Kind::RelayResult : Kind::Recognized;
    h.check = false;
    h.sequence = 7;
    ASSERT_TRUE(Seal(n, m, h, state, i == 1 ? 2 : 0, &digest, reply));
    EXPECT_EQ(Hex(reply), reply_wire[i]);
    for (int hop = 1; hop <= 3; ++hop) {
      ASSERT_TRUE(Forward(n, req));
      Bytes<16> via;
      ASSERT_TRUE(Fingerprint(n, req, via));
      EXPECT_EQ(via, digest);
      ASSERT_TRUE(Forward(n, reply));
      ASSERT_TRUE(Open(n, m, reply, &via, parsed, plain));
    }
    EXPECT_FALSE(Forward(n, req));
    EXPECT_FALSE(Forward(n, reply));
    if (i == 2) {
      Packet absent;
      ASSERT_TRUE(SignAbsence(n, seed, req, absent));
      EXPECT_EQ(Hex(absent), absence_wire);
      ASSERT_TRUE(VerifyAbsence(n, pub, absent, m.id, 81, 0, digest));
      digest[0] ^= 1;
      EXPECT_FALSE(VerifyAbsence(n, pub, absent, m.id, 81, 0, digest));
    } else {
      digest[0] ^= 1;
    }
    EXPECT_FALSE(Open(n, m, reply, &digest, parsed, plain));
  }
}
// Verifies the two nibbles, payload boundary and authentication of immutable
// bytes.
TEST(RadioFrame, BoundsAndIntegrity) {
  Network n{};
  Member m{};
  Packet p;
  Bytes<207> body{};
  Header h{Kind::RelayRequest, 0, 0, false, m.id, 1};
  ASSERT_FALSE(Seal(n, m, h, body.data(), 207, nullptr, p));
  ASSERT_TRUE(Seal(n, m, h, body.data(), 206, nullptr, p));
  EXPECT_EQ(p.size, 250u);
  for (unsigned packed = 0; packed < 256; ++packed) {
    Packet changed = p;
    changed.bytes[5] = packed;
    Bytes<250> input{};
    std::copy_n(changed.bytes.begin(), 242, input.begin() + 8);
    Bytes<32> tag;
    ASSERT_TRUE(crypto::Mac(n.forwarding, input.data(), input.size(), tag));
    std::copy_n(tag.begin(), 8, changed.bytes.begin() + 242);
    Header parsed;
    EXPECT_EQ(Inspect(n, changed, parsed),
              (packed >> 4) <= 2 && (packed & 15) <= 3);
    Bytes<206> out;
    EXPECT_EQ(Open(n, m, changed, nullptr, parsed, out), packed <= 3);
  }
}
}  // namespace
}  // namespace radio
}  // namespace roo_comms
