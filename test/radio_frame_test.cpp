#include <gtest/gtest.h>

#include <algorithm>
#include <string>

#include "roo_comms/internal/frame.h"

namespace roo_comms {
namespace radio {

namespace {

std::string Hex(const Packet& p) {
  constexpr char digits[] = "0123456789abcdef";
  std::string result;
  for (size_t i = 0; i < p.size; ++i) {
    result += digits[p.bytes[i] >> 4];
    result += digits[p.bytes[i] & 15];
  }
  return result;
}

// Verifies the independently specified probe, rotation offer and both tags.
TEST(RadioFrame, WireFixtures) {
  Network n;
  Member m;
  for (unsigned i = 0; i < 8; ++i) {
    n.id[i] = i;
    m.id[i] = 8 + i;
  }
  Bytes<40> offer{};
  for (unsigned i = 0; i < 32; ++i) {
    m.root[i] = 16 + i;
    n.forwarding[i] = 48 + i;
    offer[8 + i] = 80 + i;
  }
  Header h{Kind::MembershipProbe, 0, 0, false, m.id, 0xffff0000};
  Packet p;
  ASSERT_TRUE(Seal(n, m, h, nullptr, 0, nullptr, p));
  EXPECT_EQ(Hex(p),
            "52c1000308090a0b0c0d0e0f97a2689664ddb2344f372337e9b88f709caef58d64"
            "a590483fda119f");
  Bytes<16> digest;
  ASSERT_TRUE(Fingerprint(n, p, digest));
  Packet reply;
  Header response{Kind::Recognized, 0, 0, false, m.id, 42};
  ASSERT_TRUE(Seal(n, m, response, offer.data(), 40, &digest, reply));
  EXPECT_EQ(Hex(reply),
            "52c1000408090a0b0c0d0e0f79a84d221fe376e1be1fe4f4fd12c6c4fef32f0c23"
            "2116b5524e60da7d92a1748ac00682b974ffc45790d87a7608ba84510aad0f9574"
            "050320a2bcc7c6efb40468cde0ba");
  Bytes<208> body;
  Header parsed;
  for (int hop = 0; hop <= 3; ++hop) {
    ASSERT_TRUE(Open(n, m, reply, &digest, parsed, body));
    ASSERT_EQ(parsed.sequence, 42u);
    ASSERT_TRUE(Open(n, m, p, nullptr, parsed, body));
    EXPECT_EQ(parsed.sequence, h.sequence);
    EXPECT_EQ(Forward(n, p), hop < 3);
    EXPECT_EQ(Forward(n, reply), hop < 3);
  }
  Bytes<32> seed{};
  Bytes<32> pub;
  ASSERT_TRUE(crypto::PublicKey(seed, pub));
  ASSERT_TRUE(SignAbsence(n, seed, p, reply));
  ASSERT_TRUE(Inspect(n, p, parsed));
  EXPECT_TRUE(VerifyAbsence(n, pub, reply, m.id, parsed.sequence, 0, digest));
  digest[0] ^= 1;
  EXPECT_FALSE(VerifyAbsence(n, pub, reply, m.id, parsed.sequence, 0, digest));

  constexpr char label[] = "roo_comms/v1/rotate";
  Member successor;
  successor.id = m.id;
  ASSERT_TRUE(crypto::Derive(m.root.data(), 32, offer.data() + 8, 32,
                             reinterpret_cast<const uint8_t*>(label),
                             sizeof(label) - 1, successor.root.data(), 32));
  h.phase = true;
  h.sequence = 1;
  ASSERT_TRUE(Seal(n, successor, h, nullptr, 0, nullptr, p));
  EXPECT_EQ(Hex(p),
            "52c1008308090a0b0c0d0e0fa3bb8eeadaea2a5cd1dc023489724b2f09c348d8cc"
            "8ce46af2bc3c86");
  ASSERT_TRUE(Fingerprint(n, p, digest));
  response.sequence = 1;
  ASSERT_TRUE(Seal(n, successor, response, offer.data(), 8, &digest, reply));
  EXPECT_EQ(Hex(reply),
            "52c1000408090a0b0c0d0e0f481c2e89077a50e1d978d3b79096b968a9c8986035"
            "b2c72c8e25597461f98b73e81a94f1");
  EXPECT_FALSE(Open(n, m, reply, &digest, parsed, body));
  digest[15] ^= 1;
  EXPECT_FALSE(Open(n, successor, reply, &digest, parsed, body));
}

// Verifies both packed bytes exhaustively after recomputing the group tag.
TEST(RadioFrame, BoundsAndIntegrity) {
  Network n{};
  Member m{};
  Packet p;
  Bytes<208> body{};
  Header h{Kind::Command, 0, 0, false, m.id, 1};
  ASSERT_FALSE(Seal(n, m, h, body.data(), 209, nullptr, p));
  ASSERT_TRUE(Seal(n, m, h, body.data(), 208, nullptr, p));
  EXPECT_EQ(p.size, 248u);
  for (size_t index : {2, 3}) {
    for (unsigned packed = 0; packed < 256; ++packed) {
      Packet changed = p;
      changed.bytes[index] = packed;
      Bytes<248> input{};
      std::copy_n(changed.bytes.begin(), 240, input.begin() + 8);
      Bytes<32> tag;
      ASSERT_TRUE(crypto::Mac(n.forwarding, input.data(), input.size(), tag));
      std::copy_n(tag.begin(), 8, changed.bytes.begin() + 240);
      Header parsed;
      EXPECT_EQ(Inspect(n, changed, parsed),
                index == 2 ? (packed >> 4) <= 2 && (packed & 15) <= 3
                           : packed == 1 || (packed & 63) == 2);
      EXPECT_EQ(Open(n, m, changed, nullptr, parsed, body),
                index == 2 ? packed <= 3 : packed == 1);
    }
  }
}

}  // namespace
}  // namespace radio
}  // namespace roo_comms
