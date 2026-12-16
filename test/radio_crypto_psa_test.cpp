#include <gtest/gtest.h>

#include <cstring>

#include "roo_comms/internal/crypto_psa.h"
#include "roo_comms/internal/spake.h"

namespace roo_comms {
namespace radio {

namespace {

// Verifies one unpadded AES block against the host frame implementation.
TEST(RadioPsa, SequenceMask) {
  Bytes<16> key{1, 2, 3};
  Bytes<16> sample{4, 5, 6};
  Bytes<16> expected;
  Bytes<16> actual;
  ASSERT_TRUE(crypto::SampleMask(key, sample.data(), expected));
  ASSERT_TRUE(crypto::psa::SampleMask(key, sample.data(), actual));
  EXPECT_EQ(actual, expected);
}

// Verifies both directions for probes, unaligned reports, enrollment and
// maximum frames. Repeated bad tags must not exhaust volatile key slots.
TEST(RadioPsa, DetachedTag) {
  Bytes<16> key{1};
  Bytes<12> nonce{};
  Bytes<44> aad{3};
  Bytes<208> body{4};
  Bytes<208> ciphertext;
  Bytes<208> opened;
  Bytes<16> tag;
  for (size_t size : {0, 4, 24, 104, 208}) {
    nonce.back() = size;
    ASSERT_TRUE(crypto::psa::Gcm(true, key, nonce, aad.data(), aad.size(),
                                 body.data(), size, ciphertext.data(), tag));
    ASSERT_TRUE(crypto::Gcm(false, key, nonce, aad.data(), aad.size(),
                            ciphertext.data(), size, opened.data(), tag));
    EXPECT_EQ(0, std::memcmp(opened.data(), body.data(), size));

    ++nonce.back();
    ASSERT_TRUE(crypto::Gcm(true, key, nonce, aad.data(), aad.size(),
                            body.data(), size, ciphertext.data(), tag));
    tag[0] ^= 1;
    for (int i = 0; i < 32; ++i) {
      EXPECT_FALSE(crypto::psa::Gcm(false, key, nonce, aad.data(), aad.size(),
                                    ciphertext.data(), size, opened.data(),
                                    tag));
    }
    tag[0] ^= 1;
    opened.fill(0);
    ASSERT_TRUE(crypto::psa::Gcm(false, key, nonce, aad.data(), aad.size(),
                                 ciphertext.data(), size, opened.data(), tag));
    EXPECT_EQ(0, std::memcmp(opened.data(), body.data(), size));
  }
  EXPECT_FALSE(crypto::psa::Gcm(true, key, nonce, aad.data(), aad.size(),
                                body.data(), 209, ciphertext.data(), tag));
}

// Verifies both PBKDF2 blocks against the legacy backend with a leading-zero
// PIN and the v1 salt (label, PIN length and station MAC).
TEST(RadioPsa, PinDerivation) {
  Pin pin;
  ASSERT_TRUE(ParseCode("004271", 6, pin));
  Bytes<48> expected;
  ASSERT_TRUE(detail::DerivePin(pin, {2, 0, 0, 0, 0, 1}, expected));
  constexpr char salt[] = "roo_comms/v1/pin\x06\x02\x00\x00\x00\x00\x01";
  Bytes<48> actual;
  ASSERT_TRUE(crypto::psa::Pbkdf2(
      pin.digits.data(), pin.length, reinterpret_cast<const uint8_t*>(salt),
      sizeof(salt) - 1, detail::kPinIterations, actual));
  EXPECT_EQ(actual, expected);
}

}  // namespace
}  // namespace radio
}  // namespace roo_comms
