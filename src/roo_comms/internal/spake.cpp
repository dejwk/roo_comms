// P-256 point operations adapted from NIST PION (NIST-PD).
// See third_party/PION_LICENSE.md for the source revision and license.
#include "roo_comms/internal/spake.h"

#include <mbedtls/build_info.h>
#include <mbedtls/ecp.h>
#if MBEDTLS_VERSION_MAJOR >= 4
#include "roo_comms/internal/crypto_psa.h"
#else
#include <mbedtls/pkcs5.h>
#endif

#include <algorithm>
#if defined(ESP_PLATFORM) && !defined(ROO_TESTING)
#include <esp_random.h>
#else
#include <openssl/rand.h>
#endif
namespace roo_comms {
namespace radio {

namespace detail {

namespace {

template <typename T, void (*Init)(T*), void (*Free)(T*)>
struct Object {
  T v;
  Object() { Init(&v); }
  ~Object() { Free(&v); }
  Object(const Object&) = delete;
  Object& operator=(const Object&) = delete;
};

using Group =
    Object<mbedtls_ecp_group, mbedtls_ecp_group_init, mbedtls_ecp_group_free>;
using Point =
    Object<mbedtls_ecp_point, mbedtls_ecp_point_init, mbedtls_ecp_point_free>;
using Scalar = Object<mbedtls_mpi, mbedtls_mpi_init, mbedtls_mpi_free>;
constexpr Bytes<65> kM = {
    0x04, 0x88, 0x6e, 0x2f, 0x97, 0xac, 0xe4, 0x6e, 0x55, 0xba, 0x9d,
    0xd7, 0x24, 0x25, 0x79, 0xf2, 0x99, 0x3b, 0x64, 0xe1, 0x6e, 0xf3,
    0xdc, 0xab, 0x95, 0xaf, 0xd4, 0x97, 0x33, 0x3d, 0x8f, 0xa1, 0x2f,
    0x5f, 0xf3, 0x55, 0x16, 0x3e, 0x43, 0xce, 0x22, 0x4e, 0x0b, 0x0e,
    0x65, 0xff, 0x02, 0xac, 0x8e, 0x5c, 0x7b, 0xe0, 0x94, 0x19, 0xc7,
    0x85, 0xe0, 0xca, 0x54, 0x7d, 0x55, 0xa1, 0x2e, 0x2d, 0x20,
};

constexpr Bytes<65> kN = {
    0x04, 0xd8, 0xbb, 0xd6, 0xc6, 0x39, 0xc6, 0x29, 0x37, 0xb0, 0x4d,
    0x99, 0x7f, 0x38, 0xc3, 0x77, 0x07, 0x19, 0xc6, 0x29, 0xd7, 0x01,
    0x4d, 0x49, 0xa2, 0x4b, 0x4f, 0x98, 0xba, 0xa1, 0x29, 0x2b, 0x49,
    0x07, 0xd6, 0x0a, 0xa6, 0xbf, 0xad, 0xe4, 0x50, 0x08, 0xa6, 0x36,
    0x33, 0x7f, 0x51, 0x68, 0xc6, 0x4d, 0x9b, 0xd3, 0x60, 0x34, 0x80,
    0x8c, 0xd5, 0x64, 0x49, 0x0b, 0x1e, 0x65, 0x6e, 0xdb, 0xe7,
};

int BlindingRandom(void*, unsigned char* out, size_t size) {
  return Random(out, size) ? 0 : -1;
}

// Use blinded scalar multiplication for both secrets. Only the public
// coefficients +1 and -1 go into the variable-time group addition routine.
bool Multiply(bool hub, const Scalars& s, const Bytes<65>* peer,
              Bytes<65>& out) {
  Group g;
  Scalar x;
  Scalar w;
  Scalar one;
  Scalar sign;
  Point mask;
  Point product;
  Point input;
  Point result;
  Point base;
  bool sending = peer == nullptr;
  const auto& encoded = (hub == sending) ? kM : kN;
  if (mbedtls_ecp_group_load(&g.v, MBEDTLS_ECP_DP_SECP256R1) != 0 ||
      mbedtls_mpi_read_binary(&x.v, s.ephemeral.data(), 32) != 0 ||
      mbedtls_mpi_read_binary(&w.v, s.password.data(), 32) != 0 ||
      mbedtls_mpi_lset(&one.v, 1) != 0 ||
      mbedtls_mpi_lset(&sign.v, sending ? 1 : -1) != 0 ||
      mbedtls_ecp_point_read_binary(&g.v, &base.v, encoded.data(), 65) != 0 ||
      mbedtls_ecp_mul(&g.v, &mask.v, &w.v, &base.v, BlindingRandom, nullptr) !=
          0) {
    return false;
  }
  if (sending) {
    if (mbedtls_ecp_mul(&g.v, &input.v, &x.v, &g.v.G, BlindingRandom,
                        nullptr) != 0) {
      return false;
    }
  } else if ((*peer)[0] != 4 ||
             mbedtls_ecp_point_read_binary(&g.v, &input.v, peer->data(), 65) !=
                 0 ||
             mbedtls_ecp_check_pubkey(&g.v, &input.v) != 0) {
    return false;
  }
  if (mbedtls_ecp_muladd(&g.v, &product.v, &one.v, &input.v, &sign.v,
                         &mask.v) != 0 ||
      mbedtls_ecp_check_pubkey(&g.v, &product.v) != 0) {
    return false;
  }
  if (!sending && mbedtls_ecp_mul(&g.v, &result.v, &x.v, &product.v,
                                  BlindingRandom, nullptr) != 0) {
    return false;
  }
  size_t size = 0;
  return mbedtls_ecp_point_write_binary(&g.v, sending ? &product.v : &result.v,
                                        MBEDTLS_ECP_PF_UNCOMPRESSED, &size,
                                        out.data(), 65) == 0 &&
         size == 65;
}

}  // namespace
bool Random(uint8_t* out, size_t n) {
#if defined(ESP_PLATFORM) && !defined(ROO_TESTING)
  esp_fill_random(out, n);
  return true;
#else
  return RAND_bytes(out, n) == 1;
#endif
}

bool DerivePin(const Pin& pin, const Address& device, Bytes<48>& derived) {
  constexpr char label[] = "roo_comms/v1/pin";
  if (pin.length < 4 || pin.length > 10) return false;
  for (size_t i = 0; i < pin.length; ++i) {
    if (pin.digits[i] < '0' || pin.digits[i] > '9') return false;
  }
  Bytes<sizeof(label) + 6> salt;
  salt[sizeof(label) - 1] = pin.length;
  std::copy_n(label, sizeof(label) - 1, salt.begin());
  std::copy(device.begin(), device.end(), salt.end() - 6);
#if MBEDTLS_VERSION_MAJOR >= 4
  return crypto::psa::Pbkdf2(pin.digits.data(), pin.length, salt.data(),
                             salt.size(), kPinIterations, derived);
#else
  return mbedtls_pkcs5_pbkdf2_hmac_ext(
             MBEDTLS_MD_SHA256, pin.digits.data(), pin.length, salt.data(),
             salt.size(), kPinIterations, derived.size(), derived.data()) == 0;
#endif
}

bool Start(const Pin& pin, const Address& device, Scalars& s, bool* zero) {
  if (zero != nullptr) *zero = false;
  Bytes<48> derived;
  Group g;
  Scalar w;
  Scalar x;
  bool ok = DerivePin(pin, device, derived) &&
            mbedtls_ecp_group_load(&g.v, MBEDTLS_ECP_DP_SECP256R1) == 0 &&
            mbedtls_mpi_read_binary(&w.v, derived.data(), 48) == 0 &&
            mbedtls_mpi_mod_mpi(&w.v, &w.v, &g.v.N) == 0;
  if (ok && mbedtls_mpi_cmp_int(&w.v, 0) == 0) {
    if (zero != nullptr) *zero = true;
    ok = false;
  }
  ok = ok && mbedtls_mpi_write_binary(&w.v, s.password.data(), 32) == 0 &&
       mbedtls_ecp_gen_privkey(&g.v, &x.v, BlindingRandom, nullptr) == 0 &&
       mbedtls_mpi_write_binary(&x.v, s.ephemeral.data(), 32) == 0;
  crypto::Wipe(derived.data(), derived.size());
  return ok;
}

bool Share(bool hub, const Scalars& s, Bytes<65>& out) {
  return Multiply(hub, s, nullptr, out);
}

bool Confirm(bool hub, const Scalars& s, const Address& hub_mac,
             const Address& device_mac, const Bytes<65>& ha,
             const Bytes<65>& db, const Bytes<32>* context, Proofs& proofs) {
  Bytes<65> shared;
  if (!Multiply(hub, s, hub ? &db : &ha, shared)) return false;
  Bytes<8 * 6 + 6 * 2 + 65 * 3 + 32> transcript{};
  size_t pos = 0;
  auto append = [&](const uint8_t* value, size_t size) {
    transcript[pos] = size;
    pos += 8;
    std::copy_n(value, size, transcript.begin() + pos);
    pos += size;
  };
  append(hub_mac.data(), 6);
  append(device_mac.data(), 6);
  append(ha.data(), 65);
  append(db.data(), 65);
  append(shared.data(), 65);
  append(s.password.data(), 32);
  constexpr char label[] = "ConfirmationKeys";
  Bytes<sizeof(label) - 1 + 32> info{};
  size_t len = sizeof(label) - 1;
  std::copy_n(label, len, info.begin());
  if (context != nullptr) {
    std::copy(context->begin(), context->end(), info.begin() + len);
    len += 32;
  }
  Bytes<32> hash{};
  Bytes<32> keys{};
  Bytes<32> zero{};
  Bytes<32> a{};
  Bytes<32> b{};
  bool ok = crypto::Hash(transcript.data(), pos, hash) &&
            crypto::Derive(hash.data() + 16, 16, zero.data(), 32, info.data(),
                           len, keys.data(), 32);
  if (ok) {
    // HMAC pads both 16-byte confirmation keys with zeroes to its block size.
    std::copy_n(keys.begin(), 16, a.begin());
    std::copy_n(keys.begin() + 16, 16, b.begin());
    ok = crypto::Mac(a, transcript.data(), pos, proofs.hub) &&
         crypto::Mac(b, transcript.data(), pos, proofs.device);
  }
  if (ok) std::copy_n(hash.begin(), 16, proofs.key.begin());
  crypto::Wipe(a.data(), 32);
  crypto::Wipe(b.data(), 32);
  crypto::Wipe(hash.data(), 32);
  crypto::Wipe(keys.data(), 32);
  crypto::Wipe(shared.data(), 65);
  crypto::Wipe(transcript.data(), pos);
  return ok;
}

}  // namespace detail
}  // namespace radio
}  // namespace roo_comms
