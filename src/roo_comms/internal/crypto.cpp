#include "roo_comms/internal/crypto.h"

#include <algorithm>
#include <cstring>
#if defined(ESP_PLATFORM) && !defined(ROO_TESTING)
#include <mbedtls/build_info.h>
#include <sodium.h>
#if MBEDTLS_VERSION_MAJOR >= 4
#include "roo_comms/internal/crypto_psa.h"
#else
#include <mbedtls/aes.h>
#include <mbedtls/gcm.h>
#endif
#else
#include <openssl/crypto.h>
#include <openssl/evp.h>
#include <openssl/hmac.h>
#endif

namespace roo_comms {
namespace radio {

namespace crypto {

bool SampleMask(const Bytes<16>& key, const uint8_t* sample, Bytes<16>& mask) {
#if defined(ESP_PLATFORM) && !defined(ROO_TESTING)
#if MBEDTLS_VERSION_MAJOR >= 4
  return psa::SampleMask(key, sample, mask);
#else
  mbedtls_aes_context ctx;
  mbedtls_aes_init(&ctx);
  bool ok = mbedtls_aes_setkey_enc(&ctx, key.data(), 128) == 0 &&
            mbedtls_aes_crypt_ecb(&ctx, MBEDTLS_AES_ENCRYPT, sample,
                                  mask.data()) == 0;
  mbedtls_aes_free(&ctx);
  return ok;
#endif
#else
  EVP_CIPHER_CTX* ctx = EVP_CIPHER_CTX_new();
  int length = 0;
  bool ok = ctx != nullptr &&
            EVP_EncryptInit_ex(ctx, EVP_aes_128_ecb(), nullptr, key.data(),
                               nullptr) == 1 &&
            EVP_CIPHER_CTX_set_padding(ctx, 0) == 1 &&
            EVP_EncryptUpdate(ctx, mask.data(), &length, sample, 16) == 1 &&
            length == 16;
  EVP_CIPHER_CTX_free(ctx);
  return ok;
#endif
}

#if defined(ESP_PLATFORM) && !defined(ROO_TESTING)
void Wipe(void* p, size_t n) { sodium_memzero(p, n); }
bool Equal(const uint8_t* a, const uint8_t* b, size_t n) {
  return sodium_memcmp(a, b, n) == 0;
}

bool Hash(const uint8_t* p, size_t n, Bytes<32>& out) {
  return crypto_hash_sha256(out.data(), p, n) == 0;
}

static bool Hmac(const uint8_t* key, size_t k, const uint8_t* p, size_t n,
                 Bytes<32>& out) {
  crypto_auth_hmacsha256_state ctx;
  bool ok = crypto_auth_hmacsha256_init(&ctx, key, k) == 0 &&
            crypto_auth_hmacsha256_update(&ctx, p, n) == 0 &&
            crypto_auth_hmacsha256_final(&ctx, out.data()) == 0;
  Wipe(&ctx, sizeof(ctx));
  return ok;
}

bool Gcm(bool seal, const Bytes<16>& key, const Bytes<12>& nonce,
         const uint8_t* aad, size_t aad_size, const uint8_t* input, size_t n,
         uint8_t* out, Bytes<16>& tag) {
#if MBEDTLS_VERSION_MAJOR >= 4
  return psa::Gcm(seal, key, nonce, aad, aad_size, input, n, out, tag);
#else
  mbedtls_gcm_context ctx;
  mbedtls_gcm_init(&ctx);
  int rc = mbedtls_gcm_setkey(&ctx, MBEDTLS_CIPHER_ID_AES, key.data(), 128);
  if (rc == 0) {
    if (seal) {
      rc = mbedtls_gcm_crypt_and_tag(&ctx, MBEDTLS_GCM_ENCRYPT, n, nonce.data(),
                                     nonce.size(), aad, aad_size, input, out,
                                     tag.size(), tag.data());
    } else {
      rc = mbedtls_gcm_auth_decrypt(&ctx, n, nonce.data(), nonce.size(), aad,
                                    aad_size, tag.data(), tag.size(), input,
                                    out);
    }
  }
  mbedtls_gcm_free(&ctx);
  return rc == 0;
#endif
}

bool PublicKey(const Bytes<32>& seed, Bytes<32>& pub) {
  Bytes<64> secret;
  bool ok =
      sodium_init() >= 0 &&
      crypto_sign_seed_keypair(pub.data(), secret.data(), seed.data()) == 0;
  Wipe(secret.data(), secret.size());
  return ok;
}

bool Sign(const Bytes<32>& seed, const uint8_t* p, size_t n, Bytes<64>& sig) {
  Bytes<32> pub;
  Bytes<64> secret;
  bool ok =
      sodium_init() >= 0 &&
      crypto_sign_seed_keypair(pub.data(), secret.data(), seed.data()) == 0 &&
      crypto_sign_detached(sig.data(), nullptr, p, n, secret.data()) == 0;
  Wipe(secret.data(), secret.size());
  return ok;
}

bool Verify(const Bytes<32>& pub, const uint8_t* p, size_t n,
            const Bytes<64>& sig) {
  return sodium_init() >= 0 &&
         crypto_sign_verify_detached(sig.data(), p, n, pub.data()) == 0;
}
#else
void Wipe(void* p, size_t n) { OPENSSL_cleanse(p, n); }
bool Equal(const uint8_t* a, const uint8_t* b, size_t n) {
  return CRYPTO_memcmp(a, b, n) == 0;
}

bool Hash(const uint8_t* p, size_t n, Bytes<32>& out) {
  return EVP_Digest(p, n, out.data(), nullptr, EVP_sha256(), nullptr) == 1;
}

static bool Hmac(const uint8_t* key, size_t k, const uint8_t* p, size_t n,
                 Bytes<32>& out) {
  return HMAC(EVP_sha256(), key, k, p, n, out.data(), nullptr) != nullptr;
}

bool Gcm(bool seal, const Bytes<16>& key, const Bytes<12>& nonce,
         const uint8_t* aad, size_t aad_size, const uint8_t* input, size_t n,
         uint8_t* out, Bytes<16>& tag) {
  EVP_CIPHER_CTX* ctx = EVP_CIPHER_CTX_new();
  if (ctx == nullptr) return false;
  int len = 0;
  bool ok = EVP_CipherInit_ex(ctx, EVP_aes_128_gcm(), nullptr, key.data(),
                              nonce.data(), seal) == 1 &&
            EVP_CipherUpdate(ctx, nullptr, &len, aad, aad_size) == 1 &&
            EVP_CipherUpdate(ctx, out, &len, input, n) == 1;
  if (ok && !seal) {
    ok = EVP_CIPHER_CTX_ctrl(ctx, EVP_CTRL_GCM_SET_TAG, 16, tag.data()) == 1;
  }
  uint8_t final_block[16];
  ok = ok && EVP_CipherFinal_ex(ctx, final_block, &len) == 1;
  if (ok && seal) {
    ok = EVP_CIPHER_CTX_ctrl(ctx, EVP_CTRL_GCM_GET_TAG, 16, tag.data()) == 1;
  }
  EVP_CIPHER_CTX_free(ctx);
  return ok;
}

bool PublicKey(const Bytes<32>& seed, Bytes<32>& pub) {
  EVP_PKEY* key = EVP_PKEY_new_raw_private_key(EVP_PKEY_ED25519, nullptr,
                                               seed.data(), seed.size());
  size_t n = pub.size();
  bool ok = key != nullptr &&
            EVP_PKEY_get_raw_public_key(key, pub.data(), &n) == 1 &&
            n == pub.size();
  EVP_PKEY_free(key);
  return ok;
}

bool Sign(const Bytes<32>& seed, const uint8_t* p, size_t n, Bytes<64>& sig) {
  EVP_PKEY* key = EVP_PKEY_new_raw_private_key(EVP_PKEY_ED25519, nullptr,
                                               seed.data(), seed.size());
  EVP_MD_CTX* ctx = EVP_MD_CTX_new();
  size_t len = sig.size();
  bool ok = key != nullptr && ctx != nullptr &&
            EVP_DigestSignInit(ctx, nullptr, nullptr, nullptr, key) == 1 &&
            EVP_DigestSign(ctx, sig.data(), &len, p, n) == 1 &&
            len == sig.size();
  EVP_MD_CTX_free(ctx);
  EVP_PKEY_free(key);
  return ok;
}

bool Verify(const Bytes<32>& pub, const uint8_t* p, size_t n,
            const Bytes<64>& sig) {
  EVP_PKEY* key = EVP_PKEY_new_raw_public_key(EVP_PKEY_ED25519, nullptr,
                                              pub.data(), pub.size());
  EVP_MD_CTX* ctx = EVP_MD_CTX_new();
  bool ok = key != nullptr && ctx != nullptr &&
            EVP_DigestVerifyInit(ctx, nullptr, nullptr, nullptr, key) == 1 &&
            EVP_DigestVerify(ctx, sig.data(), sig.size(), p, n) == 1;
  EVP_MD_CTX_free(ctx);
  EVP_PKEY_free(key);
  return ok;
}
#endif
bool Mac(const Bytes<32>& key, const uint8_t* p, size_t n, Bytes<32>& mac) {
  return Hmac(key.data(), key.size(), p, n, mac);
}

bool Derive(const uint8_t* secret, size_t secret_size, const uint8_t* salt,
            size_t salt_size, const uint8_t* info, size_t info_size,
            uint8_t* out, size_t out_size) {
  Bytes<65> block;
  Bytes<32> prk;
  Bytes<32> expanded;
  if (info_size >= block.size() || out_size > expanded.size()) return false;
  std::copy_n(info, info_size, block.begin());
  block[info_size] = 1;
  bool ok = Hmac(salt, salt_size, secret, secret_size, prk) &&
            Mac(prk, block.data(), info_size + 1, expanded);
  if (ok) std::copy_n(expanded.begin(), out_size, out);
  Wipe(expanded.data(), expanded.size());
  Wipe(prk.data(), prk.size());
  return ok;
}

}  // namespace crypto
}  // namespace radio
}  // namespace roo_comms
