#include "roo_comms/internal/crypto_psa.h"

#include <mbedtls/build_info.h>

// Host tests compare the PSA implementation with the default host backend.
#if MBEDTLS_VERSION_MAJOR >= 4 || defined(ROO_TESTING)
#include <psa/crypto.h>

#include <algorithm>

namespace roo_comms {
namespace radio {

namespace crypto {

namespace psa {
namespace {

// Import a volatile key restricted to this operation. The caller destroys it
// before returning, including after authentication failures.
bool ImportAes(const Bytes<16>& key, psa_algorithm_t algorithm,
               psa_key_usage_t usage, psa_key_id_t& id) {
  if (psa_crypto_init() != PSA_SUCCESS) return false;
  psa_key_attributes_t attributes = PSA_KEY_ATTRIBUTES_INIT;
  psa_set_key_type(&attributes, PSA_KEY_TYPE_AES);
  psa_set_key_algorithm(&attributes, algorithm);
  psa_set_key_usage_flags(&attributes, usage);
  psa_status_t status =
      psa_import_key(&attributes, key.data(), key.size(), &id);
  psa_reset_key_attributes(&attributes);
  return status == PSA_SUCCESS;
}

}  // namespace

bool SampleMask(const Bytes<16>& key, const uint8_t* sample, Bytes<16>& mask) {
  psa_key_id_t id = PSA_KEY_ID_NULL;
  if (!ImportAes(key, PSA_ALG_ECB_NO_PADDING, PSA_KEY_USAGE_ENCRYPT, id)) {
    return false;
  }
  size_t written = 0;
  psa_status_t status =
      psa_cipher_encrypt(id, PSA_ALG_ECB_NO_PADDING, sample, mask.size(),
                         mask.data(), mask.size(), &written);
  return psa_destroy_key(id) == PSA_SUCCESS && status == PSA_SUCCESS &&
         written == mask.size();
}

bool Gcm(bool seal, const Bytes<16>& key, const Bytes<12>& nonce,
         const uint8_t* aad, size_t aad_size, const uint8_t* input, size_t size,
         uint8_t* out, Bytes<16>& tag) {
  // Single-shot PSA appends the tag. Stage only ciphertext and the tag, even
  // for an empty membership probe. The largest v1 body is 248 - 40 bytes.
  constexpr size_t kMaxBody = 208;
  if (size > kMaxBody) return false;
  psa_key_id_t id = PSA_KEY_ID_NULL;
  psa_key_usage_t usage = seal ? PSA_KEY_USAGE_ENCRYPT : PSA_KEY_USAGE_DECRYPT;
  if (!ImportAes(key, PSA_ALG_GCM, usage, id)) return false;

  Bytes<kMaxBody + 16> combined;
  size_t written = 0;
  bool ok;
  if (seal) {
    ok = psa_aead_encrypt(id, PSA_ALG_GCM, nonce.data(), nonce.size(), aad,
                          aad_size, input, size, combined.data(),
                          combined.size(), &written) == PSA_SUCCESS &&
         written == size + tag.size();
    if (ok) {
      std::copy_n(combined.data(), size, out);
      std::copy_n(combined.data() + size, tag.size(), tag.data());
    }
  } else {
    std::copy_n(input, size, combined.data());
    std::copy(tag.begin(), tag.end(), combined.begin() + size);
    ok = psa_aead_decrypt(id, PSA_ALG_GCM, nonce.data(), nonce.size(), aad,
                          aad_size, combined.data(), size + tag.size(), out,
                          size, &written) == PSA_SUCCESS &&
         written == size;
  }
  return psa_destroy_key(id) == PSA_SUCCESS && ok;
}

bool Pbkdf2(const uint8_t* pin, size_t pin_size, const uint8_t* salt,
            size_t salt_size, unsigned iterations, Bytes<48>& output) {
  if (psa_crypto_init() != PSA_SUCCESS) return false;
  psa_key_derivation_operation_t op = PSA_KEY_DERIVATION_OPERATION_INIT;
  bool ok =
      psa_key_derivation_setup(&op, PSA_ALG_PBKDF2_HMAC(PSA_ALG_SHA_256)) ==
          PSA_SUCCESS &&
      psa_key_derivation_input_integer(&op, PSA_KEY_DERIVATION_INPUT_COST,
                                       iterations) == PSA_SUCCESS &&
      psa_key_derivation_input_bytes(&op, PSA_KEY_DERIVATION_INPUT_SALT, salt,
                                     salt_size) == PSA_SUCCESS &&
      psa_key_derivation_input_bytes(&op, PSA_KEY_DERIVATION_INPUT_PASSWORD,
                                     pin, pin_size) == PSA_SUCCESS &&
      psa_key_derivation_output_bytes(&op, output.data(), output.size()) ==
          PSA_SUCCESS;
  return psa_key_derivation_abort(&op) == PSA_SUCCESS && ok;
}

}  // namespace psa
}  // namespace crypto
}  // namespace radio
}  // namespace roo_comms
#endif
