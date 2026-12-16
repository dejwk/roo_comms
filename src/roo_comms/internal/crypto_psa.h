#pragma once

#include "roo_comms/internal/crypto.h"

namespace roo_comms {
namespace radio {

namespace crypto {

namespace psa {

/// Encrypts the sequence protection sample with one AES-128 block.
bool SampleMask(const Bytes<16>& key, const uint8_t* sample, Bytes<16>& mask);

/// Seals or opens a radio body of up to 208 bytes with a separate 16-byte tag.
/// Discard the output on failure.
bool Gcm(bool seal, const Bytes<16>& key, const Bytes<12>& nonce,
         const uint8_t* aad, size_t aad_size, const uint8_t* input, size_t size,
         uint8_t* out, Bytes<16>& tag);

/// Derives the 48-byte PIN input to the v1 P-256 reduction using SHA-256.
bool Pbkdf2(const uint8_t* pin, size_t pin_size, const uint8_t* salt,
            size_t salt_size, unsigned iterations, Bytes<48>& output);

}  // namespace psa
}  // namespace crypto
}  // namespace radio
}  // namespace roo_comms
