#pragma once

#include <stddef.h>
#include <stdint.h>

#include <array>

namespace roo_comms {
namespace radio {

template <size_t N>
using Bytes = std::array<uint8_t, N>;
namespace crypto {

/// Hashes a bounded protocol transcript.
bool Hash(const uint8_t* input, size_t size, Bytes<32>& digest);

/// Computes HMAC-SHA-256 with a 32-byte key.
bool Mac(const Bytes<32>& key, const uint8_t* input, size_t size,
         Bytes<32>& mac);

/// Derives up to one SHA-256 block using RFC 5869.
bool Derive(const uint8_t* secret, size_t secret_size, const uint8_t* salt,
            size_t salt_size, const uint8_t* info, size_t info_size,
            uint8_t* out, size_t out_size);

/// Encrypts a single 16-byte ciphertext sample for sequence protection.
bool SampleMask(const Bytes<16>& key, const uint8_t* sample, Bytes<16>& mask);

/// Seals or opens one GCM body. On open, callers discard output on failure.
bool Gcm(bool seal, const Bytes<16>& key, const Bytes<12>& nonce,
         const uint8_t* aad, size_t aad_size, const uint8_t* input, size_t size,
         uint8_t* out, Bytes<16>& tag);

/// Signs a status transcript using the hub's Ed25519 seed.
bool Sign(const Bytes<32>& seed, const uint8_t* input, size_t size,
          Bytes<64>& signature);

/// Verifies a status transcript against the pinned public key.
bool Verify(const Bytes<32>& public_key, const uint8_t* input, size_t size,
            const Bytes<64>& signature);

/// Derives the public signing identity from its persistent seed.
bool PublicKey(const Bytes<32>& seed, Bytes<32>& public_key);

/// Compares authenticators in constant time.
bool Equal(const uint8_t* a, const uint8_t* b, size_t size);

/// Erases temporary key material.
void Wipe(void* data, size_t size);
}  // namespace crypto
}  // namespace radio
}  // namespace roo_comms
