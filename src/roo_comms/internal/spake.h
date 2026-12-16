#pragma once

#include "roo_comms/internal/commissioning.h"

namespace roo_comms {
namespace radio {

namespace detail {

/// Fixed PBKDF2 iteration count shared by every v1 PIN profile and both peers.
inline constexpr unsigned kPinIterations = 100;

/// Sensitive inputs for one PAKE exchange. Generate anew per approval.
struct Scalars {
  Bytes<32> password{};
  Bytes<32> ephemeral{};
  ~Scalars() { crypto::Wipe(this, sizeof(*this)); }
};

/// Intermediate confirmation values. Release the enrollment key only after peer
/// confirmation.
struct Proofs {
  Bytes<16> key{};
  Bytes<32> hub{};
  Bytes<32> device{};
  ~Proofs() { crypto::Wipe(this, sizeof(*this)); }
};

/// Fills a buffer from the system cryptographic RNG while the radio is active.
bool Random(uint8_t* out, size_t size);

/// Derives the v1 PIN bytes before reduction. Wipe @p derived after use.
bool DerivePin(const Pin& pin, const Address& device, Bytes<48>& derived);

/// Derives the device-specific password scalar and generates an ephemeral
/// scalar.
bool Start(const Pin& pin, const Address& device, Scalars& scalars,
           bool* zero = nullptr);

/// Generates the RFC 9382 uncompressed public share for the given role.
bool Share(bool hub, const Scalars& scalars, Bytes<65>& out);

/// Computes both confirmations for the exact shares, identities and optional
/// AAD.
bool Confirm(bool hub, const Scalars& scalars, const Address& hub_mac,
             const Address& device_mac, const Bytes<65>& hub_share,
             const Bytes<65>& device_share, const Bytes<32>* context,
             Proofs& proofs);
}  // namespace detail
}  // namespace radio
}  // namespace roo_comms
