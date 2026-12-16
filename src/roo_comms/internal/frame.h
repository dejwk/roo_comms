#pragma once

#include "roo_comms/internal/crypto.h"

namespace roo_comms {
namespace radio {

/// Enrolled frame kinds, excluding the authenticated flags.
enum class Kind : uint8_t {
  Command = 1,
  State,
  MembershipProbe,
  Recognized,
  UnknownPairing
};

/// Network credentials sufficient to authenticate and forward broadcasts.
struct Network {
  Bytes<8> id;
  Bytes<32> forwarding;
};

/// End-to-end credentials unique to an enrollment.
struct Member {
  Bytes<8> id;
  Bytes<32> root;
};

/// Fields authenticated by the endpoint, except for the forwarding hop.
struct Header {
  Kind kind;
  uint8_t hop;
  uint8_t attempt;
  bool check;
  Bytes<8> pairing;

  /// Masked on Inspect and logical on Seal and Open.
  uint32_t sequence;
  bool phase = false;
};

/// One bounded ESP-NOW payload. Only the first size bytes are on the wire.
struct Packet {
  Bytes<250> bytes{};
  size_t size = 0;
};

/// Authenticates framing and the forwarding tag before returning header fields.
bool Inspect(const Network& network, const Packet& packet, Header& header);

/// Computes the route-independent fingerprint of an outer-authenticated frame.
bool Fingerprint(const Network& network, const Packet& packet,
                 Bytes<16>& result);

/// Advances an outer-authenticated packet one hop and replaces its forwarding
/// tag.
bool Forward(const Network& network, Packet& packet);

/// Encrypts a new origin frame using a previously reserved sequence and
/// attempt. Replies require the triggering request fingerprint. On failure
/// packet.size is zero.
bool Seal(const Network& network, const Member& member, const Header& header,
          const uint8_t* body, size_t size, const Bytes<16>* request,
          Packet& packet);

/// Opens a member frame. Replies require the saved fingerprint of a live
/// attempt. On success the body occupies packet.size minus 40 bytes of
/// plaintext.
bool Open(const Network& network, const Member& member, const Packet& packet,
          const Bytes<16>* request, Header& header, Bytes<208>& plaintext);

/// Caches the traffic and sequence keys for one active enrollment.
class MemberCipher {
 public:
  /// Borrows immutable credentials for the lifetime of this cipher.
  MemberCipher(const Network& network, const Member& member)
      : network_(network), member_(member) {}
  ~MemberCipher() { crypto::Wipe(keys_, sizeof(keys_)); }
  MemberCipher(const MemberCipher&) = delete;
  MemberCipher& operator=(const MemberCipher&) = delete;

  /// Seals a fresh attempt using its validated header, plaintext and optional
  /// reply binding.
  bool seal(const Header& header, const uint8_t* body, size_t size,
            const Bytes<16>* request, Packet& out);

 private:
  friend class Endpoint;
  friend bool Open(const Network&, const Member&, const Packet&,
                   const Bytes<16>*, Header&, Bytes<208>&);
  bool openVerified(const Packet& frame, Header& verified,
                    const Bytes<16>* request, Bytes<208>& plaintext);

  struct Keys {
    Bytes<16> traffic;
    Bytes<16> protection;
  };
  const Keys* key(Kind kind);
  void reset() {
    crypto::Wipe(keys_, sizeof(keys_));
    cached_ = 0;
  }

  const Network& network_;
  const Member& member_;
  Keys keys_[4]{};
  uint8_t cached_ = 0;
};

/// Signs absence for a checked request after the registry confirms removal.
bool SignAbsence(const Network& network, const Bytes<32>& seed,
                 const Packet& request, Packet& reply);

/// Verifies signed absence against the pinned identity and pending request.
bool VerifyAbsence(const Network& network, const Bytes<32>& public_key,
                   const Packet& reply, const Bytes<8>& pairing,
                   uint32_t sequence, uint8_t attempt,
                   const Bytes<16>& request);
}  // namespace radio
}  // namespace roo_comms
