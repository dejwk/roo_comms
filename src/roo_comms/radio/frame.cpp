#include "frame.h"

#include <algorithm>
#include <cstring>

#include "frame_internal.h"

namespace roo_comms {
namespace radio {
namespace {
constexpr size_t kHeader = 20;
constexpr size_t kOuter = 8;
constexpr char kAead[] = "roo_comms/v1/aead";
constexpr char kUnknown[] = "roo_comms/v1/unknown";

bool IsReply(Kind k) { return k == Kind::Recognized || k == Kind::RelayResult; }

bool Valid(const Header& h, size_t size) {
  if (h.sequence == 0 || h.hop > 3 || h.attempt > 2 ||
      (h.check && h.kind != Kind::Notification))
    return false;
  switch (h.kind) {
    case Kind::Notification:
      return h.attempt == 0 && size > 44 && size <= 250;
    case Kind::RelayRequest:
    case Kind::RelayResult:
      return size > 44 && size <= 250;
    case Kind::Recognized:
    case Kind::Probe:
      return size == 44;
    case Kind::UnknownPairing:
      return size == 92;
    default:
      return false;
  }
}
void Write(const Header& h, Packet& p) {
  uint8_t* b = p.bytes.data();
  memcpy(b, "ROOC", 4);
  b[4] = 1;
  b[5] = (h.attempt << 4) | h.hop;
  b[6] = static_cast<uint8_t>(h.kind);
  b[7] = h.check;
  std::copy(h.pairing.begin(), h.pairing.end(), b + 8);
  for (unsigned i = 0; i < 4; ++i) b[16 + i] = h.sequence >> (24 - 8 * i);
}
bool Parse(const Packet& p, Header& h) {
  if (p.size < 44 || p.size > 250) return false;
  const uint8_t* b = p.bytes.data();
  if (memcmp(b, "ROOC", 4) != 0 || b[4] != 1 || b[7] > 1) return false;
  h.kind = static_cast<Kind>(b[6]);
  h.hop = b[5] & 15;
  h.attempt = b[5] >> 4;
  h.check = b[7] != 0;
  std::copy_n(b + 8, 8, h.pairing.begin());
  h.sequence = 0;
  for (unsigned i = 16; i < 20; ++i) h.sequence = (h.sequence << 8) | b[i];
  return Valid(h, p.size);
}
// Prepend the implicit network ID and optionally normalize the mutable hop.
size_t Transcript(const Network& n, const Packet& p, size_t count,
                  bool normalize, uint8_t* out) {
  std::copy(n.id.begin(), n.id.end(), out);
  std::copy_n(p.bytes.begin(), count, out + 8);
  if (normalize) out[8 + 5] &= 0xf0;
  return count + 8;
}
bool Outer(const Network& n, const Packet& p, Bytes<32>& tag) {
  Bytes<250> input;
  size_t len = Transcript(n, p, p.size - kOuter, false, input.data());
  return crypto::Mac(n.forwarding, input.data(), len, tag);
}
bool Finish(const Network& n, Packet& p) {
  Bytes<32> tag;
  if (!Outer(n, p, tag)) {
    p.size = 0;
    return false;
  }
  std::copy_n(tag.begin(), kOuter, p.bytes.begin() + p.size - kOuter);
  return true;
}
bool Crypt(bool seal, const Network& n, const Bytes<16>& key, const Packet& p,
           const Bytes<16>* request, const uint8_t* input, size_t size,
           uint8_t* output, Bytes<16>& tag) {
  Bytes<44> aad;
  size_t aad_size = Transcript(n, p, kHeader, true, aad.data());
  if (request != nullptr) {
    std::copy(request->begin(), request->end(), aad.begin() + aad_size);
    aad_size += request->size();
  }
  Bytes<12> nonce{};
  nonce[7] = p.bytes[5] >> 4;
  std::copy_n(p.bytes.begin() + 16, 4, nonce.begin() + 8);
  return crypto::Gcm(seal, key, nonce, aad.data(), aad_size, input, size,
                     output, tag);
}
using Statement = Bytes<sizeof(kUnknown) - 1 + 28 + 16>;
void AbsenceInput(const Network& n, const Packet& p, const Bytes<16>& req,
                  Statement& out) {
  std::copy_n(kUnknown, sizeof(kUnknown) - 1, out.begin());
  Transcript(n, p, kHeader, true, out.data() + sizeof(kUnknown) - 1);
  std::copy(req.begin(), req.end(), out.end() - 16);
}
}  // namespace
bool Inspect(const Network& n, const Packet& p, Header& h) {
  Bytes<32> tag;
  Header parsed;
  if (!Parse(p, parsed) || !Outer(n, p, tag) ||
      !crypto::Equal(tag.data(), p.bytes.data() + p.size - kOuter, kOuter))
    return false;
  h = parsed;
  return true;
}
bool Fingerprint(const Network& n, const Packet& p, Bytes<16>& result) {
  Header h;
  if (!Parse(p, h)) return false;
  Bytes<250> input;
  size_t len = Transcript(n, p, p.size - kOuter, true, input.data());
  Bytes<32> digest;
  if (!crypto::Hash(input.data(), len, digest)) return false;
  std::copy_n(digest.begin(), 16, result.begin());
  return true;
}
bool Forward(const Network& n, Packet& p) {
  Header h;
  if (!Inspect(n, p, h) || h.hop >= 3) return false;
  return detail::ForwardAuthenticated(n, p);
}
bool detail::ForwardAuthenticated(const Network& n, Packet& p) {
  ++p.bytes[5];
  return Finish(n, p);
}
bool Seal(const Network& n, const Member& m, const Header& h,
          const uint8_t* body, size_t size, const Bytes<16>* req, Packet& p) {
  return MemberCipher(n, m).seal(h, body, size, req, p);
}
const Bytes<16>* MemberCipher::key(Kind kind) {
  size_t i = static_cast<size_t>(kind) - 1;
  if (i >= 5) return nullptr;
  if ((cached_ & (1u << i)) == 0) {
    Bytes<sizeof(kAead) - 1 + 9> info;
    std::copy_n(kAead, sizeof(kAead) - 1, info.begin());
    std::copy(member_.id.begin(), member_.id.end(), info.end() - 9);
    info.back() = static_cast<uint8_t>(kind);
    if (!crypto::Derive(member_.root.data(), 32, network_.id.data(), 8,
                        info.data(), info.size(), keys_[i].data(), 16))
      return nullptr;
    cached_ |= 1u << i;
  }
  return &keys_[i];
}
bool MemberCipher::seal(const Header& h, const uint8_t* body, size_t size,
                        const Bytes<16>* req, Packet& p) {
  p.size = 0;
  if (size > 206 || (size != 0 && body == nullptr) || h.hop != 0 ||
      h.pairing != member_.id || h.kind == Kind::UnknownPairing ||
      IsReply(h.kind) != (req != nullptr) || !Valid(h, size + 44))
    return false;
  Write(h, p);
  Bytes<16> tag;
  const uint8_t empty = 0;
  const auto* traffic = key(h.kind);
  if (traffic == nullptr ||
      !Crypt(true, network_, *traffic, p, req, body == nullptr ? &empty : body,
             size, p.bytes.data() + kHeader, tag))
    return false;
  std::copy(tag.begin(), tag.end(), p.bytes.begin() + kHeader + size);
  p.size = 44 + size;
  return Finish(network_, p);
}
bool Open(const Network& n, const Member& m, const Packet& p,
          const Bytes<16>* req, Header& h, Bytes<206>& plaintext) {
  Header parsed;
  if (!Inspect(n, p, parsed) ||
      !MemberCipher(n, m).openVerified(p, parsed, req, plaintext))
    return false;
  h = parsed;
  return true;
}
bool MemberCipher::openVerified(const Packet& p, const Header& parsed,
                                const Bytes<16>* req, Bytes<206>& plaintext) {
  if (parsed.kind == Kind::UnknownPairing || parsed.pairing != member_.id ||
      IsReply(parsed.kind) != (req != nullptr))
    return false;
  size_t size = p.size - 44;
  Bytes<16> tag;
  std::copy_n(p.bytes.begin() + kHeader + size, 16, tag.begin());
  const auto* traffic = key(parsed.kind);
  if (traffic == nullptr ||
      !Crypt(false, network_, *traffic, p, req, p.bytes.data() + kHeader, size,
             plaintext.data(), tag)) {
    crypto::Wipe(plaintext.data(), size);
    return false;
  }
  return true;
}
bool SignAbsence(const Network& n, const Bytes<32>& seed, const Packet& request,
                 Packet& reply) {
  reply.size = 0;
  Header h;
  Bytes<16> digest;
  if (!Inspect(n, request, h) || (!h.check && h.kind != Kind::Probe) ||
      !Fingerprint(n, request, digest))
    return false;
  h.kind = Kind::UnknownPairing;
  h.hop = 0;
  h.check = false;
  Write(h, reply);
  Statement input;
  AbsenceInput(n, reply, digest, input);
  Bytes<64> sig;
  if (!crypto::Sign(seed, input.data(), input.size(), sig)) return false;
  std::copy(sig.begin(), sig.end(), reply.bytes.begin() + kHeader);
  reply.size = 92;
  return Finish(n, reply);
}
bool VerifyAbsence(const Network& n, const Bytes<32>& pub, const Packet& p,
                   const Bytes<8>& pairing, uint32_t seq, uint8_t attempt,
                   const Bytes<16>& request) {
  Header h;
  if (!Inspect(n, p, h) || h.kind != Kind::UnknownPairing ||
      h.pairing != pairing || h.sequence != seq || h.attempt != attempt)
    return false;
  Statement input;
  AbsenceInput(n, p, request, input);
  Bytes<64> sig;
  std::copy_n(p.bytes.begin() + kHeader, 64, sig.begin());
  return crypto::Verify(pub, input.data(), input.size(), sig);
}
}  // namespace radio
}  // namespace roo_comms
