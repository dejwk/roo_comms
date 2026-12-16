#include "roo_comms/internal/frame.h"

#include <algorithm>
#include <cstring>

#include "roo_comms/internal/frame_internal.h"

namespace roo_comms {
namespace radio {

namespace {

constexpr size_t kHeader = 16;
constexpr size_t kOuter = 8;
constexpr char kAead[] = "roo_comms/v1/aead";
constexpr char kUnknown[] = "roo_comms/v1/unknown";

bool IsReply(Kind k) { return k == Kind::Recognized; }

bool Valid(const Header& h, size_t size) {
  if (h.hop > 3 || h.attempt > 2 || (h.check && h.kind != Kind::State) ||
      (h.phase && h.kind != Kind::State && h.kind != Kind::MembershipProbe)) {
    return false;
  }
  switch (h.kind) {
    case Kind::State:
      if (h.attempt != 0) return false;
      [[fallthrough]];
    case Kind::Command:
      return size >= 44 && size <= 248 && size % 4 == 0;
    case Kind::MembershipProbe:
      return size == 40;
    case Kind::Recognized:
      return size == 48 || size == 80;
    case Kind::UnknownPairing:
      return size == 88;
    default:
      return false;
  }
}

void Write(const Header& h, Packet& p) {
  auto& b = p.bytes;
  b[0] = 0x52;
  b[1] = 0xc1;
  b[2] = (h.attempt << 4) | h.hop;
  b[3] =
      static_cast<uint8_t>(h.kind) | (h.check ? 64 : 0) | (h.phase ? 128 : 0);
  std::copy(h.pairing.begin(), h.pairing.end(), b.begin() + 4);
  for (unsigned i = 0; i < 4; ++i) b[12 + i] = h.sequence >> (24 - 8 * i);
}

bool Parse(const Packet& p, Header& h) {
  const auto& b = p.bytes;
  if (p.size < 40 || p.size > 248 || b[0] != 0x52 || b[1] != 0xc1) return false;
  h.kind = static_cast<Kind>(b[3] & 63);
  h.hop = b[2] & 15;
  h.attempt = b[2] >> 4;
  h.check = (b[3] & 64) != 0;
  h.phase = (b[3] & 128) != 0;
  std::copy_n(b.begin() + 4, 8, h.pairing.begin());
  h.sequence = 0;
  for (unsigned i = 12; i < 16; ++i) h.sequence = (h.sequence << 8) | b[i];
  return Valid(h, p.size);
}

bool Mask(const Bytes<16>& key, const Packet& p, uint32_t& sequence) {
  Bytes<16> mask;
  if (!crypto::SampleMask(key, p.bytes.data() + kHeader, mask)) return false;
  for (unsigned i = 0; i < 4; ++i) {
    sequence ^= uint32_t(mask[i]) << (24 - 8 * i);
  }
  crypto::Wipe(mask.data(), mask.size());
  return true;
}

// Prepend the implicit network ID and optionally normalize the mutable hop.
size_t Transcript(const Network& n, const Packet& p, size_t count,
                  bool normalize, uint8_t* out) {
  std::copy(n.id.begin(), n.id.end(), out);
  std::copy_n(p.bytes.begin(), count, out + 8);
  if (normalize) out[8 + 2] &= 0xf0;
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

bool Crypt(bool seal, uint32_t logical, const Network& n, const Bytes<16>& key,
           const Packet& p, const Bytes<16>* request, const uint8_t* input,
           size_t size, uint8_t* output, Bytes<16>& tag) {
  Bytes<40> aad;
  size_t aad_size = Transcript(n, p, kHeader, true, aad.data());
  if (request != nullptr) {
    std::copy(request->begin(), request->end(), aad.begin() + aad_size);
    aad_size += request->size();
  }
  Bytes<12> nonce{};
  nonce[7] = p.bytes[2] >> 4;
  for (unsigned i = 0; i < 4; ++i) {
    nonce[8 + i] = aad[20 + i] = logical >> (24 - 8 * i);
  }
  return crypto::Gcm(seal, key, nonce, aad.data(), aad_size, input, size,
                     output, tag);
}

using Statement = Bytes<sizeof(kUnknown) - 1 + 24 + 16>;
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
      !crypto::Equal(tag.data(), p.bytes.data() + p.size - kOuter, kOuter)) {
    return false;
  }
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
  ++p.bytes[2];
  return Finish(n, p);
}

bool Seal(const Network& n, const Member& m, const Header& h,
          const uint8_t* body, size_t size, const Bytes<16>* req, Packet& p) {
  return MemberCipher(n, m).seal(h, body, size, req, p);
}

const MemberCipher::Keys* MemberCipher::key(Kind kind) {
  size_t i = static_cast<size_t>(kind) - 1;
  if (i >= 4) return nullptr;
  if ((cached_ & (1u << i)) == 0) {
    auto derive = [&](const char* label, Bytes<16>& out) {
      Bytes<sizeof(kAead) - 1 + 9> info;
      size_t len = strlen(label);
      std::copy_n(label, len, info.begin());
      std::copy(member_.id.begin(), member_.id.end(), info.begin() + len);
      info[len + 8] = static_cast<uint8_t>(kind);
      return crypto::Derive(member_.root.data(), 32, network_.id.data(), 8,
                            info.data(), len + 9, out.data(), 16);
    };
    if (!derive(kAead, keys_[i].traffic) ||
        !derive("roo_comms/v1/sn", keys_[i].protection)) {
      return nullptr;
    }
    cached_ |= 1u << i;
  }
  return &keys_[i];
}

bool MemberCipher::seal(const Header& h, const uint8_t* body, size_t size,
                        const Bytes<16>* req, Packet& p) {
  p.size = 0;
  if (h.sequence == 0 || size > 208 || (size != 0 && body == nullptr) ||
      h.hop != 0 || h.pairing != member_.id || h.kind == Kind::UnknownPairing ||
      IsReply(h.kind) != (req != nullptr) || !Valid(h, size + 40)) {
    return false;
  }
  Write(h, p);
  Bytes<16> tag;
  const uint8_t empty = 0;
  const auto* traffic = key(h.kind);
  if (traffic == nullptr || !Crypt(true, h.sequence, network_, traffic->traffic,
                                   p, req, body == nullptr ? &empty : body,
                                   size, p.bytes.data() + kHeader, tag)) {
    return false;
  }
  std::copy(tag.begin(), tag.end(), p.bytes.begin() + kHeader + size);
  Header wire = h;
  if (!Mask(traffic->protection, p, wire.sequence)) return false;
  Write(wire, p);
  p.size = 40 + size;
  return Finish(network_, p);
}

bool Open(const Network& n, const Member& m, const Packet& p,
          const Bytes<16>* req, Header& h, Bytes<208>& plaintext) {
  Header parsed;
  if (!Inspect(n, p, parsed) ||
      !MemberCipher(n, m).openVerified(p, parsed, req, plaintext)) {
    return false;
  }
  h = parsed;
  return true;
}

bool MemberCipher::openVerified(const Packet& p, Header& parsed,
                                const Bytes<16>* req, Bytes<208>& plaintext) {
  if (parsed.kind == Kind::UnknownPairing || parsed.pairing != member_.id ||
      IsReply(parsed.kind) != (req != nullptr)) {
    return false;
  }
  size_t size = p.size - 40;
  Bytes<16> tag;
  std::copy_n(p.bytes.begin() + kHeader + size, 16, tag.begin());
  const auto* traffic = key(parsed.kind);
  if (traffic == nullptr || !Mask(traffic->protection, p, parsed.sequence) ||
      parsed.sequence == 0 ||
      !Crypt(false, parsed.sequence, network_, traffic->traffic, p, req,
             p.bytes.data() + kHeader, size, plaintext.data(), tag)) {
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
  if (!Inspect(n, request, h) ||
      (!h.check && h.kind != Kind::MembershipProbe) ||
      !Fingerprint(n, request, digest)) {
    return false;
  }
  h.kind = Kind::UnknownPairing;
  h.hop = 0;
  h.check = false;
  h.phase = false;
  Write(h, reply);
  Statement input;
  AbsenceInput(n, reply, digest, input);
  Bytes<64> sig;
  if (!crypto::Sign(seed, input.data(), input.size(), sig)) return false;
  std::copy(sig.begin(), sig.end(), reply.bytes.begin() + kHeader);
  reply.size = 88;
  return Finish(n, reply);
}

bool VerifyAbsence(const Network& n, const Bytes<32>& pub, const Packet& p,
                   const Bytes<8>& pairing, uint32_t seq, uint8_t attempt,
                   const Bytes<16>& request) {
  Header h;
  if (!Inspect(n, p, h) || h.kind != Kind::UnknownPairing ||
      h.pairing != pairing || h.sequence != seq || h.attempt != attempt) {
    return false;
  }
  Statement input;
  AbsenceInput(n, p, request, input);
  Bytes<64> sig;
  std::copy_n(p.bytes.begin() + kHeader, 64, sig.begin());
  return crypto::Verify(pub, input.data(), input.size(), sig);
}

}  // namespace radio
}  // namespace roo_comms
