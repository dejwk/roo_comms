#include "roo_comms/internal/enrollment.h"

#include <algorithm>
#include <cstring>

namespace roo_comms {
namespace radio {

namespace {

bool Same(const Packet& a, const Packet& b) {
  return a.size == b.size &&
         std::equal(a.bytes.begin(), a.bytes.begin() + a.size, b.bytes.begin());
}

void TransferCredentials(bool encode, Credentials& c, Bytes<104>& plain) {
  size_t pos = 0;
  auto field = [&](uint8_t* value, size_t size) {
    if (encode) {
      std::copy_n(value, size, plain.begin() + pos);
    } else {
      std::copy_n(plain.begin() + pos, size, value);
    }
    pos += size;
  };
  field(c.member.id.data(), 8);
  field(c.member.root.data(), 32);
  field(c.network.forwarding.data(), 32);
  field(c.signing_key.data(), 32);
}

}  // namespace
void Enrollment::cancel() {
  active_ = false;
  crypto::Wipe(&scalars_, sizeof(scalars_));
  crypto::Wipe(&proofs_, sizeof(proofs_));
  crypto::Wipe(enroll_key_.data(), 16);
  crypto::Wipe(&credentials_, sizeof(credentials_));
  outgoing_.size = 0;
  previous_.size = 0;
}

bool Enrollment::start(bool hub, roo_time::Uptime now, roo_time::Uptime end,
                       const Address& addr, uint8_t channel, const Packet& wire,
                       const Pin& pin) {
  cancel();
  Commission d;
  if (now >= end || end - now > roo_time::Minutes(2) || channel < 1 ||
      channel > 14 || !Decode(wire, d) || d.step != Step::Discover ||
      d.fields[0] != pin.length) {
    return false;
  }
  device_ = d.device;
  hub_ = addr;
  channel_ = channel;
  hub_role_ = hub;
  nonce_ = d.transaction;
  window_end_ = end;
  discovery_ = wire;
  if (!detail::Start(pin, device_, scalars_) ||
      !detail::Share(hub, scalars_, share_)) {
    cancel();
    return false;
  }
  active_ = true;
  next_send_ = now;
  deadline_ = end;
  return true;
}

bool Enrollment::select(roo_time::Uptime now, roo_time::Uptime end,
                        const Address& device, const Address& hub,
                        const Bytes<8>& network, uint8_t channel,
                        const Packet& d, const Pin& pin) {
  if (!start(false, now, end, hub, channel, d, pin)) return false;
  if (device != device_) {
    cancel();
    return false;
  }
  credentials_.network.id = network;
  outgoing_ = d;
  expected_ = Step::Invite;
  return true;
}

bool Enrollment::approve(roo_time::Uptime now, roo_time::Uptime end,
                         const Address& hub, uint8_t channel, const Packet& d,
                         const Pin& pin, const Credentials& proposed) {
  if (!start(true, now, end, hub, channel, d, pin)) return false;
  if (!detail::Random(hub_nonce_.data(), 16)) {
    cancel();
    return false;
  }
  credentials_ = proposed;
  Commission m{Step::Invite, device_, nonce_};
  m.size = 96;
  std::copy(hub_nonce_.begin(), hub_nonce_.end(), m.fields.begin());
  std::copy(hub_.begin(), hub_.end(), m.fields.begin() + 16);
  std::copy(proposed.network.id.begin(), proposed.network.id.end(),
            m.fields.begin() + 22);
  m.fields[30] = channel_;
  std::copy(share_.begin(), share_.end(), m.fields.begin() + 31);
  if (!advance(now, m)) {
    cancel();
    return false;
  }
  invite_ = outgoing_;
  previous_ = d;
  expected_ = Step::Request;
  return true;
}

roo_time::Uptime Enrollment::nextPoll() const {
  return active_ ? std::min(deadline_, next_send_) : roo_time::Uptime::Max();
}

bool Enrollment::poll(roo_time::Uptime now, Packet& wire) {
  if (!active_) return false;
  if (now >= deadline_) {
    cancel();
    return false;
  }
  if (now < next_send_) return false;
  next_send_ = now + roo_time::Seconds(1);
  wire = outgoing_;
  return true;
}

bool Enrollment::advance(roo_time::Uptime now, const Commission& m) {
  deadline_ = std::min(window_end_, now + roo_time::Seconds(10));
  next_send_ = now;
  return Encode(m, outgoing_);
}

bool Enrollment::exchangeKeys(const Packet& request) {
  constexpr char label[] = "roo_comms/v1/pair";
  Bytes<sizeof(label) - 1 + 94 + 124 + 109> transcript;
  std::copy_n(label, sizeof(label) - 1, transcript.begin());
  size_t pos = sizeof(label) - 1;
  for (const Packet* p : {static_cast<const Packet*>(&discovery_),
                          static_cast<const Packet*>(&invite_), &request}) {
    std::copy_n(p->bytes.begin(), p->size, transcript.begin() + pos);
    pos += p->size;
  }
  Bytes<32> context;
  Bytes<65> pa;
  Bytes<65> pb;
  std::copy_n(invite_.bytes.begin() + 59, 65, pa.begin());
  std::copy_n(request.bytes.begin() + 44, 65, pb.begin());
  constexpr char info[] = "roo_comms/v1/enroll";
  return crypto::Hash(transcript.data(), pos, context) &&
         detail::Confirm(hub_role_, scalars_, hub_, device_, pa, pb, &context,
                         proofs_) &&
         crypto::Derive(proofs_.key.data(), 16, context.data(), 32,
                        reinterpret_cast<const uint8_t*>(info),
                        sizeof(info) - 1, enroll_key_.data(), 16);
}

bool Enrollment::makeEnrollment(Packet& wire) {
  Commission m{Step::Enroll, device_, nonce_};
  m.size = 136;
  std::copy(hub_nonce_.begin(), hub_nonce_.end(), m.fields.begin());
  if (!Encode(m, wire)) return false;
  Bytes<104> plain;
  TransferCredentials(true, credentials_, plain);
  Bytes<16> tag;
  Bytes<12> iv{};
  bool ok = crypto::Gcm(true, enroll_key_, iv, wire.bytes.data(), 44,
                        plain.data(), 104, wire.bytes.data() + 44, tag);
  crypto::Wipe(plain.data(), 104);
  if (ok) std::copy(tag.begin(), tag.end(), wire.bytes.begin() + 148);
  return ok;
}

// Only answer invitations that match the selected hub and channel.
bool Enrollment::acceptInvite(roo_time::Uptime now, const Commission& m,
                              const Packet& wire, Commission& next) {
  if (!std::equal(hub_.begin(), hub_.end(), m.fields.begin() + 16) ||
      !std::equal(credentials_.network.id.begin(),
                  credentials_.network.id.end(), m.fields.begin() + 22) ||
      channel_ != m.fields[30]) {
    return false;
  }
  invite_ = wire;
  std::copy_n(m.fields.begin(), 16, hub_nonce_.begin());
  next.step = Step::Request;
  next.size = 81;
  std::copy(share_.begin(), share_.end(), next.fields.begin() + 16);
  std::copy(hub_nonce_.begin(), hub_nonce_.end(), next.fields.begin());
  if (!advance(now, next) || !exchangeKeys(outgoing_)) {
    cancel();
    return false;
  }
  expected_ = Step::HubProof;
  return true;
}

// The final enrollment ends the exchange without a reply, including on failure.
void Enrollment::acceptEnrollment(const Commission& m, const Packet& wire,
                                  EnrollmentStore& store) {
  Bytes<16> tag;
  std::copy_n(m.fields.begin() + 120, 16, tag.begin());
  Bytes<104> plain;
  Bytes<12> iv{};
  const bool ok = crypto::Gcm(false, enroll_key_, iv, wire.bytes.data(), 44,
                              m.fields.data() + 16, 104, plain.data(), tag);
  if (ok) {
    TransferCredentials(false, credentials_, plain);
    store.commit(credentials_, outgoing_, wire);
  }
  crypto::Wipe(plain.data(), 104);
  cancel();
}

// Save the response before sending it so the hub can recover a lost reply.
bool Enrollment::finishApproval(const Commission& m, const Packet& wire,
                                EnrollmentStore& store, Packet& reply) {
  if (!crypto::Equal(proofs_.device.data(), m.fields.data() + 16, 32)) {
    cancel();
    return false;
  }
  Packet final;
  bool ok = makeEnrollment(final) && store.commit(credentials_, wire, final);
  cancel();
  if (ok) reply = final;
  return ok;
}

bool Enrollment::receive(roo_time::Uptime now, const Address& from,
                         const Packet& wire, EnrollmentStore& store,
                         Packet& reply) {
  return hub_role_ ? receiveFor<true>(now, from, wire, store, reply)
                   : receiveFor<false>(now, from, wire, store, reply);
}

template <bool Hub>
bool Enrollment::receiveFor(roo_time::Uptime now, const Address& from,
                            const Packet& wire, EnrollmentStore& store,
                            Packet& reply) {
  reply.size = 0;
  if (!active_ || now >= deadline_) {
    cancel();
    return false;
  }
  if (from != (Hub ? device_ : hub_)) return false;
  Commission m;
  if (!Decode(wire, m) || m.device != device_ || m.transaction != nonce_) {
    return false;
  }
  if (Same(wire, previous_)) {
    reply = outgoing_;
    return true;
  }
  if (m.step != expected_) return false;
  if (m.step != Step::Invite &&
      !std::equal(hub_nonce_.begin(), hub_nonce_.end(), m.fields.begin())) {
    return false;
  }
  Commission next{Step::Ready, device_, nonce_};
  next.size = 48;
  if (!Hub && m.step == Step::Invite) {
    if (!acceptInvite(now, m, wire, next)) return false;
  } else if (!Hub && m.step == Step::Enroll) {
    acceptEnrollment(m, wire, store);
    return false;
  } else if (Hub && m.step == Step::DeviceProof) {
    return finishApproval(m, wire, store, reply);
  } else {
    if (Hub) {
      if (!exchangeKeys(wire)) {
        cancel();
        return false;
      }
      next.step = Step::HubProof;
      expected_ = Step::DeviceProof;
      std::copy(proofs_.hub.begin(), proofs_.hub.end(),
                next.fields.begin() + 16);
    } else {
      if (!crypto::Equal(proofs_.hub.data(), m.fields.data() + 16, 32)) {
        cancel();
        return false;
      }
      next.step = Step::DeviceProof;
      expected_ = Step::Enroll;
      std::copy(proofs_.device.begin(), proofs_.device.end(),
                next.fields.begin() + 16);
    }
    std::copy(hub_nonce_.begin(), hub_nonce_.end(), next.fields.begin());
    if (!advance(now, next)) {
      cancel();
      return false;
    }
  }
  previous_ = wire;
  return poll(now, reply);
}

template bool Enrollment::receiveFor<false>(roo_time::Uptime now,
                                            const Address& from,
                                            const Packet& wire,
                                            EnrollmentStore& store,
                                            Packet& reply);
template bool Enrollment::receiveFor<true>(roo_time::Uptime now,
                                           const Address& from,
                                           const Packet& wire,
                                           EnrollmentStore& store,
                                           Packet& reply);
}  // namespace radio
}  // namespace roo_comms
