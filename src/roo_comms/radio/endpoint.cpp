#include "endpoint.h"

#include <algorithm>
#include <cstddef>
namespace roo_comms {
namespace radio {
Endpoint::Endpoint(bool hub, const Credentials& c, const Descriptor& d,
                   const Journal& j, JournalStore& store, Delivery& sink,
                   uint32_t check_interval_ms)
    : hub_(hub),
      credentials_(c),
      cipher_(credentials_.network, credentials_.member),
      descriptor_(d),
      journal_(j),
      store_(store),
      sink_(sink),
      check_interval_ms_(check_interval_ms) {
  std::copy_n(j.reserved, 6, cursor_);
  if (j.lost != 0) status_ = Status::PairingLost;
}
bool Endpoint::restoreOutputs() {
  if (hub_ || !descriptor_.has_relay() || journal_.lost != 0) return true;
  applied_ = sink_.apply(journal_.outputs);
  return applied_;
}
bool Endpoint::persist(const Journal& next) {
  if (!store_.save(next)) {
    failed_ = true;
    status_ = Status::LocalError;
    return false;
  }
  journal_ = next;
  return true;
}
bool Endpoint::next(Kind kind, uint32_t& number) {
  can_resume_ = false;
  size_t i = static_cast<size_t>(kind);
  if (failed_ || journal_.lost != 0 || cursor_[i] == UINT32_MAX) {
    status_ = failed_ || journal_.lost == 0 ? Status::LocalError
                                            : Status::PairingLost;
    return false;
  }
  if (cursor_[i] == journal_.reserved[i]) {
    Journal state = journal_;
    state.reserved[i] += std::min(uint32_t(256), UINT32_MAX - cursor_[i]);
    if (!persist(state)) return false;
  }
  number = ++cursor_[i];
  return true;
}
bool Endpoint::allowed(Kind kind, const Data& msg) const {
  if (kind == Kind::Notification && descriptor_.has_sensor()) {
    if (!msg.has_environmental_sensor_readings()) return false;
    const auto& readings = msg.environmental_sensor_readings();
    return (!readings.has_aht20() || descriptor_.sensor().has_aht20()) &&
           (!readings.has_bmp280() || descriptor_.sensor().has_bmp280());
  }
  if (!descriptor_.has_relay()) return false;
  uint32_t ports = descriptor_.relay().port_count();
  if (ports < 1 || ports > 8) return false;
  uint32_t valid = (1u << ports) - 1;
  if (kind == Kind::RelayRequest)
    return msg.has_relay_request() &&
           (msg.relay_request().mask() & ~valid) == 0;
  return msg.has_relay_response() &&
         (msg.relay_response().state() & ~valid) == 0;
}
bool Endpoint::checkDue(uint64_t now) const {
  return !hub_ && !failed_ && journal_.lost == 0 &&
         status_ != Status::Pending && check_interval_ms_ != 0 &&
         now >= next_check_;
}

bool Endpoint::report(uint64_t now, const Data& msg, Check check, Packet& out,
                      uint16_t budget_ms) {
  if (hub_ || !allowed(Kind::Notification, msg)) return false;
  if (status_ == Status::Pending && now - start_ >= budget_ms_)
    status_ = Status::Unconfirmed;
  const bool ask = (check == Check::Now && status_ != Status::Pending) ||
                   (check == Check::IfDue && checkDue(now));
  Bytes<206> body;
  size_t size;
  uint32_t seq;
  if (roo_pb::Serialize(msg, body.data(), body.size(), size) !=
          roo_pb::Status::kOk ||
      !next(Kind::Notification, seq))
    return false;
  Header h{Kind::Notification, 0, 0, ask, credentials_.member.id, seq};
  if (!cipher_.seal(h, body.data(), size, nullptr, out)) return false;
  if (ask) {
    if (!Fingerprint(credentials_.network, out, digests_[0])) return false;
    next_check_ = now + check_interval_ms_;
    signature_checks_ = 0;
    start_ = now;
    budget_ms_ = budget_ms;
    pending_ = h.kind;
    sequence_ = seq;
    attempts_ = 1;
    status_ = Status::Pending;
  }
  return true;
}
bool Endpoint::begin(uint64_t now, Kind k, const uint8_t* body, size_t size,
                     Packet& out, uint16_t budget_ms) {
  if (status_ == Status::Pending && now - start_ < budget_ms_) return false;
  if (!next(k, sequence_)) return false;
  start_ = now;
  budget_ms_ = budget_ms;
  pending_ = k;
  retry_size_ = size;
  std::copy_n(body, size, retry_body_.begin());
  attempts_ = 0;
  status_ = Status::Pending;
  return transmit(0, out);
}
bool Endpoint::probe(uint64_t now, Packet& out, uint16_t budget_ms) {
  if (hub_ || !begin(now, Kind::Probe, retry_body_.data(), 0, out, budget_ms))
    return false;
  next_check_ = now + check_interval_ms_;
  signature_checks_ = 0;
  return true;
}
bool Endpoint::command(uint64_t now, const Data& msg, Packet& out,
                       uint16_t budget_ms) {
  Bytes<12> body;
  size_t size;
  return hub_ && allowed(Kind::RelayRequest, msg) &&
         roo_pb::Serialize(msg, body.data(), body.size(), size) ==
             roo_pb::Status::kOk &&
         begin(now, Kind::RelayRequest, body.data(), size, out, budget_ms);
}
bool Endpoint::transmit(uint8_t attempt, Packet& out) {
  Header h{pending_, 0, attempt, false, credentials_.member.id, sequence_};
  if (!cipher_.seal(h, retry_body_.data(), retry_size_, nullptr, out) ||
      !Fingerprint(credentials_.network, out, digests_[attempt])) {
    status_ = Status::LocalError;
    return false;
  }
  ++attempts_;
  return true;
}
bool Endpoint::poll(uint64_t now, Packet& out) {
  if (status_ != Status::Pending) return false;
  uint64_t elapsed = now - start_;
  if (elapsed >= budget_ms_) {
    status_ = Status::Unconfirmed;
    return false;
  }
  if (pending_ != Kind::Notification && ((attempts_ == 1 && elapsed >= 160) ||
                                         (attempts_ == 2 && elapsed >= 340)))
    return transmit(attempts_, out);
  return false;
}
SleepSchedule Endpoint::sleepSchedule(uint64_t now) const {
  uint64_t left = now >= next_check_ ? 0 : next_check_ - now;
  constexpr unsigned i = static_cast<unsigned>(Kind::Notification);
  SleepSchedule state{
      credentials_.member.id,
      static_cast<uint32_t>(std::min<uint64_t>(left, check_interval_ms_)),
      check_interval_ms_, cursor_[i], journal_.reserved[i]};
  if (hub_ || failed_ || journal_.lost ||
      !crypto::Hash(reinterpret_cast<const uint8_t*>(&state),
                    offsetof(SleepSchedule, checksum), state.checksum))
    return {};
  return state;
}
void Endpoint::resumeChecks(uint64_t now, uint64_t asleep_ms,
                            SleepSchedule& retained) {
  SleepSchedule kept = retained;
  retained = {};
  constexpr unsigned i = static_cast<unsigned>(Kind::Notification);
  Bytes<32> checksum;
  if (!can_resume_) return;
  can_resume_ = false;
  if (hub_ || status_ != Status::Idle ||
      kept.pairing != credentials_.member.id ||
      kept.remaining_ms > kept.interval_ms ||
      kept.reserved != journal_.reserved[i] || kept.cursor > kept.reserved ||
      kept.reserved - kept.cursor >= 256 ||
      !crypto::Hash(reinterpret_cast<const uint8_t*>(&kept),
                    offsetof(SleepSchedule, checksum), checksum) ||
      checksum != kept.checksum)
    return;
  cursor_[i] = kept.cursor;
  // A new cadence starts on the next report without wasting the reservation.
  if (kept.interval_ms != check_interval_ms_) return;
  next_check_ =
      now +
      (asleep_ms >= kept.remaining_ms ? 0 : kept.remaining_ms - asleep_ms);
}
void Endpoint::sendFailed(const Packet& p) {
  Header h;
  if (status_ == Status::Pending && Inspect(credentials_.network, p, h) &&
      h.pairing == credentials_.member.id && h.kind == pending_ &&
      h.sequence == sequence_ && h.attempt + 1 == attempts_)
    status_ = Status::LocalError;
}
bool Endpoint::complete(uint64_t now, const Packet& p, const Header& h) {
  if (status_ != Status::Pending || now - start_ >= budget_ms_ ||
      h.attempt >= attempts_)
    return false;
  const auto& d = digests_[h.attempt];
  if (h.kind == Kind::UnknownPairing) {
    if (hub_ || h.sequence != sequence_ || signature_checks_ >= 4) return false;
    ++signature_checks_;
    if (!VerifyAbsence(credentials_.network, credentials_.signing_key, p,
                       credentials_.member.id, sequence_, h.attempt, d))
      return false;
    Journal state = journal_;
    state.lost = 1;
    if (persist(state)) status_ = Status::PairingLost;
    return false;
  }
  if (h.kind != (hub_ ? Kind::RelayResult : Kind::Recognized)) return false;
  Bytes<206> body;
  if (!cipher_.openVerified(p, h, &d, body)) return false;
  if (hub_) {
    Data msg;
    if (!msg.ParseFromArray(body.data(), p.size - 44) || !allowed(h.kind, msg))
      return false;
    status_ = Status::RelayCompleted;
    sink_.deliver(msg);
  } else {
    recognized_at_ = now;
    status_ = Status::Recognized;
  }
  return false;
}
bool Endpoint::ack(const Header& req, const Bytes<16>& digest,
                   const Data* result, Packet& reply) {
  Kind k = result == nullptr ? Kind::Recognized : Kind::RelayResult;
  Bytes<206> body;
  size_t len = 0;
  uint32_t seq;
  if (result != nullptr && roo_pb::Serialize(*result, body.data(), body.size(),
                                             len) != roo_pb::Status::kOk)
    return false;
  if (!next(k, seq)) return false;
  Header h{k, 0, req.attempt, false, credentials_.member.id, seq};
  return cipher_.seal(h, body.data(), len, &digest, reply);
}
bool Endpoint::receive(uint64_t now, const Packet& p, Packet& reply) {
  reply.size = 0;
  Header h;
  if (failed_ || journal_.lost != 0 || !Inspect(credentials_.network, p, h) ||
      h.pairing != credentials_.member.id)
    return false;
  if (h.kind == Kind::Recognized || h.kind == Kind::RelayResult ||
      h.kind == Kind::UnknownPairing)
    return complete(now, p, h);
  if (hub_ == (h.kind == Kind::RelayRequest)) return false;
  Bytes<206> body;
  if (!cipher_.openVerified(p, h, nullptr, body)) return false;
  Data msg;
  if (h.kind != Kind::Probe &&
      (!msg.ParseFromArray(body.data(), p.size - 44) || !allowed(h.kind, msg)))
    return false;
  size_t i = static_cast<size_t>(h.kind);
  const bool checked = h.kind == Kind::Notification && h.check;
  if (h.sequence < journal_.accepted[i] &&
      (!checked || journal_.accepted[i] - h.sequence >= 32))
    return false;
  if (checked && h.sequence < journal_.last_checked_notification) return false;
  bool fresh = h.sequence > journal_.accepted[i];
  bool command = h.kind == Kind::RelayRequest;
  if (fresh || (checked && h.sequence > journal_.last_checked_notification)) {
    Journal state = journal_;
    if (fresh) state.accepted[i] = h.sequence;
    if (checked) state.last_checked_notification = h.sequence;
    if (command) {
      uint32_t mask = msg.relay_request().mask();
      state.outputs =
          (state.outputs & ~mask) | (msg.relay_request().write() & mask);
    }
    bool changed = journal_.outputs != state.outputs;
    if (!persist(state)) return false;
    if (changed) applied_ = false;
    if (fresh && h.kind == Kind::Notification) sink_.deliver(msg);
  }
  if (h.kind == Kind::Notification && !h.check) return false;
  ReplyHistory& history = history_[(i - 1) / 2];
  if (history.sequence != h.sequence) {
    history = {};
    history.sequence = h.sequence;
  }
  uint8_t bit = 1 << h.attempt;
  if ((history.sent & bit) != 0 && now - history.last[h.attempt] < 2000)
    return false;
  Data result;
  if (command) {
    if (!applied_ && !restoreOutputs()) return false;
    result.mutable_relay_response()->set_state(journal_.outputs);
  }
  Bytes<16> digest;
  if (!Fingerprint(credentials_.network, p, digest) ||
      !ack(h, digest, command ? &result : nullptr, reply))
    return false;
  history.sent |= bit;
  history.last[h.attempt] = now;
  return true;
}
bool AbsenceResponder::answer(uint64_t now, const Network& n,
                              const Bytes<32>& seed, const Packet& req,
                              Packet& reply) {
  Header h;
  Bytes<16> d;
  if (!Inspect(n, req, h) || (!h.check && h.kind != Kind::Probe) ||
      !Fingerprint(n, req, d))
    return false;
  Recent* slot = nullptr;
  unsigned count = 0;
  for (auto& r : recent_) {
    if (!r.used || now - r.time >= 2000) {
      slot = &r;
      continue;
    }
    if (r.digest == d) return false;
    if (now - r.time < 1000) ++count;
  }
  if (slot == nullptr || count >= 4 || !SignAbsence(n, seed, req, reply))
    return false;
  *slot = {d, now, true};
  return true;
}
}  // namespace radio
}  // namespace roo_comms
