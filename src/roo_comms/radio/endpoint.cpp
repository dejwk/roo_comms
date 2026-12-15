#include "endpoint.h"

#include <algorithm>
#include <cstddef>
namespace roo_comms {
namespace radio {
namespace {
uint32_t WireId(const Packet& p) {
  uint32_t id = 0;
  for (unsigned i = 12; i < 16; ++i) id = (id << 8) | p.bytes[i];
  return id;
}

unsigned Ports(const Profile& p) {
  return p.descriptor.has_smart_plug() ? 1 : p.descriptor.relay().port_count();
}

bool Retry(uint64_t elapsed, uint8_t attempts) {
  return (attempts == 1 && elapsed >= 160) || (attempts == 2 && elapsed >= 340);
}
}  // namespace

Endpoint::Endpoint(bool hub, const Credentials& c, const Descriptor& d,
                   const Journal& j, JournalStore& store, Delivery& sink,
                   uint32_t interval)
    : Endpoint(
          hub, c,
          Profile{d, static_cast<uint32_t>(d.role_case()),
                  static_cast<uint8_t>(
                      d.has_relay() || d.has_smart_plug() ? kActuator : 0)},
          j, store, sink, interval) {}

Endpoint::Endpoint(bool hub, const Credentials& c, const Profile& p,
                   const Journal& j, JournalStore& store, Delivery& sink,
                   uint32_t interval)
    : hub_(hub),
      credentials_(c),
      cipher_(credentials_.network, credentials_.member),
      profile_(p),
      journal_(j),
      store_(store),
      sink_(sink),
      cursor_(j.reserved),
      check_interval_ms_(interval) {
  if (j.lost != 0) status_ = Status::PairingLost;
  if (hub && p.supported() && (p.flags & kActuator) != 0 && Ports(p) <= 8) {
    capacity_ = Ports(p) + 1;
    goals_ = std::make_unique<Goal[]>(capacity_);
  }
}

Endpoint::~Endpoint() { crypto::Wipe(&credentials_, sizeof(credentials_)); }

bool Endpoint::restoreOutputs() {
  if (hub_ || (profile_.flags & kActuator) == 0 || journal_.lost != 0)
    return true;
  applied_ = sink_.apply(journal_.outputs);
  return applied_;
}

bool Endpoint::persist(const Journal& state) {
  if (failed_) return false;
  if (!store_.save(state)) {
    failed_ = true;
    status_ = Status::LocalError;
    for (size_t i = 0; i < capacity_; ++i)
      if (goals_[i].id != 0) finish(goals_[i], Outcome::LocalError);
    return false;
  }
  journal_ = state;
  return true;
}

bool Endpoint::next(uint32_t& number) {
  can_resume_ = false;
  if (failed_ || journal_.lost != 0 || cursor_ == UINT32_MAX) return false;
  if (cursor_ == journal_.reserved) {
    Journal state = journal_;
    state.reserved += std::min(uint32_t{256}, UINT32_MAX - cursor_);
    if (!persist(state)) return false;
  }
  number = ++cursor_;
  return true;
}

bool Endpoint::checkDue(uint64_t now) const {
  return !hub_ && !failed_ && journal_.lost == 0 &&
         status_ != Status::Pending && check_interval_ms_ != 0 &&
         now >= next_check_;
}

bool Endpoint::publishState(uint64_t now, const State& message, Check mode,
                            Packet& out, uint16_t budget) {
  if (hub_ || failed_ || journal_.lost != 0) return false;
  expire(now);
  Snapshot sample;
  sample.state = message;
  if ((profile_.flags & kPower) != 0) sample.power = sink_.powerState();
  if ((profile_.flags & kActuator) != 0) {
    if (!applied_ && !restoreOutputs()) return false;
    sample.has_ack = true;
    sample.ack_id = journal_.ack_id;
    if (profile_.descriptor.has_relay()) {
      sample.state.mutable_relay()->set_outputs(journal_.outputs);
    } else if (profile_.descriptor.has_smart_plug()) {
      auto* plug = sample.state.mutable_smart_plug();
      sink_.plugMeasurements(*plug);
      plug->set_on(journal_.outputs != 0);
    }
  }
  bool ask = (mode == Check::Now && status_ != Status::Pending) ||
             (mode == Check::IfDue && checkDue(now));
  Body body;
  size_t size;
  uint32_t id;
  if (!EncodeState(profile_, sample, body, size) || !next(id)) return false;
  Header h{Kind::State, 0, 0, ask, credentials_.member.id, id};
  if (!cipher_.seal(h, body.data(), size, nullptr, out)) return false;
  if (!ask) return true;
  sequence_ = id;
  pending_ = Kind::State;
  attempts_ = 0;
  budget_ms_ = budget;
  return remember(now, out);
}

bool Endpoint::setLocalOutputs(uint64_t now, uint32_t outputs, Check mode,
                               Packet& out) {
  if (hub_ || failed_ || journal_.lost != 0 || !profile_.supported() ||
      (profile_.flags & kActuator) == 0 || outputs >= (1u << Ports(profile_)))
    return false;
  if (outputs != journal_.outputs) {
    Journal update = journal_;
    update.outputs = outputs;
    if (!persist(update)) return false;
    applied_ = false;
  }
  return publishState(now, {}, mode, out);
}

bool Endpoint::remember(uint64_t now, const Packet& p) {
  Attempt& a = attempts_sent_[attempts_];
  if (!Fingerprint(credentials_.network, p, a.digest)) {
    status_ = Status::LocalError;
    return false;
  }
  a.wire = WireId(p);
  a.sent = now;
  if (attempts_ == 0) {
    start_ = now;
    next_check_ = now + check_interval_ms_;
    status_ = Status::Pending;
    signature_checks_ = 0;
  }
  ++attempts_;
  return true;
}

bool Endpoint::check(uint64_t now, Packet& out) {
  Header h{Kind::MembershipProbe,  0,        attempts_, false,
           credentials_.member.id, sequence_};
  if (!cipher_.seal(h, nullptr, 0, nullptr, out)) {
    status_ = Status::LocalError;
    return false;
  }
  return remember(now, out);
}

bool Endpoint::probe(uint64_t now, Packet& out, uint16_t budget) {
  expire(now);
  if (hub_ || status_ == Status::Pending || !next(sequence_)) return false;
  pending_ = Kind::MembershipProbe;
  attempts_ = 0;
  budget_ms_ = budget;
  return check(now, out);
}

void Endpoint::finish(Goal& goal, Outcome outcome, uint32_t different) {
  auto done = goal;
  goal = {};
  sink_.commandFinished(done.id, outcome, done.remaining, different);
}

void Endpoint::expire(uint64_t now) {
  if (!hub_) {
    if (status_ == Status::Pending && now - start_ >= budget_ms_)
      status_ = Status::Unconfirmed;
    return;
  }
  for (size_t i = 0; i < capacity_; ++i) {
    auto& g = goals_[i];
    if (g.id != 0 && now - g.start >= g.budget) {
      finish(g, Outcome::Unconfirmed);
      status_ = Status::Unconfirmed;
    }
  }
}

uint32_t Endpoint::command(uint64_t now, const Command& cmd, Packet& out,
                           uint16_t budget) {
  if (capacity_ == 0 || budget == 0) return 0;
  expire(now);
  Body body;
  size_t size;
  uint32_t id;
  if (!EncodeCommand(profile_, cmd, body, size) || !next(id)) return 0;
  Header h{Kind::Command, 0, 0, false, credentials_.member.id, id};
  if (!cipher_.seal(h, body.data(), size, nullptr, out)) return 0;
  uint8_t mask =
      cmd.has_relay() ? cmd.relay().mask() : cmd.smart_plug().has_on();
  uint32_t desired =
      cmd.has_relay() ? cmd.relay().outputs() : cmd.smart_plug().on();
  Goal* slot = nullptr;
  // At most one read and one disjoint goal per output can survive.
  for (size_t i = 0; i < capacity_; ++i) {
    auto& g = goals_[i];
    if (g.id != 0 &&
        ((g.remaining & mask) != 0 || (g.remaining == 0 && mask == 0))) {
      g.remaining &= ~mask;
      g.attempts = 3;
      if (g.remaining == 0) finish(g, Outcome::Superseded);
    }
    if (g.id == 0) slot = &g;
  }
  if (slot == nullptr) return 0;
  *slot = {now, id, budget, mask, desired, 1, WireId(out)};
  status_ = Status::Pending;
  return id;
}

bool Endpoint::sendCommand(Goal& g, Packet& out) {
  Command cmd;
  if (profile_.descriptor.has_relay()) {
    cmd.mutable_relay()->set_mask(g.remaining);
    cmd.mutable_relay()->set_outputs(g.desired);
  } else {
    auto* plug = cmd.mutable_smart_plug();
    if (g.remaining != 0) plug->set_on(g.desired != 0);
  }
  Header h{Kind::Command, 0, g.attempts++, false, credentials_.member.id, g.id};
  Body body;
  size_t size;
  if (!EncodeCommand(profile_, cmd, body, size) ||
      !cipher_.seal(h, body.data(), size, nullptr, out)) {
    finish(g, Outcome::LocalError);
    return false;
  }
  g.wire = WireId(out);
  return true;
}

void Endpoint::resolve(const Snapshot& sample) {
  uint32_t outputs = sample.state.has_relay() ? sample.state.relay().outputs()
                                              : sample.state.smart_plug().on();
  for (size_t i = 0; i < capacity_; ++i) {
    auto& g = goals_[i];
    if (g.id == 0 || g.id > sample.ack_id) continue;
    uint32_t different = (outputs ^ g.desired) & g.remaining;
    finish(g, different == 0 ? Outcome::Satisfied : Outcome::Mismatch,
           different);
    status_ = Status::CommandCompleted;
  }
}

bool Endpoint::poll(uint64_t now, Packet& out) {
  expire(now);
  if (failed_ || journal_.lost != 0) return false;
  for (size_t i = 0; i < capacity_; ++i) {
    auto& g = goals_[i];
    if (g.id != 0 && Retry(now - g.start, g.attempts))
      return sendCommand(g, out);
  }
  return !hub_ && status_ == Status::Pending &&
         pending_ == Kind::MembershipProbe && Retry(now - start_, attempts_) &&
         check(now, out);
}
SleepSchedule Endpoint::sleepSchedule(uint64_t now) const {
  uint64_t left = now >= next_check_ ? 0 : next_check_ - now;

  SleepSchedule state{
      credentials_.member.id,
      static_cast<uint32_t>(std::min<uint64_t>(left, check_interval_ms_)),
      check_interval_ms_, cursor_, journal_.reserved};
  if (hub_ || failed_ || journal_.lost != 0 ||
      !crypto::Hash(reinterpret_cast<const uint8_t*>(&state),
                    offsetof(SleepSchedule, checksum), state.checksum))
    return {};
  return state;
}
void Endpoint::resumeChecks(uint64_t now, uint64_t asleep_ms,
                            SleepSchedule& retained) {
  SleepSchedule kept = retained;
  retained = {};

  Bytes<32> checksum;
  if (!can_resume_) return;
  can_resume_ = false;
  if (hub_ || status_ != Status::Idle ||
      kept.pairing != credentials_.member.id ||
      kept.remaining_ms > kept.interval_ms ||
      kept.reserved != journal_.reserved || kept.cursor > kept.reserved ||
      kept.reserved - kept.cursor >= 256 ||
      !crypto::Hash(reinterpret_cast<const uint8_t*>(&kept),
                    offsetof(SleepSchedule, checksum), checksum) ||
      checksum != kept.checksum)
    return;
  cursor_ = kept.cursor;
  // A new cadence starts on the next report without wasting the reservation.
  if (kept.interval_ms != check_interval_ms_) return;
  next_check_ =
      now +
      (asleep_ms >= kept.remaining_ms ? 0 : kept.remaining_ms - asleep_ms);
}
void Endpoint::sendFailed(const Packet& p) {
  Header h;
  if (!Inspect(credentials_.network, p, h) ||
      h.pairing != credentials_.member.id)
    return;
  if (hub_) {
    for (size_t i = 0; i < capacity_; ++i) {
      auto& g = goals_[i];
      if (g.id != 0 && h.kind == Kind::Command && g.wire == h.sequence &&
          h.attempt + 1 == g.attempts) {
        finish(g, Outcome::LocalError);
        status_ = Status::LocalError;
        return;
      }
    }
  } else if (status_ == Status::Pending && h.kind == pending_ &&
             h.attempt + 1 == attempts_ &&
             h.sequence == attempts_sent_[h.attempt].wire) {
    status_ = Status::LocalError;
  }
}

bool Endpoint::complete(uint64_t now, const Packet& p, Header h) {
  if (hub_ || status_ != Status::Pending || now - start_ >= budget_ms_ ||
      h.attempt >= attempts_)
    return false;
  const auto& a = attempts_sent_[h.attempt];
  if (h.kind == Kind::UnknownPairing) {
    if (h.sequence != a.wire || signature_checks_ >= 4) return false;
    ++signature_checks_;
    if (!VerifyAbsence(credentials_.network, credentials_.signing_key, p,
                       credentials_.member.id, a.wire, h.attempt, a.digest))
      return false;
    Journal state = journal_;
    state.lost = 1;
    if (persist(state)) status_ = Status::PairingLost;
    return false;
  }
  Body body;
  if (!cipher_.openVerified(p, h, &a.digest, body) || p.size != 48)
    return false;
  uint64_t utc = 0;
  for (unsigned i = 0; i < 8; ++i) utc = (utc << 8) | body[i];
  recognized_at_ = now;
  status_ = Status::Recognized;
  if (utc != 0) sink_.hubTime(utc, now, now - a.sent);
  return false;
}

bool Endpoint::duplicate(const Header& h, uint64_t now) {
  ReplyHistory& history = history_[static_cast<unsigned>(h.kind) - 1];
  if (history.sequence != h.sequence) {
    history = {};
    history.sequence = h.sequence;
  }
  uint8_t bit = 1 << h.attempt;
  if ((history.sent & bit) != 0 && now - history.last[h.attempt] < 2000)
    return true;
  history.sent |= bit;
  history.last[h.attempt] = now;
  return false;
}

bool Endpoint::acceptCommand(uint64_t now, const Header& h, const Body& body,
                             size_t size, Packet& reply) {
  Command cmd;
  if (h.sequence < journal_.ack_id || !DecodeCommand(profile_, body, size, cmd))
    return false;
  if (!applied_ && journal_.ack_id != 0 && !restoreOutputs()) return false;
  if (h.sequence > journal_.ack_id) {
    uint32_t mask =
        cmd.has_relay() ? cmd.relay().mask() : cmd.smart_plug().has_on();
    uint32_t desired =
        cmd.has_relay() ? cmd.relay().outputs() : cmd.smart_plug().on();
    Journal state = journal_;
    state.outputs = (state.outputs & ~mask) | (desired & mask);
    state.ack_id = h.sequence;
    if (state.outputs != journal_.outputs) applied_ = false;
    if (!persist(state)) return false;
  }
  if (!applied_ && !restoreOutputs()) return false;
  return !duplicate(h, now) && publishState(now, {}, Check::None, reply);
}

bool Endpoint::acceptReport(uint64_t now, const Header& h, const Body& body,
                            const Packet& p, Packet& reply, uint64_t utc) {
  Journal state = journal_;
  if (h.kind == Kind::State) {
    Snapshot sample;
    if (!DecodeState(profile_, body, p.size - 40, sample)) return false;
    bool fresh = h.sequence > state.last_state;
    if (!fresh && (!h.check || state.last_state - h.sequence >= 32))
      return false;
    if (h.check && h.sequence < state.last_checked) return false;
    if (fresh) {
      if (sample.has_ack &&
          (sample.ack_id < state.ack_id || sample.ack_id > cursor_))
        return false;
      state.last_state = h.sequence;
      state.ack_id = sample.ack_id;
    }
    if (h.check) state.last_checked = h.sequence;
    if ((fresh || state.last_checked != journal_.last_checked) &&
        !persist(state))
      return false;
    if (fresh) {
      if ((profile_.flags & kPower) != 0)
        sink_.powerStateReceived(0, h.sequence, sample.power);
      if (profile_.supported()) {
        sink_.deliver(h.sequence, sample);
        if (sample.has_ack) resolve(sample);
      }
    }
    if (!h.check) return false;
  } else {
    if (h.sequence < state.last_probe) return false;
    state.last_probe = h.sequence;
    if (state.last_probe != journal_.last_probe && !persist(state))
      return false;
  }
  if (duplicate(h, now)) return false;
  Bytes<16> digest;
  uint32_t id;
  if (!Fingerprint(credentials_.network, p, digest) || !next(id)) return false;
  Bytes<8> time;
  for (unsigned i = 0; i < 8; ++i) time[i] = utc >> (56 - 8 * i);
  Header response{Kind::Recognized,       0, h.attempt, false,
                  credentials_.member.id, id};
  return cipher_.seal(response, time.data(), time.size(), &digest, reply);
}

bool Endpoint::receive(uint64_t now, const Packet& p, Packet& reply,
                       uint64_t utc) {
  reply.size = 0;
  expire(now);
  Header h;
  if (failed_ || journal_.lost != 0 || !Inspect(credentials_.network, p, h) ||
      h.pairing != credentials_.member.id)
    return false;
  if (h.kind == Kind::Recognized || h.kind == Kind::UnknownPairing)
    return complete(now, p, h);
  if (hub_ == (h.kind == Kind::Command) || h.phase) return false;
  Body body;
  if (!cipher_.openVerified(p, h, nullptr, body)) return false;
  return hub_ ? acceptReport(now, h, body, p, reply, utc)
              : acceptCommand(now, h, body, p.size - 40, reply);
}
bool AbsenceResponder::answer(uint64_t now, const Network& n,
                              const Bytes<32>& seed, const Packet& req,
                              Packet& reply) {
  Header h;
  Bytes<16> d;
  if (!Inspect(n, req, h) || (!h.check && h.kind != Kind::MembershipProbe) ||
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
