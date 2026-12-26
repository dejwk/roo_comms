#include "roo_comms/internal/endpoint.h"

#include <algorithm>
#include <cstddef>

#include "roo_comms/internal/protocol_time.h"

namespace roo_comms {
namespace radio {

namespace {

constexpr uint32_t kRenew = 0xc0000000;
constexpr uint32_t kReserve = 0xffff0000;

uint32_t WireId(const Packet& p) {
  uint32_t id = 0;
  for (unsigned i = 12; i < 16; ++i) id = (id << 8) | p.bytes[i];
  return id;
}

const roo::comms::RelayCommand& MaskedCommand(const Command& cmd) {
  return cmd.has_custom() ? cmd.custom() : cmd.relay();
}

uint32_t Mask(const Command& cmd) {
  return cmd.has_smart_plug() ? cmd.smart_plug().has_on()
                              : MaskedCommand(cmd).mask();
}

uint32_t Desired(const Command& cmd) {
  return cmd.has_smart_plug() ? cmd.smart_plug().on()
                              : MaskedCommand(cmd).outputs();
}

// Only called for a supported role with an acknowledgment.
uint32_t OutputBits(const State& state) {
  if (state.has_custom()) return state.custom().outputs();
  if (state.has_relay()) return state.relay().outputs();
  return state.smart_plug().on() ? 1u : 0u;
}

roo_time::Uptime RetryAt(roo_time::Uptime start, uint8_t attempts) {
  if (attempts == 1) return detail::Deadline(start, roo_time::Millis(160));
  if (attempts == 2) return detail::Deadline(start, roo_time::Millis(340));
  return roo_time::Uptime::Max();
}

}  // namespace

Endpoint::Endpoint(bool hub, const Credentials& c, const Descriptor& d,
                   const Journal& j, JournalStore& store, Delivery& sink,
                   roo_time::Duration check_interval,
                   roo_time::Duration rotation_interval,
                   roo_time::Uptime installed_at)
    : Endpoint(
          hub, c,
          Profile{d, static_cast<uint32_t>(d.role_case()),
                  static_cast<uint8_t>(OutputCount(d) != 0 ? kActuator : 0)},
          j, store, sink, check_interval, rotation_interval, installed_at) {}

Endpoint::Endpoint(bool hub, const Credentials& c, const Profile& p,
                   const Journal& j, JournalStore& store, Delivery& sink,
                   roo_time::Duration check_interval,
                   roo_time::Duration rotation_interval,
                   roo_time::Uptime installed_at)
    : hub_(hub),
      credentials_(c),
      cipher_(credentials_.network, credentials_.member),
      profile_(p),
      journal_(j),
      store_(store),
      sink_(sink),
      cursor_(j.reserved),
      installed_at_(installed_at),
      rotation_interval_(rotation_interval),
      check_interval_(check_interval) {
  if (j.initialized != 0) {
    credentials_.member.root = j.root;
  } else {
    journal_.root = c.member.root;
    journal_.initialized = 1;
  }
  if (j.lost != 0) status_ = RadioStatus::PairingLost;
  if (hub && p.supported() && (p.flags & kActuator) != 0 &&
      OutputCount(p.descriptor) <= 8) {
    capacity_ = OutputCount(p.descriptor) + 1;
    goals_ = std::make_unique<Goal[]>(capacity_);
  }
}

Endpoint::~Endpoint() {
  crypto::Wipe(&credentials_, sizeof(credentials_));
  crypto::Wipe(&journal_, sizeof(journal_));
}

bool Endpoint::restoreOutputs() {
  if (hub_ || (profile_.flags & kActuator) == 0 || journal_.lost != 0) {
    return true;
  }
  applied_ = sink_.apply(journal_.outputs);
  return applied_;
}

bool Endpoint::persist(const Journal& state) {
  if (failed_) return false;
  if (!store_.save(state)) {
    failed_ = true;
    status_ = RadioStatus::LocalError;
    finishAll(Outcome::LocalError);
    return false;
  }
  if (state.generation != journal_.generation) {
    // Old outcomes still refer to the old generation during their callbacks.
    finishAll(Outcome::Unconfirmed);
    cipher_.reset();
    credentials_.member.root = state.root;
    cursor_ = 0;
    for (auto& h : history_) h = {};
    attempts_ = 0;
    can_resume_ = false;
    maintenance_at_ = roo_time::Uptime::Start();
    status_ = RadioStatus::Idle;
    publish_outputs_at_ = !hub_ && (profile_.flags & kActuator) != 0
                              ? roo_time::Uptime::Start()
                              : roo_time::Uptime::Max();
  }
  journal_ = state;
  return true;
}

RotationStatus Endpoint::rotationStatus() const {
  if (cursor_ == UINT32_MAX) return RotationStatus::Exhausted;
  if (cursor_ >= kReserve - 1) return RotationStatus::Emergency;
  if (journal_.confirming != 0) return RotationStatus::Confirming;
  if (journal_.staged != 0) return RotationStatus::Offered;
  if (cursor_ >= kRenew - 1 || journal_.ack_id >= kRenew) {
    return RotationStatus::Due;
  }
  return RotationStatus::Idle;
}

bool Endpoint::maintenance() const {
  return !hub_ && (cursor_ >= kRenew - 1 || journal_.ack_id >= kRenew ||
                   journal_.confirming != 0);
}

// Derive into an empty journal. The caller must add the first accepted
// cursor before making the promotion durable.
bool Endpoint::successor(const uint8_t* secret, Journal& state) const {
  if (journal_.generation == UINT32_MAX) return false;
  state = {};
  state.initialized = 1;
  state.generation = journal_.generation + 1;
  state.outputs = journal_.outputs;
  state.observed = journal_.observed;
  constexpr char label[] = "roo_comms/v1/rotate";
  return crypto::Derive(journal_.root.data(), 32, secret, 32,
                        reinterpret_cast<const uint8_t*>(label),
                        sizeof(label) - 1, state.root.data(), 32);
}

bool Endpoint::next(uint32_t& number, bool maintenance) {
  if (!maintenance && cursor_ >= kReserve - 1) return false;
  can_resume_ = false;
  if (failed_ || journal_.lost != 0 || cursor_ == UINT32_MAX) return false;
  if (cursor_ == journal_.reserved) {
    Journal state = journal_;
    if (cursor_ >= kReserve - 1) {
      state.reserved += std::min(uint32_t{4}, UINT32_MAX - cursor_);
    } else {
      // End each reservation in its current range, even across a reboot.
      const uint32_t limit = cursor_ < kRenew - 1 ? kRenew - 1 : kReserve - 1;
      state.reserved += std::min(uint32_t{256}, limit - cursor_);
    }
    if (!persist(state)) return false;
  }
  number = ++cursor_;
  return true;
}

roo_time::Uptime Endpoint::scheduledCheck() const {
  if (hub_ || failed_ || journal_.lost != 0 || cursor_ == UINT32_MAX ||
      status_ == RadioStatus::Pending) {
    return roo_time::Uptime::Max();
  }
  const roo_time::Uptime due = check_interval_ == roo_time::Duration()
                                   ? roo_time::Uptime::Max()
                                   : next_check_;
  return maintenance() ? std::min(due, maintenance_at_) : due;
}

bool Endpoint::checkDue(roo_time::Uptime now) const {
  const roo_time::Uptime due = scheduledCheck();
  return due != roo_time::Uptime::Max() && now >= due;
}

bool Endpoint::publishState(roo_time::Uptime now, const State& message,
                            Check mode, Packet& out,
                            roo_time::Duration budget) {
  if (!detail::ValidBudget(now, budget) || hub_ || failed_ ||
      journal_.lost != 0) {
    return false;
  }
  expire(now);
  uint32_t selected = static_cast<uint32_t>(message.contents_case());
  if (selected != 0 && selected != profile_.role) return false;
  Snapshot sample;
  sample.state = message;
  if (profile_.descriptor.has_custom()) {
    sink_.customMeasurements(*sample.state.mutable_custom());
  }
  if ((profile_.flags & kPower) != 0) sample.power = sink_.powerState();
  if ((profile_.flags & kActuator) != 0) {
    if (!applied_ && !restoreOutputs()) return false;
    sample.has_ack = true;
    sample.ack_id = journal_.ack_id;
    if (profile_.descriptor.has_custom()) {
      sample.state.mutable_custom()->set_outputs(journal_.outputs);
    } else if (profile_.descriptor.has_relay()) {
      sample.state.mutable_relay()->set_outputs(journal_.outputs);
    } else if (profile_.descriptor.has_smart_plug()) {
      auto* plug = sample.state.mutable_smart_plug();
      sink_.plugMeasurements(*plug);
      plug->set_on(journal_.outputs != 0);
    }
  }
  bool ask = !maintenance() &&
             ((mode == Check::Now && status_ != RadioStatus::Pending) ||
              (mode == Check::IfDue && checkDue(now)));
  Body body;
  size_t size;
  uint32_t id;
  if (!EncodeState(profile_, sample, body, size) || !next(id)) return false;
  Header h{Kind::State,
           0,
           0,
           ask,
           credentials_.member.id,
           id,
           (generation() & 1) != 0};
  if (!cipher_.seal(h, body.data(), size, nullptr, out)) return false;
  // A local update or command response can beat the startup timer.
  startup_report_ = false;
  if (!ask) return true;
  sequence_ = id;
  pending_ = Kind::State;
  attempts_ = 0;
  budget_ = budget;
  return remember(now, out);
}

bool Endpoint::setLocalOutputs(roo_time::Uptime now, uint32_t outputs,
                               Check mode, Packet& out) {
  if (hub_ || failed_ || journal_.lost != 0 || !profile_.supported() ||
      (profile_.flags & kActuator) == 0 ||
      OutputCount(profile_.descriptor) == 0 ||
      OutputCount(profile_.descriptor) > 8 ||
      outputs >= (1u << OutputCount(profile_.descriptor))) {
    return false;
  }
  if (!applied_ && !restoreOutputs()) return false;
  if (outputs != journal_.outputs) {
    Journal update = journal_;
    update.outputs = outputs;
    if (!persist(update)) return false;
    applied_ = false;
  }
  return publishState(now, {}, mode, out);
}

bool Endpoint::remember(roo_time::Uptime now, const Packet& p) {
  Attempt& a = attempts_sent_[attempts_];
  if (!Fingerprint(credentials_.network, p, a.digest)) {
    status_ = RadioStatus::LocalError;
    return false;
  }
  a.wire = WireId(p);
  a.sent = now;
  if (attempts_ == 0) {
    start_ = now;
    next_check_ = detail::Deadline(now, check_interval_);
    if (maintenance()) {
      maintenance_at_ =
          now + (check_interval_ == roo_time::Duration()
                     ? kDefaultCheckInterval
                     : std::min(check_interval_, kDefaultCheckInterval));
    }
    status_ = RadioStatus::Pending;
    signature_checks_ = 0;
  }
  ++attempts_;
  return true;
}

bool Endpoint::check(roo_time::Uptime now, Packet& out) {
  Header h{Kind::MembershipProbe,
           0,
           attempts_,
           false,
           credentials_.member.id,
           sequence_,
           (generation() & 1) != 0};
  if (!cipher_.seal(h, nullptr, 0, nullptr, out)) {
    status_ = RadioStatus::LocalError;
    return false;
  }
  return remember(now, out);
}

bool Endpoint::probe(roo_time::Uptime now, Packet& out,
                     roo_time::Duration budget) {
  if (!detail::ValidBudget(now, budget)) return false;
  expire(now);
  if (hub_ || status_ == RadioStatus::Pending || !next(sequence_, true)) {
    return false;
  }
  pending_ = Kind::MembershipProbe;
  attempts_ = 0;
  budget_ = budget;
  // A local encoding failure must not immediately rearm a periodic probe.
  next_check_ = detail::Deadline(now, check_interval_);
  return check(now, out);
}

void Endpoint::finish(Goal& goal, Outcome outcome, uint32_t different) {
  auto done = goal;
  goal = {};
  sink_.commandFinished(done.id, outcome, done.remaining, different);
}

bool Endpoint::hasPendingCommands() const {
  for (size_t i = 0; i < capacity_; ++i) {
    if (goals_[i].id != 0) return true;
  }
  return false;
}

void Endpoint::finishAll(Outcome outcome) {
  for (size_t i = 0; i < capacity_; ++i) {
    if (goals_[i].id != 0) finish(goals_[i], outcome);
  }
}

void Endpoint::expire(roo_time::Uptime now) {
  if (!hub_) {
    if (status_ == RadioStatus::Pending && now - start_ >= budget_) {
      status_ = RadioStatus::Unconfirmed;
    }
    return;
  }
  for (size_t i = 0; i < capacity_; ++i) {
    auto& g = goals_[i];
    if (g.id != 0 && now - g.start >= g.budget) {
      finish(g, Outcome::Unconfirmed);
      status_ = RadioStatus::Unconfirmed;
    }
  }
}

uint32_t Endpoint::command(roo_time::Uptime now, const Command& cmd,
                           Packet& out, roo_time::Duration budget) {
  if (capacity_ == 0 || !detail::ValidBudget(now, budget)) return 0;
  expire(now);
  Body body;
  size_t size;
  uint32_t id;
  if (!EncodeCommand(profile_, cmd, body, size) || !next(id)) return 0;
  Header h{Kind::Command, 0, 0, false, credentials_.member.id, id};
  if (!cipher_.seal(h, body.data(), size, nullptr, out)) return 0;
  uint8_t mask = Mask(cmd);
  uint32_t desired = Desired(cmd);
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
  *slot = {now, budget, id, desired, WireId(out), mask, 1};
  status_ = RadioStatus::Pending;
  return id;
}

bool Endpoint::sendCommand(Goal& g, Packet& out) {
  Command cmd;
  if (!profile_.descriptor.has_smart_plug()) {
    auto* write = profile_.descriptor.has_custom() ? cmd.mutable_custom()
                                                   : cmd.mutable_relay();
    write->set_mask(g.remaining);
    write->set_outputs(g.desired);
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
  const uint32_t outputs = OutputBits(sample.state);
  for (size_t i = 0; i < capacity_; ++i) {
    auto& g = goals_[i];
    if (g.id == 0 || g.id > sample.ack_id) continue;
    uint32_t different = (outputs ^ g.desired) & g.remaining;
    finish(g, different == 0 ? Outcome::Satisfied : Outcome::Mismatch,
           different);
    status_ = RadioStatus::CommandCompleted;
  }
}

roo_time::Uptime Endpoint::nextPoll() const {
  if (failed_ || journal_.lost != 0) return roo_time::Uptime::Max();
  roo_time::Uptime due = roo_time::Uptime::Max();
  for (size_t i = 0; i < capacity_; ++i) {
    const auto& g = goals_[i];
    if (g.id == 0) continue;
    due = std::min(due, g.start + g.budget);
    due = std::min(due, RetryAt(g.start, g.attempts));
  }
  if (hub_) return due;

  // Scheduled report checks are driven by publishState(), not poll().
  if (status_ == RadioStatus::Pending) {
    due = start_ + budget_;
    if (pending_ == Kind::MembershipProbe) {
      due = std::min(due, RetryAt(start_, attempts_));
    }
  } else if (maintenance() && cursor_ != UINT32_MAX) {
    due = maintenance_at_;
  }
  if (cursor_ < kReserve - 1) due = std::min(due, publish_outputs_at_);
  return due;
}

bool Endpoint::poll(roo_time::Uptime now, Packet& out) {
  return hub_ ? pollFor<true>(now, out) : pollFor<false>(now, out);
}

template <bool Hub>
bool Endpoint::pollFor(roo_time::Uptime now, Packet& out) {
  expire(now);
  if (failed_ || journal_.lost != 0) return false;
  if (Hub) {
    for (size_t i = 0; i < capacity_; ++i) {
      auto& g = goals_[i];
      if (g.id != 0 && now >= RetryAt(g.start, g.attempts)) {
        return sendCommand(g, out);
      }
    }
    return false;
  }
  // A local failure must not keep an automatic transmission due immediately.
  if (maintenance() && status_ != RadioStatus::Pending &&
      now >= maintenance_at_) {
    if (probe(now, out)) return true;
    maintenance_at_ = now + roo_time::Seconds(1);
    return false;
  }
  if (now >= publish_outputs_at_) {
    if (publishState(now, {}, Check::None, out)) {
      publish_outputs_at_ = roo_time::Uptime::Max();
      return true;
    }
    publish_outputs_at_ = now + roo_time::Seconds(1);
  }
  return !Hub && status_ == RadioStatus::Pending &&
         pending_ == Kind::MembershipProbe &&
         now >= RetryAt(start_, attempts_) && check(now, out);
}

template bool Endpoint::pollFor<false>(roo_time::Uptime now, Packet& out);
template bool Endpoint::pollFor<true>(roo_time::Uptime now, Packet& out);

SleepSchedule Endpoint::sleepSchedule(roo_time::Uptime now) const {
  if (!detail::ValidCheckInterval(check_interval_)) return {};
  // Round up at the RTC boundary so a check never fires early.
  const auto remaining = [now](roo_time::Uptime due) {
    return due > now ? due - now : roo_time::Duration();
  };
  SleepSchedule state{
      credentials_.member.id,
      generation(),
      static_cast<uint32_t>(remaining(maintenance_at_).inMillisRoundedUp()),
      static_cast<uint32_t>(std::min(remaining(next_check_), check_interval_)
                                .inMillisRoundedUp()),
      static_cast<uint32_t>(check_interval_.inMillisRoundedUp()),
      cursor_,
      journal_.reserved};
  if (hub_ || failed_ || journal_.lost != 0 ||
      !crypto::Hash(reinterpret_cast<const uint8_t*>(&state),
                    offsetof(SleepSchedule, checksum), state.checksum)) {
    return {};
  }
  return state;
}

void Endpoint::resumeChecks(roo_time::Uptime now, roo_time::Duration asleep,
                            SleepSchedule& retained) {
  SleepSchedule kept = retained;
  retained = {};

  Bytes<32> checksum;
  if (!can_resume_) return;
  can_resume_ = false;
  if (asleep < roo_time::Duration() || hub_ || status_ != RadioStatus::Idle ||
      kept.pairing != credentials_.member.id ||
      kept.generation != generation() ||
      roo_time::Millis(kept.maintenance_ms) > kDefaultCheckInterval ||
      kept.remaining_ms > kept.interval_ms ||
      kept.reserved != journal_.reserved || kept.cursor > kept.reserved ||
      kept.reserved - kept.cursor >= (kept.reserved >= kReserve ? 4u : 256u) ||
      !crypto::Hash(reinterpret_cast<const uint8_t*>(&kept),
                    offsetof(SleepSchedule, checksum), checksum) ||
      checksum != kept.checksum) {
    return;
  }
  cursor_ = kept.cursor;
  maintenance_at_ =
      detail::Deadline(now, roo_time::Millis(kept.maintenance_ms) - asleep);
  // A new cadence starts on the next report without wasting the reservation.
  if (kept.interval_ms != check_interval_.inMillisRoundedUp()) return;
  next_check_ =
      detail::Deadline(now, roo_time::Millis(kept.remaining_ms) - asleep);
}

void Endpoint::sendFailed(const Packet& p) {
  Header h;
  if (!Inspect(credentials_.network, p, h) ||
      h.pairing != credentials_.member.id) {
    return;
  }
  if (hub_) {
    for (size_t i = 0; i < capacity_; ++i) {
      auto& g = goals_[i];
      if (g.id != 0 && h.kind == Kind::Command && g.wire == h.sequence &&
          h.attempt + 1 == g.attempts) {
        finish(g, Outcome::LocalError);
        status_ = RadioStatus::LocalError;
        return;
      }
    }
  } else if (status_ == RadioStatus::Pending && h.kind == pending_ &&
             h.attempt + 1 == attempts_ &&
             h.sequence == attempts_sent_[h.attempt].wire) {
    status_ = RadioStatus::LocalError;
  }
}

bool Endpoint::complete(roo_time::Uptime now, const Packet& p, Header h) {
  if (hub_ || status_ != RadioStatus::Pending || now - start_ >= budget_ ||
      h.attempt >= attempts_) {
    return false;
  }
  const auto& a = attempts_sent_[h.attempt];
  if (h.kind == Kind::UnknownPairing) {
    if (h.sequence != a.wire || signature_checks_ >= 4) return false;
    ++signature_checks_;
    if (!VerifyAbsence(credentials_.network, credentials_.signing_key, p,
                       credentials_.member.id, a.wire, h.attempt, a.digest)) {
      return false;
    }
    Journal state = journal_;
    state.lost = 1;
    if (persist(state)) status_ = RadioStatus::PairingLost;
    return false;
  }
  Body body;
  if (!cipher_.openVerified(p, h, &a.digest, body) ||
      (h.sequence >= kReserve && p.size != 80)) {
    return false;
  }
  uint64_t utc_ms = 0;
  for (unsigned i = 0; i < 8; ++i) utc_ms = (utc_ms << 8) | body[i];
  const roo_time::WallTime utc = detail::DecodeUtc(utc_ms);
  if (p.size == 80) {
    Journal fresh;
    bool ok = successor(body.data() + 8, fresh);
    crypto::Wipe(body.data(), body.size());
    fresh.confirming = 1;
    if (!ok || !persist(fresh)) return false;
  } else if (journal_.confirming != 0) {
    Journal state = journal_;
    state.confirming = 0;
    if (!persist(state)) return false;
  }
  recognized_at_ = now;
  status_ = RadioStatus::Recognized;
  if (utc.isSet()) {
    sink_.hubTime(utc, now, now - a.sent);
  }
  return false;
}

bool Endpoint::duplicate(const Header& h, roo_time::Uptime now) {
  ReplyHistory& history = history_[static_cast<unsigned>(h.kind) - 1];
  if (history.sequence != h.sequence) {
    history = {};
    history.sequence = h.sequence;
  }
  uint8_t bit = 1 << h.attempt;
  if ((history.sent & bit) != 0 &&
      now - history.last[h.attempt] < roo_time::Seconds(2)) {
    return true;
  }
  history.sent |= bit;
  history.last[h.attempt] = now;
  return false;
}

bool Endpoint::acceptCommand(roo_time::Uptime now, const Header& h,
                             const Body& body, size_t size, Packet& reply) {
  Command cmd;
  if (h.sequence >= kReserve || cursor_ >= kReserve - 1) return false;
  if (h.sequence < journal_.ack_id ||
      !DecodeCommand(profile_, body, size, cmd)) {
    return false;
  }
  // A local target or a newly rotated pairing can have a zero Command cursor.
  // Reconcile it before accepting a new operation.
  if (!applied_ && !restoreOutputs()) return false;
  if (h.sequence > journal_.ack_id) {
    uint32_t mask = Mask(cmd);
    uint32_t desired = Desired(cmd);
    Journal state = journal_;
    state.outputs = (state.outputs & ~mask) | (desired & mask);
    state.ack_id = h.sequence;
    if (state.outputs != journal_.outputs) applied_ = false;
    if (!persist(state)) return false;
  }
  if (!applied_ && !restoreOutputs()) return false;
  return !duplicate(h, now) && publishState(now, {}, Check::None, reply);
}

// Commit replay cursors and output history before delivering a fresh sample.
// A duplicate may still need a receipt, but must never trigger delivery.
bool Endpoint::acceptSnapshot(const Header& h, const Body& body, size_t size,
                              Journal& state) {
  const bool promoting = state.generation != generation();
  Snapshot sample;
  if (h.sequence >= kReserve || !DecodeState(profile_, body, size, sample)) {
    return false;
  }
  bool fresh = h.sequence > state.last_state;
  if (!fresh && (!h.check || state.last_state - h.sequence >= 32)) {
    return false;
  }
  if (h.check && h.sequence < state.last_checked) return false;
  if (fresh) {
    if (sample.has_ack && (sample.ack_id < state.ack_id ||
                           sample.ack_id > (promoting ? 0 : cursor_))) {
      return false;
    }
    state.last_state = h.sequence;
    state.ack_id = sample.ack_id;
    if (sample.has_ack && profile_.supported()) {
      state.outputs = OutputBits(sample.state);
      state.observed = 1;
    }
  }
  if (h.check) state.last_checked = h.sequence;
  if ((fresh || state.last_checked != journal_.last_checked) &&
      !persist(state)) {
    return false;
  }
  if (fresh) {
    if ((profile_.flags & kPower) != 0) {
      sink_.powerStateReceived(generation(), h.sequence, sample.power);
    }
    if (profile_.supported()) {
      sink_.deliver(h.sequence, sample);
      if (sample.has_ack) resolve(sample);
    }
  }
  return true;
}

bool Endpoint::acceptReport(roo_time::Uptime now, const Header& h,
                            const Body& body, const Packet& p, Packet& reply,
                            roo_time::WallTime utc, Journal& state) {
  bool promoting = state.generation != generation();
  if (promoting) state.installed_utc = detail::EncodeUtc(utc);
  // Initialize the emergency replay floor before the first reserve request
  // contributes to the receive cursors.
  if (!promoting && cursor_ >= kReserve - 1 && state.answered == 0) {
    state.answered = std::max(state.last_state, state.last_probe);
    state.answered_attempt = 2;
  }
  if (h.kind == Kind::State) {
    if (!acceptSnapshot(h, body, p.size - 40, state)) return false;
    if (!h.check) {
      if (promoting) installed_at_ = now;
      return false;
    }
  } else {
    if (h.sequence < state.last_probe) return false;
    state.last_probe = h.sequence;
    if ((promoting || state.last_probe != journal_.last_probe) &&
        !persist(state)) {
      return false;
    }
  }
  if (promoting) installed_at_ = now;
  return recognize(now, utc, h, p, reply);
}

bool Endpoint::recognize(roo_time::Uptime now, roo_time::WallTime utc,
                         const Header& h, const Packet& p, Packet& reply) {
  if (duplicate(h, now) || cursor_ == UINT32_MAX) return false;
  Journal state = journal_;
  bool save = false;
  const uint64_t utc_ms = detail::EncodeUtc(utc);
  roo_time::WallTime installed = detail::DecodeUtc(state.installed_utc);
  if (!installed.isSet() && utc_ms != 0 &&
      rotation_interval_ > roo_time::Duration()) {
    state.installed_utc = utc_ms;
    installed = utc;
    save = true;
  }
  const roo_time::Duration age =
      installed.isSet() && utc.isSet() && utc >= installed
          ? utc - installed
          : now - installed_at_;
  const bool due =
      rotation_interval_ > roo_time::Duration() && age >= rotation_interval_;
  if (state.staged == 0 &&
      (due || h.sequence >= kRenew || cursor_ >= kRenew - 1)) {
    if (!detail::Random(state.secret.data(), 32)) return false;
    state.staged = 1;
    save = true;
  }
  if (cursor_ >= kReserve - 1) {
    if (h.sequence < state.answered ||
        (h.sequence == state.answered && h.attempt <= state.answered_attempt)) {
      return false;
    }
    state.answered = h.sequence;
    state.answered_attempt = h.attempt;
    save = true;
  }
  if (save && !persist(state)) return false;
  Bytes<16> digest;
  uint32_t id;
  if (!Fingerprint(credentials_.network, p, digest) ||
      !next(id, state.staged != 0)) {
    return false;
  }
  Bytes<40> response;
  for (unsigned i = 0; i < 8; ++i) response[i] = utc_ms >> (56 - 8 * i);
  if (state.staged != 0) {
    std::copy(state.secret.begin(), state.secret.end(), response.begin() + 8);
  }
  Header header{Kind::Recognized,       0, h.attempt, false,
                credentials_.member.id, id};
  bool sealed = cipher_.seal(header, response.data(),
                             state.staged != 0 ? 40 : 8, &digest, reply);
  crypto::Wipe(response.data(), response.size());
  return sealed;
}

bool Endpoint::receive(roo_time::Uptime now, const Packet& p, Packet& reply,
                       roo_time::WallTime utc) {
  return hub_ ? receiveFor<true>(now, p, reply, utc)
              : receiveFor<false>(now, p, reply, utc);
}

template <bool Hub>
bool Endpoint::receiveFor(roo_time::Uptime now, const Packet& p, Packet& reply,
                          roo_time::WallTime utc) {
  reply.size = 0;
  expire(now);
  Header h;
  if (failed_ || journal_.lost != 0 || !Inspect(credentials_.network, p, h) ||
      h.pairing != credentials_.member.id) {
    return false;
  }
  if (h.kind == Kind::Recognized || h.kind == Kind::UnknownPairing) {
    return complete(now, p, h);
  }
  if (Hub == (h.kind == Kind::Command)) return false;
  Body body;
  Journal state = journal_;
  if (Hub && h.phase != ((generation() & 1) != 0)) {
    if (journal_.staged == 0 || !successor(journal_.secret.data(), state)) {
      return false;
    }
    Member candidate{credentials_.member.id, state.root};
    bool ok = MemberCipher(credentials_.network, candidate)
                  .openVerified(p, h, nullptr, body);
    crypto::Wipe(candidate.root.data(), candidate.root.size());
    if (!ok) return false;
  } else if (!cipher_.openVerified(p, h, nullptr, body)) {
    return false;
  }
  return Hub ? acceptReport(now, h, body, p, reply, utc, state)
             : acceptCommand(now, h, body, p.size - 40, reply);
}

template bool Endpoint::receiveFor<false>(roo_time::Uptime now, const Packet& p,
                                          Packet& reply,
                                          roo_time::WallTime utc);
template bool Endpoint::receiveFor<true>(roo_time::Uptime now, const Packet& p,
                                         Packet& reply, roo_time::WallTime utc);

bool AbsenceResponder::answer(roo_time::Uptime now, const Network& n,
                              const Bytes<32>& seed, const Packet& req,
                              Packet& reply) {
  Header h;
  Bytes<16> d;
  if (!Inspect(n, req, h) || (!h.check && h.kind != Kind::MembershipProbe) ||
      !Fingerprint(n, req, d)) {
    return false;
  }
  Recent* slot = nullptr;
  unsigned count = 0;
  for (auto& r : recent_) {
    if (!r.used || now - r.time >= roo_time::Seconds(2)) {
      slot = &r;
      continue;
    }
    if (r.digest == d) return false;
    if (now - r.time < roo_time::Seconds(1)) ++count;
  }
  if (slot == nullptr || count >= 4 || !SignAbsence(n, seed, req, reply)) {
    return false;
  }
  *slot = {d, now, true};
  return true;
}

}  // namespace radio
}  // namespace roo_comms
