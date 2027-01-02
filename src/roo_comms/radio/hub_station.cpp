#include "hub_station.h"

#include <algorithm>
#include <utility>

#include "roo_comms/internal/actuator_polling.h"
#include "roo_comms/internal/protocol_time.h"
#include "roo_comms/internal/spake.h"

namespace roo_comms {
namespace radio {

namespace {

// Reject writes from custom adapters before starting a background command.
// The normal command encoder also checks the enrolled role and field bounds.
bool IsPollRead(const Command& command) {
  if (command.has_smart_plug()) return !command.smart_plug().has_on();
  if (!command.has_relay() && !command.has_custom()) return false;
  const auto& read = command.has_custom() ? command.custom() : command.relay();
  return read.has_mask() && read.mask() == 0 && read.has_outputs() &&
         read.outputs() == 0;
}

PairingSelection SelectionOf(const Commission& d, const Registry& registry) {
  PairingSelection out;
  out.device = d.device;
  out.replacement = registry.device(d.device) != nullptr;
  out.pin_profile = d.fields[0];
  out.capabilities = d.fields[1];
  out.size = d.size - 2;
  std::copy_n(d.fields.begin() + 2, out.size, out.descriptor.begin());
  return out;
}

}  // namespace

struct HubStation::Peer : JournalStore, Delivery {
  Registry& registry;
  HubEvents& events;
  Address mac;
  Bytes<8> pairing;
  Endpoint endpoint;
  roo_time::Uptime cache_until;
  roo_time::Uptime next_poll = roo_time::Uptime::Max();

  Peer(HubStation& station, const Entry& entry, const Profile& role,
       const Journal& j)
      : registry(station.registry_),
        events(station.events_),
        mac(entry.device),
        pairing(entry.credentials.member.id),
        endpoint(true, entry.credentials, role, j, *this, *this,
                 roo_time::Duration(), station.options_.rotation_interval,
                 station.link_.now()) {
    if (station.options_.poll_interval > roo_time::Duration() &&
        role.supported() && (role.flags & kActuator) != 0) {
      schedulePoll(station.link_.now(), station.options_, true);
    }
  }

  // On random source failure, skip this read and try again in one interval.
  bool schedulePoll(roo_time::Uptime now, const HubOptions& options,
                    bool initial) {
    uint32_t draw;
    const bool ok =
        detail::Random(reinterpret_cast<uint8_t*>(&draw), sizeof(draw));
    next_poll =
        detail::Deadline(now, ok ? detail::PollDelay(options, initial, draw)
                                 : options.poll_interval);
    return ok;
  }

  bool save(const Journal& j) override { return registry.save(pairing, j); }

  void deliver(uint32_t id, const Snapshot& s) override {
    events.state(mac, id, s);
  }

  void powerStateReceived(uint32_t gen, uint32_t id,
                          const PowerState& power) override {
    events.powerStateReceived(mac, gen, id, power);
  }

  void commandFinished(uint32_t id, Outcome result, uint32_t remaining,
                       uint32_t different) override {
    events.commandFinished(mac, commandId(id), result, remaining, different);
  }

  CommandId commandId(uint32_t sequence) const {
    return {pairing, endpoint.generation(), sequence};
  }

  bool apply(uint32_t) override { return false; }
};

struct HubStation::Approval : Attempt {
  Approval(HubStation& station, const Commission& discovery, bool replace)
      : station(station), replace(replace) {
    Describe(entry, discovery, station.own_, station.channel());
  }

  HubStation& station;
  Entry entry{};
  bool replace;
  roo_time::WallTime expiry = roo_time::WallTime::Unset();
  roo_time::WallTime installed_utc = roo_time::WallTime::Unset();

  bool commit(const Credentials& c, const Packet& proof,
              const Packet& final) override {
    entry.credentials = c;
    Registry& registry = station.registry_;
    if (!Registry::Cache(entry, proof, final, expiry) ||
        !registry.install(entry, replace, installed_utc)) {
      return false;
    }
    installed = station.attach(*registry.device(entry.device));
    return installed;
  }
};

struct HubStation::Candidate {
  Address mac;
  Packet request;
  bool consumed = false;
  std::unique_ptr<Approval> attempt;
};

HubStation::HubStation(Registry& registry, Link& link, HubEvents& events,
                       HubOptions options)
    : Station(link), registry_(registry), events_(events), options_(options) {}

HubStation::~HubStation() = default;

HubStation::Peer* HubStation::lookup(const Address& d) const {
  for (const auto& p : peers_) {
    if (p->mac == d) return p.get();
  }
  return nullptr;
}

const Endpoint* HubStation::endpoint(const Address& d) const {
  auto* p = lookup(d);
  return p == nullptr ? nullptr : &p->endpoint;
}

std::optional<uint32_t> HubStation::lastOutputs(const Address& device) const {
  const Endpoint* peer = endpoint(device);
  if (!active() || peer == nullptr) return std::nullopt;
  return peer->lastOutputs();
}

// Retire goals while their original pairing and generation are still available.
void HubStation::retire(const Address& device) {
  for (auto it = peers_.begin(); it != peers_.end(); ++it) {
    if ((*it)->mac != device) continue;
    (*it)->endpoint.finishAll(Outcome::Unconfirmed);
    peers_.erase(it);
    return;
  }
}

bool HubStation::attach(const Entry& entry) {
  Profile role;
  Journal journal;
  if (!entry.profile(role) ||
      !registry_.restore(entry.credentials.member.id, journal)) {
    return false;
  }
  auto p = std::make_unique<Peer>(*this, entry, role, journal);
  retire(entry.device);
  peers_.push_back(std::move(p));
  return true;
}

bool HubStation::begin() {
  const bool initialized = initialize();
  for (const auto& peer : peers_) {
    peer->endpoint.finishAll(Outcome::Unconfirmed);
  }
  peers_.clear();
  if (!initialized || options_.rotation_interval < roo_time::Duration() ||
      !detail::ValidPolling(options_)) {
    return false;
  }
  for (const Entry& entry : registry_.entries()) {
    if (entry.hub != own_ || !legal(entry.channel) || !attach(entry)) {
      return false;
    }
  }
  if (!activate(channel())) return false;
  events_.devicesChanged();
  return true;
}

void HubStation::cancel() {
  window_ = roo_time::Uptime::Start();
  for (const auto& c : candidates_) events_.selectionCleared(c->mac);
  candidates_.clear();
  update();
}

bool HubStation::openPairing() {
  const roo_time::Uptime now = link_.now();
  if (!active() || options_.minimum_pin < 4 || options_.minimum_pin > 10) {
    return false;
  }
  cancel();
  window_ = now + roo_time::Minutes(2);
  update();
  return true;
}

bool HubStation::approve(const PairingSelection& displayed, const char* digits,
                         size_t length, bool replace) {
  const roo_time::Uptime now = link_.now();
  const Address& mac = displayed.device;
  if (now >= window_ || !active() ||
      (registry_.device(mac) != nullptr && !replace)) {
    return false;
  }
  size_t approvals = 0;
  Candidate* chosen = nullptr;
  for (auto& c : candidates_) {
    if (c->attempt != nullptr) ++approvals;
    if (c->mac == mac) chosen = c.get();
  }
  Pin pin;
  if (chosen == nullptr || chosen->consumed || approvals >= 4 ||
      !ParseCode(digits, length, pin)) {
    return false;
  }
  Commission d;
  if (!Decode(chosen->request, d) || d.fields[0] != length ||
      length < options_.minimum_pin) {
    return false;
  }
  const PairingSelection current = SelectionOf(d, registry_);
  if (displayed.replacement != current.replacement ||
      displayed.pin_profile != current.pin_profile ||
      displayed.capabilities != current.capabilities ||
      displayed.size != current.size ||
      displayed.descriptor != current.descriptor) {
    return false;
  }
  const auto& id = registry_.identity();
  Credentials c;
  c.network = id.network;
  bool ok = crypto::PublicKey(id.seed, c.signing_key) &&
            detail::Random(c.member.root.data(), 32);
  do {
    ok = ok && detail::Random(c.member.id.data(), 8);
  } while (ok && registry_.find(c.member.id) != nullptr);
  chosen->consumed = true;
  auto attempt = std::make_unique<Approval>(*this, d, replace);
  ok = ok && attempt->session.approve(now, window_, own_, id.channel,
                                      chosen->request, pin, c);

  crypto::Wipe(&c, sizeof(c));
  if (!ok) return false;
  chosen->attempt = std::move(attempt);
  update();
  return true;
}

// An exact retransmission can recover a lost final response outside the window.
bool HubStation::recoverEnrollment(roo_time::Uptime now, roo_time::WallTime utc,
                                   const Address& from, const Packet& p,
                                   Packet& out) {
  Peer* prior = lookup(from);
  const Entry* e = registry_.device(from);
  Bytes<32> digest;
  if (prior != nullptr && now < prior->cache_until && e != nullptr &&
      crypto::Hash(p.bytes.data(), p.size, digest) && digest == e->proof_hash) {
    out.size = e->final.size();
    std::copy(e->final.begin(), e->final.end(), out.bytes.begin());
    link_.send(from, out);
    return true;
  }
  if (registry_.recover(from, p, utc, out)) {
    link_.send(from, out);
    return true;
  }
  return false;
}

// A broadcast only solicits a direct exchange. It cannot change a selection.
void HubStation::sendReady(const Commission& m, uint8_t channel) {
  Packet out;
  const Address& from = m.device;
  Profile role;
  if (!DescriptorOf(m, role)) return;
  Commission ready{Step::Ready, from, m.transaction};
  ready.size = 15;
  std::copy(own_.begin(), own_.end(), ready.fields.begin());
  const auto& id = registry_.identity();
  std::copy(id.network.id.begin(), id.network.id.end(),
            ready.fields.begin() + 6);
  ready.fields[14] = channel;
  if (Encode(ready, out)) link_.send(from, out);
}

// Only refresh a pending selection when its displayed fields change.
void HubStation::discover(Candidate* cand, const Packet& p,
                          const Commission& m) {
  const Address& from = m.device;
  if (cand != nullptr) {
    Commission previous;
    bool had = Decode(cand->request, previous);
    bool same = had && previous.size == m.size &&
                std::equal(m.fields.begin(), m.fields.begin() + m.size,
                           previous.fields.begin());
    if (had && previous.transaction == m.transaction &&
        (same || cand->consumed)) {
      return;
    }
    bool pending = had && !cand->consumed;
    cand->request = p;
    cand->consumed = false;
    if (pending && same) return;
    events_.selectionCleared(from);
    Profile role;
    if (DescriptorOf(m, role)) {
      events_.candidate(SelectionOf(m, registry_), role);
    }
    return;
  }
  Profile role;
  if (candidates_.size() >= 16 || !DescriptorOf(m, role)) return;
  auto c = std::make_unique<Candidate>();
  c->mac = from;
  c->request = p;
  candidates_.push_back(std::move(c));
  events_.candidate(SelectionOf(m, registry_), role);
}

void HubStation::commission(roo_time::Uptime now, roo_time::WallTime utc,
                            const Address& from, const Address& dest,
                            uint8_t channel, const Packet& p,
                            const Commission& m) {
  Packet out;
  if (dest == own_ && channel == registry_.identity().channel &&
      m.step == Step::DeviceProof && m.device == from) {
    if (recoverEnrollment(now, utc, from, p, out)) return;
  }
  if (now >= window_) return;
  if (m.device != from || channel != registry_.identity().channel) return;
  if (m.step == Step::Discover && m.fields[0] < options_.minimum_pin) {
    if (dest == own_) {
      for (auto& c : candidates_) {
        if (c->mac == from && c->attempt == nullptr) {
          c->consumed = true;
          c->request.size = 0;
          events_.selectionCleared(from);
        }
      }
    }
    return;
  }
  if (dest == kBroadcast && m.step == Step::Discover) {
    sendReady(m, channel);
    return;
  }
  if (dest != own_) return;
  Candidate* cand = nullptr;
  for (auto& c : candidates_) {
    if (c->mac == from) {
      cand = c.get();
      break;
    }
  }
  // Approval freezes the exact transcript until that attempt terminates.
  if (cand == nullptr ||
      (m.step == Step::Discover && cand->attempt == nullptr)) {
    discover(cand, p, m);
    return;
  }
  if (cand->attempt == nullptr) return;
  auto& a = *cand->attempt;
  a.installed_utc = utc;
  a.expiry = detail::RecoveryExpiry(utc, window_ - now);
  if (a.session.receiveFor<true>(now, from, p, a, out)) link_.send(from, out);
  if (a.installed) {
    lookup(from)->cache_until = window_;
    events_.devicesChanged();
    events_.enrolled(from);
    cand->attempt.reset();
  } else if (!a.session.active()) {
    cand->attempt.reset();
  }
}

void HubStation::data(roo_time::Uptime now, roo_time::WallTime utc,
                      const Packet& p) {
  Bytes<8> id;
  std::copy_n(p.bytes.begin() + 4, 8, id.begin());
  const Entry* e = registry_.find(id);
  Packet out;
  if (e == nullptr) {
    if (absence_.answer(now, registry_.identity().network,
                        registry_.identity().seed, p, out)) {
      link_.send(kBroadcast, out);
    }
    return;
  }
  auto* peer = lookup(e->device);
  if (peer == nullptr) return;
  if (peer->endpoint.receiveFor<true>(now, p, out, utc)) {
    sendEndpoint(peer->endpoint, out);
  }
}

roo_time::Uptime HubStation::deadline() const {
  if (!active()) return roo_time::Uptime::Max();
  roo_time::Uptime due = roo_time::Uptime::Max();
  if (pairing()) {
    due = window_;
    for (const auto& c : candidates_) {
      if (c->attempt != nullptr) {
        due = std::min(due, c->attempt->session.nextPoll());
      }
    }
  }
  for (const auto& p : peers_) {
    due = std::min(due, p->endpoint.nextPoll());
    due = std::min(due, p->next_poll);
  }
  return due;
}

void HubStation::onTimer(roo_time::Uptime now) {
  if (!active()) return;
  Packet out;
  if (pairing() && now >= window_) cancel();
  if (pairing()) {
    for (auto& c : candidates_) {
      if (c->attempt != nullptr) {
        if (c->attempt->session.poll(now, out)) link_.send(c->mac, out);
        if (!c->attempt->session.active()) c->attempt.reset();
      }
    }
  }
  // Finish protocol work first. Leave other overdue peers for the next turn.
  Peer* due = nullptr;
  for (auto& p : peers_) {
    if (p->endpoint.pollFor<true>(now, out)) sendEndpoint(p->endpoint, out);
    if (p->next_poll <= now && p->next_poll != roo_time::Uptime::Max() &&
        (due == nullptr || p->next_poll < due->next_poll)) {
      due = p.get();
    }
  }
  if (due == nullptr || !active()) return;

  // Draw from the actual dispatch time even when skipping a busy peer.
  if (!due->schedulePoll(link_.now(), options_, false) || pairing() ||
      due->endpoint.hasPendingCommands()) {
    return;
  }
  Command read;
  if (!events_.makePollCommand(due->mac, read) || !IsPollRead(read)) {
    due->next_poll = roo_time::Uptime::Max();
    return;
  }
  command(due->mac, read);
}

CommandId HubStation::command(const Address& device, const Command& msg,
                              roo_time::Duration budget) {
  return startCommand(device, msg, budget, false);
}

CommandId HubStation::commandAndWait(const Address& device, const Command& msg,
                                     roo_time::Duration budget) {
  return startCommand(device, msg, budget, true);
}

CommandId HubStation::startCommand(const Address& device, const Command& msg,
                                   roo_time::Duration budget, bool wait) {
  auto* p = lookup(device);
  if (!active() || p == nullptr) return {};
  Packet out;
  const roo_time::Uptime now = link_.now();
  uint32_t id = p->endpoint.command(now, msg, out, budget);
  if (id != 0) {
    if (wait) {
      // Include time spent persisting a fresh counter reservation.
      const roo_time::Duration elapsed = link_.now() - now;
      if (elapsed >= budget ||
          !link_.sendAndWait(
              kBroadcast, out,
              std::min(roo_time::Millis(100), budget - elapsed))) {
        p->endpoint.sendFailed(out);
        id = 0;
      }
    } else if (!sendEndpoint(p->endpoint, out)) {
      id = 0;
    }
  }
  const CommandId result = id == 0 ? CommandId{} : p->commandId(id);
  update();
  return result;
}

bool HubStation::remove(Address mac) {
  if (!active() || !registry_.remove(mac)) return false;
  // Keep other approvals, command deadlines and recovery windows intact.
  for (auto it = candidates_.begin(); it != candidates_.end(); ++it) {
    if ((*it)->mac != mac) continue;
    candidates_.erase(it);
    events_.selectionCleared(mac);
    break;
  }
  retire(mac);
  update();
  events_.devicesChanged();
  return true;
}

bool HubStation::reset() {
  if (!active() || !registry_.reset()) return false;
  for (auto it = peers_.begin(); it != peers_.end();) {
    if (registry_.device((*it)->mac) == nullptr) {
      (*it)->endpoint.finishAll(Outcome::Unconfirmed);
      it = peers_.erase(it);
    } else {
      ++it;
    }
  }
  cancel();
  events_.devicesChanged();
  return true;
}

}  // namespace radio
}  // namespace roo_comms
