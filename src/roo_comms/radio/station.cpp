#include "station.h"

#include <algorithm>
namespace roo_comms {
namespace radio {
namespace {
const Address kBroadcast = {255, 255, 255, 255, 255, 255};
bool DescriptorOf(const Commission& d, Profile& role) {
  return d.step == Step::Discover && d.size >= 4 &&
         DecodeProfile(d.fields.data() + 2, d.size - 2, d.fields[1], role);
}

Selection SelectionOf(const Commission& d) {
  Selection out;
  out.pin_profile = d.fields[0];
  out.capabilities = d.fields[1];
  out.size = d.size - 2;
  std::copy_n(d.fields.begin() + 2, out.size, out.descriptor.begin());
  return out;
}
}  // namespace
struct Station::Peer : JournalStore, Delivery {
  Registry& registry;
  StationEvents& events;
  Address mac;
  Bytes<8> pairing;
  Endpoint endpoint;
  uint64_t cache_until = 0;
  Peer(Station& station, const Entry& entry, const Profile& role,
       const Journal& j)
      : registry(station.registry_),
        events(station.events_),
        mac(entry.device),
        pairing(entry.credentials.member.id),
        endpoint(station.hub_, entry.credentials, role, j, *this, *this,
                 station.check_interval_ms_, station.rotation_days_) {}
  bool save(const Journal& j) override { return registry.save(pairing, j); }
  void deliver(uint32_t id, const Snapshot& s) override {
    events.state(mac, id, s.has_ack ? &s.ack_id : nullptr, s.power, s.state);
  }
  PowerState powerState() override { return events.powerState(); }
  void plugMeasurements(roo::comms::SmartPlugState& s) override {
    events.plugMeasurements(s);
  }
  void powerStateReceived(uint32_t gen, uint32_t id,
                          const PowerState& power) override {
    events.powerStateReceived(mac, gen, id, power);
  }
  void commandFinished(uint32_t id, Outcome result, uint32_t remaining,
                       uint32_t different) override {
    events.commandFinished(mac, id, result, remaining, different);
  }
  void hubTime(uint64_t utc, uint64_t now, uint64_t elapsed) override {
    events.hubTime(utc, now, elapsed);
  }
  bool apply(uint32_t state) override { return events.apply(state); }
};

struct Station::Attempt : EnrollmentStore {
  Station& station;
  Entry entry{};
  bool replace = false;
  bool installed = false;
  uint64_t expiry = 0;
  uint64_t installed_utc = 0;
  Enrollment session;
  Attempt(Station& s, const Commission& d, const Address& hub, uint8_t channel,
          bool replacing)
      : station(s), replace(replacing) {
    entry.device = d.device;
    entry.hub = hub;
    entry.channel = channel;
    entry.capabilities = d.fields[1];
    entry.descriptor_size = d.size - 2;
    std::copy_n(d.fields.begin() + 2, entry.descriptor_size,
                entry.descriptor.begin());
  }
  bool commit(const Credentials& c, const Packet& proof,
              const Packet& final) override {
    entry.credentials = c;
    if (station.hub_ && !Registry::Cache(entry, proof, final, expiry)) {
      return false;
    }
    if (!station.registry_.install(entry, replace, installed_utc)) return false;
    installed = station.attach(*station.registry_.device(entry.device));
    return installed;
  }
};

struct Station::Candidate {
  Address mac;
  Packet request;
  bool consumed = false;
  std::unique_ptr<Attempt> attempt;
};

Station::Station(bool hub, Registry& r, Link& link, StationEvents& events,
                 uint8_t first, uint8_t count, uint32_t check_interval_ms,
                 uint8_t minimum_pin, uint32_t rotation_days)
    : hub_(hub),
      registry_(r),
      link_(link),
      events_(events),
      first_(first),
      count_(count),
      check_interval_ms_(check_interval_ms),
      minimum_pin_(minimum_pin),
      rotation_days_(rotation_days) {}
Station::~Station() = default;
bool Station::legal(uint8_t ch) const {
  return ch >= first_ && ch < first_ + count_;
}

Station::Peer* Station::lookup(const Address& d) const {
  for (const auto& p : peers_) {
    if (p->mac == d) return p.get();
  }
  return nullptr;
}

const Endpoint* Station::endpoint(const Address& d) const {
  auto* p = lookup(d);
  return p == nullptr ? nullptr : &p->endpoint;
}

bool Station::attach(const Entry& entry) {
  Profile role;
  Journal journal;
  if (!DecodeProfile(entry.descriptor.data(), entry.descriptor_size,
                     entry.capabilities, role) ||
      !registry_.restore(entry.credentials.member.id, journal)) {
    return false;
  }
  auto p = std::make_unique<Peer>(*this, entry, role, journal);
  peers_.erase(std::remove_if(peers_.begin(), peers_.end(),
                              [&](const std::unique_ptr<Peer>& other) {
                                return other->mac == entry.device;
                              }),
               peers_.end());
  if (!hub_) {
    repeater_.reset();
    if (role.descriptor.has_repeater() && journal.lost == 0) {
      repeater_ = std::make_unique<Repeater>(entry.credentials.network);
    }
  }
  if (!p->endpoint.restoreOutputs()) return false;
  peers_.push_back(std::move(p));
  return true;
}

bool Station::begin() {
  if (!registry_.ready() || first_ < 1 || count_ == 0 || first_ + count_ > 15) {
    return false;
  }
  own_ = link_.address();
  peers_.clear();
  repeater_.reset();
  for (const auto& e : registry_.entries()) {
    if ((hub_ ? e.hub : e.device) != own_ || !legal(e.channel) || !attach(e)) {
      return false;
    }
  }
  uint8_t channel =
      hub_ ? registry_.identity().channel
           : (registry_.entries().empty() ? first_
                                          : registry_.entries()[0].channel);
  return legal(channel) && link_.tune(channel);
}

void Station::restoreChannel() {
  if (hub_ || registry_.entries().empty()) return;
  link_.tune(registry_.entries()[0].channel);
}

void Station::cancel() {
  window_ = 0;
  selected_ = false;
  local_.reset();
  for (const auto& c : candidates_) events_.selectionCleared(c->mac);
  candidates_.clear();
  pin_ = {};
  restoreChannel();
}

bool Station::openHub(uint64_t now) {
  if (!hub_ || !registry_.ready() || minimum_pin_ < 4 || minimum_pin_ > 10) {
    return false;
  }
  cancel();
  window_ = now + 120000;
  return true;
}

bool Station::openDevice(uint64_t now, const Descriptor& role,
                         const char* digits, size_t length,
                         uint8_t capabilities) {
  if (hub_ || !registry_.ready()) return false;
  cancel();
  Commission d{Step::Discover, own_, {}};
  size_t len;
  if (roo_pb::Serialize(role, d.fields.data() + 2, 64, len) !=
          roo_pb::Status::kOk ||
      len == 0 || !detail::Random(d.transaction.data(), 16)) {
    return false;
  }
  d.fields[0] = length;
  d.fields[1] = capabilities;
  d.size = len + 2;
  Profile validated;
  if (!DescriptorOf(d, validated) || !Encode(d, discover_) ||
      !ParseCode(digits, length, pin_)) {
    return false;
  }
  discovery_ = {};
  window_ = now + 120000;
  scanned_ = 0;
  scan_due_ = now;
  scan(now);
  return window_ != 0;
}

void Station::scan(uint64_t now) {
  if (scanned_ == count_) {
    Address hub;
    Bytes<8> network;
    uint8_t ch;
    if (discovery_.selected(hub, network, ch)) {
      Commission d;
      Decode(discover_, d);
      local_ = std::make_unique<Attempt>(*this, d, hub, ch, true);
      if (!link_.tune(ch) ||
          !local_->session.select(now, window_, own_, hub, network, ch,
                                  discover_, pin_)) {
        cancel();
        return;
      }
      pin_ = {};
      selected_ = true;
      tuned_ = ch;
      return;
    }
    scanned_ = 0;
  }
  tuned_ = first_ + scanned_++;
  if (!link_.tune(tuned_)) {
    cancel();
    return;
  }
  link_.send(kBroadcast, discover_);
  scan_due_ = now + 100;
}

bool Station::approve(uint64_t now, const Address& mac,
                      const Selection& displayed, const char* digits,
                      size_t length, bool replace) {
  if (!hub_ || now >= window_ || !registry_.ready() ||
      (registry_.device(mac) != nullptr && !replace)) {
    return false;
  }
  size_t active = 0;
  Candidate* chosen = nullptr;
  for (auto& c : candidates_) {
    if (c->attempt != nullptr) ++active;
    if (c->mac == mac) chosen = c.get();
  }
  Pin pin;
  if (chosen == nullptr || chosen->consumed || active >= 4 ||
      !ParseCode(digits, length, pin)) {
    return false;
  }
  Commission d;
  if (!Decode(chosen->request, d) || d.fields[0] != length ||
      length < minimum_pin_) {
    return false;
  }
  auto current = SelectionOf(d);
  if (displayed.pin_profile != current.pin_profile ||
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
  auto attempt = std::make_unique<Attempt>(*this, d, own_, id.channel, replace);
  ok = ok && attempt->session.approve(now, window_, own_, id.channel,
                                      chosen->request, pin, c);

  crypto::Wipe(&c, sizeof(c));
  if (!ok) return false;
  chosen->attempt = std::move(attempt);
  return true;
}

void Station::commission(uint64_t now, uint64_t utc, const Address& from,
                         const Address& dest, uint8_t channel, const Packet& p,
                         const Commission& m) {
  Packet out;
  if (hub_ && dest == own_ && channel == registry_.identity().channel &&
      m.step == Step::DeviceProof && m.device == from) {
    Peer* prior = lookup(from);
    const Entry* e = registry_.device(from);
    Bytes<32> digest;
    if (prior != nullptr && now < prior->cache_until && e != nullptr &&
        crypto::Hash(p.bytes.data(), p.size, digest) &&
        digest == e->proof_hash) {
      out.size = e->final.size();
      std::copy(e->final.begin(), e->final.end(), out.bytes.begin());
      link_.send(from, out);
      return;
    }
    if (registry_.recover(from, p, utc, out)) {
      link_.send(from, out);
      return;
    }
  }
  if (now >= window_) return;
  if (!hub_) {
    if (m.step == Step::Ready && dest == own_ && legal(channel)) {
      Commission d;
      Decode(discover_, d);
      discovery_.observe(m, from, channel, own_, d.transaction);
      if (discovery_.ambiguous()) cancel();
      return;
    }
    if (selected_ && dest == own_ && channel == tuned_ && local_ != nullptr) {
      if (local_->session.receive(now, from, p, *local_, out)) {
        link_.send(from, out);
      }
      if (local_->installed) {
        cancel();
        events_.enrolled(own_);
      } else if (!local_->session.active()) {
        cancel();
      }
    }
    return;
  }
  if (m.device != from || channel != registry_.identity().channel) return;
  if (m.step == Step::Discover && m.fields[0] < minimum_pin_) {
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
  if (cand != nullptr && m.step == Step::Discover && cand->attempt == nullptr) {
    // Approval freezes the exact transcript until that attempt terminates.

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
      events_.candidate(from, role, SelectionOf(m),
                        registry_.device(from) != nullptr);
    }
    return;
  }
  if (cand == nullptr) {
    Profile role;
    if (candidates_.size() >= 16 || !DescriptorOf(m, role)) return;
    auto c = std::make_unique<Candidate>();
    c->mac = from;
    c->request = p;
    candidates_.push_back(std::move(c));
    events_.candidate(from, role, SelectionOf(m),
                      registry_.device(from) != nullptr);
    return;
  }
  if (cand->attempt == nullptr) return;
  auto& a = *cand->attempt;
  a.installed_utc = utc;
  a.expiry = utc == 0 ? 0 : utc + (window_ - now);
  if (a.session.receive(now, from, p, a, out)) link_.send(from, out);
  if (a.installed) {
    lookup(from)->cache_until = window_;
    events_.enrolled(from);
    cand->attempt.reset();
  } else if (!a.session.active()) {
    cand->attempt.reset();
  }
}

bool Station::sendEndpoint(Peer& p, const Packet& packet) {
  if (link_.send(kBroadcast, packet)) return true;
  p.endpoint.sendFailed(packet);
  return false;
}

void Station::receive(uint64_t now, uint64_t utc, const Address& from,
                      const Address& dest, uint8_t channel, const Packet& p) {
  if (!registry_.ready() || !legal(channel)) return;
  Commission m;
  if (Decode(p, m)) {
    commission(now, utc, from, dest, channel, p, m);
    return;
  }
  if (dest != kBroadcast || p.size < 40 || p.size > 248) return;
  if (!hub_ && (registry_.entries().empty() ||
                channel != registry_.entries()[0].channel)) {
    return;
  }
  if (hub_ && channel != registry_.identity().channel) return;
  if (repeater_ != nullptr) repeater_->receive(now, p);
  Bytes<8> id;
  std::copy_n(p.bytes.begin() + 4, 8, id.begin());
  const Entry* e = registry_.find(id);
  Packet out;
  if (e == nullptr) {
    if (hub_ && absence_.answer(now, registry_.identity().network,
                                registry_.identity().seed, p, out)) {
      link_.send(kBroadcast, out);
    }
    return;
  }
  auto* peer = lookup(e->device);
  if (peer == nullptr) return;
  if (peer->endpoint.receive(now, p, out, utc)) sendEndpoint(*peer, out);
  if (peer->endpoint.status() == Status::PairingLost) repeater_.reset();
}

uint64_t Station::nextPoll() const {
  if (!registry_.ready()) return UINT64_MAX;
  uint64_t due = UINT64_MAX;
  if (window_ != 0) {
    due = window_;
    if (!hub_ && !selected_) due = std::min(due, scan_due_);
    if (local_ != nullptr) due = std::min(due, local_->session.nextPoll());
    for (const auto& c : candidates_) {
      if (c->attempt != nullptr) {
        due = std::min(due, c->attempt->session.nextPoll());
      }
    }
  }
  for (const auto& p : peers_) due = std::min(due, p->endpoint.nextPoll());
  if (repeater_ != nullptr) due = std::min(due, repeater_->nextPoll());
  return due;
}

void Station::poll(uint64_t now) {
  if (!registry_.ready()) return;
  Packet out;
  if (window_ != 0 && now >= window_) cancel();
  if (window_ != 0) {
    if (!hub_ && !selected_ && now >= scan_due_) scan(now);
    if (local_ != nullptr && local_->session.poll(now, out)) {
      link_.send(local_->entry.hub, out);
    }
    if (local_ != nullptr && !local_->session.active()) cancel();
    for (auto& c : candidates_) {
      if (c->attempt != nullptr) {
        if (c->attempt->session.poll(now, out)) link_.send(c->mac, out);
        if (!c->attempt->session.active()) c->attempt.reset();
      }
    }
  }
  for (auto& p : peers_) {
    if (p->endpoint.poll(now, out)) sendEndpoint(*p, out);
  }
  while (repeater_ != nullptr && repeater_->poll(now, out)) {
    link_.send(kBroadcast, out);
  }
}

bool Station::publishState(uint64_t now, const State& msg, Check check,
                           uint16_t budget_ms) {
  auto* p = lookup(own_);
  Packet out;
  return registry_.ready() && p != nullptr &&
         p->endpoint.publishState(now, msg, check, out, budget_ms) &&
         sendEndpoint(*p, out);
}

bool Station::setLocalOutputs(uint64_t now, uint32_t outputs, Check mode) {
  auto* p = lookup(own_);
  Packet out;
  return registry_.ready() && p != nullptr &&
         p->endpoint.setLocalOutputs(now, outputs, mode, out) &&
         sendEndpoint(*p, out);
}

bool Station::probe(uint64_t now, uint16_t budget_ms) {
  auto* p = lookup(own_);
  Packet out;
  return registry_.ready() && p != nullptr &&
         p->endpoint.probe(now, out, budget_ms) && sendEndpoint(*p, out);
}

uint32_t Station::command(uint64_t now, const Address& device,
                          const Command& msg, uint16_t budget_ms) {
  auto* p = lookup(device);
  Packet out;
  if (!registry_.ready() || p == nullptr) return 0;
  uint32_t id = p->endpoint.command(now, msg, out, budget_ms);
  return id != 0 && sendEndpoint(*p, out) ? id : 0;
}

void Station::resumeChecks(uint64_t now, uint64_t asleep_ms,
                           SleepSchedule& retained) {
  Peer* p = lookup(own_);
  if (!hub_ && p != nullptr) p->endpoint.resumeChecks(now, asleep_ms, retained);
}

bool Station::remove(const Address& mac) {
  cancel();
  if (!registry_.remove(mac)) return false;
  return begin();
}

bool Station::reset() {
  cancel();
  if (!registry_.reset()) return false;
  return begin();
}
}  // namespace radio
}  // namespace roo_comms
