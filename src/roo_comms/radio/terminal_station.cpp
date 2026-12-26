#include "terminal_station.h"

#include <algorithm>

#include "roo_comms/internal/protocol_time.h"

namespace roo_comms {
namespace radio {

struct TerminalStation::Join : Attempt {
  Join(TerminalStation& station, const Commission& discovery,
       const Address& hub, uint8_t channel)
      : station(station) {
    Describe(entry, discovery, hub, channel);
  }

  TerminalStation& station;
  Pairing entry{};

  bool commit(const Credentials& c, const Packet&, const Packet&) override {
    entry.credentials = c;
    if (!station.store_.install(entry)) return false;
    installed = station.attach();
    return installed;
  }
};

TerminalStation::TerminalStation(PairingStore& store, Link& link,
                                 DeviceEvents& events, TerminalOptions options)
    : Station(link), store_(store), events_(events), options_(options) {}

TerminalStation::~TerminalStation() = default;

void TerminalStation::notifyChanges() {
  if (pairing_active_ != pairing()) {
    pairing_active_ = pairing();
    events_.pairingChanged(pairing_active_);
  }
  const RadioStatus status = !store_.ready()        ? RadioStatus::LocalError
                             : endpoint_ == nullptr ? RadioStatus::Idle
                                                    : endpoint_->status();
  if (last_status_ != status) {
    last_status_ = status;
    events_.statusChanged(status);
  }
}

bool TerminalStation::save(const Journal& journal) {
  return store_.save(pairing_id_, journal);
}

bool TerminalStation::storageReady() const {
  return store_.ready() &&
         (endpoint_ == nullptr ||
          (store_.current() != nullptr &&
           store_.current()->credentials.member.id == pairing_id_));
}

bool TerminalStation::attach() {
  const Pairing& entry = *store_.current();
  Profile role;
  if (entry.device != own_ || !legal(entry.channel) || !entry.profile(role)) {
    return false;
  }
  pairing_id_ = entry.credentials.member.id;
  return bind(entry, role, store_.journal());
}

void TerminalStation::unbind() {
  endpoint_.reset();
  pairing_id_ = {};
}

bool TerminalStation::bind(const Pairing& entry, const Profile& role,
                           const Journal& journal) {
  endpoint_ = std::make_unique<Endpoint>(
      false, entry.credentials, role, journal,
      static_cast<JournalStore&>(*this), static_cast<Delivery&>(*this),
      options_.check_interval);
  if (endpoint_->restoreOutputs()) return true;
  endpoint_.reset();
  return false;
}

uint8_t TerminalStation::channel() const {
  const Pairing* entry = store_.current();
  return entry == nullptr ? 0 : entry->channel;
}

bool TerminalStation::begin() {
  unbind();
  if (!detail::ValidCheckInterval(options_.check_interval) || !initialize()) {
    return false;
  }
  if (store_.current() == nullptr) return activate(link_.first());
  if (!attach()) return false;
  // Defer until the enrolled channel is active and the caller has had a
  // chance to resume checks. A fresh enrollment has no startup report.
  if (endpoint_ != nullptr) {
    endpoint_->startup_report_ =
        endpoint_->applied_ && endpoint_->profile_.supported();
  }
  return activate(channel());
}

bool TerminalStation::begin(const Descriptor& hardware, uint8_t flags) {
  const Pairing* stored = store_.current();
  if (stored == nullptr || stored->matches(hardware, flags)) return begin();
  unbind();
  return detail::ValidCheckInterval(options_.check_interval) && initialize() &&
         activate(link_.first());
}

bool TerminalStation::forget() {
  if (!active()) return false;
  const bool paired = store_.current() != nullptr;
  const bool committed = store_.forget();
  unbind();
  cancel();
  if (paired && committed) events_.unpaired();
  return committed;
}

void TerminalStation::cancel() {
  window_ = roo_time::Uptime::Start();
  local_.reset();
  pin_ = {};
  if (active() && channel() != 0) link_.tune(channel());
  update();
}

bool TerminalStation::openPairing(const Descriptor& role, const char* digits,
                                  size_t length, uint8_t capabilities) {
  const roo_time::Uptime now = link_.now();
  if (!active()) return false;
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
  window_ = now + roo_time::Minutes(2);
  scanned_ = 0;
  scan_due_ = now;
  scan(now);
  update();
  return pairing();
}

void TerminalStation::scan(roo_time::Uptime now) {
  if (scanned_ == link_.count()) {
    Address hub;
    Bytes<8> network;
    uint8_t ch;
    if (discovery_.selected(hub, network, ch)) {
      Commission d;
      Decode(discover_, d);
      local_ = std::make_unique<Join>(*this, d, hub, ch);
      if (!link_.tune(ch) ||
          !local_->session.select(now, window_, own_, hub, network, ch,
                                  discover_, pin_)) {
        cancel();
        return;
      }
      pin_ = {};

      tuned_ = ch;
      return;
    }
    scanned_ = 0;
  }
  tuned_ = link_.first() + scanned_++;
  if (!link_.tune(tuned_)) {
    cancel();
    return;
  }
  link_.send(kBroadcast, discover_);
  scan_due_ = now + roo_time::Millis(100);
}

void TerminalStation::commission(roo_time::Uptime now, roo_time::WallTime,
                                 const Address& from, const Address& dest,
                                 uint8_t channel, const Packet& p,
                                 const Commission& m) {
  Packet out;
  if (now >= window_) return;
  if (m.step == Step::Ready && dest == own_ && legal(channel)) {
    Commission d;
    Decode(discover_, d);
    discovery_.observe(m, from, channel, own_, d.transaction);
    if (discovery_.ambiguous()) cancel();
    return;
  }
  if (dest == own_ && channel == tuned_ && local_ != nullptr) {
    if (local_->session.receiveFor<false>(now, from, p, *local_, out)) {
      link_.send(from, out);
    }
    if (local_->installed) {
      cancel();
      events_.enrolled(own_);
    } else if (!local_->session.active()) {
      cancel();
    }
  }
}

void TerminalStation::data(roo_time::Uptime now, roo_time::WallTime utc,
                           const Packet& packet) {
  Packet reply;
  if (endpoint_ != nullptr &&
      endpoint_->receiveFor<false>(now, packet, reply, utc)) {
    sendEndpoint(*endpoint_, reply);
  }
}

roo_time::Uptime TerminalStation::deadline() const {
  if (!active()) return roo_time::Uptime::Max();
  roo_time::Uptime due =
      endpoint_ == nullptr ? roo_time::Uptime::Max() : endpoint_->nextPoll();
  if (pairing()) {
    return std::min(
        {due, window_,
         local_ == nullptr ? scan_due_ : local_->session.nextPoll()});
  }
  if (endpoint_ == nullptr) return due;
  if (endpoint_->startup_report_) return roo_time::Uptime::Start();
  if (options_.periodic_probes) {
    due = std::min(due, endpoint_->scheduledCheck());
  }
  return due;
}

void TerminalStation::onTimer(roo_time::Uptime now) {
  if (!active()) return;
  Packet out;
  if (pairing() && now >= window_) cancel();
  if (pairing()) {
    if (local_ == nullptr && now >= scan_due_) scan(now);
    if (local_ != nullptr && local_->session.poll(now, out)) {
      link_.send(local_->entry.hub, out);
    }
    if (local_ != nullptr && !local_->session.active()) cancel();
  }
  if (endpoint_ == nullptr) return;
  if (endpoint_->pollFor<false>(now, out)) {
    sendEndpoint(*endpoint_, out);
    return;
  }
  if (pairing()) return;
  if (endpoint_->startup_report_) {
    // Let this one snapshot carry the first due membership check.
    endpoint_->startup_report_ = false;
    if (endpoint_->publishState(now, {}, Check::IfDue, out)) {
      sendEndpoint(*endpoint_, out);
    }
  } else if (options_.periodic_probes && endpoint_->checkDue(now) &&
             endpoint_->probe(now, out)) {
    sendEndpoint(*endpoint_, out);
  }
}

bool TerminalStation::publishState(const State& msg, Check check,
                                   roo_time::Duration budget) {
  const roo_time::Uptime now = link_.now();
  Packet out;
  const bool sent = active() && endpoint_ != nullptr &&
                    endpoint_->publishState(now, msg, check, out, budget) &&
                    sendEndpoint(*endpoint_, out);
  update();
  return sent;
}

bool TerminalStation::setLocalOutputs(uint32_t outputs, Check mode) {
  const roo_time::Uptime now = link_.now();
  Packet out;
  const bool sent = active() && endpoint_ != nullptr &&
                    endpoint_->setLocalOutputs(now, outputs, mode, out) &&
                    sendEndpoint(*endpoint_, out);
  update();
  return sent;
}

bool TerminalStation::probe(roo_time::Duration budget) {
  const roo_time::Uptime now = link_.now();
  Packet out;
  const bool sent = active() && endpoint_ != nullptr &&
                    endpoint_->probe(now, out, budget) &&
                    sendEndpoint(*endpoint_, out);
  update();
  return sent;
}

void TerminalStation::resumeChecks(roo_time::Duration asleep,
                                   SleepSchedule& retained) {
  const roo_time::Uptime now = link_.now();
  if (active() && endpoint_ != nullptr) {
    endpoint_->resumeChecks(now, asleep, retained);
  }
  update();
}

}  // namespace radio
}  // namespace roo_comms
