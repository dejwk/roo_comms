#include <gtest/gtest.h>

#include <algorithm>
#include <deque>

#include "radio_test_blobs.h"
#include "roo_comms/internal/repeater_indicator.h"
#include "roo_comms/radio/hub_station.h"
#include "roo_comms/radio/repeater_station.h"
#include "test/radio_test_signaler.h"
#include "test/radio_test_time.h"

namespace roo_comms {
namespace radio {

namespace {

struct Air {
  Address source;
  Address dest;
  uint8_t channel;
  Packet packet;
};

struct TestLink : Link {
  using Link::received;
  roo_time::Uptime time;
  roo_time::Uptime now() const override { return time; }
  uint8_t first() const override { return 1; }
  uint8_t count() const override { return 3; }
  roo_time::Uptime due = roo_time::Uptime::Max();
  void setTimer(roo_time::Uptime deadline) override { due = deadline; }

  void advance(roo_time::Uptime now) {
    time = now;
    if (due > now) return;
    due = roo_time::Uptime::Max();
    timerExpired(now);
  }

  Address mac;
  std::deque<Air>& air;
  uint8_t channel = 0;
  TestLink(uint8_t id, std::deque<Air>& bus) : mac{id}, air(bus) {}
  Address address() const override { return mac; }
  bool tune(uint8_t ch) override {
    channel = ch;
    return true;
  }
  bool send(const Address& target, const Packet& p) override {
    air.push_back({mac, target, channel, p});
    return true;
  }
};

struct Events : HubEvents, DeviceEvents {
  RadioStatus status = RadioStatus::Idle;
  void statusChanged(RadioStatus current) override { status = current; }
  bool pairing = false;
  void pairingChanged(bool active) override { pairing = active; }
  int cleared = 0;
  void selectionCleared(const Address&) override { ++cleared; }
  int candidates = 0;
  int samples = 0;
  int pairs = 0;
  int catalogs = 0;
  void devicesChanged() override { ++catalogs; }
  Address pending{};
  PairingSelection selection;
  void candidate(const PairingSelection& displayed, const Profile&) override {
    selection = displayed;
    ++candidates;
    pending = displayed.device;
  }
  void enrolled(const Address&) override { ++pairs; }
  void state(const Address&, uint32_t, const Snapshot&) override { ++samples; }
};

// Verifies an ordinary terminal never forwards other members' traffic, even
// if the previous firmware on this board was a repeater.
TEST(Station, ForwardingRequiresRepeaterStation) {
  testing::MemoryBlobs db;
  PairingStore store(db);
  ASSERT_EQ(store.load(StorageSource::CurrentInstallation), Read::Ok);
  std::deque<Air> bus;
  TestLink link(2, bus);
  Events events;
  Pairing entry;
  entry.device = link.mac;
  entry.channel = 1;
  Descriptor role;
  role.mutable_repeater();
  size_t size;
  ASSERT_EQ(roo_pb::Serialize(role, entry.descriptor.data(), 64, size),
            roo_pb::Status::kOk);
  entry.descriptor_size = size;
  ASSERT_TRUE(store.install(entry));
  TerminalStation device(store, link, events);
  ASSERT_TRUE(device.begin());
  Member other{};
  other.id[0] = 5;
  Packet packet;
  Header header{Kind::MembershipProbe, 0, 0, false, other.id, 7};
  ASSERT_TRUE(Seal(entry.credentials.network, other, header, nullptr, 0,
                   nullptr, packet));
  link.received(At(0), roo_time::WallTime::Unset(), Address{4},
                Address{255, 255, 255, 255, 255, 255}, 1, packet);
  EXPECT_EQ(link.due, roo_time::Uptime::Max());
  link.advance(At(20));
  EXPECT_TRUE(bus.empty());
}

// Verifies an idle powered device probes on its alarm and pauses routine
// checks during local pairing. The interval starts at the initial send.
TEST(Station, PeriodicProbes) {
  testing::MemoryBlobs db;
  PairingStore store(db);
  ASSERT_EQ(store.load(StorageSource::CurrentInstallation), Read::Ok);
  std::deque<Air> bus;
  TestLink link(2, bus);
  Events events;
  Pairing entry;
  entry.device = link.mac;
  entry.channel = 1;
  Descriptor role;
  role.mutable_repeater();
  size_t size;
  ASSERT_EQ(roo_pb::Serialize(role, entry.descriptor.data(), 64, size),
            roo_pb::Status::kOk);
  entry.descriptor_size = size;
  ASSERT_TRUE(store.install(entry));
  RepeaterStation device(store, link, events,
                         TerminalOptions{roo_time::Millis(5000), true});
  ASSERT_TRUE(device.begin());
  EXPECT_EQ(link.due, At(0));
  link.advance(At(1));
  EXPECT_EQ(events.status, RadioStatus::Pending);
  ASSERT_EQ(bus.size(), 1u);
  link.advance(At(551));
  EXPECT_EQ(events.status, RadioStatus::Unconfirmed);
  EXPECT_EQ(link.due, At(5001));
  link.time = At(5000);
  ASSERT_TRUE(device.openPairing(role, "123456", 6));
  EXPECT_EQ(link.due, At(5100));
  link.advance(At(5001));
  device.cancel();
  EXPECT_EQ(link.due, At(5001));
  link.advance(At(5001));
  EXPECT_EQ(events.status, RadioStatus::Pending);
  EXPECT_GT(link.due, At(5001));
}

// Verifies local removal stops discovery, probes and forwarding. Only a
// durable removal can emit an unpaired event.
TEST(Station, ForgetCancelsAllLocalWork) {
  for (bool fail : {false, true}) {
    SCOPED_TRACE(fail);
    testing::MemoryBlobs db;
    PairingStore store(db);
    ASSERT_EQ(store.load(StorageSource::CurrentInstallation), Read::Ok);
    std::deque<Air> bus;
    TestLink link(2, bus);
    struct Listener : Events {
      int removals = 0;
      void unpaired() override { ++removals; }
    } events;
    Pairing entry;
    entry.device = link.mac;
    entry.channel = 1;
    Descriptor role;
    role.mutable_repeater();
    size_t size;
    ASSERT_EQ(roo_pb::Serialize(role, entry.descriptor.data(), 64, size),
              roo_pb::Status::kOk);
    entry.descriptor_size = size;
    ASSERT_TRUE(store.install(entry));
    RepeaterStation device(store, link, events,
                           TerminalOptions{roo_time::Millis(5000), true});
    EXPECT_FALSE(device.forget());
    ASSERT_TRUE(device.begin());
    link.advance(At(1));
    ASSERT_EQ(events.status, RadioStatus::Pending);
    ASSERT_TRUE(device.openPairing(role, "123456", 6));
    ASSERT_TRUE(events.pairing);
    Member other{};
    other.id[0] = 5;
    Header header{Kind::MembershipProbe, 0, 0, false, other.id, 7};
    Packet packet;
    ASSERT_TRUE(Seal(entry.credentials.network, other, header, nullptr, 0,
                     nullptr, packet));
    const Address broadcast{255, 255, 255, 255, 255, 255};
    link.received(At(1), roo_time::WallTime::Unset(), Address{4}, broadcast, 1,
                  packet);
    ASSERT_LT(link.due, At(20));
    bus.clear();

    if (fail) db.fail = "members1";
    EXPECT_EQ(device.forget(), !fail);
    EXPECT_EQ(events.removals, fail ? 0 : 1);
    EXPECT_FALSE(device.pairing());
    EXPECT_FALSE(events.pairing);
    EXPECT_EQ(events.status,
              fail ? RadioStatus::LocalError : RadioStatus::Idle);
    EXPECT_EQ(device.endpoint(), nullptr);
    EXPECT_EQ(link.due, roo_time::Uptime::Max());
    EXPECT_FALSE(device.probe());
    link.received(At(2), roo_time::WallTime::Unset(), Address{4}, broadcast, 1,
                  packet);
    link.advance(At(20));
    link.advance(At(10000));
    EXPECT_TRUE(bus.empty());

    db.fail.clear();
    ASSERT_EQ(store.load(StorageSource::CurrentInstallation), Read::Ok);
    ASSERT_TRUE(device.begin());
    EXPECT_EQ(device.endpoint() != nullptr, fail);
    ASSERT_TRUE(device.forget());
    EXPECT_EQ(events.removals, 1);
    EXPECT_TRUE(device.openPairing(role, "123456", 6));
  }
}

// Verifies idle stations need no timer and discovery wakes only for channel
// changes or expiration.
TEST(Station, DiscoveryDeadlines) {
  testing::MemoryBlobs db;
  PairingStore store(db);
  ASSERT_EQ(store.load(StorageSource::CurrentInstallation), Read::Ok);
  std::deque<Air> bus;
  TestLink link(2, bus);
  Events events;
  TerminalStation device(store, link, events);
  ASSERT_TRUE(device.begin());
  EXPECT_EQ(link.due, roo_time::Uptime::Max());
  Descriptor role;
  role.mutable_sensor()->set_temperature_probe_count(1);
  link.time = At(1);
  ASSERT_TRUE(device.openPairing(role, "0000000042", 10));
  EXPECT_TRUE(events.pairing);
  EXPECT_EQ(link.due, At(101));
  link.advance(link.due);
  EXPECT_EQ(link.channel, 2);
  EXPECT_EQ(link.due, At(201));
  link.advance(At(120000));
  EXPECT_EQ(link.due, At(120001));
  link.advance(link.due);
  EXPECT_FALSE(device.pairing());
  EXPECT_FALSE(events.pairing);
  EXPECT_EQ(link.due, roo_time::Uptime::Max());
}

// Verifies a failed second owner cannot transmit or retune an active link,
// and restarting the owner discards its pending discovery and alarm.
TEST(Station, ExclusiveLink) {
  testing::MemoryBlobs db;
  PairingStore store(db);
  ASSERT_EQ(store.load(StorageSource::CurrentInstallation), Read::Ok);
  std::deque<Air> bus;
  TestLink link(2, bus);
  Events events;
  Descriptor role;
  role.mutable_sensor()->set_temperature_probe_count(1);
  TerminalStation first(store, link, events);
  ASSERT_TRUE(first.begin());
  ASSERT_TRUE(first.openPairing(role, "123456", 6));
  link.advance(link.due);
  ASSERT_EQ(link.channel, 2);
  const roo_time::Uptime due = link.due;
  bus.clear();
  {
    TerminalStation other(store, link, events);
    EXPECT_FALSE(other.begin());
    EXPECT_FALSE(other.openPairing(role, "123456", 6));
    other.cancel();
  }
  EXPECT_TRUE(bus.empty());
  EXPECT_EQ(link.channel, 2);
  EXPECT_EQ(link.due, due);
  ASSERT_TRUE(first.begin());
  EXPECT_FALSE(first.pairing());
  EXPECT_FALSE(events.pairing);
  EXPECT_EQ(link.due, roo_time::Uptime::Max());
}

// Verifies nonce-only restarts preserve input, changes invalidate stale
// approval, and a competing advertisement cannot restart an approved PAKE.
TEST(Station, ExactApproval) {
  testing::MemoryBlobs hb;
  Registry registry(hb);
  ASSERT_TRUE(registry.createHub(3));
  std::deque<Air> bus;
  TestLink link(1, bus);
  Events events;
  HubStation hub(registry, link, events);
  ASSERT_TRUE(hub.begin());
  ASSERT_TRUE(hub.openPairing());
  Address sender{2};
  Commission d{Step::Discover, sender, {}};
  d.size = 4;
  d.fields[0] = 6;
  d.fields[2] = 42;
  auto offer = [&]() {
    Packet p;
    ++d.transaction[0];
    ASSERT_TRUE(Encode(d, p));
    link.received(At(10), roo_time::WallTime::Unset(), sender, link.mac, 3, p);
  };
  offer();
  PairingSelection old = events.selection;
  EXPECT_EQ(old.device, sender);
  EXPECT_FALSE(old.replacement);
  PairingSelection stale = old;
  stale.replacement = true;
  EXPECT_FALSE(hub.approve(stale, "000001", 6, true));
  offer();
  EXPECT_EQ(events.candidates, 1);
  EXPECT_EQ(events.cleared, 0);
  d.fields[1] = kPower;
  offer();
  EXPECT_EQ(events.candidates, 2);
  link.time = At(12);
  EXPECT_FALSE(hub.approve(old, "000001", 6));
  d.fields[0] = 4;
  offer();
  link.time = At(12);
  EXPECT_FALSE(hub.approve(events.selection, "000001", 6));
  d.fields[0] = 6;
  offer();
  link.time = At(12);
  ASSERT_TRUE(hub.approve(events.selection, "000001", 6));
  link.advance(At(12));
  ASSERT_FALSE(bus.empty());
  Packet invite = bus.back().packet;
  Packet repeat;
  ASSERT_TRUE(Encode(d, repeat));
  bus.clear();
  link.received(At(13), roo_time::WallTime::Unset(), sender, link.mac, 3,
                repeat);
  ASSERT_EQ(bus.size(), 1u);
  EXPECT_EQ(invite.bytes, bus.back().packet.bytes);
  d.fields[1] = 0;
  offer();
  EXPECT_EQ(events.candidates, 3);
  link.time = At(13);
  EXPECT_FALSE(hub.approve(events.selection, "000001", 6));
  ASSERT_TRUE(hub.begin());
  EXPECT_FALSE(hub.pairing());
  ASSERT_TRUE(hub.openPairing());
  EXPECT_FALSE(hub.approve(events.selection, "000001", 6));
}

// Verifies the firmware entry points from a full channel sweep through
// enrollment, loss recovery, fresh reports, authoritative reset and persistence
// of pairing loss. Both clocks start unsynchronized.
TEST(Station, CommissionAndRecover) {
  testing::MemoryBlobs hb;
  testing::MemoryBlobs db;
  Registry hr(hb);
  PairingStore dr(db);
  ASSERT_TRUE(hr.createHub(3));
  ASSERT_EQ(dr.load(StorageSource::CurrentInstallation), Read::Ok);
  std::deque<Air> bus;
  TestLink hl(1, bus);
  TestLink dl(2, bus);
  Events he;
  Events de;
  HubStation hub(hr, hl, he);
  TerminalStation dev(dr, dl, de, TerminalOptions{roo_time::Millis(12500)});
  ASSERT_TRUE(hub.begin());
  ASSERT_TRUE(dev.begin());
  Descriptor role;
  role.mutable_sensor()->set_temperature_probe_count(1);
  ASSERT_TRUE(hub.openPairing());
  dl.time = At(1);
  ASSERT_TRUE(dev.openPairing(role, "0000000042", 10));
  bool dropped = false;
  auto drain = [&](int64_t t) {
    while (!bus.empty()) {
      Air a = bus.front();
      bus.pop_front();
      bool from_hub = a.source == hl.mac;
      if (from_hub && a.packet.bytes[3] == 'P' && a.packet.bytes[5] == 6 &&
          !dropped) {
        dropped = true;
        continue;
      }
      if (a.channel == (from_hub ? dl : hl).channel) {
        (from_hub ? dl : hl)
            .received(At(t), roo_time::WallTime::Unset(), a.source, a.dest,
                      a.channel, a.packet);
      }
    }
  };
  for (unsigned t = 1; t <= 37000; t += 100) {
    dl.advance(At(t));
    hl.advance(At(t));
    drain(t);
    if (t == 31001) {
      ASSERT_EQ(he.candidates, 1);
      ASSERT_TRUE(hub.approve(he.selection, "0000000042", 10));
    }
  }
  EXPECT_TRUE(dropped);
  EXPECT_EQ(he.pairs, 1);
  EXPECT_EQ(he.catalogs, 2);
  EXPECT_EQ(de.pairs, 1);
  ASSERT_NE(dev.endpoint(), nullptr);
  State sample;
  sample.mutable_sensor()->add_probe_temperatures_celsius(20);
  dl.time = At(40000);
  ASSERT_TRUE(dev.publishState(sample));
  dl.time = At(40001);
  ASSERT_TRUE(dev.publishState(sample));
  drain(40002);
  EXPECT_EQ(he.samples, 2);
  EXPECT_EQ(dev.endpoint()->status(), RadioStatus::Recognized);
  EXPECT_EQ(de.status, RadioStatus::Recognized);
  EXPECT_EQ(dl.due, roo_time::Uptime::Max());
  EXPECT_FALSE(dev.endpoint()->checkDue(At(52499)));
  EXPECT_TRUE(dev.endpoint()->checkDue(At(52500)));
  ASSERT_TRUE(hub.reset());
  dl.time = At(52500);
  ASSERT_TRUE(dev.probe());
  drain(52501);
  EXPECT_EQ(dev.endpoint()->status(), RadioStatus::PairingLost);
  TestLink rebooted(2, bus);
  TerminalStation boot(dr, rebooted, de);
  ASSERT_TRUE(boot.begin());
  EXPECT_EQ(boot.endpoint()->status(), RadioStatus::PairingLost);
}

// Verifies recovery with one approval when any single commissioning packet
// is lost, including discovery and its ready response.
TEST(Station, PacketLossAtEachCommissioningFlight) {
  for (unsigned loss = 0; loss < 8; ++loss) {
    SCOPED_TRACE(loss);
    testing::MemoryBlobs hb;
    testing::MemoryBlobs db;
    Registry hr(hb);
    PairingStore dr(db);
    ASSERT_TRUE(hr.createHub(3));
    ASSERT_EQ(dr.load(StorageSource::CurrentInstallation), Read::Ok);
    std::deque<Air> bus;
    TestLink hl(1, bus);
    TestLink dl(2, bus);
    Events he;
    Events de;
    HubStation hub(hr, hl, he);
    TerminalStation dev(dr, dl, de);
    ASSERT_TRUE(hub.begin());
    ASSERT_TRUE(dev.begin());
    Descriptor role;
    role.mutable_sensor()->set_temperature_probe_count(1);
    ASSERT_TRUE(hub.openPairing());
    dl.time = At(1);
    ASSERT_TRUE(dev.openPairing(role, "0000000042", 10));
    bool lost = false;
    bool approved = false;
    // Advance only to requested deadlines, including immediate work after
    // approval. Bound the number of wakes to catch an overdue timer spinning.
    roo_time::Uptime time = At(1);
    for (int wakes = 0; time < At(25001) && de.pairs == 0; ++wakes) {
      ASSERT_LT(wakes, 100);
      hl.advance(time);
      dl.advance(time);
      while (!bus.empty()) {
        auto a = bus.front();
        bus.pop_front();
        bool from_hub = a.source == hl.mac;
        if (a.channel != (from_hub ? dl : hl).channel) continue;
        Commission m;
        ASSERT_TRUE(Decode(a.packet, m));
        const bool broadcast = a.dest == Address{255, 255, 255, 255, 255, 255};
        // 0 is broadcast Discover, 1 is Ready, 2 is unicast Discover.
        unsigned flight = m.step == Step::Discover ? (broadcast ? 0 : 2)
                          : m.step == Step::Ready  ? 1
                                                   : unsigned(m.step) + 1;
        if (!lost && flight == loss) {
          lost = true;
          continue;
        }
        (from_hub ? dl : hl)
            .received(time, roo_time::WallTime::Unset(), a.source, a.dest,
                      a.channel, a.packet);
      }
      if (he.candidates && !approved) {
        ASSERT_TRUE(hub.approve(he.selection, "0000000042", 10));
        approved = true;
      }
      time = std::max(time, std::min(hl.due, dl.due));
    }
    EXPECT_TRUE(lost);
    EXPECT_EQ(he.candidates, 1);
    EXPECT_EQ(he.pairs, 1);
    EXPECT_EQ(de.pairs, 1);
  }
}

// Verifies only a trusted clock can recover a lost enrollment response
// after the hub commits a replacement and restarts.
TEST(Station, LostEnrollmentAcrossHubRestart) {
  for (bool clock : {false, true}) {
    testing::MemoryBlobs hb;
    testing::MemoryBlobs db;
    Registry hr(hb);
    PairingStore dr(db);
    ASSERT_TRUE(hr.createHub(3));
    ASSERT_EQ(dr.load(StorageSource::CurrentInstallation), Read::Ok);
    std::deque<Air> bus;
    TestLink hl(1, bus);
    TestLink dl(2, bus);
    Events he;
    Events de;
    std::unique_ptr<HubStation> hub;
    auto boot = [&] {
      hub.reset();
      EXPECT_EQ(hr.load(StorageSource::CurrentInstallation), Read::Ok);
      hub = std::make_unique<HubStation>(hr, hl, he);
      EXPECT_TRUE(hub->begin());
    };
    boot();
    TerminalStation device(dr, dl, de);
    ASSERT_TRUE(device.begin());
    Descriptor role;
    role.mutable_sensor()->set_temperature_probe_count(1);
    bool dropped = false;
    for (unsigned round = 0; round < (clock ? 2u : 3u); ++round) {
      unsigned start = round * 40000 + 1;
      hl.time = At(start);
      ASSERT_TRUE(hub->openPairing());
      dl.time = At(start);
      ASSERT_TRUE(device.openPairing(role, "0000000042", 10));
      bool approved = false;
      for (unsigned t = start; t < start + 22000; t += 100) {
        dl.advance(At(t));
        hl.advance(At(t));
        while (!bus.empty()) {
          Air a = bus.front();
          bus.pop_front();
          bool from_hub = a.source == hl.mac;
          if (round == 1 && !dropped && from_hub && a.packet.bytes[3] == 'P' &&
              a.packet.bytes[5] == 6) {
            dropped = true;
            boot();
            continue;
          }
          if (a.channel == (from_hub ? dl : hl).channel) {
            (from_hub ? dl : hl)
                .received(At(t),
                          clock ? roo_time::WallTime::SinceEpoch(
                                      roo_time::Millis(1000000 + t))
                                : roo_time::WallTime::Unset(),
                          a.source, a.dest, a.channel, a.packet);
          }
        }
        if (!approved && he.candidates == int(round + 1)) {
          ASSERT_TRUE(hub->approve(he.selection, "0000000042", 10, round > 0));
          approved = true;
        }
      }
      ASSERT_TRUE(approved);
      ASSERT_NE(dr.current(), nullptr);
      ASSERT_NE(hr.device(dl.mac), nullptr);
      EXPECT_EQ(dr.current()->credentials.member.id ==
                    hr.device(dl.mac)->credentials.member.id,
                clock || round != 1);
    }
    EXPECT_TRUE(dropped);
  }
}

// Verifies reset preserves the only route between the sensor and its hub.
TEST(Station, TerminalResetPreservesItsOnlyRepeater) {
  testing::MemoryBlobs hb;
  testing::MemoryBlobs rb;
  testing::MemoryBlobs sb;
  Registry hr(hb);
  PairingStore rr(rb);
  PairingStore sr(sb);
  ASSERT_TRUE(hr.createHub(3));
  ASSERT_EQ(rr.load(StorageSource::CurrentInstallation), Read::Ok);
  ASSERT_EQ(sr.load(StorageSource::CurrentInstallation), Read::Ok);
  std::deque<Air> bus;
  TestLink hl(1, bus);
  TestLink rl(2, bus);
  TestLink sl(3, bus);
  Events he;
  Events re;
  Events se;
  for (bool repeater : {true, false}) {
    Entry entry{};
    entry.device = repeater ? rl.mac : sl.mac;
    entry.hub = hl.mac;
    entry.channel = 3;
    entry.credentials.network = hr.identity().network;
    entry.credentials.member.id[0] = entry.device[0];
    ASSERT_TRUE(
        crypto::PublicKey(hr.identity().seed, entry.credentials.signing_key));
    Descriptor role;
    if (repeater) {
      role.mutable_repeater();
    } else {
      role.mutable_sensor()->set_temperature_probe_count(1);
    }
    size_t size;
    ASSERT_EQ(roo_pb::Serialize(role, entry.descriptor.data(), 64, size),
              roo_pb::Status::kOk);
    entry.descriptor_size = size;
    ASSERT_TRUE(hr.install(entry, false));
    ASSERT_TRUE((repeater ? rr : sr).install(entry));
  }
  HubStation hub(hr, hl, he);
  RepeaterStation relay(rr, rl, re);
  TerminalStation sensor(sr, sl, se);
  ASSERT_TRUE(hub.begin());
  ASSERT_TRUE(relay.begin());
  ASSERT_TRUE(sensor.begin());
  ASSERT_TRUE(hub.reset());
  bool awake = false;
  auto advance = [&](unsigned start) {
    for (unsigned t = start; t < start + 150; ++t) {
      rl.advance(At(t));
      hl.advance(At(t));
      if (awake) sl.advance(At(t));
      while (!bus.empty()) {
        auto a = bus.front();
        bus.pop_front();
        if (a.source == rl.mac) {
          hl.received(At(t), roo_time::WallTime::Unset(), a.source, a.dest, 3,
                      a.packet);
          if (awake)
            sl.received(At(t), roo_time::WallTime::Unset(), a.source, a.dest, 3,
                        a.packet);
        } else
          rl.received(At(t), roo_time::WallTime::Unset(), a.source, a.dest, 3,
                      a.packet);
      }
    }
  };
  rl.time = At(1);
  ASSERT_TRUE(relay.probe());
  advance(1);
  ASSERT_EQ(relay.endpoint()->status(), RadioStatus::Recognized);
  awake = true;
  sl.time = At(60000);
  ASSERT_TRUE(sensor.probe());
  advance(60000);
  EXPECT_EQ(sensor.endpoint()->status(), RadioStatus::PairingLost);
}

class ActuatorBoot : public ::testing::Test {
 protected:
  struct Hardware : DeviceEvents {
    bool apply(uint32_t value) override {
      ++applications;
      outputs = value;
      return working;
    }

    bool working = true;
    unsigned applications = 0;
    uint32_t outputs = 0;
  };

  void SetUp() override {
    ASSERT_TRUE(registry.createHub(3));
    ASSERT_EQ(store.load(StorageSource::CurrentInstallation), Read::Ok);
    role.mutable_relay()->set_port_count(4);
  }

  // Provision matching peers, with the terminal's saved output target.
  void enroll(uint8_t outputs, bool lost = false) {
    Entry entry{};
    entry.device = radio.mac;
    entry.hub = controller.mac;
    entry.channel = 3;
    entry.capabilities = kActuator;
    entry.credentials.network = registry.identity().network;
    entry.credentials.member.id[0] = 2;
    size_t size;
    ASSERT_EQ(roo_pb::Serialize(role, entry.descriptor.data(), 64, size),
              roo_pb::Status::kOk);
    entry.descriptor_size = size;
    ASSERT_TRUE(registry.install(entry, false));
    ASSERT_TRUE(store.install(entry));
    Journal saved = store.journal();
    saved.outputs = outputs;
    saved.lost = lost;
    ASSERT_TRUE(store.save(entry.credentials.member.id, saved));
    ASSERT_TRUE(hub.begin());
  }

  // Deliver one frame on the receiver's current channel.
  void deliver(TestLink& receiver) {
    ASSERT_EQ(bus.size(), 1u);
    const Air frame = bus.front();
    bus.pop_front();
    ASSERT_EQ(receiver.channel, frame.channel);
    receiver.received(receiver.now(), roo_time::WallTime::Unset(), frame.source,
                      frame.dest, frame.channel, frame.packet);
  }

  testing::MemoryBlobs hub_storage;
  testing::MemoryBlobs device_storage;
  Registry registry{hub_storage};
  PairingStore store{device_storage};
  std::deque<Air> bus;
  TestLink controller{1, bus};
  TestLink radio{2, bus};
  Events events;
  Hardware hardware;
  Descriptor role;
  HubStation hub{registry, controller, events};
  TerminalStation device{store, radio, hardware,
                         TerminalOptions{kDefaultCheckInterval, true}};
};

// Verifies one checked State reaches the hub without a read, even when the
// restored target is zero. A reboot preserves the last acknowledged command.
TEST_F(ActuatorBoot, RestoredRelay) {
  enroll(0);
  ASSERT_TRUE(device.begin(role, kActuator));
  EXPECT_EQ(hardware.applications, 1u);
  EXPECT_TRUE(bus.empty());
  radio.advance(At(10));
  deliver(controller);
  EXPECT_EQ(hub.lastOutputs(radio.mac), 0u);
  deliver(radio);
  ASSERT_EQ(device.endpoint()->status(), RadioStatus::Recognized);
  EXPECT_EQ(radio.due, At(10) + kDefaultCheckInterval);

  Command write;
  write.mutable_relay()->set_mask(15);
  write.mutable_relay()->set_outputs(10);
  const CommandId id = hub.command(radio.mac, write);
  ASSERT_TRUE(id.valid());
  deliver(radio);
  ASSERT_EQ(bus.size(), 1u);
  bus.clear();  // Lose the command reply and power-cycle just the relay.
  hardware.outputs = 0;
  ASSERT_EQ(store.load(StorageSource::CurrentInstallation), Read::Ok);
  ASSERT_TRUE(device.begin(role, kActuator));
  EXPECT_EQ(hardware.outputs, 10u);
  radio.advance(At(20));
  deliver(controller);
  EXPECT_EQ(events.samples, 2);
  EXPECT_EQ(hub.lastOutputs(radio.mac), 10u);
  EXPECT_FALSE(hub.endpoint(radio.mac)->hasPendingCommands());
  deliver(radio);
  EXPECT_EQ(radio.due, At(20) + kDefaultCheckInterval);
  EXPECT_TRUE(bus.empty());
}

// Verifies a failed application or incompatible hardware cannot announce
// the stored target. Unpaired startup remains silent too.
TEST_F(ActuatorBoot, NoRestoredOutputs) {
  ASSERT_TRUE(device.begin());
  EXPECT_EQ(radio.due, roo_time::Uptime::Max());
  enroll(5);
  Descriptor mismatch;
  mismatch.mutable_relay()->set_port_count(1);
  ASSERT_TRUE(device.begin(mismatch, kActuator));
  EXPECT_EQ(hardware.applications, 0u);
  EXPECT_EQ(radio.due, roo_time::Uptime::Max());
  hardware.working = false;
  EXPECT_FALSE(device.begin());
  EXPECT_EQ(hardware.applications, 1u);
  EXPECT_EQ(radio.due, roo_time::Uptime::Max());
  EXPECT_TRUE(bus.empty());
}

// Verifies a persisted revocation blocks both output restoration and traffic.
TEST_F(ActuatorBoot, Revoked) {
  enroll(1, true);
  ASSERT_TRUE(device.begin());
  EXPECT_EQ(hardware.applications, 0u);
  EXPECT_EQ(radio.due, roo_time::Uptime::Max());
  EXPECT_TRUE(bus.empty());
}

// Verifies an offline hub does not block a smart plug's restoration or
// trigger retransmission of an unconfirmed startup snapshot.
TEST_F(ActuatorBoot, OfflineStartup) {
  role.mutable_smart_plug();
  enroll(1);
  ASSERT_TRUE(device.begin());
  radio.advance(At(0));
  ASSERT_EQ(bus.size(), 1u);
  Header header{};
  ASSERT_TRUE(Inspect(registry.identity().network, bus.front().packet, header));
  EXPECT_EQ(header.kind, Kind::State);
  EXPECT_TRUE(header.check);
  bus.clear();
  radio.advance(At(160));
  radio.advance(At(340));
  radio.advance(At(550));
  EXPECT_TRUE(bus.empty());
  EXPECT_EQ(hardware.outputs, 1u);
  EXPECT_EQ(device.endpoint()->status(), RadioStatus::Unconfirmed);
  EXPECT_EQ(radio.due, At(0) + kDefaultCheckInterval);
}

// Verifies an earlier local change replaces the startup snapshot.
TEST_F(ActuatorBoot, LocalChangeBeforeTimer) {
  role.mutable_smart_plug();
  enroll(0);
  ASSERT_TRUE(device.begin());
  ASSERT_TRUE(device.setLocalOutputs(1));
  radio.advance(At(1));
  deliver(controller);
  EXPECT_EQ(hub.lastOutputs(radio.mac), 1u);
  deliver(radio);
  EXPECT_EQ(device.endpoint()->status(), RadioStatus::Recognized);
  EXPECT_TRUE(bus.empty());
  EXPECT_EQ(radio.due, At(0) + kDefaultCheckInterval);
}

// Verifies scanning defers a custom actuator's report to its saved channel.
TEST_F(ActuatorBoot, WaitForEnrolledChannel) {
  role.mutable_custom()->set_type(1024);
  role.mutable_custom()->set_port_count(2);
  enroll(3);
  ASSERT_TRUE(device.begin());
  ASSERT_TRUE(device.openPairing(role, "000042", 6, kActuator));
  bus.clear();
  radio.advance(At(1));
  EXPECT_TRUE(bus.empty());
  device.cancel();
  radio.advance(At(2));
  deliver(controller);
  EXPECT_EQ(hub.lastOutputs(radio.mac), 3u);
  deliver(radio);
  EXPECT_EQ(radio.due, At(2) + kDefaultCheckInterval);
}

// Verifies removing another device preserves an outstanding relay command,
// its alarm and the active admission window.
TEST(Station, RemoveOnePeer) {
  testing::MemoryBlobs hb;
  Registry registry(hb);
  ASSERT_TRUE(registry.createHub(3));
  std::deque<Air> bus;
  TestLink link(1, bus);
  struct Results : Events {
    CommandId done;
    void commandFinished(const Address& mac, CommandId id, Outcome outcome,
                         uint32_t, uint32_t) override {
      EXPECT_EQ(mac, Address{2});
      EXPECT_EQ(outcome, Outcome::Satisfied);
      done = id;
    }
  } events;
  Entry entry;
  entry.hub = link.mac;
  entry.channel = 3;
  entry.capabilities = kActuator;
  entry.credentials.network = registry.identity().network;
  Descriptor role;
  role.mutable_relay()->set_port_count(1);
  size_t size;
  ASSERT_EQ(roo_pb::Serialize(role, entry.descriptor.data(), 64, size),
            roo_pb::Status::kOk);
  entry.descriptor_size = size;
  for (uint8_t device : {3, 2}) {
    entry.device = Address{device};
    entry.credentials.member.id[0] = device;
    ASSERT_TRUE(registry.install(entry, false));
  }
  HubStation hub(registry, link, events);
  ASSERT_TRUE(hub.begin());
  ASSERT_TRUE(hub.openPairing());
  Command command;
  command.mutable_relay()->set_mask(1);
  command.mutable_relay()->set_outputs(1);
  const CommandId id = hub.command(entry.device, command);
  ASSERT_TRUE(id.valid());
  EXPECT_EQ(id.pairing, entry.credentials.member.id);
  EXPECT_EQ(id.generation, 0u);
  CommandId next = id;
  ++next.generation;
  EXPECT_FALSE(id == next);
  EXPECT_FALSE(hub.command(Address{7}, command).valid());
  const roo_time::Uptime due = link.due;
  ASSERT_FALSE(hub.remove(Address{4}));
  ASSERT_TRUE(hub.remove(registry.entries().front().device));
  EXPECT_EQ(events.catalogs, 2);
  EXPECT_EQ(hub.endpoint(Address{3}), nullptr);
  EXPECT_TRUE(hub.pairing());
  EXPECT_EQ(link.due, due);

  Profile profile;
  ASSERT_TRUE(entry.profile(profile));
  Snapshot reply;
  reply.has_ack = true;
  reply.ack_id = id.sequence;
  reply.state.mutable_relay()->set_outputs(1);
  Body body;
  ASSERT_TRUE(EncodeState(profile, reply, body, size));
  Packet packet;
  Header header{Kind::State, 0, 0, false, entry.credentials.member.id, 1};
  ASSERT_TRUE(Seal(entry.credentials.network, entry.credentials.member, header,
                   body.data(), size, nullptr, packet));
  link.received(At(1), roo_time::WallTime::Unset(), entry.device,
                Address{255, 255, 255, 255, 255, 255}, 3, packet);
  EXPECT_EQ(events.done, id);
}

// Verifies a hub stops answering when the registry loses its authority.
TEST(Station, UntrustedRestoreSuppressesAbsenceFromAnAlreadyRunningHub) {
  testing::MemoryBlobs hb;
  Registry hr(hb);
  ASSERT_TRUE(hr.createHub(3));
  std::deque<Air> bus;
  TestLink link(1, bus);
  Events events;
  HubStation hub(hr, link, events);
  ASSERT_TRUE(hub.begin());
  Packet check;
  Member unknown{};
  Header header{Kind::MembershipProbe, 0, 0, false, unknown.id, 1};
  ASSERT_TRUE(
      Seal(hr.identity().network, unknown, header, nullptr, 0, nullptr, check));
  Address broadcast;
  broadcast.fill(255);
  link.received(At(10), roo_time::WallTime::Unset(), Address{2}, broadcast, 3,
                check);
  ASSERT_EQ(bus.size(), 1u);
  bus.clear();
  ASSERT_EQ(hr.load(StorageSource::RestoredOrUnknown), Read::Error);
  link.received(At(10000), roo_time::WallTime::Unset(), Address{2}, broadcast,
                3, check);
  link.advance(At(10001));
  EXPECT_TRUE(bus.empty());
  link.time = At(10002);
  EXPECT_FALSE(hub.openPairing());
}

// Verifies invalid check intervals fail before arming a station alarm.
TEST(Station, CheckIntervalBounds) {
  testing::MemoryBlobs db;
  PairingStore store(db);
  ASSERT_EQ(store.load(StorageSource::CurrentInstallation), Read::Ok);
  std::deque<Air> bus;
  TestLink link(2, bus);
  Events events;
  const auto limit = roo_time::Millis(UINT32_MAX);
  for (auto interval : {roo_time::Micros(-1), limit + roo_time::Micros(1)}) {
    TerminalStation device(store, link, events, TerminalOptions{interval});
    EXPECT_FALSE(device.begin());
    EXPECT_EQ(link.due, roo_time::Uptime::Max());
  }
  TerminalStation device(store, link, events, TerminalOptions{limit});
  EXPECT_TRUE(device.begin());
}

// Verifies zero disables calendar rotation while a negative lifetime is
// invalid.
TEST(Station, RotationIntervalBounds) {
  testing::MemoryBlobs db;
  Registry registry(db);
  ASSERT_TRUE(registry.createHub(3));
  std::deque<Air> bus;
  TestLink link(1, bus);
  Events events;
  HubOptions options;
  options.rotation_interval = roo_time::Micros(-1);
  HubStation invalid(registry, link, events, options);
  EXPECT_FALSE(invalid.begin());
  options.rotation_interval = {};
  HubStation manual(registry, link, events, options);
  EXPECT_TRUE(manual.begin());
}

// Verifies the LED follows the actual pairing exchange, cancellation and
// verified removal. Ordinary missed replies leave the ready indication alone.
TEST(Station, RepeaterIndications) {
  testing::MemoryBlobs hb;
  testing::MemoryBlobs rb;
  Registry registry(hb);
  PairingStore store(rb);
  ASSERT_TRUE(registry.createHub(3));
  ASSERT_EQ(store.load(StorageSource::CurrentInstallation), Read::Ok);
  std::deque<Air> bus;
  TestLink hl(1, bus);
  TestLink rl(2, bus);
  Events he;
  Events re;
  testing::RecordingSignaler light;
  light.hold = roo_time::Hours(1);
  roo_scheduler::SchedulingService scheduler;
  detail::RepeaterIndicator indicator(scheduler, store, re, light);
  HubStation hub(registry, hl, he);
  RepeaterStation repeater(store, rl, indicator);
  Descriptor role;
  role.mutable_repeater();
  ASSERT_TRUE(hub.begin());
  ASSERT_TRUE(repeater.begin(role));
  indicator.start(repeater);
  scheduler.executeEligibleTasks();
  EXPECT_EQ(light.unpaired, 1);

  ASSERT_TRUE(repeater.openPairing(role, "0000000042", 10));
  scheduler.executeEligibleTasks();
  EXPECT_TRUE(re.pairing);
  EXPECT_EQ(light.pairing, 1);
  repeater.cancel();
  scheduler.executeEligibleTasks();
  EXPECT_FALSE(re.pairing);
  EXPECT_EQ(light.unpaired, 2);
  bus.clear();

  auto deliver = [&](roo_time::Uptime now) {
    while (!bus.empty()) {
      const Air a = bus.front();
      bus.pop_front();
      TestLink& target = a.source == hl.mac ? rl : hl;
      if (a.channel == target.channel) {
        target.received(now, roo_time::WallTime::Unset(), a.source, a.dest,
                        a.channel, a.packet);
      }
    }
  };
  ASSERT_TRUE(hub.openPairing());
  ASSERT_TRUE(repeater.openPairing(role, "0000000042", 10));
  for (int t = 0; t <= 5000 && re.pairs == 0; t += 100) {
    rl.advance(At(t));
    hl.advance(At(t));
    deliver(At(t));
    if (t == 1000) {
      ASSERT_EQ(he.candidates, 1);
      ASSERT_TRUE(hub.approve(he.selection, "0000000042", 10));
    }
    scheduler.executeEligibleTasks();
  }
  ASSERT_EQ(re.pairs, 1);
  EXPECT_FALSE(re.pairing);
  EXPECT_EQ(light.pairing, 2);
  EXPECT_EQ(light.paired, 1);
  EXPECT_EQ(light.ready, 0);
  EXPECT_NE(scheduler.getNearestExecutionTime(), roo_time::Uptime::Max());

  // A new pairing attempt interrupts the long success animation.
  ASSERT_TRUE(repeater.openPairing(role, "0000000042", 10));
  scheduler.executeEligibleTasks();
  EXPECT_EQ(light.pairing, 3);
  EXPECT_EQ(scheduler.getNearestExecutionTime(), roo_time::Uptime::Max());
  rl.advance(At(130000));
  scheduler.executeEligibleTasks();
  EXPECT_FALSE(re.pairing);
  EXPECT_EQ(light.ready, 1);
  bus.clear();
  ASSERT_TRUE(repeater.probe());
  bus.clear();
  rl.advance(At(130550));
  scheduler.executeEligibleTasks();
  EXPECT_EQ(re.status, RadioStatus::Unconfirmed);
  EXPECT_EQ(light.unpaired, 2);
  EXPECT_EQ(light.ready, 1);

  ASSERT_TRUE(hub.remove(rl.mac));
  ASSERT_TRUE(repeater.probe());
  deliver(At(130551));
  scheduler.executeEligibleTasks();
  EXPECT_EQ(re.status, RadioStatus::PairingLost);
  EXPECT_EQ(light.unpaired, 3);
  EXPECT_EQ(light.reports, 0);
}

}  // namespace
}  // namespace radio
}  // namespace roo_comms
