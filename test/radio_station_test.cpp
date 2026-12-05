#include <gtest/gtest.h>

#include <deque>

#include "radio_test_blobs.h"
#include "roo_comms/radio/station.h"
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
struct Events : StationEvents {
  int candidates = 0;
  int samples = 0;
  int pairs = 0;
  Address pending{};
  void candidate(const Address& d, const Descriptor&, bool) override {
    ++candidates;
    pending = d;
  }
  void enrolled(const Address&) override { ++pairs; }
  void data(const Address&, const Data&) override { ++samples; }
};
// Verifies the firmware entry points from a full channel sweep through
// enrollment, loss recovery, fresh reports, authoritative reset and persistence
// of pairing loss. Both clocks start unsynchronized.
TEST(Station, CommissionAndRecover) {
  testing::MemoryBlobs hb, db;
  Registry hr(hb), dr(db);
  ASSERT_TRUE(hr.createHub(3));
  ASSERT_EQ(dr.load(false), Read::Ok);
  std::deque<Air> bus;
  TestLink hl(1, bus), dl(2, bus);
  Events he, de;
  Station hub(true, hr, hl, he, 1, 3), dev(false, dr, dl, de, 1, 3);
  ASSERT_TRUE(hub.begin());
  ASSERT_TRUE(dev.begin());
  Descriptor role;
  role.mutable_sensor();
  ASSERT_TRUE(hub.openHub(0));
  ASSERT_TRUE(dev.openDevice(1, role, "0000000042", 10));
  bool dropped = false;
  auto drain = [&](uint64_t t) {
    while (!bus.empty()) {
      Air a = bus.front();
      bus.pop_front();
      bool from_hub = a.source == hl.mac;
      if (from_hub && a.packet.bytes[3] == 'P' && a.packet.bytes[5] == 6 &&
          !dropped) {
        dropped = true;
        continue;
      }
      if (a.channel == (from_hub ? dl : hl).channel)
        (from_hub ? dev : hub)
            .receive(t, 0, a.source, a.dest, a.channel, a.packet);
    }
  };
  for (unsigned t = 1; t <= 37000; t += 100) {
    dev.poll(t);
    hub.poll(t);
    drain(t);
    if (t == 31001) {
      ASSERT_EQ(he.candidates, 1);
      ASSERT_TRUE(hub.approve(t, dl.mac, "0000000042", 10));
    }
  }
  EXPECT_TRUE(dropped);
  EXPECT_EQ(he.pairs, 1);
  EXPECT_EQ(de.pairs, 1);
  ASSERT_NE(dev.endpoint(dl.mac), nullptr);
  Data sample;
  sample.mutable_environmental_sensor_readings()
      ->set_generic_temperature_celsius(20);
  ASSERT_TRUE(dev.report(40000, sample));
  ASSERT_TRUE(dev.report(40001, sample));
  drain(40002);
  EXPECT_EQ(he.samples, 2);
  EXPECT_EQ(dev.endpoint(dl.mac)->status(), Status::Recognized);
  ASSERT_TRUE(hub.reset());
  ASSERT_TRUE(dev.probe(40100));
  drain(40101);
  EXPECT_EQ(dev.endpoint(dl.mac)->status(), Status::PairingLost);
  Station boot(false, dr, dl, de, 1, 3);
  ASSERT_TRUE(boot.begin());
  EXPECT_EQ(boot.endpoint(dl.mac)->status(), Status::PairingLost);
}
}  // namespace
}  // namespace radio
}  // namespace roo_comms
