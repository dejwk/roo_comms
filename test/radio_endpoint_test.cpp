#include <gtest/gtest.h>

#include "roo_comms/radio/endpoint.h"
namespace roo_comms {
namespace radio {
namespace {
struct Memory : JournalStore, Delivery {
  Journal j{};
  int samples = 0;
  int writes = 0;
  bool available = true;
  bool save(const Journal& v) override {
    if (!available) return false;
    j = v;
    return true;
  }
  void deliver(const Data&) override { ++samples; }
  bool apply(uint32_t) override {
    ++writes;
    return true;
  }
};
// Verifies newer readings leave the checked sample pending and signed absence
// requires a live match.
TEST(Endpoint, ReportsAcrossReset) {
  Credentials c;
  Bytes<32> seed{};
  ASSERT_TRUE(crypto::PublicKey(seed, c.signing_key));
  Descriptor role;
  role.mutable_sensor();
  Memory a, b;
  Endpoint terminal(false, c, role, a.j, a, a), hub(true, c, role, b.j, b, b);
  Data sample;
  sample.mutable_environmental_sensor_readings()
      ->set_generic_temperature_celsius(5);
  Packet checked, fresh, ack, unused, nack;
  ASSERT_TRUE(terminal.report(1, sample, Check::IfDue, checked));
  ASSERT_TRUE(hub.receive(2, checked, ack));
  ASSERT_TRUE(terminal.report(3, sample, Check::IfDue, fresh));
  EXPECT_FALSE(hub.receive(4, fresh, unused));
  EXPECT_EQ(b.samples, 2);
  EXPECT_FALSE(terminal.receive(5, ack, unused));
  EXPECT_EQ(terminal.status(), Status::Recognized);
  ASSERT_TRUE(terminal.probe(60001, checked));
  EXPECT_FALSE(terminal.receive(60002, ack, unused));
  EXPECT_EQ(terminal.status(), Status::Pending);
  AbsenceResponder absent;
  ASSERT_TRUE(absent.answer(60003, c.network, seed, checked, nack));
  EXPECT_FALSE(absent.answer(60004, c.network, seed, checked, unused));
  EXPECT_FALSE(terminal.receive(60005, nack, unused));
  EXPECT_EQ(terminal.status(), Status::PairingLost);
  Endpoint reboot(false, c, role, a.j, a, a);
  EXPECT_FALSE(reboot.report(1, sample, Check::None, unused));
}
// Verifies lost replies, retained request digests, restart reservation and
// atomic actuator state.
TEST(Endpoint, RelayAndLoss) {
  Credentials c;
  Descriptor d;
  d.mutable_relay()->set_port_count(2);
  Memory a, b;
  Endpoint hub(true, c, d, a.j, a, a), relay(false, c, d, b.j, b, b);
  Data cmd;
  cmd.mutable_relay_request()->set_mask(1);
  cmd.mutable_relay_request()->set_write(1);
  Packet first, retry, late, ack, none;
  ASSERT_TRUE(hub.command(0, cmd, first));
  ASSERT_TRUE(relay.receive(1, first, late));
  EXPECT_EQ(b.writes, 1);
  EXPECT_FALSE(hub.poll(159, retry));
  ASSERT_TRUE(hub.poll(160, retry));
  ASSERT_TRUE(relay.receive(161, retry, ack));
  EXPECT_EQ(b.writes, 1);
  EXPECT_FALSE(relay.receive(162, retry, none));
  EXPECT_FALSE(hub.receive(163, late, none));
  EXPECT_EQ(hub.status(), Status::RelayCompleted);
  EXPECT_FALSE(hub.receive(164, ack, none));
  EXPECT_EQ(a.samples, 1);
  Endpoint restarted(true, c, d, a.j, a, a);
  ASSERT_TRUE(restarted.command(0, cmd, retry));
  Header before, after;
  ASSERT_TRUE(Inspect(c.network, first, before));
  ASSERT_TRUE(Inspect(c.network, retry, after));
  EXPECT_GT(after.sequence, before.sequence);
  EXPECT_FALSE(restarted.poll(550, none));
  EXPECT_EQ(restarted.status(), Status::Unconfirmed);
  b.available = false;
  EXPECT_FALSE(relay.receive(551, retry, none));
  EXPECT_EQ(relay.status(), Status::LocalError);
  EXPECT_EQ(b.writes, 1);
}
// Verifies an application wake budget ends the check before its first retry.
TEST(Endpoint, ShortWakeBudget) {
  Credentials c;
  Descriptor d;
  d.mutable_repeater();
  Memory a;
  Endpoint terminal(false, c, d, a.j, a, a);
  Packet p;
  ASSERT_TRUE(terminal.probe(5, p, 50));
  EXPECT_FALSE(terminal.poll(54, p));
  EXPECT_EQ(terminal.status(), Status::Pending);
  EXPECT_FALSE(terminal.poll(55, p));
  EXPECT_EQ(terminal.status(), Status::Unconfirmed);
}
}  // namespace
}  // namespace radio
}  // namespace roo_comms
