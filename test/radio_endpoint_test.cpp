#include <gtest/gtest.h>

#include <memory>
#include <vector>

#include "roo_comms/radio/endpoint.h"
#include "roo_comms/radio/repeater.h"
namespace roo_comms {
namespace radio {
namespace {
struct Memory : JournalStore, Delivery {
  Journal j{};
  int samples = 0;
  int writes = 0;
  unsigned commits = 0;
  bool available = true;
  bool save(const Journal& v) override {
    if (!available) return false;
    ++commits;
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
TEST(Endpoint, CheckedReadingCanArriveAfterNewerTelemetry) {
  Credentials c{};
  Descriptor d;
  d.mutable_sensor();
  Memory terminal_store, hub_store;
  terminal_store.j.reserved[1] = 80;
  Endpoint device(false, c, d, terminal_store.j, terminal_store,
                  terminal_store);
  Endpoint hub(true, c, d, hub_store.j, hub_store, hub_store);
  Data reading;
  reading.mutable_environmental_sensor_readings()
      ->set_generic_temperature_celsius(81);
  Packet checked, newer, reply, unused;
  ASSERT_TRUE(device.report(0, reading, Check::Now, checked));
  reading.mutable_environmental_sensor_readings()
      ->set_generic_temperature_celsius(82);
  ASSERT_TRUE(device.report(1, reading, Check::None, newer));
  EXPECT_FALSE(hub.receive(2, newer, unused));
  ASSERT_TRUE(hub.receive(3, checked, reply));
  EXPECT_FALSE(hub.receive(4, checked, unused));
  EXPECT_EQ(hub_store.j.accepted[1], 82u);
  EXPECT_EQ(hub_store.j.last_checked_notification, 81u);
  EXPECT_EQ(hub_store.samples, 1);
  device.receive(5, reply, unused);
  EXPECT_EQ(device.status(), Status::Recognized);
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
// Verifies 1,000 checked reports per topology with independent repeater chains
// on the return leg.
TEST(Endpoint, FourCoverageProfiles) {
  Credentials c;
  Descriptor sensor;
  sensor.mutable_sensor()->set_has_aht20(true);
  sensor.mutable_sensor()->set_has_bmp280(true);
  Data msg;
  auto* reading = msg.mutable_environmental_sensor_readings();
  reading->set_generic_temperature_celsius(20);
  reading->mutable_aht20()->set_temperature_celsius(21);
  reading->mutable_aht20()->set_humidity_percent(50);
  reading->mutable_bmp280()->set_temperature_celsius(22);
  reading->mutable_bmp280()->set_pressure_pa(100000);
  for (int hops = 0; hops <= 3; ++hops) {
    Memory a, b;
    Endpoint terminal(false, c, sensor, a.j, a, a),
        hub(true, c, sensor, b.j, b, b);
    std::vector<std::unique_ptr<Repeater>> forward, reverse;
    for (int i = 0; i < hops; ++i) {
      forward.push_back(std::make_unique<Repeater>(c.network));
      reverse.push_back(std::make_unique<Repeater>(c.network));
    }
    for (int i = 0; i < 1000; ++i) {
      uint64_t time = 60000ULL * i;
      Packet p, ack, unused;
      ASSERT_TRUE(terminal.report(time, msg, Check::Now, p));
      ASSERT_EQ(p.size, 75u);
      for (auto& relay : forward) {
        ASSERT_TRUE(relay->receive(time, p));
        time += 15;
        ASSERT_TRUE(relay->poll(time, p));
      }
      ASSERT_TRUE(hub.receive(time, p, ack));
      ASSERT_EQ(ack.size, 44u);
      for (auto& relay : reverse) {
        ASSERT_TRUE(relay->receive(time, ack));
        time += 15;
        ASSERT_TRUE(relay->poll(time, ack));
      }
      terminal.receive(time, ack, unused);
      ASSERT_EQ(terminal.status(), Status::Recognized);
    }
    EXPECT_EQ(b.samples, 1000);
  }
}
// Verifies declared sensor capabilities are enforced before transmitting.
TEST(Endpoint, DescriptorPermissions) {
  Credentials c;
  Descriptor sensor;
  sensor.mutable_sensor()->set_has_bmp280(true);
  Memory a;
  Endpoint terminal(false, c, sensor, a.j, a, a);
  Data msg;
  msg.mutable_environmental_sensor_readings()
      ->mutable_aht20()
      ->set_humidity_percent(20);
  Packet p;
  EXPECT_FALSE(terminal.report(1, msg, Check::None, p));
}
// Verifies an explicitly configured one-minute check across a timer wake.
TEST(Endpoint, CustomCadenceAcrossSleep) {
  Credentials c{};
  Descriptor sensor;
  sensor.mutable_sensor();
  Memory memory;
  Data msg;
  msg.mutable_environmental_sensor_readings();
  Packet packet;
  Endpoint first(false, c, sensor, memory.j, memory, memory, 60000);
  ASSERT_TRUE(first.report(10, msg, Check::IfDue, packet));
  auto kept = first.sleepSchedule(510);
  EXPECT_EQ(kept.remaining_ms, 59500u);
  Endpoint wake(false, c, sensor, memory.j, memory, memory, 60000);
  wake.resumeChecks(2, 4500, kept);
  Header header;
  ASSERT_TRUE(wake.report(55001, msg, Check::IfDue, packet));
  ASSERT_TRUE(Inspect(c.network, packet, header));
  EXPECT_FALSE(header.check);
  ASSERT_TRUE(wake.report(55002, msg, Check::IfDue, packet));
  ASSERT_TRUE(Inspect(c.network, packet, header));
  EXPECT_TRUE(header.check);
}

// Verifies that changing the interval preserves the active nonce reservation
// and that a manual probe restarts the configured interval.
TEST(Endpoint, ChangeCadenceAndRequestExplicitChecks) {
  Credentials c{};
  Descriptor sensor;
  sensor.mutable_sensor();
  Memory memory;
  Data sample;
  sample.mutable_environmental_sensor_readings();
  Packet packet;
  Header header;
  Endpoint first(false, c, sensor, memory.j, memory, memory);
  ASSERT_TRUE(first.report(0, sample, Check::IfDue, packet));
  auto retained = first.sleepSchedule(550);
  Endpoint manual(false, c, sensor, memory.j, memory, memory, 0);
  manual.resumeChecks(0, 4450, retained);
  EXPECT_FALSE(manual.checkDue(300000));
  ASSERT_TRUE(manual.report(300000, sample, Check::IfDue, packet));
  ASSERT_TRUE(Inspect(c.network, packet, header));
  EXPECT_FALSE(header.check);
  EXPECT_EQ(header.sequence, 2u);
  ASSERT_TRUE(manual.report(300001, sample, Check::Now, packet));
  ASSERT_TRUE(Inspect(c.network, packet, header));
  EXPECT_TRUE(header.check);
  retained = manual.sleepSchedule(300551);
  Endpoint longer(false, c, sensor, memory.j, memory, memory, 900000);
  longer.resumeChecks(0, 4450, retained);
  EXPECT_TRUE(longer.checkDue(0));
  ASSERT_TRUE(longer.report(0, sample, Check::IfDue, packet));
  ASSERT_TRUE(Inspect(c.network, packet, header));
  EXPECT_EQ(header.sequence, 4u);
  EXPECT_TRUE(header.check);
  ASSERT_TRUE(longer.probe(1000, packet));
  retained = longer.sleepSchedule(1550);
  EXPECT_EQ(retained.remaining_ms, 899450u);
  Endpoint wake(false, c, sensor, memory.j, memory, memory, 900000);
  wake.resumeChecks(0, 4450, retained);
  EXPECT_FALSE(wake.checkDue(894999));
  EXPECT_TRUE(wake.checkDue(895000));
}

// Verifies one check per 60 five-second reports across deep-sleep resets.
TEST(Endpoint, ScheduledWakesConsumeOneReservationAndColdBootSkipsTheTail) {
  Credentials c{};
  Descriptor d;
  d.mutable_sensor();
  Memory memory;
  SleepSchedule retained{};
  Data sample;
  sample.mutable_environmental_sensor_readings();
  Packet packet;
  Header h;
  for (unsigned wake = 0; wake < 270; ++wake) {
    Endpoint sensor(false, c, d, memory.j, memory, memory);
    if (wake != 0) sensor.resumeChecks(0, 5000, retained);
    ASSERT_TRUE(sensor.report(0, sample, Check::IfDue, packet));
    ASSERT_TRUE(Inspect(c.network, packet, h));
    EXPECT_EQ(h.sequence, wake + 1);
    EXPECT_EQ(h.check, wake % 60 == 0);
    retained = sensor.sleepSchedule(0);
  }
  EXPECT_EQ(memory.commits, 2u);
  retained.cursor--;  // Damaged RTC cursor within an otherwise valid lease.
  Endpoint cold(false, c, d, memory.j, memory, memory);
  cold.resumeChecks(0, 5000, retained);
  ASSERT_TRUE(cold.report(0, sample, Check::IfDue, packet));
  ASSERT_TRUE(Inspect(c.network, packet, h));
  EXPECT_EQ(h.sequence, 513u);
  EXPECT_TRUE(h.check);
}
}  // namespace
}  // namespace radio
}  // namespace roo_comms
