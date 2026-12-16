#include <gtest/gtest.h>

#include <memory>
#include <vector>

#include "roo_comms/internal/endpoint.h"
#include "roo_comms/internal/forwarding_queue.h"
#include "test/radio_test_time.h"

namespace roo_comms {
namespace radio {

namespace {

bool Logical(const Credentials& c, const Packet& p, Header& h) {
  Body body;
  return Open(c.network, c.member, p, nullptr, h, body);
}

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
  void deliver(uint32_t, const Snapshot&) override { ++samples; }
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
  role.mutable_sensor()->set_temperature_probe_count(1);
  Memory a;
  Memory b;
  Endpoint terminal(false, c, role, a.j, a, a);
  Endpoint hub(true, c, role, b.j, b, b);
  State sample;
  sample.mutable_sensor()->add_probe_temperatures_celsius(5);
  Packet checked;
  Packet fresh;
  Packet ack;
  Packet unused;
  Packet nack;
  ASSERT_TRUE(terminal.publishState(At(1), sample, Check::IfDue, checked));
  EXPECT_EQ(terminal.nextPoll(), At(551));
  ASSERT_TRUE(hub.receive(At(2), checked, ack));
  ASSERT_TRUE(terminal.publishState(At(3), sample, Check::IfDue, fresh));
  EXPECT_FALSE(hub.receive(At(4), fresh, unused));
  EXPECT_EQ(b.samples, 2);
  EXPECT_FALSE(terminal.receive(At(5), ack, unused));
  EXPECT_EQ(terminal.status(), RadioStatus::Recognized);
  ASSERT_TRUE(terminal.probe(At(60001), checked));
  EXPECT_FALSE(terminal.receive(At(60002), ack, unused));
  EXPECT_EQ(terminal.status(), RadioStatus::Pending);
  AbsenceResponder absent;
  ASSERT_TRUE(absent.answer(At(60003), c.network, seed, checked, nack));
  EXPECT_FALSE(absent.answer(At(60004), c.network, seed, checked, unused));
  EXPECT_FALSE(terminal.receive(At(60005), nack, unused));
  EXPECT_EQ(terminal.status(), RadioStatus::PairingLost);
  Endpoint reboot(false, c, role, a.j, a, a);
  EXPECT_FALSE(reboot.publishState(At(1), sample, Check::None, unused));
}

// Verifies a delayed check never republishes an older reading.
TEST(Endpoint, CheckedReadingCanArriveAfterNewerTelemetry) {
  Credentials c{};
  Descriptor d;
  d.mutable_sensor()->set_temperature_probe_count(1);
  Memory terminal_store;
  Memory hub_store;
  terminal_store.j.reserved = 80;
  Endpoint device(false, c, d, terminal_store.j, terminal_store,
                  terminal_store);
  Endpoint hub(true, c, d, hub_store.j, hub_store, hub_store);
  State reading;
  reading.mutable_sensor()->add_probe_temperatures_celsius(81);
  Packet checked;
  Packet newer;
  Packet reply;
  Packet unused;
  ASSERT_TRUE(device.publishState(At(0), reading, Check::Now, checked));
  *reading.mutable_sensor()->mutable_probe_temperatures_celsius(0) = 82;
  ASSERT_TRUE(device.publishState(At(1), reading, Check::None, newer));
  EXPECT_FALSE(hub.receive(At(2), newer, unused));
  ASSERT_TRUE(hub.receive(At(3), checked, reply));
  EXPECT_FALSE(hub.receive(At(4), checked, unused));
  EXPECT_EQ(hub_store.j.last_state, 82u);
  EXPECT_EQ(hub_store.j.last_checked, 81u);
  EXPECT_EQ(hub_store.samples, 1);
  device.receive(At(5), reply, unused);
  EXPECT_EQ(device.status(), RadioStatus::Recognized);
}

// Verifies lost replies, retained request digests, restart reservation and
// atomic actuator state.
TEST(Endpoint, RelayAndLoss) {
  Credentials c;
  Descriptor d;
  d.mutable_relay()->set_port_count(2);
  Memory a;
  Memory b;
  Endpoint hub(true, c, d, a.j, a, a);
  Endpoint relay(false, c, d, b.j, b, b);
  ASSERT_TRUE(relay.restoreOutputs());
  ASSERT_EQ(b.writes, 1);
  b.writes = 0;
  Command cmd;
  cmd.mutable_relay()->set_mask(1);
  cmd.mutable_relay()->set_outputs(1);
  Packet first;
  Packet retry;
  Packet late;
  Packet ack;
  Packet none;
  ASSERT_TRUE(hub.command(At(0), cmd, first));
  EXPECT_EQ(hub.nextPoll(), At(160));
  ASSERT_TRUE(relay.receive(At(1), first, late));
  EXPECT_EQ(b.writes, 1);
  EXPECT_FALSE(hub.poll(At(159), retry));
  ASSERT_TRUE(hub.poll(At(160), retry));
  EXPECT_EQ(hub.nextPoll(), At(340));
  ASSERT_TRUE(relay.receive(At(161), retry, ack));
  EXPECT_EQ(b.writes, 1);
  EXPECT_FALSE(relay.receive(At(162), retry, none));
  EXPECT_FALSE(hub.receive(At(163), late, none));
  EXPECT_EQ(hub.status(), RadioStatus::CommandCompleted);
  EXPECT_EQ(hub.nextPoll(), roo_time::Uptime::Max());
  EXPECT_FALSE(hub.receive(At(164), ack, none));
  EXPECT_EQ(a.samples, 2);
  Endpoint restarted(true, c, d, a.j, a, a);
  ASSERT_TRUE(restarted.command(At(0), cmd, retry));
  Header before;
  Header after;
  ASSERT_TRUE(Logical(c, first, before));
  ASSERT_TRUE(Logical(c, retry, after));
  EXPECT_GT(after.sequence, before.sequence);
  EXPECT_FALSE(restarted.poll(At(550), none));
  EXPECT_EQ(restarted.status(), RadioStatus::Unconfirmed);
  b.available = false;
  EXPECT_FALSE(relay.receive(At(551), retry, none));
  EXPECT_EQ(relay.status(), RadioStatus::LocalError);
  EXPECT_EQ(b.writes, 1);
}

// Verifies a probe can run entirely from deadlines, including its timeout.
TEST(Endpoint, ProbeDeadlines) {
  Credentials c;
  Descriptor d;
  d.mutable_repeater();
  Memory a;
  Endpoint device(false, c, d, a.j, a, a);
  Packet packet;
  EXPECT_EQ(device.nextPoll(), roo_time::Uptime::Max());
  ASSERT_TRUE(device.probe(At(10), packet));
  EXPECT_EQ(device.nextPoll(), At(170));
  ASSERT_TRUE(device.poll(device.nextPoll(), packet));
  EXPECT_EQ(device.nextPoll(), At(350));
  ASSERT_TRUE(device.poll(device.nextPoll(), packet));
  EXPECT_EQ(device.nextPoll(), At(560));
  EXPECT_FALSE(device.poll(device.nextPoll(), packet));
  EXPECT_EQ(device.status(), RadioStatus::Unconfirmed);
  EXPECT_EQ(device.nextPoll(), roo_time::Uptime::Max());
}

// Verifies an application wake budget ends the check before its first retry.
TEST(Endpoint, ShortWakeBudget) {
  Credentials c;
  Descriptor d;
  d.mutable_repeater();
  Memory a;
  Endpoint terminal(false, c, d, a.j, a, a);
  Packet p;
  ASSERT_TRUE(terminal.probe(At(5), p, roo_time::Millis(50)));
  EXPECT_EQ(terminal.nextPoll(), At(55));
  EXPECT_FALSE(terminal.poll(At(54), p));
  EXPECT_EQ(terminal.status(), RadioStatus::Pending);
  EXPECT_FALSE(terminal.poll(At(55), p));
  EXPECT_EQ(terminal.nextPoll(), roo_time::Uptime::Max());
  EXPECT_EQ(terminal.status(), RadioStatus::Unconfirmed);
}

// Verifies 1,000 checked reports per topology with independent repeater chains
// on the return leg.
TEST(Endpoint, FourCoverageProfiles) {
  Credentials c;
  Descriptor sensor;
  sensor.mutable_sensor()->set_temperature_probe_count(1);
  sensor.mutable_sensor()->set_has_aht20(true);
  sensor.mutable_sensor()->set_has_bmp280(true);
  State msg;
  auto* reading = msg.mutable_sensor();
  reading->add_probe_temperatures_celsius(20);
  reading->set_aht20_temperature_celsius(21);
  reading->set_aht20_humidity_percent(50);
  reading->set_bmp280_temperature_celsius(22);
  reading->set_bmp280_pressure_pa(100000);
  for (int hops = 0; hops <= 3; ++hops) {
    Memory a;
    Memory b;
    Endpoint terminal(false, c, sensor, a.j, a, a),
        hub(true, c, sensor, b.j, b, b);
    std::vector<std::unique_ptr<ForwardingQueue>> forward;
    std::vector<std::unique_ptr<ForwardingQueue>> reverse;
    for (int i = 0; i < hops; ++i) {
      forward.push_back(std::make_unique<ForwardingQueue>(c.network));
      reverse.push_back(std::make_unique<ForwardingQueue>(c.network));
    }
    for (int i = 0; i < 1000; ++i) {
      roo_time::Uptime time = At(60000 * i);
      Packet p;
      Packet ack;
      Packet unused;
      ASSERT_TRUE(terminal.publishState(time, msg, Check::Now, p));
      ASSERT_EQ(p.size, 68u);
      for (auto& relay : forward) {
        ASSERT_TRUE(relay->receive(time, p));
        time += roo_time::Millis(15);
        ASSERT_TRUE(relay->poll(time, p));
      }
      ASSERT_TRUE(hub.receive(time, p, ack));
      ASSERT_EQ(ack.size, 48u);
      for (auto& relay : reverse) {
        ASSERT_TRUE(relay->receive(time, ack));
        time += roo_time::Millis(15);
        ASSERT_TRUE(relay->poll(time, ack));
      }
      terminal.receive(time, ack, unused);
      ASSERT_EQ(terminal.status(), RadioStatus::Recognized);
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
  State msg;
  msg.mutable_sensor()->set_aht20_humidity_percent(20);
  Packet p;
  EXPECT_FALSE(terminal.publishState(At(1), msg, Check::None, p));
}

// Verifies an explicitly configured one-minute check across a timer wake.
TEST(Endpoint, CustomCadenceAcrossSleep) {
  Credentials c{};
  Descriptor sensor;
  sensor.mutable_sensor();
  Memory memory;
  State msg;
  msg.mutable_sensor();
  Packet packet;
  Endpoint first(false, c, sensor, memory.j, memory, memory,
                 roo_time::Minutes(1));
  ASSERT_TRUE(first.publishState(At(10), msg, Check::IfDue, packet));
  auto kept = first.sleepSchedule(At(510));
  EXPECT_EQ(kept.remaining_ms, 59500u);
  Endpoint wake(false, c, sensor, memory.j, memory, memory,
                roo_time::Minutes(1));
  wake.resumeChecks(At(2), roo_time::Millis(4500), kept);
  Header header;
  ASSERT_TRUE(wake.publishState(At(55001), msg, Check::IfDue, packet));
  ASSERT_TRUE(Logical(c, packet, header));
  EXPECT_FALSE(header.check);
  ASSERT_TRUE(wake.publishState(At(55002), msg, Check::IfDue, packet));
  ASSERT_TRUE(Logical(c, packet, header));
  EXPECT_TRUE(header.check);
}

// Verifies that changing the interval preserves the active nonce reservation
// and that a manual probe restarts the configured interval.
TEST(Endpoint, ChangeCadenceAndRequestExplicitChecks) {
  Credentials c{};
  Descriptor sensor;
  sensor.mutable_sensor();
  Memory memory;
  State sample;
  sample.mutable_sensor();
  Packet packet;
  Header header;
  Endpoint first(false, c, sensor, memory.j, memory, memory);
  ASSERT_TRUE(first.publishState(At(0), sample, Check::IfDue, packet));
  auto retained = first.sleepSchedule(At(550));
  Endpoint manual(false, c, sensor, memory.j, memory, memory,
                  roo_time::Duration());
  manual.resumeChecks(At(0), roo_time::Millis(4450), retained);
  EXPECT_FALSE(manual.checkDue(At(300000)));
  ASSERT_TRUE(manual.publishState(At(300000), sample, Check::IfDue, packet));
  ASSERT_TRUE(Logical(c, packet, header));
  EXPECT_FALSE(header.check);
  EXPECT_EQ(header.sequence, 2u);
  ASSERT_TRUE(manual.publishState(At(300001), sample, Check::Now, packet));
  ASSERT_TRUE(Logical(c, packet, header));
  EXPECT_TRUE(header.check);
  retained = manual.sleepSchedule(At(300551));
  Endpoint longer(false, c, sensor, memory.j, memory, memory,
                  roo_time::Minutes(15));
  longer.resumeChecks(At(0), roo_time::Millis(4450), retained);
  EXPECT_TRUE(longer.checkDue(At(0)));
  ASSERT_TRUE(longer.publishState(At(0), sample, Check::IfDue, packet));
  ASSERT_TRUE(Logical(c, packet, header));
  EXPECT_EQ(header.sequence, 4u);
  EXPECT_TRUE(header.check);
  ASSERT_TRUE(longer.probe(At(1000), packet));
  retained = longer.sleepSchedule(At(1550));
  EXPECT_EQ(retained.remaining_ms, 899450u);
  Endpoint wake(false, c, sensor, memory.j, memory, memory,
                roo_time::Minutes(15));
  wake.resumeChecks(At(0), roo_time::Millis(4450), retained);
  EXPECT_FALSE(wake.checkDue(At(894999)));
  EXPECT_TRUE(wake.checkDue(At(895000)));
}

// Verifies one check per 60 five-second reports across deep-sleep resets.
TEST(Endpoint, ScheduledWakesConsumeOneReservationAndColdBootSkipsTheTail) {
  Credentials c{};
  Descriptor d;
  d.mutable_sensor();
  Memory memory;
  SleepSchedule retained{};
  State sample;
  sample.mutable_sensor();
  Packet packet;
  Header h;
  for (unsigned wake = 0; wake < 270; ++wake) {
    Endpoint sensor(false, c, d, memory.j, memory, memory);
    if (wake != 0) sensor.resumeChecks(At(0), roo_time::Millis(5000), retained);
    ASSERT_TRUE(sensor.publishState(At(0), sample, Check::IfDue, packet));
    ASSERT_TRUE(Logical(c, packet, h));
    EXPECT_EQ(h.sequence, wake + 1);
    EXPECT_EQ(h.check, wake % 60 == 0);
    retained = sensor.sleepSchedule(At(0));
  }
  EXPECT_EQ(memory.commits, 2u);
  retained.cursor--;  // Damaged RTC cursor within an otherwise valid lease.
  Endpoint cold(false, c, d, memory.j, memory, memory);
  cold.resumeChecks(At(0), roo_time::Millis(5000), retained);
  ASSERT_TRUE(cold.publishState(At(0), sample, Check::IfDue, packet));
  ASSERT_TRUE(Logical(c, packet, h));
  EXPECT_EQ(h.sequence, 513u);
  EXPECT_TRUE(h.check);
}

// Verifies submillisecond precision through retries and budget expiry.
TEST(Endpoint, PreciseDeadlines) {
  Credentials c;
  Descriptor role;
  role.mutable_repeater();
  Memory memory;
  Endpoint device(false, c, role, memory.j, memory, memory);
  Packet packet;
  const auto start = At(12) + roo_time::Micros(345);
  const auto budget = roo_time::Micros(160500);
  ASSERT_TRUE(device.probe(start, packet, budget));
  EXPECT_EQ(device.nextPoll(), start + roo_time::Millis(160));
  EXPECT_FALSE(device.poll(start + roo_time::Micros(159999), packet));
  ASSERT_TRUE(device.poll(start + roo_time::Millis(160), packet));
  EXPECT_EQ(device.nextPoll(), start + budget);
  EXPECT_FALSE(device.poll(start + budget, packet));
  EXPECT_EQ(device.status(), RadioStatus::Unconfirmed);
}

// Verifies that an invalid budget never starts a send or consumes a counter.
TEST(Endpoint, InvalidBudget) {
  Credentials c;
  Descriptor role;
  role.mutable_sensor();
  Memory memory;
  Endpoint device(false, c, role, memory.j, memory, memory);
  State sample;
  sample.mutable_sensor();
  Packet packet;
  for (auto budget : {roo_time::Micros(-1), roo_time::Duration(),
                      roo_time::Duration::Max()}) {
    EXPECT_FALSE(device.probe(At(1), packet, budget));
    EXPECT_FALSE(
        device.publishState(At(1), sample, Check::Now, packet, budget));
  }
  EXPECT_EQ(device.status(), RadioStatus::Idle);
  EXPECT_EQ(memory.commits, 0u);
}

// Verifies a fractional interval rounds up on save and a fractional sleep
// is subtracted at full precision on wake.
TEST(Endpoint, FractionalSleep) {
  Credentials c;
  Descriptor sensor;
  sensor.mutable_sensor();
  Memory memory;
  const auto interval = roo_time::Seconds(1) + roo_time::Micros(1500);
  Endpoint first(false, c, sensor, memory.j, memory, memory, interval);
  Packet packet;
  ASSERT_TRUE(first.probe(At(0), packet));
  auto retained = first.sleepSchedule(At(1000));
  EXPECT_EQ(retained.interval_ms, 1002u);
  EXPECT_EQ(retained.remaining_ms, 2u);
  Endpoint wake(false, c, sensor, memory.j, memory, memory, interval);
  wake.resumeChecks(At(4), roo_time::Micros(1250), retained);
  EXPECT_FALSE(wake.checkDue(At(4) + roo_time::Micros(749)));
  EXPECT_TRUE(wake.checkDue(At(4) + roo_time::Micros(750)));
}

// Verifies an impossible sleep duration discards the single-use checkpoint.
TEST(Endpoint, BackwardsSleepClock) {
  Credentials c;
  Descriptor sensor;
  sensor.mutable_sensor();
  Memory memory;
  Endpoint first(false, c, sensor, memory.j, memory, memory);
  Packet packet;
  ASSERT_TRUE(first.probe(At(0), packet));
  auto retained = first.sleepSchedule(At(1000));
  ASSERT_NE(retained.cursor, 0u);
  Endpoint wake(false, c, sensor, memory.j, memory, memory);
  wake.resumeChecks(At(0), roo_time::Micros(-1), retained);
  EXPECT_EQ(retained.cursor, 0u);
  EXPECT_TRUE(wake.checkDue(At(0)));
  ASSERT_TRUE(wake.probe(At(0), packet));
  Header header;
  ASSERT_TRUE(Logical(c, packet, header));
  EXPECT_EQ(header.sequence, 257u);
}

}  // namespace
}  // namespace radio
}  // namespace roo_comms
