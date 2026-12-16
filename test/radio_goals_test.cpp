#include <gtest/gtest.h>

#include <map>

#include "roo_comms/internal/endpoint.h"
#include "test/radio_test_time.h"

namespace roo_comms {
namespace radio {

namespace {

struct Sink : Delivery, JournalStore {
  Journal saved;
  Snapshot snapshot;
  unsigned deliveries = 0;
  unsigned powers = 0;
  unsigned applies = 0;
  bool working = true;
  std::map<uint32_t, Outcome> results;
  std::map<uint32_t, uint32_t> differences;
  bool save(const Journal& state) override {
    saved = state;
    return true;
  }
  bool apply(uint32_t outputs) override {
    ++applies;
    return working;
  }
  void deliver(uint32_t id, const Snapshot& s) override {
    EXPECT_EQ(id, saved.last_state);
    snapshot = s;
    ++deliveries;
  }
  PowerState powerState() override { return {true, true, 3300, 0}; }
  void powerStateReceived(uint32_t generation, uint32_t id,
                          const PowerState& power) override {
    EXPECT_EQ(saved.generation, generation);
    EXPECT_EQ(saved.last_state, id);
    ++powers;
  }
  void plugMeasurements(roo::comms::SmartPlugState& state) override {
    state.set_power_watts(0);
    state.set_energy_wh(UINT64_MAX);
  }
  void commandFinished(uint32_t id, Outcome result, uint32_t remaining,
                       uint32_t different) override {
    EXPECT_EQ(results.count(id), 0u);
    results[id] = result;
    differences[id] = different;
  }
};

Command Relay(uint32_t mask, uint32_t outputs) {
  Command c;
  c.mutable_relay()->set_mask(mask);
  c.mutable_relay()->set_outputs(outputs);
  return c;
}

// Verifies custom sensors and actuators use the same receipt and retry logic.
TEST(CommandGoals, CustomTelemetryAndOutputs) {
  Descriptor d;
  auto* type = d.mutable_custom();
  type->set_type(1024);
  char bytes[128] = {};
  type->set_config(bytes, 48);
  auto decode = [&](uint8_t flags, Profile& p) {
    uint8_t data[64];
    size_t size;
    return roo_pb::Serialize(d, data, sizeof(data), size) ==
               roo_pb::Status::kOk &&
           DecodeProfile(data, size, flags, p);
  };
  Profile p;
  ASSERT_TRUE(decode(kPower, p));
  Snapshot sample;
  sample.state.mutable_custom()->set_payload(bytes, sizeof(bytes));
  Body body;
  size_t size;
  ASSERT_TRUE(EncodeState(p, sample, body, size));
  Snapshot decoded;
  ASSERT_TRUE(DecodeState(p, body, size, decoded));
  EXPECT_EQ(decoded.state.custom().payload().size(), 128u);
  sample.state.mutable_custom()->set_outputs(0);
  EXPECT_FALSE(EncodeState(p, sample, body, size));
  type->set_type(1023);
  EXPECT_FALSE(decode(kPower, p));
  type->set_type(4096);
  type->set_port_count(9);
  EXPECT_FALSE(decode(kActuator, p));
  type->set_port_count(2);
  EXPECT_FALSE(decode(kPower, p));
  ASSERT_TRUE(decode(kActuator | kPower, p));
  Credentials c;
  Sink a;
  struct Measurements : Sink {
    void customMeasurements(roo::comms::CustomState& s) override {
      s.set_payload("x");
      s.set_outputs(0);
    }
  } b;
  Endpoint hub(true, c, p, a.saved, a, a);
  Endpoint device(false, c, p, b.saved, b, b);
  Packet request;
  Packet response;
  Packet unused;
  Command cmd;
  auto* write = cmd.mutable_custom();
  write->set_mask(4);
  write->set_outputs(2);
  EXPECT_EQ(hub.command(At(0), cmd, request), 0u);
  write->set_mask(2);
  ASSERT_EQ(hub.command(At(0), cmd, request), 1u);
  ASSERT_TRUE(device.receive(At(1), request, response));
  unsigned count = b.applies;
  ASSERT_TRUE(hub.poll(At(160), request));
  ASSERT_TRUE(device.receive(At(161), request, response));
  EXPECT_EQ(b.applies, count);
  hub.receive(At(162), response, unused);
  EXPECT_EQ(a.results.at(1), Outcome::Satisfied);
  EXPECT_EQ(a.snapshot.state.custom().outputs(), 2u);
  ASSERT_EQ(a.snapshot.state.custom().payload().size(), 1u);
  EXPECT_EQ(a.snapshot.state.custom().payload().data()[0], 'x');
  EXPECT_EQ(a.snapshot.power.battery_mv, 3300);
}

// Verifies an unapplied local target survives reboot and blocks a newer
// remote write until reconciliation, even with no previous Command.
TEST(CommandGoals, ReconcileBeforeFirstCommand) {
  Credentials c;
  Descriptor d;
  d.mutable_relay()->set_port_count(2);
  Sink a;
  Sink b;
  Endpoint hub(true, c, d, a.saved, a, a);
  Endpoint relay(false, c, d, b.saved, b, b);
  Packet request;
  Packet response;
  ASSERT_TRUE(relay.restoreOutputs());
  b.working = false;
  EXPECT_FALSE(relay.setLocalOutputs(At(0), 2, Check::None, response));
  ASSERT_EQ(b.saved.outputs, 2u);
  ASSERT_EQ(b.saved.ack_id, 0u);
  ASSERT_EQ(hub.command(At(1), Relay(1, 1), request), 1u);
  EXPECT_FALSE(relay.receive(At(2), request, response));
  EXPECT_EQ(b.saved.ack_id, 0u);
  EXPECT_EQ(b.saved.outputs, 2u);
  b.working = true;
  Endpoint reboot(false, c, d, b.saved, b, b);
  ASSERT_TRUE(reboot.restoreOutputs());
  ASSERT_TRUE(reboot.receive(At(3), request, response));
  EXPECT_EQ(b.saved.ack_id, 1u);
  EXPECT_EQ(b.saved.outputs, 3u);
  State wrong;
  wrong.mutable_binary_sensor()->set_active(true);
  EXPECT_FALSE(reboot.publishState(At(4), wrong, Check::None, response));
}

// Verifies eight disjoint writes and a read against one covering State,
// supersession, partial mismatches and exclusion of expired operations.
TEST(CommandGoals, Coverage) {
  Credentials c;
  Descriptor d;
  d.mutable_relay()->set_port_count(8);
  Sink a;
  Sink b;
  Endpoint hub(true, c, d, a.saved, a, a);
  Endpoint relay(false, c, d, b.saved, b, b);
  Packet p;
  Packet response;
  Packet unused;
  for (unsigned i = 0; i < 8; ++i) {
    EXPECT_EQ(hub.command(At(0), Relay(1 << i, 1 << i), p), i + 1);
  }
  ASSERT_EQ(hub.command(At(0), Relay(0, 0), p), 9u);
  ASSERT_TRUE(relay.receive(At(1), p, response));
  hub.receive(At(2), response, unused);
  ASSERT_EQ(a.results.size(), 9u);
  EXPECT_EQ(a.results.at(9), Outcome::Satisfied);
  for (unsigned i = 0; i < 8; ++i) EXPECT_EQ(a.differences.at(i + 1), 1u << i);
  ASSERT_EQ(hub.command(At(10), Relay(3, 3), p), 10u);
  ASSERT_EQ(hub.command(At(11), Relay(2, 0), p), 11u);
  ASSERT_EQ(hub.command(At(12), Relay(2, 2), p), 12u);
  EXPECT_EQ(a.results.at(11), Outcome::Superseded);
  ASSERT_TRUE(hub.poll(At(180), p));
  ASSERT_FALSE(hub.poll(At(181), unused));
  ASSERT_TRUE(relay.receive(At(182), p, response));
  hub.receive(At(183), response, unused);
  EXPECT_EQ(a.differences.at(10), 1u);
  EXPECT_EQ(a.results.at(12), Outcome::Satisfied);
  ASSERT_EQ(hub.command(At(200), Relay(0, 0), p, roo_time::Millis(20)), 13u);
  ASSERT_TRUE(relay.receive(At(201), p, response));
  hub.receive(At(220), response, unused);
  EXPECT_EQ(a.results.at(13), Outcome::Unconfirmed);
  EXPECT_EQ(a.snapshot.ack_id, 13u);
}

// Verifies a local override and lost response during an independent check.
// A retry cannot reapply the switch or complete an expired membership check.
TEST(CommandGoals, LocalPlugOverride) {
  Credentials c;
  Profile p;
  uint8_t bytes[] = {50, 4, 24, 1, 32, 1};
  ASSERT_TRUE(DecodeProfile(bytes, 6, 3, p));
  Sink a;
  Sink b;
  Endpoint hub(true, c, p, a.saved, a, a);
  Endpoint plug(false, c, p, b.saved, b, b);
  Packet checked;
  Packet ack;
  Packet request;
  Packet state;
  Packet unused;
  ASSERT_TRUE(plug.setLocalOutputs(At(0), 0, Check::Now, checked));
  ASSERT_TRUE(hub.receive(At(1), checked, ack));
  EXPECT_EQ(a.snapshot.ack_id, 0u);
  Command cmd;
  cmd.mutable_smart_plug()->set_on(true);
  ASSERT_EQ(hub.command(At(2), cmd, request), 2u);
  ASSERT_TRUE(plug.receive(At(3), request, state));
  EXPECT_EQ(b.saved.outputs, 1u);
  ASSERT_TRUE(plug.setLocalOutputs(At(4), 0, Check::None, state));
  ASSERT_TRUE(hub.poll(At(162), request));
  ASSERT_TRUE(plug.receive(At(163), request, state));
  EXPECT_EQ(b.saved.outputs, 0u);
  EXPECT_EQ(plug.status(), RadioStatus::Pending);
  hub.receive(At(164), state, unused);
  hub.receive(At(165), state, unused);
  EXPECT_EQ(a.results.at(2), Outcome::Mismatch);
  EXPECT_EQ(a.powers, 2u);
  EXPECT_EQ(a.snapshot.power.battery_percent, 0);
  EXPECT_EQ(a.snapshot.state.smart_plug().energy_wh(), UINT64_MAX);
  EXPECT_EQ(a.snapshot.state.smart_plug().power_watts(), 0);
  plug.receive(At(166), ack, unused);
  EXPECT_EQ(plug.recognizedAt(), At(166));
}

// Verifies an unknown role can report power and check membership without
// a typed delivery. Replays across restart and malformed fields stay silent.
TEST(CommandGoals, UnknownPower) {
  Credentials c;
  Profile p;
  uint8_t role[] = {130, 1, 0};
  ASSERT_TRUE(DecodeProfile(role, 3, 1, p));
  Sink sink;
  Endpoint hub(true, c, p, sink.saved, sink, sink);
  Header h{Kind::State, 0, 0, true, c.member.id, 1};
  Body body{255, 255, 255, 130, 1, 0};
  Packet packet;
  Packet reply;
  ASSERT_TRUE(Seal(c.network, c.member, h, body.data(), 8, nullptr, packet));
  ASSERT_TRUE(hub.receive(At(1), packet, reply));
  Endpoint reboot(true, c, p, sink.saved, sink, sink);
  reboot.receive(At(2), packet, reply);
  body[2] = 101;
  h.sequence = 2;
  ASSERT_TRUE(Seal(c.network, c.member, h, body.data(), 8, nullptr, packet));
  EXPECT_FALSE(reboot.receive(At(3), packet, reply));
  EXPECT_EQ(sink.powers, 1u);
  EXPECT_EQ(sink.deliveries, 0u);
  EXPECT_EQ(reboot.command(At(4), Relay(1, 1), packet), 0u);
}

}  // namespace
}  // namespace radio
}  // namespace roo_comms
