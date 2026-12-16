#include <gtest/gtest.h>

#include "radio_test_blobs.h"
#include "roo_comms/radio/hub_universe.h"
#include "roo_transceivers/remote/server.h"

namespace roo_comms {
namespace radio {
namespace {

namespace tx = roo_transceivers;

struct Radio : Link {
  uint64_t now() const override { return 100; }
  uint8_t first() const override { return 1; }
  uint8_t count() const override { return 3; }
  Address address() const override { return {1}; }
  bool tune(uint8_t channel) override { return channel == 3; }
  void setTimer(uint64_t) override {}

  bool send(const Address&, const Packet& packet) override {
    sent.push_back(packet);
    return true;
  }

  void deliver(const Packet& packet) {
    received(now(), 0, Address{2}, Address{255, 255, 255, 255, 255, 255}, 3,
             packet);
  }

  std::vector<Packet> sent;
};

struct Events : HubEvents {
  void state(const Address&, uint32_t, const uint32_t*, const PowerState&,
             const State&) override {
    ++samples;
  }

  void commandFinished(const Address&, uint32_t, Outcome result, uint32_t,
                       uint32_t) override {
    outcome = result;
  }

  int samples = 0;
  Outcome outcome = Outcome::Unconfirmed;
};

struct Listener : tx::EventListener {
  void devicesChanged() override { ++catalogs; }
  void newReadingsAvailable() override { ++samples; }

  int catalogs = 0;
  int samples = 0;
};

struct Channel : tx::UniverseServerChannel, tx::Executor {
  void execute(std::function<void()> task) override { task(); }

  void registerClientMessageCallback(ClientMessageCb cb) override {
    receive = cb;
  }

  void sendServerMessage(const tx::ServerMessage& message) override {
    if (message.has_device_added()) ++devices;
    if (message.has_reading()) ++readings;
  }

  ClientMessageCb receive;
  int devices = 0;
  int readings = 0;
};

class HubUniverseTest : public ::testing::Test {
 protected:
  void SetUp() override { ASSERT_TRUE(registry.createHub(3)); }

  // Provision an enrollment and retain its terminal-side key for the test.
  void install(const Descriptor& role, uint8_t flags = 0, uint8_t pairing = 2) {
    Entry entry;
    entry.hub = link.address();
    entry.device = Address{2};
    entry.channel = 3;
    entry.capabilities = flags;
    entry.credentials.network = registry.identity().network;
    entry.credentials.member.id[0] = pairing;
    size_t size;
    ASSERT_EQ(roo_pb::Serialize(role, entry.descriptor.data(),
                                entry.descriptor.size(), size),
              roo_pb::Status::kOk);
    entry.descriptor_size = size;
    ASSERT_TRUE(entry.profile(profile));
    ASSERT_TRUE(registry.install(entry, pairing != 2));
    credentials = entry.credentials;
    ASSERT_TRUE(universe.station().begin());
  }

  // Build a real encrypted state packet so reports go through replay checks.
  void report(const Snapshot& snapshot, uint32_t sequence, Packet& packet) {
    Body body;
    size_t size;
    ASSERT_TRUE(EncodeState(profile, snapshot, body, size));
    Header header{Kind::State, 0, 0, false, credentials.member.id, sequence};
    ASSERT_TRUE(Seal(credentials.network, credentials.member, header,
                     body.data(), size, nullptr, packet));
    link.deliver(packet);
  }

  // Inspect the operation as the enrolled terminal would receive it.
  void lastCommand(Command& command, Header& header) {
    ASSERT_FALSE(link.sent.empty());
    const Packet& packet = link.sent.back();
    Body body;
    ASSERT_TRUE(Open(credentials.network, credentials.member, packet, nullptr,
                     header, body));
    ASSERT_EQ(header.kind, Kind::Command);
    ASSERT_TRUE(DecodeCommand(profile, body, packet.size - 40, command));
  }

  testing::MemoryBlobs blobs;
  Registry registry{blobs};
  Radio link;
  Events events;
  HubUniverse universe{registry, link, events};
  tx::DeviceLocator device{"roo", "02-00-00-00-00-00"};
  Credentials credentials{};
  Profile profile;
};

// Verifies legacy sensor names, authenticated updates and cache invalidation
// on replacement at the same address.
TEST_F(HubUniverseTest, SensorSnapshots) {
  Listener listener;
  universe.addEventListener(&listener);
  universe.addEventListener(&listener);
  Descriptor role;
  role.mutable_sensor()->set_has_aht20(true);
  role.mutable_sensor()->set_has_bmp280(true);
  role.mutable_sensor()->set_temperature_probe_count(1);
  install(role, kPower);
  EXPECT_EQ(listener.catalogs, 1);
  EXPECT_EQ(universe.deviceCount(), 1u);
  EXPECT_FALSE(universe.forEachDevice([&](const tx::DeviceLocator& locator) {
    EXPECT_EQ(locator, device);
    return false;
  }));
  tx::Descriptor descriptor;
  ASSERT_TRUE(universe.getDeviceDescriptor(device, descriptor));
  EXPECT_EQ(descriptor.sensors_size(), 7u);
  EXPECT_EQ(descriptor.actuators_size(), 0u);
  tx::SensorLocator humidity(device, "aht20_humidity");
  EXPECT_TRUE(universe.read(humidity).isInitial());
  universe.requestUpdate();
  EXPECT_TRUE(link.sent.empty());

  Snapshot sample;
  sample.power = {true, true, 3675, 65};
  sample.state.mutable_sensor()->add_probe_temperatures_celsius(21);
  sample.state.mutable_sensor()->set_aht20_humidity_percent(45);
  sample.state.mutable_sensor()->set_bmp280_pressure_pa(100100);
  Packet packet;
  report(sample, 1, packet);
  link.deliver(packet);
  packet.bytes[packet.size - 1] ^= 1;
  link.deliver(packet);
  EXPECT_EQ(events.samples, 1);
  EXPECT_EQ(listener.samples, 1);
  EXPECT_EQ(universe.read(humidity).value(), 45);
  EXPECT_EQ(universe.read({device, "bmp280_pressure"}).value(), 100100);
  EXPECT_EQ(universe.read({device, "probe_1"}).value(), 21);
  EXPECT_FLOAT_EQ(universe.read({device, "battery_voltage"}).value(), 3.675f);
  EXPECT_TRUE(universe.read({device, "probe_2"}).isInitial());

  universe.removeEventListener(&listener);
  sample.state.mutable_sensor()->clear_aht20_humidity_percent();
  report(sample, 2, packet);
  EXPECT_TRUE(universe.read(humidity).isUnknown());
  EXPECT_EQ(listener.samples, 1);
  install(role, kPower, 3);
  EXPECT_TRUE(universe.read({device, "probe_1"}).isInitial());
  ASSERT_TRUE(universe.station().remove(Address{2}));
  EXPECT_FALSE(universe.getDeviceDescriptor(device, descriptor));
  EXPECT_EQ(listener.catalogs, 1);
}

// Verifies the remote server can enumerate, command and observe a relay.
// A queued write alone must never change the reading.
TEST_F(HubUniverseTest, RemoteRelay) {
  Descriptor role;
  role.mutable_relay()->set_port_count(2);
  install(role, kActuator);
  Channel channel;
  tx::UniverseServer server(universe, channel, channel);
  server.begin();
  tx::ClientMessage message;
  message.mutable_request_state();
  channel.receive(message);
  EXPECT_EQ(channel.devices, 1);
  EXPECT_FALSE(universe.write({device, "relay_3"}, 1));
  EXPECT_FALSE(universe.write({device, "relay_2"}, 0.5f));
  EXPECT_FALSE(
      universe.write({"other", device.device_id().view(), "relay_2"}, 1));
  EXPECT_TRUE(link.sent.empty());

  auto* write = message.mutable_write();
  write->set_device_locator_schema("roo");
  write->set_device_locator_id(device.device_id().view());
  write->set_device_locator_actuator_id("relay_2");
  write->set_value(1);
  channel.receive(message);
  Command command;
  Header header{};
  lastCommand(command, header);
  EXPECT_EQ(command.relay().mask(), 2u);
  EXPECT_EQ(command.relay().outputs(), 2u);
  const size_t before_refresh = link.sent.size();
  universe.requestUpdate();
  EXPECT_EQ(link.sent.size(), before_refresh);
  EXPECT_TRUE(universe.read({device, "relay_2"}).isInitial());

  Snapshot sample;
  sample.has_ack = true;
  sample.ack_id = header.sequence;
  sample.state.mutable_relay()->set_outputs(2);
  Packet packet;
  report(sample, 1, packet);
  EXPECT_EQ(events.outcome, Outcome::Satisfied);
  EXPECT_EQ(universe.read({device, "relay_2"}).value(), 1);
  EXPECT_EQ(channel.readings, 1);

  message.mutable_request_update();
  channel.receive(message);
  lastCommand(command, header);
  EXPECT_EQ(command.relay().mask(), 0u);
  EXPECT_EQ(command.relay().outputs(), 0u);
  ASSERT_TRUE(universe.station().reset());
  EXPECT_EQ(universe.deviceCount(), 0u);
}

// Verifies reads leave an outlet untouched and energy follows the Universe
// unit convention.
TEST_F(HubUniverseTest, SmartPlug) {
  Descriptor role;
  role.mutable_smart_plug()->set_measures_energy(true);
  install(role, kActuator);
  Snapshot sample;
  sample.has_ack = true;
  sample.state.mutable_smart_plug()->set_on(true);
  sample.state.mutable_smart_plug()->set_energy_wh(2);
  Packet packet;
  report(sample, 1, packet);
  EXPECT_EQ(universe.read({device, "energy"}).value(), 7200);
  EXPECT_FALSE(universe.write({device, "energy"}, 1));
  universe.requestUpdate();
  Command command;
  Header header{};
  lastCommand(command, header);
  EXPECT_TRUE(command.has_smart_plug());
  EXPECT_FALSE(command.smart_plug().has_on());
  ASSERT_TRUE(universe.write({device, "on"}, 0));
  lastCommand(command, header);
  EXPECT_TRUE(command.smart_plug().has_on());
  EXPECT_FALSE(command.smart_plug().on());
}

// Verifies a repeater never appears as a transceiver, even when it replaces
// a supported device at the same address.
TEST_F(HubUniverseTest, BinarySensorReplacedByRepeater) {
  Descriptor role;
  role.mutable_binary_sensor();
  install(role);
  Snapshot sample;
  sample.state.mutable_binary_sensor()->set_active(false);
  Packet packet;
  report(sample, 1, packet);
  EXPECT_EQ(universe.read({device, "active"}).value(), 0);
  EXPECT_FALSE(universe.write({device, "active"}, 1));
  role.mutable_repeater();
  install(role, 0, 3);
  EXPECT_EQ(universe.deviceCount(), 0u);
  EXPECT_TRUE(universe.read({device, "active"}).isInitial());
}

}  // namespace
}  // namespace radio
}  // namespace roo_comms
