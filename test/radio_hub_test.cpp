#include <esp_wifi.h>
#include <gtest/gtest.h>
#include <nvs_flash.h>

#include <utility>

#include "radio_test_blobs.h"
#include "roo_comms/hub/hub.h"
#include "roo_comms/hub/pairing_input.h"
#include "roo_transceivers/remote/server.h"
#include "test/radio_test_time.h"

namespace roo_comms {
namespace radio {

namespace {

namespace tx = roo_transceivers;

struct Radio : Link {
  roo_time::Uptime now() const override { return clock; }
  uint8_t first() const override { return 1; }
  uint8_t count() const override { return 3; }
  Address address() const override { return {1}; }
  bool tune(uint8_t channel) override { return channel == 3; }
  void setTimer(roo_time::Uptime due) override { alarm = due; }

  // Dispatch one alarm, allowing deliberate scheduler delays.
  void fireAt(roo_time::Uptime time) {
    ASSERT_NE(alarm, roo_time::Uptime::Max());
    ASSERT_GE(time, alarm);
    clock = time;
    alarm = roo_time::Uptime::Max();
    timerExpired(clock);
  }

  bool send(const Address&, const Packet& packet) override {
    sent.push_back(packet);
    return send_ok;
  }

  bool sendAndWait(const Address& target, const Packet& packet,
                   roo_time::Duration timeout) override {
    ++waits;
    EXPECT_GT(timeout, roo_time::Duration());
    EXPECT_LE(timeout, roo_time::Millis(100));
    return send(target, packet) && transmit_ok;
  }

  void deliver(const Packet& packet) {
    received(now(), roo_time::WallTime::Unset(), Address{2},
             Address{255, 255, 255, 255, 255, 255}, 3, packet);
  }

  roo_time::Uptime clock = At(100);
  roo_time::Uptime alarm = roo_time::Uptime::Max();
  bool send_ok = true;
  int waits = 0;
  bool transmit_ok = true;
  std::vector<Packet> sent;
};

struct Events : HubEvents {
  void state(const Address&, uint32_t, const Snapshot&) override { ++samples; }

  void commandFinished(const Address&, CommandId, Outcome result, uint32_t,
                       uint32_t) override {
    ++finished;
    outcome = result;
  }

  int samples = 0;
  unsigned finished = 0;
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

class HubTest : public ::testing::Test {
 protected:
  explicit HubTest(HubDeviceFactory factory = MakeHubDevice,
                   HubOptions options = {})
      : universe(registry, link, events, options, std::move(factory)) {}

  void SetUp() override { ASSERT_TRUE(registry.createHub(3)); }

  // Provision an enrollment and retain its terminal-side key for the test.
  void install(const Descriptor& role, uint8_t flags = 0, uint8_t pairing = 2,
               Address address = Address{2}) {
    Entry entry;
    entry.hub = link.address();
    entry.device = address;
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
    ASSERT_TRUE(registry.install(entry, registry.device(address) != nullptr));
    credentials = entry.credentials;
    ASSERT_TRUE(universe.begin());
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
  Hub universe;
  tx::DeviceLocator device{"roo", "02-00-00-00-00-00"};
  Credentials credentials{};
  Profile profile;
};

// Verifies existing callers get no idle alarm and invalid timing fails startup.
TEST_F(HubTest, PollingIsOptIn) {
  Descriptor role;
  role.mutable_relay()->set_port_count(4);
  install(role, kActuator);
  EXPECT_EQ(link.alarm, roo_time::Uptime::Max());

  Radio other;
  HubOptions options;
  options.poll_interval = roo_time::Millis(1500);
  Hub invalid(registry, other, events, options);
  EXPECT_FALSE(invalid.begin());
  EXPECT_EQ(other.alarm, roo_time::Uptime::Max());
}

HubOptions PollingOptions() {
  HubOptions options;
  options.poll_interval = roo_time::Seconds(2);
  options.poll_jitter_percent = 0;
  return options;
}

class PollingHubTest : public HubTest {
 protected:
  PollingHubTest() : HubTest(MakeHubDevice, PollingOptions()) {}

  void reply(uint32_t sequence) {
    Command command;
    Header header{};
    lastCommand(command, header);
    ASSERT_TRUE(command.has_relay());
    EXPECT_EQ(command.relay().mask(), 0u);
    EXPECT_EQ(command.relay().outputs(), 0u);
    Snapshot sample;
    sample.has_ack = true;
    sample.ack_id = header.sequence;
    sample.state.mutable_relay()->set_outputs(2);
    Packet packet;
    report(sample, sequence, packet);
    EXPECT_EQ(events.outcome, Outcome::Satisfied);
  }
};

// Verifies interactive reads and authenticated replies preserve the poll clock.
// A timeout leaves the last observation intact even after both retries.
TEST_F(PollingHubTest, IndependentRefresh) {
  Descriptor role;
  role.mutable_relay()->set_port_count(4);
  install(role, kActuator);
  const roo_time::Uptime first = link.alarm;
  EXPECT_GE(first, link.now());
  EXPECT_LT(first, link.now() + roo_time::Seconds(2));

  universe.requestUpdate();
  ASSERT_EQ(link.sent.size(), 1u);
  reply(1);
  EXPECT_EQ(link.alarm, first);
  const tx::SensorLocator port(device, "relay_2");
  const roo_time::Uptime previous = universe.read(port).time();
  link.fireAt(first);
  ASSERT_EQ(link.sent.size(), 2u);
  universe.requestUpdate();
  EXPECT_EQ(link.sent.size(), 2u);
  reply(2);
  EXPECT_EQ(events.samples, 2);
  EXPECT_EQ(universe.read(port).value(), 1);
  const roo_time::Uptime received = universe.read(port).time();
  EXPECT_GT(received, previous);
  EXPECT_EQ(link.alarm, first + roo_time::Seconds(2));

  link.fireAt(link.alarm);
  for (int i = 0; i < 3; ++i) link.fireAt(link.alarm);
  EXPECT_EQ(link.sent.size(), 5u);
  EXPECT_EQ(link.waits, 0);
  EXPECT_EQ(events.outcome, Outcome::Unconfirmed);
  EXPECT_EQ(universe.read(port).time(), received);
  EXPECT_EQ(link.alarm, first + roo_time::Seconds(4));
}

// Verifies late timers consume one opportunity per turn, in peer order for
// ties. A pending write protects only its own peer and survives the poll.
TEST_F(PollingHubTest, PairingAndBusyPeer) {
  Descriptor role;
  role.mutable_relay()->set_port_count(2);
  install(role, kActuator);
  install(role, kActuator, 4, Address{4});
  ASSERT_TRUE(universe.openPairing());
  // Both are overdue. Skipping both at the same time aligns their next polls.
  link.fireAt(At(10000));
  link.fireAt(At(10000));
  EXPECT_TRUE(link.sent.empty());
  universe.cancelPairing();
  ASSERT_EQ(link.alarm, At(12000));

  link.clock = At(12000);
  ASSERT_TRUE(universe.write({device, "relay_1"}, 1));
  link.fireAt(At(12000));
  EXPECT_EQ(link.sent.size(), 1u);
  ASSERT_EQ(link.alarm, At(12000));
  link.fireAt(At(12000));
  ASSERT_EQ(link.sent.size(), 2u);
  Command command;
  Header header{};
  lastCommand(command, header);
  EXPECT_EQ(header.pairing, credentials.member.id);
  EXPECT_EQ(command.relay().mask(), 0u);
  EXPECT_EQ(events.finished, 0u);
  EXPECT_EQ(link.alarm, At(12160));

  ASSERT_TRUE(universe.remove(Address{2}));
  reply(1);
  EXPECT_EQ(link.alarm, At(14000));
  ASSERT_TRUE(universe.reset());
  EXPECT_EQ(link.alarm, roo_time::Uptime::Max());
}

// Verifies the standard plug read leaves 'on' absent, and a local send
// failure consumes the opportunity without immediate retry or catch-up.
TEST_F(PollingHubTest, FailedPlugRead) {
  Descriptor role;
  role.mutable_smart_plug();
  install(role, kActuator);
  link.send_ok = false;
  link.fireAt(At(15000));
  ASSERT_EQ(link.sent.size(), 1u);
  EXPECT_EQ(events.outcome, Outcome::LocalError);
  EXPECT_EQ(link.alarm, At(17000));
  Command command;
  Header header{};
  lastCommand(command, header);
  ASSERT_TRUE(command.has_smart_plug());
  EXPECT_FALSE(command.smart_plug().has_on());

  link.send_ok = true;
  link.fireAt(At(17000));
  ASSERT_TRUE(universe.write({device, "on"}, 1));
  EXPECT_EQ(link.sent.size(), 3u);
  ASSERT_TRUE(universe.remove(Address{2}));
  EXPECT_EQ(link.alarm, roo_time::Uptime::Max());
}

// Verifies restart and replacement discard retired deadlines and only the
// current pairing receives a read. Sensors and repeaters get no alarms.
TEST_F(PollingHubTest, EnrollmentLifetime) {
  Descriptor role;
  role.mutable_relay()->set_port_count(2);
  install(role, kActuator);
  link.clock = At(10000);
  ASSERT_TRUE(universe.begin());
  EXPECT_GE(link.alarm, At(10000));
  EXPECT_LT(link.alarm, At(12000));

  link.clock = At(20000);
  install(role, kActuator, 3);
  EXPECT_GE(link.alarm, At(20000));
  EXPECT_LT(link.alarm, At(22000));
  link.fireAt(link.alarm);
  reply(1);
  role.mutable_binary_sensor();
  install(role, 0, 4);
  EXPECT_EQ(link.alarm, roo_time::Uptime::Max());
  role.mutable_repeater();
  install(role, 0, 5);
  EXPECT_EQ(link.alarm, roo_time::Uptime::Max());
}

// Verifies legacy sensor names, authenticated updates and cache invalidation
// on replacement at the same address.
TEST_F(HubTest, SensorSnapshots) {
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
  ASSERT_TRUE(universe.remove(Address{2}));
  EXPECT_FALSE(universe.getDeviceDescriptor(device, descriptor));
  EXPECT_EQ(listener.catalogs, 1);
}

// Verifies the remote server can enumerate, command and observe a relay.
// A queued write alone must never change the reading.
TEST_F(HubTest, RemoteRelay) {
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
  EXPECT_EQ(link.waits, 1);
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
  EXPECT_EQ(link.waits, 1);
  EXPECT_EQ(command.relay().mask(), 0u);
  EXPECT_EQ(command.relay().outputs(), 0u);
  ASSERT_TRUE(universe.reset());
  EXPECT_EQ(universe.deviceCount(), 0u);
}

// Verifies the public factory rejects out-of-range profiles even if the
// caller constructs them directly.
TEST(HubDeviceFactory, RejectsInvalidPortCounts) {
  Profile profile;
  profile.role = 2;
  profile.descriptor.mutable_sensor()->set_temperature_probe_count(7);
  EXPECT_EQ(MakeHubDevice({}, profile), nullptr);
  profile.role = 3;
  profile.descriptor.mutable_relay()->set_port_count(9);
  EXPECT_EQ(MakeHubDevice({}, profile), nullptr);
}

// Verifies reads leave an outlet untouched and energy follows the Universe
// unit convention.
TEST_F(HubTest, SmartPlug) {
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
  auto adapter = MakeHubDevice({}, profile);
  ASSERT_NE(adapter, nullptr);
  ASSERT_TRUE(adapter->makeUpdate(command));
  EXPECT_FALSE(command.smart_plug().has_on());
  link.transmit_ok = false;
  EXPECT_FALSE(universe.write({device, "on"}, 1));
  EXPECT_EQ(events.outcome, Outcome::LocalError);
}

// Verifies a repeater never appears as a transceiver, even when it replaces
// a supported device at the same address.
TEST_F(HubTest, BinarySensorReplacedByRepeater) {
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

// A one-byte temperature report and one remotely controlled switch.
class Thermostat : public HubDevice {
 public:
  void getDescriptor(tx::Descriptor& descriptor) const override {
    auto* sensor = descriptor.add_sensors();
    sensor->set_id("temperature");
    sensor->set_quantity(tx::Quantity::kTemperature);
    auto* actuator = descriptor.add_actuators();
    actuator->set_id("heater");
    actuator->set_quantity(tx::Quantity::kBinaryState);
  }

  tx::Measurement read(const tx::SensorId& id) const override {
    return id == "temperature" ? reading_ : tx::Measurement{};
  }

  bool update(const PowerState&, const State& sample,
              roo_time::Uptime time) override {
    const auto& payload = sample.custom().payload();
    if (payload.size() != 1) return false;
    reading_ = tx::Measurement(tx::Quantity::kTemperature, time,
                               static_cast<uint8_t>(payload.data()[0]));
    return true;
  }

  bool makeWrite(const tx::ActuatorId& id, float value,
                 Command& out) const override {
    if (id != "heater" || (value != 0 && value != 1)) return false;
    out.mutable_custom()->set_mask(1);
    out.mutable_custom()->set_outputs(value == 1 ? 1 : 0);
    return true;
  }

 private:
  tx::Measurement reading_;
};

Descriptor ThermostatRole() {
  Descriptor role;
  auto* custom = role.mutable_custom();
  custom->set_type(1024);
  custom->set_config("C");
  custom->set_port_count(1);
  return role;
}

// Verifies hidden devices never send reads or retain a recurring alarm.
TEST_F(PollingHubTest, HiddenActuator) {
  install(ThermostatRole(), kActuator);
  link.fireAt(link.alarm);
  EXPECT_TRUE(link.sent.empty());
  EXPECT_EQ(link.alarm, roo_time::Uptime::Max());
}

class PollAdapter : public Thermostat {
 public:
  explicit PollAdapter(const Command& command) : command_(command) {}

  bool makeUpdate(Command& out) const override {
    out = command_;
    return true;
  }

 private:
  Command command_;
};

class PollAdapterTest : public HubTest {
 protected:
  PollAdapterTest()
      : HubTest(
            [this](const Address&, const Profile&) {
              return std::make_unique<PollAdapter>(read);
            },
            PollingOptions()) {}

  Command read;
};

// Verifies custom adapters can request a snapshot without changing outputs.
TEST_F(PollAdapterTest, CustomRead) {
  read.mutable_custom()->set_mask(0);
  read.mutable_custom()->set_outputs(0);
  install(ThermostatRole(), kActuator);
  link.fireAt(link.alarm);
  Command command;
  Header header{};
  lastCommand(command, header);
  ASSERT_TRUE(command.has_custom());
  EXPECT_EQ(command.custom().mask(), 0u);
  EXPECT_EQ(command.custom().outputs(), 0u);
}

// Verifies even a valid OFF command from a faulty adapter disables background
// polling without sending a write, for each supported actuator type.
TEST_F(PollAdapterTest, RejectWrites) {
  read.mutable_custom()->set_mask(1);
  read.mutable_custom()->set_outputs(0);
  install(ThermostatRole(), kActuator);
  link.fireAt(link.alarm);
  EXPECT_EQ(link.alarm, roo_time::Uptime::Max());

  Descriptor role;
  role.mutable_smart_plug();
  read.mutable_smart_plug()->set_on(false);
  install(role, kActuator, 3);
  link.fireAt(link.alarm);
  EXPECT_EQ(link.alarm, roo_time::Uptime::Max());

  role.mutable_relay()->set_port_count(1);
  read.mutable_relay()->set_mask(1);
  read.mutable_relay()->set_outputs(0);
  install(role, kActuator, 4);
  link.fireAt(link.alarm);
  EXPECT_EQ(link.alarm, roo_time::Uptime::Max());
  EXPECT_TRUE(link.sent.empty());
}

// Verifies the standard factory leaves application-defined payloads private
// while the station continues to deliver authenticated events.
TEST_F(HubTest, CustomRoleRequiresAdapter) {
  install(ThermostatRole(), kActuator);
  EXPECT_EQ(universe.deviceCount(), 0u);
  Snapshot sample;
  sample.has_ack = true;
  sample.state.mutable_custom()->set_outputs(0);
  Packet packet;
  report(sample, 1, packet);
  EXPECT_EQ(events.samples, 1);
}

std::unique_ptr<HubDevice> MakeTestDevice(const Address& address,
                                          const Profile& profile) {
  if (!profile.descriptor.has_custom()) return MakeHubDevice(address, profile);
  const auto& custom = profile.descriptor.custom();
  if (custom.type() != 1024 || custom.port_count() != 1 ||
      custom.config().size() != 1 || custom.config().data()[0] != 'C') {
    return nullptr;
  }
  return std::make_unique<Thermostat>();
}

class CustomDeviceTest : public HubTest {
 protected:
  CustomDeviceTest() : HubTest(MakeTestDevice) {}
};

// Verifies custom adapters can validate application data, build secure
// commands and delegate built-in roles to the standard factory.
TEST_F(CustomDeviceTest, CustomSensorAndActuator) {
  install(ThermostatRole(), kActuator);
  tx::Descriptor descriptor;
  ASSERT_TRUE(universe.getDeviceDescriptor(device, descriptor));
  EXPECT_EQ(descriptor.sensors_size(), 1u);
  EXPECT_EQ(descriptor.actuators_size(), 1u);

  Listener listener;
  universe.addEventListener(&listener);
  Snapshot sample;
  sample.has_ack = true;
  sample.state.mutable_custom()->set_outputs(0);
  sample.state.mutable_custom()->set_payload("\x15", 1);
  Packet packet;
  report(sample, 1, packet);
  EXPECT_EQ(universe.read({device, "temperature"}).value(), 21);
  sample.state.mutable_custom()->set_payload("bad");
  report(sample, 2, packet);
  EXPECT_EQ(listener.samples, 1);
  EXPECT_EQ(events.samples, 2);
  EXPECT_EQ(universe.read({device, "temperature"}).value(), 21);
  universe.removeEventListener(&listener);

  ASSERT_TRUE(universe.write({device, "heater"}, 1));
  Command command;
  Header header{};
  lastCommand(command, header);
  ASSERT_TRUE(command.has_custom());
  EXPECT_EQ(command.custom().mask(), 1u);
  EXPECT_EQ(command.custom().outputs(), 1u);

  Descriptor standard;
  standard.mutable_binary_sensor();
  install(standard, 0, 3);
  ASSERT_TRUE(universe.getDeviceDescriptor(device, descriptor));
  EXPECT_EQ(descriptor.actuators_size(), 0u);
  EXPECT_TRUE(universe.read({device, "temperature"}).isInitial());
}

// Verifies a partial acknowledgment leaves the other write protected from
// refresh, and removing the device completes exactly that remaining goal.
TEST_F(HubTest, DisjointWritesAndRemoval) {
  Descriptor role;
  role.mutable_relay()->set_port_count(2);
  install(role, kActuator);
  ASSERT_TRUE(universe.write({device, "relay_1"}, 1));
  ASSERT_TRUE(universe.write({device, "relay_2"}, 1));
  Snapshot sample;
  sample.has_ack = true;
  sample.ack_id = 1;
  sample.state.mutable_relay()->set_outputs(1);
  Packet packet;
  report(sample, 1, packet);
  ASSERT_EQ(events.finished, 1u);
  universe.requestUpdate();
  EXPECT_EQ(link.sent.size(), 2u);
  ASSERT_TRUE(universe.remove(Address{2}));
  EXPECT_EQ(events.finished, 2u);
  EXPECT_EQ(events.outcome, Outcome::Unconfirmed);
}

// Verifies the output observation survives a hub restart with its cursors,
// and a fresh pairing at the same address has no inherited observation.
TEST_F(HubTest, HistoricalOutputs) {
  Descriptor role;
  role.mutable_relay()->set_port_count(2);
  install(role, kActuator);
  EXPECT_FALSE(universe.lastOutputs(Address{2}).has_value());
  ASSERT_TRUE(universe.write({device, "relay_2"}, 1));
  Snapshot sample;
  sample.has_ack = true;
  sample.ack_id = 1;
  sample.state.mutable_relay()->set_outputs(2);
  Packet packet;
  report(sample, 1, packet);
  ASSERT_EQ(registry.load(StorageSource::CurrentInstallation), Read::Ok);
  ASSERT_TRUE(universe.begin());
  Journal journal;
  ASSERT_TRUE(registry.restore(credentials.member.id, journal));
  EXPECT_EQ(journal.last_state, 1u);
  EXPECT_EQ(journal.ack_id, 1u);
  EXPECT_EQ(journal.outputs, 2u);
  EXPECT_EQ(universe.lastOutputs(Address{2}), 2u);
  EXPECT_TRUE(universe.read({device, "relay_2"}).isInitial());
  sample.state.mutable_relay()->set_outputs(0);
  report(sample, 2, packet);
  EXPECT_EQ(universe.lastOutputs(Address{2}), 0u);
  install(role, kActuator, 3);
  EXPECT_FALSE(universe.lastOutputs(Address{2}).has_value());
}

// Verifies restarting the same hub ends outstanding commands before
// restoring the enrolled devices from their journals.
TEST_F(HubTest, RestartRetiresWrites) {
  Descriptor role;
  role.mutable_smart_plug();
  install(role, kActuator);
  ASSERT_TRUE(universe.write({device, "on"}, 1));
  ASSERT_TRUE(universe.begin());
  EXPECT_EQ(events.finished, 1u);
  EXPECT_EQ(events.outcome, Outcome::Unconfirmed);
}

// Verifies reset retires outstanding writes before the catalog disappears.
TEST_F(HubTest, ResetFinishesGoals) {
  Descriptor role;
  role.mutable_smart_plug();
  install(role, kActuator);
  ASSERT_TRUE(universe.write({device, "on"}, 1));
  ASSERT_TRUE(universe.reset());
  EXPECT_EQ(events.finished, 1u);
  EXPECT_EQ(events.outcome, Outcome::Unconfirmed);
}

// Verifies the production constructor restores the installed channel, even
// when a later boot specifies a different first-install preference.
TEST(HubStartup, RestoresChannel) {
  ASSERT_EQ(nvs_flash_init(), ESP_OK);
  roo_scheduler::SchedulingService scheduler;
  Events events;
  {
    Hub hub(scheduler, events);
    ASSERT_TRUE(hub.begin(3));
    EXPECT_TRUE(hub.openPairing());
    hub.cancelPairing();
    EXPECT_EQ(hub.deviceCount(), 0u);
  }
  Hub restored(scheduler, events);
  ASSERT_TRUE(restored.begin(4));
  uint8_t channel = 0;
  wifi_second_chan_t second;
  ASSERT_EQ(esp_wifi_get_channel(&channel, &second), ESP_OK);
  EXPECT_EQ(channel, 3u);
}

// Verifies the hub can describe and command a relay without exposing its
// registry or requiring the caller to drive a station.
TEST_F(HubTest, DirectCommand) {
  Descriptor role;
  role.mutable_relay()->set_port_count(2);
  install(role, kActuator);
  Profile enrolled;
  EXPECT_FALSE(universe.getProfile(Address{1}, enrolled));
  ASSERT_TRUE(universe.getProfile(Address{2}, enrolled));
  EXPECT_EQ(enrolled.descriptor.relay().port_count(), 2u);
  Command command;
  command.mutable_relay()->set_mask(1);
  command.mutable_relay()->set_outputs(1);
  const CommandId id = universe.command(Address{2}, command);
  EXPECT_TRUE(id.valid());
  EXPECT_EQ(id.pairing, credentials.member.id);
  EXPECT_EQ(link.sent.size(), 1u);
}

// Verifies unrelated discoveries preserve leading zeros, a new profile
// cancels the entire stale line, and a malformed PIN cannot be truncated.
TEST(HubConsole, PerDeviceInput) {
  std::vector<std::string> lines;
  PairingInput input([&](char* line) { lines.emplace_back(line); });
  auto type = [&](const char* text) {
    while (*text != 0) input.push(*text++);
  };
  PairingSelection first;
  first.device = Address{2};
  first.pin_profile = 6;
  PairingSelection other;
  other.device = Address{3};
  input.remember(first);
  type("pair 02-00-00-00-00-00 00");
  input.remember(other);
  input.discard(other.device);
  type("0123\r\n");
  ASSERT_EQ(lines.size(), 1u);
  EXPECT_EQ(lines.front(), "pair 02-00-00-00-00-00 000123");
  EXPECT_NE(input.find(first.device), nullptr);
  EXPECT_EQ(input.find(other.device), nullptr);

  type("pair 02-00-00-00-00-00 00");
  input.discard(first.device);
  first.pin_profile = 8;
  input.remember(first);
  type("012345\n");
  type("pair 02-00-00-00-00-00 00012345");
  input.push(0);
  type("9\n");
  for (int i = 0; i < 100; ++i) input.push('9');
  type("\n");
  EXPECT_EQ(lines.size(), 1u);
  type("pair 02-00-00-00-00-00 01234567\n");
  EXPECT_EQ(lines.size(), 2u);
  ASSERT_NE(input.find(first.device), nullptr);
  EXPECT_EQ(input.find(first.device)->pin_profile, 8);
}

}  // namespace
}  // namespace radio
}  // namespace roo_comms
