#include <Arduino.h>
#include <esp_wifi.h>
#include <gtest/gtest.h>

#include "radio_test_blobs.h"
#include "roo_comms/device/pairable_device.h"
#include "roo_comms/internal/esp_now_transport.h"
#include "roo_threads/thread.h"

namespace roo_comms {
namespace radio {

namespace {

struct Indicators : StateSignaler {
  int unpaired = 0;
  int paired = 0;
  int ready = 0;
  int reports = 0;
  bool success = false;

  void turnOff() override {}
  void signalReady() override { ++ready; }
  void signalUnpaired() override { ++unpaired; }
  void signalPaired() override { ++paired; }
  void signalPairing() override {}

  roo_time::Duration signalReport(bool ok) override {
    success = ok;
    ++reports;
    return {};
  }
};

struct Sensor : ::testing::Test {
  testing::MemoryBlobs storage;
  roo_scheduler::SchedulingService scheduler;
  PairableDevice::Memory memory;
  Indicators indicators;
  Descriptor descriptor;
  PairableDevice device{scheduler, 5, memory, &indicators, &storage};

  void SetUp() override {
    // The host GPIO shim does not model INPUT_PULLUP.
    digitalWrite(5, HIGH);
    descriptor.mutable_sensor()->set_temperature_probe_count(1);
  }

  void enroll(uint8_t flags = 0) {
    PairingStore store(storage);
    ASSERT_EQ(store.load(StorageSource::CurrentInstallation), Read::Ok);
    Pairing entry;
    entry.capabilities = flags;
    ASSERT_EQ(esp_wifi_get_mac(WIFI_IF_STA, entry.device.data()), ESP_OK);
    entry.channel = 1;
    size_t size;
    ASSERT_EQ(roo_pb::Serialize(descriptor, entry.descriptor.data(), 64, size),
              roo_pb::Status::kOk);
    entry.descriptor_size = size;
    ASSERT_TRUE(store.install(entry));
  }
};

// Verifies an always-on actuator reconciles before Ready, reports power,
// persists a local change and ceases operation after local removal.
TEST_F(Sensor, PoweredActuator) {
  descriptor.mutable_relay()->set_port_count(2);
  enroll(kPower | kActuator);
  struct Hardware : DeviceEvents {
    uint32_t outputs = 99;
    int samples = 0;
    bool removed = false;
    bool apply(uint32_t value) override {
      outputs = value;
      return true;
    }
    PowerState powerState() override {
      ++samples;
      return {true, false};
    }
    void unpaired() override { removed = true; }
  } hardware;
  PairableDevice::Options options;
  options.events = &hardware;
  options.reports_power = true;
  options.check_interval = {};
  device.begin(descriptor, {}, options);
  scheduler.executeEligibleTasks();
  ASSERT_EQ(device.state(), DeviceState::Ready);
  EXPECT_EQ(indicators.ready, 1);
  EXPECT_EQ(hardware.outputs, 0u);
  EXPECT_FALSE(device.sleepFor(roo_time::Seconds(1)));
  ASSERT_TRUE(device.setLocalOutputs(2));
  EXPECT_EQ(hardware.outputs, 2u);
  EXPECT_EQ(hardware.samples, 1);
  PairingStore copy(storage);
  ASSERT_EQ(copy.load(StorageSource::CurrentInstallation), Read::Ok);
  EXPECT_EQ(copy.journal().outputs, 2u);
  ASSERT_TRUE(device.forget());
  EXPECT_TRUE(hardware.removed);
  EXPECT_EQ(indicators.unpaired, 1);
  EXPECT_FALSE(device.setLocalOutputs(1));
  scheduler.executeEligibleTasks();
  EXPECT_EQ(device.state(), DeviceState::Unpaired);
  EXPECT_EQ(scheduler.getNearestExecutionTime(), roo_time::Uptime::Max());
}

// Verifies local removal can complete without starting the radio.
TEST_F(Sensor, ForgetBeforeRadio) {
  enroll();
  device.begin(descriptor, {});
  scheduler.executeEligibleTasks();
  ASSERT_EQ(device.state(), DeviceState::Ready);
  ASSERT_TRUE(device.forget());
  scheduler.executeEligibleTasks();
  EXPECT_EQ(device.state(), DeviceState::Unpaired);
  EXPECT_EQ(indicators.unpaired, 1);
  EXPECT_FALSE(device.publishState({}, [](ReportResult) { FAIL(); }));
}

// Verifies startup notifies once and leaves an unpaired device idle.
TEST_F(Sensor, Unpaired) {
  unsigned changes = 0;
  device.begin(descriptor, [&](DeviceState state) {
    ++changes;
    EXPECT_EQ(state, DeviceState::Unpaired);
  });
  EXPECT_EQ(changes, 0u);
  scheduler.executeEligibleTasks();
  EXPECT_EQ(changes, 1u);
  EXPECT_EQ(indicators.unpaired, 1);
  EXPECT_FALSE(device.publishState({}, [](ReportResult) { FAIL(); }));
  EXPECT_EQ(scheduler.getNearestExecutionTime(), roo_time::Uptime::Max());
}

// Verifies ordinary wakes skip the enrollment sequence and each local
// completion delivers exactly one callback, with no polling by the application.
TEST_F(Sensor, ReportCompletion) {
  enroll();
  unsigned completions = 0;
  State sample;
  sample.mutable_sensor()->add_probe_temperatures_celsius(20);
  auto done = [&](ReportResult result) {
    ++completions;
    EXPECT_EQ(result, ReportResult::Sent);
  };
  device.begin(descriptor, [&](DeviceState state) {
    ASSERT_EQ(state, DeviceState::Ready);
    ASSERT_TRUE(device.publishState(sample, done, Check::None));
    EXPECT_FALSE(device.publishState(sample, done, Check::None));
    EXPECT_EQ(completions, 0u);
  });
  scheduler.executeEligibleTasks();
  EXPECT_EQ(indicators.paired, 0);
  EXPECT_EQ(indicators.reports, 1);
  EXPECT_TRUE(indicators.success);
  EXPECT_EQ(completions, 1u);
  ASSERT_TRUE(device.publishState(sample, done, Check::None));
  scheduler.executeEligibleTasks();
  EXPECT_EQ(completions, 2u);
  EXPECT_EQ(scheduler.getNearestExecutionTime(), roo_time::Uptime::Max());
}

// Verifies missing receipts expire on the station alarm without inbound traffic
// and a later unchecked report does not inherit the previous timeout.
TEST_F(Sensor, ReceiptTimeout) {
  enroll();
  device.begin(descriptor, {});
  scheduler.executeEligibleTasks();
  State sample;
  sample.mutable_sensor()->add_probe_temperatures_celsius(20);
  unsigned completions = 0;
  ASSERT_TRUE(device.publishState(
      sample,
      [&](ReportResult result) {
        ++completions;
        EXPECT_EQ(result, ReportResult::Unconfirmed);
      },
      Check::Now, roo_time::Millis(50)));
  scheduler.executeEligibleTasks();
  EXPECT_EQ(indicators.reports, 1);
  EXPECT_TRUE(indicators.success);
  EXPECT_EQ(completions, 0u);
  roo::this_thread::sleep_for(roo_time::Millis(70));
  scheduler.executeEligibleTasks();
  EXPECT_EQ(completions, 1u);
  EXPECT_EQ(indicators.reports, 2);
  EXPECT_FALSE(indicators.success);
  ASSERT_TRUE(device.publishState(
      sample,
      [&](ReportResult result) {
        ++completions;
        EXPECT_EQ(result, ReportResult::Sent);
      },
      Check::None));
  scheduler.executeEligibleTasks();
  EXPECT_TRUE(indicators.success);
  EXPECT_EQ(completions, 2u);
}

// Verifies a firmware change cannot apply a saved two-port mask to a
// single-port relay, and the owner can still remove the disabled pairing.
TEST_F(Sensor, ChangedActuatorHardware) {
  descriptor.mutable_relay()->set_port_count(2);
  enroll(kActuator);
  PairingStore boot(storage);
  ASSERT_EQ(boot.load(StorageSource::CurrentInstallation), Read::Ok);
  Journal journal = boot.journal();
  journal.outputs = 2;
  ASSERT_TRUE(boot.save(boot.current()->credentials.member.id, journal));
  descriptor.mutable_relay()->set_port_count(1);
  struct Hardware : DeviceEvents {
    bool apply(uint32_t) override {
      ADD_FAILURE() << "Incompatible target reached the hardware";
      return false;
    }
  } hardware;
  DeviceOptions options;
  options.events = &hardware;
  device.begin(descriptor, {}, options);
  scheduler.executeEligibleTasks();
  EXPECT_EQ(device.state(), DeviceState::Incompatible);
  EXPECT_EQ(indicators.unpaired, 1);
  EXPECT_FALSE(device.setLocalOutputs(1));
  ASSERT_TRUE(device.forget());
  EXPECT_EQ(device.state(), DeviceState::Unpaired);
}

// Verifies a sleeping sensor checks framing before inviting a sample.
TEST_F(Sensor, ChangedPowerCapability) {
  enroll(kPower);
  device.begin(descriptor, {});
  scheduler.executeEligibleTasks();
  EXPECT_EQ(device.state(), DeviceState::Incompatible);
  EXPECT_FALSE(device.publishState({}, [](ReportResult) { FAIL(); }));
}

// Verifies an unchecked state cannot end the wake before a due rotation
// probe or inherit the result of that probe.
TEST_F(Sensor, ConfirmationOnWake) {
  enroll();
  PairingStore boot(storage);
  ASSERT_EQ(boot.load(StorageSource::CurrentInstallation), Read::Ok);
  Journal j = boot.journal();
  j.generation = 1;
  j.confirming = 1;
  ASSERT_TRUE(boot.save(boot.current()->credentials.member.id, j));
  struct Events : DeviceEvents {
    RadioStatus status = RadioStatus::Idle;
    void statusChanged(RadioStatus s) override { status = s; }
  } events;
  PairableDevice::Options options;
  options.events = &events;
  device.begin(descriptor, {}, options);
  scheduler.executeEligibleTasks();
  State sample;
  sample.mutable_sensor()->add_probe_temperatures_celsius(20);
  bool done = false;
  ASSERT_TRUE(device.publishState(
      sample,
      [&](ReportResult result) {
        done = true;
        EXPECT_EQ(result, ReportResult::Sent);
      },
      Check::None, roo_time::Millis(15)));
  scheduler.executeEligibleTasks();
  EXPECT_FALSE(done);
  EXPECT_EQ(events.status, RadioStatus::Pending);
  roo::this_thread::sleep_for(roo_time::Millis(130));
  scheduler.executeEligibleTasks();
  EXPECT_TRUE(done);
}

// Verifies that an SDK failure after successful queueing reaches the user.
TEST_F(Sensor, AsyncSendFailure) {
  enroll();
  PairableDevice::Options options;
  options.always_on = true;
  options.check_interval = {};
  device.begin(descriptor, {}, options);
  scheduler.executeEligibleTasks();
  ASSERT_TRUE(Transport().idle());
  ASSERT_EQ(esp_now_unregister_send_cb(), ESP_OK);
  State sample;
  sample.mutable_sensor()->add_probe_temperatures_celsius(20);
  bool done = false;
  ASSERT_TRUE(device.publishState(
      sample,
      [&](ReportResult result) {
        done = true;
        EXPECT_EQ(result, ReportResult::Failed);
      },
      Check::None));
  ASSERT_FALSE(Transport().idle());
  Transport().ackSent(roo_io::MacAddress::Broadcast(), false);
  scheduler.executeEligibleTasks();
  EXPECT_TRUE(done);
  EXPECT_FALSE(indicators.success);
}

}  // namespace
}  // namespace radio
}  // namespace roo_comms
