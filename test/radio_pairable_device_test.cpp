#include <Arduino.h>
#include <esp_wifi.h>
#include <gtest/gtest.h>

#include "radio_test_blobs.h"
#include "roo_comms/radio/pairable_device.h"
#include "roo_threads/thread.h"

namespace roo_comms {
namespace radio {
namespace {

struct Indicators : StateSignaler {
  int unpaired = 0;
  int paired = 0;
  int reports = 0;
  bool success = false;

  void turnOff() override {}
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

  void enroll() {
    PairingStore store(storage);
    ASSERT_EQ(store.load(StorageSource::CurrentInstallation), Read::Ok);
    Pairing entry;
    ASSERT_EQ(esp_wifi_get_mac(WIFI_IF_STA, entry.device.data()), ESP_OK);
    entry.channel = 1;
    size_t size;
    ASSERT_EQ(roo_pb::Serialize(descriptor, entry.descriptor.data(), 64, size),
              roo_pb::Status::kOk);
    entry.descriptor_size = size;
    ASSERT_TRUE(store.install(entry));
  }
};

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
      Check::Now, 50));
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

}  // namespace
}  // namespace radio
}  // namespace roo_comms
