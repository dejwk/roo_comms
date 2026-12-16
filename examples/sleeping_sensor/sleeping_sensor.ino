#include <Arduino.h>
#include <esp_system.h>
#include <sys/time.h>

#include "roo_comms/device/pairable_device.h"
#include "roo_comms/radio/sleep.h"
#include "roo_prefs/retained_pref.h"

#ifndef ROO_PAIRING_BUTTON
#if defined(CONFIG_IDF_TARGET_ESP32C3) || defined(CONFIG_IDF_TARGET_ESP32S3)
#define ROO_PAIRING_BUTTON 4
#else
#define ROO_PAIRING_BUTTON 0
#endif
#endif

#ifndef ROO_CHECK_BUDGET_MS
#define ROO_CHECK_BUDGET_MS 550
#endif
using namespace roo_comms;

namespace {

struct SleepState {
  PairableDevice::Memory device;
  int64_t due_us = 0;
  roo_prefs::RetainedPref<uint32_t>::Cache check{};
  roo_prefs::RetainedPref<uint32_t>::Cache period{};
};
#ifndef ROO_TESTING
RTC_DATA_ATTR
#endif
SleepState sleep_state{};
roo_prefs::Collection settings("radio-settings");
roo_prefs::RetainedPref<uint32_t> checks(settings, "check_ms",
                                         sleep_state.check,
                                         kDefaultCheckInterval.inMillis());
roo_prefs::RetainedPref<uint32_t> period(settings, "sample_ms",
                                         sleep_state.period, 5000);

roo_scheduler::SchedulingService scheduler;
PairableDevice device(scheduler, ROO_PAIRING_BUTTON, sleep_state.device);
Descriptor descriptor;

int64_t WallUs() {
  timeval t{};
  gettimeofday(&t, nullptr);
  return int64_t(t.tv_sec) * 1000000 + t.tv_usec;
}

// Keep a fixed sampling cadence even when radio latency varies.
void Sleep() {
  int64_t now = WallUs();
  int64_t remaining = sleep_state.due_us - now;
  if (remaining <= 0) {
    int64_t step = int64_t(period.get()) * 1000;
    if (step <= 0) step = 5000000;
    sleep_state.due_us += ((now - sleep_state.due_us) / step + 1) * step;
    remaining = sleep_state.due_us - now;
  }
  if (!device.sleepFor(roo_time::Micros(remaining))) {
    Serial.println("Unable to arm sleep.");
  }
}

void OnState(DeviceState state) {
  if (state == DeviceState::Unpaired || state == DeviceState::Incompatible ||
      state == DeviceState::Error) {
    Sleep();
    return;
  }
  if (state != DeviceState::Ready) return;
  // Sample before Wi-Fi starts on routine reporting wakes.
  State reading;
  reading.mutable_sensor()->add_probe_temperatures_celsius(20);
  device.publishState(
      reading,
      [](ReportResult result) {
        if (result != ReportResult::Interrupted) Sleep();
      },
      Check::IfDue, roo_time::Millis(ROO_CHECK_BUDGET_MS));
}

}  // namespace

void setup() {
  Serial.begin(115200);
  if (!radio::IsTimerWake()) {
    sleep_state.check = {};
    sleep_state.period = {};
  }
  if (esp_reset_reason() != ESP_RST_DEEPSLEEP) sleep_state.due_us = WallUs();
  descriptor.mutable_sensor()->set_temperature_probe_count(1);
  DeviceOptions options;
  options.check_interval = roo_time::Millis(checks.get());
  device.begin(descriptor, OnState, options);
}

void loop() { scheduler.run(); }
