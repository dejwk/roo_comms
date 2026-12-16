#include <Arduino.h>
#include <esp_sleep.h>
#include <esp_system.h>
#include <esp_timer.h>
#include <sys/time.h>

#include <cstring>
#include <memory>

#include "roo_comms/radio/esp_now_link.h"
#include "roo_comms/radio/local_pairing.h"
#include "roo_comms/radio/sleep.h"
#include "roo_comms/radio/terminal_station.h"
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
using namespace roo_comms::radio;
namespace {
#ifndef ROO_TESTING
RTC_DATA_ATTR
#endif
PairingMemory pairing_memory{};
LocalPairing pairing(ROO_PAIRING_BUTTON, pairing_memory);

roo_scheduler::SchedulingService scheduler;
EspNowLink radio_link(scheduler);
PreferenceBlobs primary("roo-v1-device");
PreferenceBlobs alternate("roo-v1-device-b");
PreferenceBlobs heads("roo-v1-device-h");
WitnessedBlobs blobs(primary, alternate, heads);
Registry registry(blobs);
class Events : public TerminalEvents {
  void enrolled(const Address&) override {
    Serial.println("Enrolled with hub.");
  }
} events;
std::unique_ptr<TerminalStation> device;
Descriptor descriptor;
struct SleepState {
  SleepSchedule schedule{};
  int64_t start_us = 0;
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
                                         kDefaultCheckIntervalMs);
roo_prefs::RetainedPref<uint32_t> period(settings, "sample_ms",
                                         sleep_state.period, 5000);
State reading;
bool sent = false;
uint64_t started = 0;
bool radio_started = false;
int64_t wallUs() {
  timeval t{};
  gettimeofday(&t, nullptr);
  return int64_t(t.tv_sec) * 1000000 + t.tv_usec;
}

// A consumed press arms release so the same held level cannot wake in a loop.
void Sleep() {
  int64_t now = wallUs();
  int64_t remaining = sleep_state.due_us - now;
  if (remaining <= 0) {
    int64_t step = int64_t(period.get()) * 1000;
    if (step <= 0) step = 5000000;
    sleep_state.due_us += ((now - sleep_state.due_us) / step + 1) * step;
    remaining = sleep_state.due_us - now;
  }
  sleep_state.start_us = now;
  pairing.armWake();
  if (esp_sleep_enable_timer_wakeup(remaining) == ESP_OK) {
    esp_deep_sleep_start();
  }
}
}  // namespace

void setup() {
  Serial.begin(115200);
  bool wake = esp_reset_reason() == ESP_RST_DEEPSLEEP;
  bool timer = IsTimerWake();
  if (!timer) {
    sleep_state.schedule = {};
    sleep_state.check = {};
    sleep_state.period = {};
  }
  if (!wake) sleep_state.due_us = wallUs();
  pairing.begin(blobs);
  if (wake && !timer && !pairing.awaitPress() &&
      wallUs() < sleep_state.due_us) {
    Sleep();
    return;
  }
  // Capture the physical sample before enabling the radio.
  reading.mutable_sensor()->add_probe_temperatures_celsius(20);
  descriptor.mutable_sensor()->set_temperature_probe_count(1);
  uint32_t interval = checks.get();
  period.get();
  if (registry.load(false, Registry::Source::CurrentInstallation) != Read::Ok) {
    return;
  }
  started = esp_timer_get_time() / 1000;
  if (!radio_link.begin()) {
    Sleep();
    return;
  }
  radio_started = true;
  device = std::make_unique<TerminalStation>(registry, radio_link, events,
                                             radio_link.first(),
                                             radio_link.count(), interval);
  if (!device->begin()) {
    device.reset();
    Sleep();
    return;
  }
  if (timer) {
    int64_t elapsed = wallUs() - sleep_state.start_us;
    if (elapsed >= 0) {
      device->resumeChecks(esp_timer_get_time() / 1000, elapsed / 1000,
                           sleep_state.schedule);
    }
  }
  sleep_state.schedule = {};
}

void loop() {
  if (device == nullptr || !radio_started) {
    delay(10);
    return;
  }
  uint64_t now = esp_timer_get_time() / 1000;
  scheduler.executeEligibleTasks();
  if (pairing.poll(now, *device, descriptor) || device->pairing()) {
    started = now;
    scheduler.delay(roo_time::Millis(1));
    return;
  }
  const auto* endpoint = device->endpoint(radio_link.address());
  if (endpoint == nullptr || endpoint->status() == Status::PairingLost) {
    Sleep();
    return;
  }
  if (!sent) {
    sent = true;
    device->publishState(now, reading, Check::IfDue, ROO_CHECK_BUDGET_MS);
  }
  if ((endpoint->status() != Status::Pending && radio_link.idle()) ||
      now - started >= ROO_CHECK_BUDGET_MS + 100) {
    sleep_state.schedule = endpoint->sleepSchedule(now);
    Sleep();
  }
  scheduler.delay(roo_time::Millis(1));
}
