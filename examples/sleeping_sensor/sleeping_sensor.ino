#include <Arduino.h>
#include <esp_sleep.h>
#include <esp_system.h>
#include <esp_timer.h>
#include <sys/time.h>

#include <cstring>
#include <memory>

#include "roo_comms/radio/esp_now_link.h"

// Provision a unique ten-digit pairing key per physical board at build time.
#ifndef ROO_DEVICE_CASE_CODE
#define ROO_DEVICE_CASE_CODE ""
#endif
#ifndef ROO_CHECK_BUDGET_MS
#define ROO_CHECK_BUDGET_MS 550
#endif
using namespace roo_comms::radio;
namespace {
constexpr int kButton = 0;

const char kPairingKey[] = ROO_DEVICE_CASE_CODE;
EspNowLink radio_link;
PreferenceBlobs primary("roo-v1-device"), alternate("roo-v1-device-b"),
    heads("roo-v1-device-h");
WitnessedBlobs blobs(primary, alternate, heads);
Registry registry(blobs);
class Events : public StationEvents {
  void enrolled(const Address&) override {
    Serial.println("Enrolled with hub.");
  }
} events;
std::unique_ptr<Station> device;
Descriptor descriptor;
struct SleepState {
  SleepSchedule schedule{};
  int64_t start_us = 0;
};
#ifndef ROO_TESTING
RTC_DATA_ATTR
#endif
SleepState sleep_state{};
int64_t wallUs() {
  timeval t{};
  gettimeofday(&t, nullptr);
  return int64_t(t.tv_sec) * 1000000 + t.tv_usec;
}
}  // namespace
void setup() {
  Serial.begin(115200);
  pinMode(kButton, INPUT_PULLUP);
  if (!radio_link.begin() ||
      registry.load(false, Registry::Source::CurrentInstallation) != Read::Ok)
    return;
  descriptor.mutable_sensor()->set_temperature_probe_count(1);
  device = std::make_unique<Station>(false, registry, radio_link, events,
                                     radio_link.first(), radio_link.count());
  if (!device->begin()) {
    device.reset();
    return;
  }
  Serial.printf("Station MAC: %02X:%02X:%02X:%02X:%02X:%02X\n",
                radio_link.address()[0], radio_link.address()[1],
                radio_link.address()[2], radio_link.address()[3],
                radio_link.address()[4], radio_link.address()[5]);
  if (esp_reset_reason() == ESP_RST_DEEPSLEEP &&
      esp_sleep_get_wakeup_cause() == ESP_SLEEP_WAKEUP_TIMER) {
    int64_t elapsed = wallUs() - sleep_state.start_us;
    if (elapsed >= 0)
      device->resumeChecks(esp_timer_get_time() / 1000, elapsed / 1000,
                           sleep_state.schedule);
  }
  sleep_state.schedule = {};
  Serial.println(
      "Open the hub window, then hold BOOT for two seconds. Press again to "
      "cancel.");
}
void loop() {
  if (device == nullptr) {
    delay(10);
    return;
  }
  uint64_t now = esp_timer_get_time() / 1000;
  radio_link.service(*device, now);
  static bool held = false, handled = false;
  static uint64_t down = 0;
  if (digitalRead(kButton) == LOW) {
    if (!held) {
      held = true;
      handled = device->pairing();
      down = now;
      if (handled) device->cancel();
    }
    if (!handled && now - down >= 2000) {
      handled = true;
      Serial.println(
          device->openDevice(now, descriptor, kPairingKey, strlen(kPairingKey))
              ? "Searching for ready hub."
              : "Set this board's ten-digit pairing key first.");
    }
  } else {
    held = false;
  }
  static bool sent = false;
  const auto* endpoint = device->endpoint(radio_link.address());
  if (!held && !device->pairing() && endpoint &&
      endpoint->status() != Status::PairingLost) {
    if (!sent) {
      // Replace the synthetic temperature with the physical sensor's sample.
      State reading;
      reading.mutable_sensor()->add_probe_temperatures_celsius(20);
      sent =
          device->publishState(now, reading, Check::IfDue, ROO_CHECK_BUDGET_MS);
    }
    if (endpoint->status() != Status::Pending && radio_link.idle()) {
      sleep_state.schedule = endpoint->sleepSchedule(now);
      sleep_state.start_us = wallUs();
      if (esp_sleep_enable_timer_wakeup(5000000) == ESP_OK)
        esp_deep_sleep_start();
    }
  }
  delay(1);
}
