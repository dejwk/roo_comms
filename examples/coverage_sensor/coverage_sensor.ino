#include <Arduino.h>
#include <esp_timer.h>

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
}  // namespace
void setup() {
  Serial.begin(115200);
  pinMode(kButton, INPUT_PULLUP);
  if (!radio_link.begin() ||
      registry.load(false, Registry::Source::CurrentInstallation) != Read::Ok)
    return;
  descriptor.mutable_sensor()->set_temperature_probe_count(1);
  descriptor.mutable_sensor()->set_has_aht20(true);
  descriptor.mutable_sensor()->set_has_bmp280(true);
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
  Serial.println("After enrollment send b to run the coverage measurement.");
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
  // Send 1,000 checked, maximum-size fixtures at one-second intervals. Each
  // row measures a real radio exchange. The five values are bench inputs.
  static unsigned sent = 0;
  static bool running = false;
  static bool waiting = false;
  static uint64_t started = 0;
  static uint64_t next_send = 0;
  const auto* endpoint = device->endpoint(radio_link.address());
  if (!running && endpoint != nullptr && Serial.available() > 0 &&
      Serial.read() == 'b') {
    running = true;
    sent = 0;
    next_send = now;
    Serial.println("sample,outcome,elapsed_ms");
  }
  if (waiting && endpoint != nullptr && endpoint->status() != Status::Pending) {
    const char* outcome = "local_error";
    switch (endpoint->status()) {
      case Status::Recognized:
        outcome = "recognized";
        break;
      case Status::Unconfirmed:
        outcome = "timeout";
        break;
      case Status::PairingLost:
        outcome = "pairing_lost";
        break;
      default:
        break;
    }
    Serial.printf("%u,%s,%lu\n", sent, outcome,
                  static_cast<unsigned long>(now - started));
    waiting = false;
    if (sent == 1000 || endpoint->status() == Status::PairingLost)
      running = false;
  }
  if (running && !waiting && now >= next_send && !device->pairing()) {
    State msg;
    auto* sample = msg.mutable_sensor();
    sample->add_probe_temperatures_celsius(20);
    sample->set_aht20_temperature_celsius(20);
    sample->set_aht20_humidity_percent(50);
    sample->set_bmp280_temperature_celsius(20);
    sample->set_bmp280_pressure_pa(100000);
    ++sent;
    started = now;
    next_send = now + 1000;
    waiting = device->publishState(now, msg, Check::Now, ROO_CHECK_BUDGET_MS);
    if (!waiting) {
      Serial.printf("%u,local_error,0\n", sent);
      if (sent == 1000) running = false;
    }
  }
  delay(1);
}
