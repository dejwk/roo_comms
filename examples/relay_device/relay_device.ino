#include <Arduino.h>
#include <esp_timer.h>

#include <cstring>
#include <memory>

#include "roo_comms/radio/esp_now_link.h"

// Provision a unique ten-digit pairing key per physical board at build time.
#ifndef ROO_DEVICE_CASE_CODE
#define ROO_DEVICE_CASE_CODE ""
#endif
using namespace roo_comms::radio;
namespace {
constexpr int kButton = 0;
constexpr int kOutput = 2;  // Example logic output for the first relay port.
const char kPairingKey[] = ROO_DEVICE_CASE_CODE;
EspNowLink radio_link;
PreferenceBlobs primary("roo-v1-device"), alternate("roo-v1-device-b"),
    heads("roo-v1-device-h");
WitnessedBlobs blobs(primary, alternate, heads);
Registry registry(blobs);
class Events : public StationEvents {
  bool apply(uint32_t state) override {
    digitalWrite(kOutput, (state & 1) != 0 ? HIGH : LOW);
    return true;
  }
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
  pinMode(kOutput, OUTPUT);
  digitalWrite(kOutput, LOW);
  if (!radio_link.begin() ||
      registry.load(false, Registry::Source::CurrentInstallation) != Read::Ok)
    return;
  descriptor.mutable_relay()->set_port_count(1);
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
  static uint64_t down = 0, next_probe = 0;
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
  if (!device->pairing() && now >= next_probe &&
      device->endpoint(radio_link.address()) != nullptr) {
    device->probe(now);
    next_probe = now + 60000;
  }
  static Status previous = Status::Idle;
  auto* endpoint = device->endpoint(radio_link.address());
  if (endpoint != nullptr && endpoint->status() != previous) {
    previous = endpoint->status();
    if (previous == Status::PairingLost)
      Serial.println("Hub has removed this pairing. Pair again.");
    if (previous == Status::Unconfirmed)
      Serial.println("No membership reply this wake.");
  }
  delay(1);
}
