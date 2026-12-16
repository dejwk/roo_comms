#include <Arduino.h>
#include <esp_timer.h>

#include <cstring>
#include <memory>

#include "roo_comms/radio/esp_now_link.h"
#include "roo_comms/radio/local_pairing.h"
#include "roo_comms/radio/terminal_station.h"
#ifndef ROO_PAIRING_BUTTON
#if defined(CONFIG_IDF_TARGET_ESP32C3) || defined(CONFIG_IDF_TARGET_ESP32S3)
#define ROO_PAIRING_BUTTON 4
#else
#define ROO_PAIRING_BUTTON 0
#endif
#endif

using namespace roo_comms::radio;
namespace {
#ifndef ROO_TESTING
RTC_DATA_ATTR
#endif
PairingMemory pairing_memory{};
LocalPairing pairing(ROO_PAIRING_BUTTON, pairing_memory);
constexpr int kOutput = 2;  // Example logic output for the first relay port.

roo_scheduler::SchedulingService scheduler;
EspNowLink radio_link(scheduler);
PreferenceBlobs primary("roo-v1-device");
PreferenceBlobs alternate("roo-v1-device-b");
PreferenceBlobs heads("roo-v1-device-h");
WitnessedBlobs blobs(primary, alternate, heads);
Registry registry(blobs);
class Events : public TerminalEvents {
  bool apply(uint32_t state) override {
    digitalWrite(kOutput, (state & 1) != 0 ? HIGH : LOW);
    return true;
  }
  void enrolled(const Address&) override {
    Serial.println("Enrolled with hub.");
  }
} events;
std::unique_ptr<TerminalStation> device;
Descriptor descriptor;
}  // namespace
void setup() {
  Serial.begin(115200);
  pairing.begin(blobs);
  pinMode(kOutput, OUTPUT);
  digitalWrite(kOutput, LOW);
  if (!radio_link.begin() ||
      registry.load(false, Registry::Source::CurrentInstallation) != Read::Ok) {
    return;
  }
  descriptor.mutable_relay()->set_port_count(1);
  device = std::make_unique<TerminalStation>(
      registry, radio_link, events, radio_link.first(), radio_link.count());
  if (!device->begin()) {
    device.reset();
    return;
  }
  Serial.printf("Station MAC: %02X:%02X:%02X:%02X:%02X:%02X\n",
                radio_link.address()[0], radio_link.address()[1],
                radio_link.address()[2], radio_link.address()[3],
                radio_link.address()[4], radio_link.address()[5]);
  Serial.println(
      "Open the hub window, then hold the pairing button for two seconds. "
      "Press again to "
      "cancel.");
}

void loop() {
  if (device == nullptr) {
    delay(10);
    return;
  }
  uint64_t now = esp_timer_get_time() / 1000;
  scheduler.executeEligibleTasks();
  pairing.poll(now, *device, descriptor, kActuator);
  static Status previous = Status::Idle;
  const Endpoint* endpoint = device->endpoint(radio_link.address());
  if (!device->pairing() && endpoint != nullptr && endpoint->checkDue(now)) {
    device->probe(now);
  }
  if (endpoint != nullptr && endpoint->status() != previous) {
    previous = endpoint->status();
    if (previous == Status::PairingLost) {
      Serial.println("Hub has removed this pairing. Pair again.");
    }
    if (previous == Status::Unconfirmed) {
      Serial.println("No membership reply this wake.");
    }
  }
  scheduler.delay(roo_time::Millis(1));
}
