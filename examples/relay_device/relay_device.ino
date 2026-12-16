#include <Arduino.h>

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
constexpr int kOutput = 2;  // Example logic output for the first relay port.

roo_scheduler::SchedulingService scheduler;
EspNowLink radio_link(scheduler);
PreferenceBlobs primary("roo-v1-device");
PreferenceBlobs alternate("roo-v1-device-b");
PreferenceBlobs heads("roo-v1-device-h");
WitnessedBlobs blobs(primary, alternate, heads);
PairingStore store(blobs);
class Events : public TerminalEvents {
  bool apply(uint32_t state) override {
    digitalWrite(kOutput, (state & 1) != 0 ? HIGH : LOW);
    return true;
  }
  void statusChanged(Status status) override {
    if (status == Status::PairingLost) {
      Serial.println("Hub has removed this pairing. Pair again.");
    } else if (status == Status::Unconfirmed) {
      Serial.println("No membership reply.");
    }
  }

  void enrolled(const Address&) override {
    Serial.println("Enrolled with hub.");
  }
} events;
constexpr TerminalOptions kOptions{kDefaultCheckIntervalMs,
                                   /*periodic_probes=*/true};
TerminalStation device(store, radio_link, events, kOptions);
Descriptor descriptor;
LocalPairing pairing(scheduler, ROO_PAIRING_BUTTON, pairing_memory);
}  // namespace
void setup() {
  Serial.begin(115200);
  pairing.begin(blobs);
  pinMode(kOutput, OUTPUT);
  digitalWrite(kOutput, LOW);
  if (!radio_link.begin() ||
      store.load(StorageSource::CurrentInstallation) != Read::Ok) {
    return;
  }
  descriptor.mutable_relay()->set_port_count(1);
  if (!device.begin()) return;
  pairing.listen(device, descriptor, kActuator);
  Serial.printf("Station MAC: %02X:%02X:%02X:%02X:%02X:%02X\n",
                radio_link.address()[0], radio_link.address()[1],
                radio_link.address()[2], radio_link.address()[3],
                radio_link.address()[4], radio_link.address()[5]);
  Serial.println(
      "Open the hub window, then hold the pairing button for two seconds. "
      "Press again to "
      "cancel.");
}

void loop() { scheduler.run(); }
