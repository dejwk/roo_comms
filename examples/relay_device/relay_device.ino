#include <Arduino.h>

#include "roo_comms/radio/pairable_device.h"
#ifndef ROO_PAIRING_BUTTON
#if defined(CONFIG_IDF_TARGET_ESP32C3) || defined(CONFIG_IDF_TARGET_ESP32S3)
#define ROO_PAIRING_BUTTON 4
#else
#define ROO_PAIRING_BUTTON 0
#endif
#endif

using namespace roo_comms;
using namespace roo_comms::radio;
namespace {
PairableDevice::Memory memory{};
constexpr int kOutput = 2;  // Example logic output for the first relay port.

roo_scheduler::SchedulingService scheduler;
PairableDevice device(scheduler, ROO_PAIRING_BUTTON, memory);
class Events : public DeviceEvents {
  bool apply(uint32_t state) override {
    digitalWrite(kOutput, (state & 1) != 0 ? HIGH : LOW);
    return true;
  }
  void statusChanged(RadioStatus status) override {
    if (status == RadioStatus::PairingLost) {
      Serial.println("Hub has removed this pairing. Pair again.");
    } else if (status == RadioStatus::Unconfirmed) {
      Serial.println("No membership reply.");
    }
  }

  void enrolled(const Address&) override {
    Serial.println("Enrolled with hub.");
  }
} events;
Descriptor descriptor;
}  // namespace
void setup() {
  Serial.begin(115200);
  pinMode(kOutput, OUTPUT);
  digitalWrite(kOutput, LOW);
  descriptor.mutable_relay()->set_port_count(1);
  PairableDevice::Options options;
  options.events = &events;
  device.begin(
      descriptor,
      [](DeviceState state) {
        if (state == DeviceState::Unpaired ||
            state == DeviceState::Incompatible || state == DeviceState::Error) {
          digitalWrite(kOutput, LOW);
        }
      },
      options);
  Serial.println(
      "Open the hub window, then hold the pairing button for two seconds. "
      "Press again to "
      "cancel.");
}

void loop() { scheduler.run(); }
