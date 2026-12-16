#include <Arduino.h>

#include "roo_blink.h"
#include "roo_comms/repeater.h"

#ifndef ROO_PAIRING_BUTTON
#if defined(CONFIG_IDF_TARGET_ESP32C3) || defined(CONFIG_IDF_TARGET_ESP32S3)
#define ROO_PAIRING_BUTTON 4
#else
#define ROO_PAIRING_BUTTON 0
#endif
#endif

using namespace roo_comms;
namespace {

roo_scheduler::SchedulingService scheduler;

class Events : public DeviceEvents {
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

// Define ROO_PAIRING_LED for an active-high monochrome LED on a separate GPIO.
#ifdef ROO_PAIRING_LED
static_assert(ROO_PAIRING_LED != ROO_PAIRING_BUTTON,
              "Use separate LED and button pins");
roo_blink::esp32::GpioLed led(ROO_PAIRING_LED);
MonochromeLedSignaler signaler(led, scheduler);
Repeater repeater(scheduler, ROO_PAIRING_BUTTON, events, nullptr, &signaler);
#else
Repeater repeater(scheduler, ROO_PAIRING_BUTTON, events);
#endif

}  // namespace

void setup() {
  Serial.begin(115200);
  if (!repeater.begin()) {
    Serial.println("Cannot start repeater.");
    return;
  }
  const Address mac = repeater.address();
  Serial.printf("Station MAC: %02X:%02X:%02X:%02X:%02X:%02X\n", mac[0], mac[1],
                mac[2], mac[3], mac[4], mac[5]);
  Serial.println(
      "Open the hub window, then hold the pairing button for two seconds. "
      "Press again to cancel.");
}

void loop() { scheduler.run(); }
