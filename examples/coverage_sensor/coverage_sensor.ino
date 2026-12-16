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

#ifndef ROO_CHECK_BUDGET_MS
#define ROO_CHECK_BUDGET_MS 550
#endif
using namespace roo_comms;
using namespace roo_comms::radio;
namespace {

#ifndef ROO_TESTING
RTC_DATA_ATTR
#endif
PairingMemory pairing_memory{};

roo_scheduler::SchedulingService scheduler;
EspNowLink radio_link(scheduler);
PreferenceBlobs primary("roo-v1-device");
PreferenceBlobs alternate("roo-v1-device-b");
PreferenceBlobs heads("roo-v1-device-h");
WitnessedBlobs blobs(primary, alternate, heads);
PairingStore store(blobs);
unsigned sent = 0;
bool waiting = false;
roo_time::Uptime started;
void Measure();
roo_scheduler::RepetitiveTask measurements(scheduler, roo_time::Seconds(1),
                                           Measure);

class Events : public DeviceEvents {
  void statusChanged(RadioStatus status) override {
    if (!waiting || status == RadioStatus::Pending) return;
    const char* outcome = "local_error";
    if (status == RadioStatus::Recognized) {
      outcome = "recognized";
    } else if (status == RadioStatus::Unconfirmed) {
      outcome = "timeout";
    } else if (status == RadioStatus::PairingLost) {
      outcome = "pairing_lost";
    }
    Serial.printf(
        "%u,%s,%lu\n", sent, outcome,
        static_cast<unsigned long>((radio_link.now() - started).inMillis()));
    waiting = false;
    if (sent == 1000 || status == RadioStatus::PairingLost) measurements.stop();
  }

  void enrolled(const Address&) override {
    Serial.println("Enrolled with hub.");
  }
} events;
TerminalStation device(store, radio_link, events);
Descriptor descriptor;
LocalPairing pairing(scheduler, ROO_PAIRING_BUTTON, pairing_memory);

// Each row measures a real radio exchange with five fixed bench inputs.
void Measure() {
  if (waiting || device.pairing()) return;
  State msg;
  auto* sample = msg.mutable_sensor();
  sample->add_probe_temperatures_celsius(20);
  sample->set_aht20_temperature_celsius(20);
  sample->set_aht20_humidity_percent(50);
  sample->set_bmp280_temperature_celsius(20);
  sample->set_bmp280_pressure_pa(100000);
  ++sent;
  started = radio_link.now();
  const bool queued = device.publishState(
      msg, Check::Now, roo_time::Millis(ROO_CHECK_BUDGET_MS));
  waiting = queued && device.endpoint()->status() == RadioStatus::Pending;
  if (!waiting) {
    Serial.printf("%u,local_error,0\n", sent);
    if (sent == 1000) measurements.stop();
  }
}

void ReadConsole() {
  if (measurements.is_active() || device.endpoint() == nullptr ||
      Serial.read() != 'b') {
    return;
  }
  sent = 0;
  Serial.println("sample,outcome,elapsed_ms");
  measurements.startInstantly();
}

roo_scheduler::RepetitiveTask console(scheduler, roo_time::Millis(20),
                                      ReadConsole);
}  // namespace
void setup() {
  Serial.begin(115200);
  pairing.begin(blobs);
  if (!radio_link.begin() ||
      store.load(StorageSource::CurrentInstallation) != Read::Ok) {
    return;
  }
  descriptor.mutable_sensor()->set_temperature_probe_count(1);
  descriptor.mutable_sensor()->set_has_aht20(true);
  descriptor.mutable_sensor()->set_has_bmp280(true);
  if (!device.begin(descriptor)) return;
  pairing.listen(device, descriptor);
  console.start();
  Serial.printf("Station MAC: %02X:%02X:%02X:%02X:%02X:%02X\n",
                radio_link.address()[0], radio_link.address()[1],
                radio_link.address()[2], radio_link.address()[3],
                radio_link.address()[4], radio_link.address()[5]);
  Serial.println("After enrollment send b to run the coverage measurement.");
  Serial.println(
      "Open the hub window, then hold the pairing button for two seconds. "
      "Press again to "
      "cancel.");
}

void loop() { scheduler.run(); }
