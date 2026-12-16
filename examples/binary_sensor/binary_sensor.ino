#include <Arduino.h>
#include <esp_timer.h>

#include "roo_comms/radio/binary_reports.h"
#include "roo_comms/radio/esp_now_link.h"
#include "roo_comms/radio/local_pairing.h"
#include "roo_comms/radio/terminal_station.h"

namespace {
using namespace roo_comms::radio;
constexpr int kInput = 5;
constexpr uint32_t kHoldMs = 3000;
BinaryReports reports(kHoldMs);
roo_scheduler::SchedulingService scheduler;
EspNowLink radio_link(scheduler);
PreferenceBlobs primary("motion");
PreferenceBlobs backup("motion-b");
PreferenceBlobs heads("motion-h");
WitnessedBlobs records(primary, backup, heads);
Registry members(records);
TerminalEvents events;
Descriptor role;
PairingMemory memory;
LocalPairing pairing(4, memory);
std::unique_ptr<TerminalStation> device;
}  // namespace

void setup() {
  Serial.begin(115200);
  pairing.begin(records);
  pinMode(kInput, INPUT_PULLUP);
  role.mutable_binary_sensor()->set_type(
      roo::comms::PairingDescriptor::BinarySensor::Type::kMotion);
  role.mutable_binary_sensor()->set_hold_ms(kHoldMs);
  if (!radio_link.begin() ||
      members.load(false, Registry::Source::CurrentInstallation) != Read::Ok) {
    return;
  }
  device = std::make_unique<TerminalStation>(
      members, radio_link, events, radio_link.first(), radio_link.count());
  if (!device->begin()) device.reset();
}

void loop() {
  if (device == nullptr) {
    delay(10);
    return;
  }
  uint64_t now = esp_timer_get_time() / 1000;
  scheduler.executeEligibleTasks();
  pairing.poll(now, *device, role);
  State state;
  if (!device->pairing() && device->endpoint(radio_link.address()) != nullptr &&
      reports.sample(now, digitalRead(kInput) == LOW, state)) {
    device->publishState(now, state);
  }
  delay(5);
}
