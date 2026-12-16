#include <Arduino.h>

#include "roo_comms/device/binary_reports.h"
#include "roo_comms/radio/esp_now_link.h"
#include "roo_comms/radio/local_pairing.h"
#include "roo_comms/radio/terminal_station.h"

namespace {

using namespace roo_comms;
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
PairingStore store(records);
void Sample(bool edge);
roo_scheduler::SingletonTask refresh(scheduler, [] { Sample(false); });

struct Events : DeviceEvents {
  void pairingChanged(bool active) override {
    if (!active) refresh.scheduleNow();
  }

  void enrolled(const Address&) override { reports = BinaryReports(kHoldMs); }
} events;
Descriptor role;
PairingMemory memory;
TerminalStation device(store, radio_link, events);
LocalPairing pairing(scheduler, 4, memory);

// Each edge extends the hold, even if a short pulse has already ended.
void Sample(bool edge) {
  if (device.pairing() || device.endpoint() == nullptr ||
      device.endpoint()->status() == RadioStatus::PairingLost) {
    return;
  }
  State state;
  if (reports.sample(radio_link.now(), edge || digitalRead(kInput) == LOW,
                     state)) {
    device.publishState(state);
  }
  refresh.scheduleOn(roo_time::Uptime::Start() +
                     roo_time::Millis(reports.deadline()));
}

roo_scheduler::Task motion([] { Sample(true); });

void ARDUINO_ISR_ATTR InputChanged() {
#if ROO_THREADS_HAS_ISR_SUPPORT
  scheduler.tryScheduleNowFromIsr(motion);
#elif defined(ROO_TESTING)
  scheduler.scheduleNow(motion);
#endif
}

}  // namespace

void setup() {
  Serial.begin(115200);
  pairing.begin(records);
  pinMode(kInput, INPUT_PULLUP);
  role.mutable_binary_sensor()->set_type(
      roo::comms::PairingDescriptor::BinarySensor::Type::kMotion);
  role.mutable_binary_sensor()->set_hold_ms(kHoldMs);
  if (!radio_link.begin() ||
      store.load(StorageSource::CurrentInstallation) != Read::Ok) {
    return;
  }
  if (!device.begin(role)) return;
  pairing.listen(device, role);
  attachInterrupt(digitalPinToInterrupt(kInput), InputChanged, CHANGE);
  refresh.scheduleNow();
}

void loop() { scheduler.run(); }
