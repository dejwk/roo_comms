#include <Arduino.h>

#include "roo_comms/radio/esp_now_link.h"
#include "roo_comms/radio/local_pairing.h"
#include "roo_comms/radio/terminal_station.h"
#include "roo_prefs/retained_pref.h"

namespace {
using namespace roo_comms::radio;
constexpr int kIndicator = 2;
roo_scheduler::SchedulingService scheduler;
EspNowLink radio_link(scheduler);
PreferenceBlobs primary("plug");
PreferenceBlobs backup("plug-b");
PreferenceBlobs heads("plug-h");
WitnessedBlobs records(primary, backup, heads);
PairingStore store(records);
roo_prefs::Collection meter("plug-meter");
roo_prefs::RetainedPref<uint64_t>::Cache total_cache{};
roo_prefs::RetainedPref<uint64_t> total(meter, "wh", total_cache);

void Report();
roo_scheduler::SingletonTask report(scheduler, Report);

struct Events : TerminalEvents {
  void pairingChanged(bool active) override {
    if (!active) report.scheduleNow();
  }

  bool on = false;
  bool apply(uint32_t value) override {
    on = value != 0;
    digitalWrite(kIndicator, on ? HIGH : LOW);
    return true;
  }
  void plugMeasurements(roo::comms::SmartPlugState& state) override {
    // Simulate an unloaded outlet. Never infer switch state from watts.
    state.set_power_watts(0);
    if (total.isSet()) state.set_energy_wh(total.get());
  }
} events;
Descriptor role;
PairingMemory memory;
TerminalStation device(store, radio_link, events);
LocalPairing pairing(scheduler, 4, memory);

void Report() {
  if (device.pairing() || device.endpoint() == nullptr ||
      device.endpoint()->status() == Status::PairingLost) {
    return;
  }
  device.publishState({});
  report.scheduleAfter(roo_time::Seconds(60));
}

void ReadConsole() {
  if (device.pairing() || device.endpoint() == nullptr) return;
  int key = Serial.read();
  // 'w' simulates one additional Wh from a persistent meter.
  if (key == 'w' && total.get() != UINT64_MAX &&
      total_cache.state != roo_prefs::RetainedPref<uint64_t>::State::kUnknown &&
      total.set(total.get() + 1)) {
    report.scheduleNow();
  } else if (key == 't') {
    device.setLocalOutputs(events.on ? 0 : 1);
  }
}

roo_scheduler::RepetitiveTask console(scheduler, roo_time::Millis(20),
                                      ReadConsole);
}  // namespace

void setup() {
  Serial.begin(115200);
  pinMode(kIndicator, OUTPUT);
  pairing.begin(records);
  role.mutable_smart_plug()->set_measures_power(true);
  role.mutable_smart_plug()->set_measures_energy(true);
  if (!radio_link.begin() ||
      store.load(StorageSource::CurrentInstallation) != Read::Ok) {
    return;
  }
  if (!device.begin()) return;
  pairing.listen(device, role, kActuator);
  report.scheduleNow();
  console.start();
}

void loop() { scheduler.run(); }
