#include <Arduino.h>
#include <esp_timer.h>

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
Registry members(records);
roo_prefs::Collection meter("plug-meter");
roo_prefs::RetainedPref<uint64_t>::Cache total_cache{};
roo_prefs::RetainedPref<uint64_t> total(meter, "wh", total_cache);

struct Events : TerminalEvents {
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
LocalPairing pairing(4, memory);
std::unique_ptr<TerminalStation> device;
}  // namespace

void setup() {
  Serial.begin(115200);
  pinMode(kIndicator, OUTPUT);
  pairing.begin(records);
  role.mutable_smart_plug()->set_measures_power(true);
  role.mutable_smart_plug()->set_measures_energy(true);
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
  pairing.poll(now, *device, role, kActuator);
  static uint64_t next = 0;
  if (!device->pairing() && device->endpoint(radio_link.address()) != nullptr) {
    int key = Serial.read();
    // 'w' simulates one additional Wh from a persistent meter.
    if (key == 'w' && total.get() != UINT64_MAX &&
        total_cache.state !=
            roo_prefs::RetainedPref<uint64_t>::State::kUnknown &&
        total.set(total.get() + 1)) {
      next = now;
    }
    if (key == 't') {
      device->setLocalOutputs(now, events.on ? 0 : 1);
    } else if (now >= next) {
      device->publishState(now, {});
      next = now + 60000;
    }
  }
  delay(5);
}
