#include <Arduino.h>

#include "roo_comms/device/pairable_device.h"
#include "roo_prefs/retained_pref.h"

namespace {

using namespace roo_comms;
constexpr int kIndicator = 2;
constexpr auto kReportInterval = roo_time::Seconds(60);
roo_scheduler::SchedulingService scheduler;
radio::PreferenceBlobs primary("plug");
radio::PreferenceBlobs backup("plug-b");
radio::PreferenceBlobs heads("plug-h");
radio::WitnessedBlobs records(primary, backup, heads);
roo_prefs::Collection meter("plug-meter");
roo_prefs::RetainedPref<uint64_t>::Cache total_cache{};
roo_prefs::RetainedPref<uint64_t> total(meter, "wh", total_cache);

void Report();
roo_scheduler::SingletonTask report(scheduler, Report);

struct Events : DeviceEvents {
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
PairableDevice::Memory memory;
PairableDevice device(scheduler, 4, memory, nullptr, &records);

void Report() {
  if (device.state() != DeviceState::Ready) return;
  device.publishState({}, [](ReportResult) {});
  report.scheduleAfter(kReportInterval);
}

void ReadConsole() {
  if (device.state() != DeviceState::Ready) return;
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
  digitalWrite(kIndicator, LOW);
  role.mutable_smart_plug()->set_measures_power(true);
  role.mutable_smart_plug()->set_measures_energy(true);
  PairableDevice::Options options;
  options.events = &events;
  device.begin(
      role,
      [startup = true](DeviceState state) mutable {
        // Restoration already sends a snapshot. Report immediately after
        // pairing.
        if (state == DeviceState::Ready) {
          report.scheduleAfter(startup ? kReportInterval
                                       : roo_time::Duration());
        }
        startup = false;
        if (state == DeviceState::Unpaired ||
            state == DeviceState::Incompatible || state == DeviceState::Error) {
          events.apply(0);
        }
      },
      options);
  console.start();
}

void loop() { scheduler.run(); }
