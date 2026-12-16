#include "roo_comms/radio/hub_device.h"

#include <cmath>
#include <iterator>

namespace roo_comms {
namespace radio {
namespace {

namespace tx = roo_transceivers;
using tx::Quantity;

constexpr const char* kProbes[] = {"probe_1", "probe_2", "probe_3",
                                   "probe_4", "probe_5", "probe_6"};
constexpr const char* kRelays[] = {"relay_1", "relay_2", "relay_3", "relay_4",
                                   "relay_5", "relay_6", "relay_7", "relay_8"};

struct ReadOnly {
  bool command(uint32_t, bool, Command&) const { return false; }
};

struct EnvironmentalSensor : ReadOnly {
  explicit EnvironmentalSensor(const Descriptor& role)
      : descriptor(role.sensor()) {}

  void update(const State& state) { sample = state.sensor(); }

  template <typename Visit>
  void ports(Visit visit) const {
    if (descriptor.has_aht20()) {
      visit("aht20_temperature", Quantity::kTemperature,
            sample.has_aht20_temperature_celsius()
                ? sample.aht20_temperature_celsius()
                : NAN,
            0);
      visit("aht20_humidity", Quantity::kAirHumidity,
            sample.has_aht20_humidity_percent()
                ? sample.aht20_humidity_percent()
                : NAN,
            0);
    }
    if (descriptor.has_bmp280()) {
      visit("bmp280_temperature", Quantity::kTemperature,
            sample.has_bmp280_temperature_celsius()
                ? sample.bmp280_temperature_celsius()
                : NAN,
            0);
      visit("bmp280_pressure", Quantity::kPressure,
            sample.has_bmp280_pressure_pa() ? sample.bmp280_pressure_pa() : NAN,
            0);
    }
    for (size_t i = 0; i < descriptor.temperature_probe_count(); ++i) {
      visit(kProbes[i], Quantity::kTemperature,
            i < sample.probe_temperatures_celsius_size()
                ? sample.probe_temperatures_celsius(i)
                : NAN,
            0);
    }
  }

  roo::comms::PairingDescriptor_EnvironmentalSensor descriptor;
  roo::comms::EnvironmentalSensorState sample;
};

struct BinarySensor : ReadOnly {
  explicit BinarySensor(const Descriptor&) {}

  void update(const State& state) { sample = state.binary_sensor(); }

  template <typename Visit>
  void ports(Visit visit) const {
    visit("active", Quantity::kBinaryState,
          sample.has_active() ? sample.active() : NAN, 0);
  }

  roo::comms::BinarySensorState sample;
};

struct Relay {
  explicit Relay(const Descriptor& role) : count(role.relay().port_count()) {}

  void update(const State& state) { sample = state.relay(); }

  template <typename Visit>
  void ports(Visit visit) const {
    for (size_t i = 0; i < count; ++i) {
      uint32_t mask = 1u << i;
      visit(kRelays[i], Quantity::kBinaryState,
            sample.has_outputs() ? (sample.outputs() & mask) != 0 : NAN, mask);
    }
  }

  bool command(uint32_t mask, bool on, Command& out) const {
    out.mutable_relay()->set_mask(mask);
    out.mutable_relay()->set_outputs(on ? mask : 0);
    return true;
  }

  size_t count;
  roo::comms::RelayState sample;
};

struct SmartPlug {
  explicit SmartPlug(const Descriptor& role) : descriptor(role.smart_plug()) {}

  void update(const State& state) { sample = state.smart_plug(); }

  template <typename Visit>
  void ports(Visit visit) const {
    visit("on", Quantity::kBinaryState, sample.has_on() ? sample.on() : NAN, 1);
    if (descriptor.measures_voltage()) {
      visit("voltage", Quantity::kVoltage,
            sample.has_voltage_volts() ? sample.voltage_volts() : NAN, 0);
    }
    if (descriptor.measures_current()) {
      visit("current", Quantity::kElectricCurrent,
            sample.has_current_amps() ? sample.current_amps() : NAN, 0);
    }
    if (descriptor.measures_power()) {
      visit("power", Quantity::kPower,
            sample.has_power_watts() ? sample.power_watts() : NAN, 0);
    }
    if (descriptor.measures_energy()) {
      // roo_transceivers measures energy in joules.
      visit("energy", Quantity::kEnergy,
            sample.has_energy_wh() ? sample.energy_wh() * 3600.0f : NAN, 0);
    }
  }

  bool command(uint32_t mask, bool on, Command& out) const {
    auto* plug = out.mutable_smart_plug();
    if (mask == 0) {
      plug->clear_on();
    } else {
      plug->set_on(on);
    }
    return true;
  }

  roo::comms::PairingDescriptor_SmartPlug descriptor;
  roo::comms::SmartPlugState sample;
};

// Keep just the selected role's descriptor fields and readings per enrollment.
// A single port list drives discovery, lookup and writable output selection.
template <typename Role>
class StandardDevice final : public HubDevice {
 public:
  explicit StandardDevice(const Profile& profile)
      : role_(profile.descriptor),
        reports_power_((profile.flags & kPower) != 0) {}

  void getDescriptor(tx::Descriptor& descriptor) const override {
    forEachPort([&](const char* id, Quantity quantity, float, uint32_t mask) {
      auto* sensor = descriptor.add_sensors();
      sensor->set_id(id);
      sensor->set_quantity(quantity);
      if (mask != 0) {
        auto* actuator = descriptor.add_actuators();
        actuator->set_id(id);
        actuator->set_quantity(quantity);
      }
    });
  }

  tx::Measurement read(const tx::SensorId& id) const override {
    tx::Measurement result;
    forEachPort(
        [&](const char* name, Quantity quantity, float value, uint32_t) {
          if (id == name) result = tx::Measurement(quantity, received_, value);
        });
    return result;
  }

  bool update(const PowerState& power, const State& sample,
              roo_time::Uptime time) override {
    role_.update(sample);
    power_ = power;
    received_ = time;
    return true;
  }

  bool makeWrite(const tx::ActuatorId& id, float value,
                 Command& out) const override {
    if (value != 0.0f && value != 1.0f) return false;
    uint32_t mask = 0;
    role_.ports([&](const char* name, Quantity, float, uint32_t bit) {
      if (id == name) mask = bit;
    });
    return mask != 0 && role_.command(mask, value == 1.0f, out);
  }

  bool makeUpdate(Command& out) const override {
    return role_.command(0, false, out);
  }

 private:
  template <typename Visit>
  void forEachPort(Visit visit) const {
    role_.ports(visit);
    if (!reports_power_) return;
    visit("on_battery", Quantity::kBinaryState,
          power_.present ? power_.on_battery : NAN, 0);
    visit("battery_voltage", Quantity::kVoltage,
          power_.present && power_.battery_mv != 0xffff
              ? power_.battery_mv / 1000.0f
              : NAN,
          0);
  }

  Role role_;
  bool reports_power_;
  PowerState power_;
  roo_time::Uptime received_ = roo_time::Uptime::Start();
};

}  // namespace

std::unique_ptr<HubDevice> MakeHubDevice(const Address&,
                                         const Profile& profile) {
  if (!profile.supported()) return nullptr;
  const Descriptor& role = profile.descriptor;
  if (role.has_sensor()) {
    if (role.sensor().temperature_probe_count() > std::size(kProbes)) {
      return nullptr;
    }
    return std::make_unique<StandardDevice<EnvironmentalSensor>>(profile);
  }
  if (role.has_binary_sensor()) {
    return std::make_unique<StandardDevice<BinarySensor>>(profile);
  }
  if (role.has_relay()) {
    if (role.relay().port_count() > std::size(kRelays)) return nullptr;
    return std::make_unique<StandardDevice<Relay>>(profile);
  }
  if (role.has_smart_plug()) {
    return std::make_unique<StandardDevice<SmartPlug>>(profile);
  }
  return nullptr;
}

}  // namespace radio
}  // namespace roo_comms
