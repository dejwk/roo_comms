#include "roo_comms/radio/hub_universe.h"

#include <algorithm>
#include <cmath>

#include "roo_io/net/mac_address.h"
#include "roo_time.h"

namespace roo_comms {
namespace radio {
namespace tx = roo_transceivers;
namespace {

using tx::Quantity;

constexpr const char* kProbes[] = {"probe_1", "probe_2", "probe_3",
                                   "probe_4", "probe_5", "probe_6"};
constexpr const char* kRelays[] = {"relay_1", "relay_2", "relay_3", "relay_4",
                                   "relay_5", "relay_6", "relay_7", "relay_8"};

}  // namespace

struct HubUniverse::Device {
  Address address;
  Bytes<8> pairing;
  Profile profile;
  State sample;
  PowerState power;
  roo_time::Uptime received = roo_time::Uptime::Start();

  // Project the same advertised ports for discovery, reads and writes.
  // A nonzero mask identifies a writable switch and its command bit.
  template <typename Visit>
  void forEachPort(Visit visit) const {
    const Descriptor& role = profile.descriptor;
    if (role.has_sensor()) {
      const auto& d = role.sensor();
      const auto& s = sample.sensor();
      if (d.has_aht20()) {
        visit("aht20_temperature", Quantity::kTemperature,
              s.has_aht20_temperature_celsius() ? s.aht20_temperature_celsius()
                                                : NAN,
              0);
        visit("aht20_humidity", Quantity::kAirHumidity,
              s.has_aht20_humidity_percent() ? s.aht20_humidity_percent() : NAN,
              0);
      }
      if (d.has_bmp280()) {
        visit("bmp280_temperature", Quantity::kTemperature,
              s.has_bmp280_temperature_celsius()
                  ? s.bmp280_temperature_celsius()
                  : NAN,
              0);
        visit("bmp280_pressure", Quantity::kPressure,
              s.has_bmp280_pressure_pa() ? s.bmp280_pressure_pa() : NAN, 0);
      }
      for (size_t i = 0; i < d.temperature_probe_count(); ++i) {
        visit(kProbes[i], Quantity::kTemperature,
              i < s.probe_temperatures_celsius_size()
                  ? s.probe_temperatures_celsius(i)
                  : NAN,
              0);
      }
    } else if (role.has_relay()) {
      const auto& s = sample.relay();
      for (size_t i = 0; i < role.relay().port_count(); ++i) {
        uint32_t mask = 1u << i;
        visit(kRelays[i], Quantity::kBinaryState,
              s.has_outputs() ? (s.outputs() & mask) != 0 : NAN, mask);
      }
    } else if (role.has_binary_sensor()) {
      const auto& s = sample.binary_sensor();
      visit("active", Quantity::kBinaryState, s.has_active() ? s.active() : NAN,
            0);
    } else if (role.has_smart_plug()) {
      const auto& d = role.smart_plug();
      const auto& s = sample.smart_plug();
      visit("on", Quantity::kBinaryState, s.has_on() ? s.on() : NAN, 1);
      if (d.measures_voltage()) {
        visit("voltage", Quantity::kVoltage,
              s.has_voltage_volts() ? s.voltage_volts() : NAN, 0);
      }
      if (d.measures_current()) {
        visit("current", Quantity::kElectricCurrent,
              s.has_current_amps() ? s.current_amps() : NAN, 0);
      }
      if (d.measures_power()) {
        visit("power", Quantity::kPower,
              s.has_power_watts() ? s.power_watts() : NAN, 0);
      }
      if (d.measures_energy()) {
        // roo_transceivers measures energy in joules.
        visit("energy", Quantity::kEnergy,
              s.has_energy_wh() ? s.energy_wh() * 3600.0f : NAN, 0);
      }
    }
    if ((profile.flags & kPower) != 0) {
      visit("on_battery", Quantity::kBinaryState,
            power.present ? power.on_battery : NAN, 0);
      visit("battery_voltage", Quantity::kVoltage,
            power.present && power.battery_mv != 0xffff
                ? power.battery_mv / 1000.0f
                : NAN,
            0);
    }
  }
};

HubUniverse::HubUniverse(Registry& registry, Link& link, HubEvents& events,
                         HubOptions options)
    : registry_(registry),
      events_(events),
      station_(registry, link, *this, options) {}

HubUniverse::~HubUniverse() = default;

size_t HubUniverse::deviceCount() const { return devices_.size(); }

bool HubUniverse::forEachDevice(
    std::function<bool(const tx::DeviceLocator&)> callback) const {
  for (const Device& device : devices_) {
    char mac[18];
    roo_io::MacAddress(device.address.data()).writeStringTo(mac);
    if (!callback(tx::DeviceLocator("roo", mac))) return false;
  }
  return true;
}

const HubUniverse::Device* HubUniverse::find(
    const tx::DeviceLocator& locator) const {
  if (locator.schema() != "roo" || locator.device_id().length() != 17) {
    return nullptr;
  }
  char text[18] = {};
  roo::string_view id = locator.device_id().view();
  std::copy(id.begin(), id.end(), text);
  roo_io::MacAddress mac;
  if (!mac.parseFrom(text)) return nullptr;
  Address address;
  mac.writeTo(address.data());
  for (const Device& device : devices_) {
    if (device.address == address) return &device;
  }
  return nullptr;
}

bool HubUniverse::getDeviceDescriptor(const tx::DeviceLocator& locator,
                                      tx::Descriptor& descriptor) const {
  const Device* device = find(locator);
  if (device == nullptr) return false;
  descriptor.Clear();
  device->forEachPort(
      [&](const char* id, Quantity quantity, float, uint32_t mask) {
        auto* sensor = descriptor.add_sensors();
        sensor->set_id(id);
        sensor->set_quantity(quantity);
        if (mask != 0) {
          auto* actuator = descriptor.add_actuators();
          actuator->set_id(id);
          actuator->set_quantity(quantity);
        }
      });
  return true;
}

tx::Measurement HubUniverse::read(const tx::SensorLocator& locator) const {
  const Device* device = find(locator.device_locator());
  if (device == nullptr) return {};
  tx::Measurement result;
  device->forEachPort(
      [&](const char* id, Quantity quantity, float value, uint32_t) {
        if (locator.sensor_id() == id) {
          result = tx::Measurement(quantity, device->received, value);
        }
      });
  return result;
}

bool HubUniverse::write(const tx::ActuatorLocator& locator, float value) {
  if (value != 0.0f && value != 1.0f) return false;
  const Device* device = find(locator.device_locator());
  if (device == nullptr) return false;
  uint32_t mask = 0;
  device->forEachPort([&](const char* id, Quantity, float, uint32_t bit) {
    if (locator.actuator_id() == id) mask = bit;
  });
  if (mask == 0) return false;
  Command command;
  if (device->profile.descriptor.has_relay()) {
    command.mutable_relay()->set_mask(mask);
    command.mutable_relay()->set_outputs(value == 1.0f ? mask : 0);
  } else {
    command.mutable_smart_plug()->set_on(value == 1.0f);
  }
  return station_.command(device->address, command) != 0;
}

void HubUniverse::requestUpdate() {
  for (const Device& device : devices_) {
    const Endpoint* endpoint = station_.endpoint(device.address);
    if (endpoint == nullptr || endpoint->status() == Status::Pending) continue;
    Command command;
    const Descriptor& role = device.profile.descriptor;
    if (role.has_relay()) {
      command.mutable_relay()->set_mask(0);
      command.mutable_relay()->set_outputs(0);
    } else if (role.has_smart_plug()) {
      command.mutable_smart_plug();
    } else {
      continue;
    }
    station_.command(device.address, command);
  }
}

void HubUniverse::addEventListener(tx::EventListener* listener) {
  if (listener != nullptr && std::find(listeners_.begin(), listeners_.end(),
                                       listener) == listeners_.end()) {
    listeners_.push_back(listener);
  }
}

void HubUniverse::removeEventListener(tx::EventListener* listener) {
  listeners_.erase(std::remove(listeners_.begin(), listeners_.end(), listener),
                   listeners_.end());
}

void HubUniverse::notify(void (tx::EventListener::*event)()) {
  for (tx::EventListener* listener : listeners_) (listener->*event)();
}

// Retain a snapshot across catalog changes only for the same enrollment.
// A replacement at the same MAC must start with unknown readings.
void HubUniverse::refresh() {
  const size_t previous = devices_.size();
  bool replaced = false;
  auto retired = [&](const Device& device) {
    const Entry* entry = registry_.device(device.address);
    if (entry == nullptr) return true;
    if (entry->credentials.member.id == device.pairing) return false;
    replaced = true;
    return true;
  };
  devices_.erase(std::remove_if(devices_.begin(), devices_.end(), retired),
                 devices_.end());
  const size_t retained = devices_.size();
  for (const Entry& entry : registry_.entries()) {
    if (std::any_of(devices_.begin(), devices_.end(), [&](const Device& d) {
          return d.address == entry.device;
        })) {
      continue;
    }
    Profile role;
    if (!entry.profile(role) || !role.supported() ||
        role.descriptor.has_repeater()) {
      continue;
    }
    Device& device = devices_.emplace_back();
    device.address = entry.device;
    device.pairing = entry.credentials.member.id;
    device.profile = role;
  }
  if (retained == previous && retained == devices_.size()) return;
  std::sort(
      devices_.begin(), devices_.end(),
      [](const Device& a, const Device& b) { return a.address < b.address; });
  notify(&tx::EventListener::devicesChanged);
  if (replaced) notify(&tx::EventListener::newReadingsAvailable);
}

void HubUniverse::devicesChanged() {
  refresh();
  events_.devicesChanged();
}

void HubUniverse::enrolled(const Address& device) { events_.enrolled(device); }

void HubUniverse::state(const Address& device, uint32_t sequence,
                        const uint32_t* ack_id, const PowerState& power,
                        const State& sample) {
  for (Device& current : devices_) {
    if (current.address != device) continue;
    current.sample = sample;
    current.power = power;
    current.received = roo_time::Uptime::Now();
    notify(&tx::EventListener::newReadingsAvailable);
    break;
  }
  events_.state(device, sequence, ack_id, power, sample);
}

}  // namespace radio
}  // namespace roo_comms
