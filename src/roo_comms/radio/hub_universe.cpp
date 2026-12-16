#include "roo_comms/radio/hub_universe.h"

#include <algorithm>
#include <utility>

#include "roo_io/net/mac_address.h"
#include "roo_time.h"

namespace roo_comms {
namespace radio {
namespace tx = roo_transceivers;

HubUniverse::HubUniverse(Registry& registry, Link& link, HubEvents& events,
                         HubOptions options, HubDeviceFactory factory)
    : registry_(registry),
      events_(events),
      factory_(std::move(factory)),
      station_(registry, link, *this, options) {}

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
  device->adapter->getDescriptor(descriptor);
  return true;
}

tx::Measurement HubUniverse::read(const tx::SensorLocator& locator) const {
  const Device* device = find(locator.device_locator());
  if (device == nullptr) return {};
  return device->adapter->read(locator.sensor_id());
}

bool HubUniverse::write(const tx::ActuatorLocator& locator, float value) {
  const Device* device = find(locator.device_locator());
  Command command;
  return device != nullptr &&
         device->adapter->makeWrite(locator.actuator_id(), value, command) &&
         station_.commandAndWait(device->address, command) != 0;
}

void HubUniverse::requestUpdate() {
  for (const Device& device : devices_) {
    const Endpoint* endpoint = station_.endpoint(device.address);
    if (endpoint == nullptr || endpoint->status() == Status::Pending) continue;
    Command command;
    if (device.adapter->makeUpdate(command)) {
      station_.command(device.address, command);
    }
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
    if (!factory_) continue;
    std::unique_ptr<HubDevice> adapter = factory_(entry.device, role);
    if (adapter != nullptr) {
      devices_.push_back(
          {entry.device, entry.credentials.member.id, std::move(adapter)});
    }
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
    if (current.adapter->update(power, sample, roo_time::Uptime::Now())) {
      notify(&tx::EventListener::newReadingsAvailable);
    }
    break;
  }
  events_.state(device, sequence, ack_id, power, sample);
}

}  // namespace radio
}  // namespace roo_comms
