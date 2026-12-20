#include "roo_comms/hub/hub.h"

#include <algorithm>
#include <utility>

#include "roo_comms/radio/esp_now_link.h"
#include "roo_io/net/mac_address.h"
#include "roo_time.h"

namespace roo_comms {
namespace tx = roo_transceivers;

// Own the production dependencies only for the scheduler-based constructor.
struct Hub::Resources {
  explicit Resources(roo_scheduler::Scheduler& scheduler) : link(scheduler) {}

  // Create an identity only if no current installation exists.
  bool start(uint8_t initial_channel, Mode mode) {
    if (!link.begin(mode)) return false;
    const radio::Read loaded =
        registry.load(radio::StorageSource::CurrentInstallation);
    if (loaded == radio::Read::Error) return false;
    if (loaded == radio::Read::Missing) {
      const uint8_t channel =
          initial_channel == 0 ? link.first() : initial_channel;
      if (channel < link.first() || channel >= link.first() + link.count() ||
          !registry.createHub(channel)) {
        return false;
      }
    }
    return true;
  }

  radio::PreferenceBlobs primary{"roo-v1-hub"};
  radio::PreferenceBlobs alternate{"roo-v1-hub-b"};
  radio::PreferenceBlobs heads{"roo-v1-hub-h"};
  radio::WitnessedBlobs storage{primary, alternate, heads};
  radio::Registry registry{storage};
  radio::EspNowLink link;
};

Hub::Hub(roo_scheduler::Scheduler& scheduler, HubEvents& events,
         HubOptions options, HubDeviceFactory factory)
    : resources_(std::make_unique<Resources>(scheduler)),
      registry_(resources_->registry),
      events_(events),
      factory_(std::move(factory)),
      station_(resources_->registry, resources_->link, *this, options) {}

Hub::Hub(radio::Registry& registry, radio::Link& link, HubEvents& events,
         HubOptions options, HubDeviceFactory factory)
    : registry_(registry),
      events_(events),
      factory_(std::move(factory)),
      station_(registry, link, *this, options) {}

Hub::~Hub() = default;

bool Hub::begin(uint8_t initial_channel, Mode mode) {
  if (resources_ == nullptr) {
    if (initial_channel != 0 || mode != kLongRangeMode) return false;
  } else if (!resources_->start(initial_channel, mode)) {
    return false;
  }

  // A new session has no fresh measurements, even if the same enrollment
  // is restored. Historical output masks remain available via lastOutputs().
  const bool restarting = !devices_.empty();
  devices_.clear();
  const bool started = station_.begin();
  if (restarting) {
    if (devices_.empty()) notify(&tx::EventListener::devicesChanged);
    notify(&tx::EventListener::newReadingsAvailable);
  }
  return started;
}

bool Hub::getProfile(const Address& device, Profile& profile) const {
  const radio::Entry* entry = registry_.device(device);
  return registry_.ready() && entry != nullptr && entry->profile(profile);
}

size_t Hub::deviceCount() const { return devices_.size(); }

bool Hub::forEachDevice(
    std::function<bool(const tx::DeviceLocator&)> callback) const {
  for (const Device& device : devices_) {
    char mac[18];
    roo_io::MacAddress(device.address.data()).writeStringTo(mac);
    if (!callback(tx::DeviceLocator("roo", mac))) return false;
  }
  return true;
}

const Hub::Device* Hub::find(const tx::DeviceLocator& locator) const {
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
  return find(address);
}

const Hub::Device* Hub::find(const Address& address) const {
  for (const Device& device : devices_) {
    if (device.address == address) return &device;
  }
  return nullptr;
}

bool Hub::getDeviceDescriptor(const tx::DeviceLocator& locator,
                              tx::Descriptor& descriptor) const {
  const Device* device = find(locator);
  if (device == nullptr) return false;
  descriptor.Clear();
  device->adapter->getDescriptor(descriptor);
  return true;
}

tx::Measurement Hub::read(const tx::SensorLocator& locator) const {
  const Device* device = find(locator.device_locator());
  if (device == nullptr) return {};
  return device->adapter->read(locator.sensor_id());
}

bool Hub::write(const tx::ActuatorLocator& locator, float value) {
  const Device* device = find(locator.device_locator());
  Command command;
  return device != nullptr &&
         device->adapter->makeWrite(locator.actuator_id(), value, command) &&
         station_.commandAndWait(device->address, command).valid();
}

bool Hub::makePollCommand(const Address& address, Command& out) const {
  const Device* device = find(address);
  return device != nullptr && device->adapter->makeUpdate(out);
}

void Hub::requestUpdate() {
  for (const Device& device : devices_) {
    const radio::Endpoint* endpoint = station_.endpoint(device.address);
    if (endpoint == nullptr || endpoint->hasPendingCommands()) continue;
    Command command;
    if (device.adapter->makeUpdate(command)) {
      station_.command(device.address, command);
    }
  }
}

void Hub::addEventListener(tx::EventListener* listener) {
  if (listener != nullptr && std::find(listeners_.begin(), listeners_.end(),
                                       listener) == listeners_.end()) {
    listeners_.push_back(listener);
  }
}

void Hub::removeEventListener(tx::EventListener* listener) {
  listeners_.erase(std::remove(listeners_.begin(), listeners_.end(), listener),
                   listeners_.end());
}

void Hub::notify(void (tx::EventListener::*event)()) {
  for (tx::EventListener* listener : listeners_) (listener->*event)();
}

// Retain a snapshot across catalog changes only for the same enrollment.
// A replacement at the same MAC must start with unknown readings.
void Hub::refresh() {
  const size_t previous = devices_.size();
  bool replaced = false;
  auto retired = [&](const Device& device) {
    const radio::Entry* entry = registry_.device(device.address);
    if (entry == nullptr) return true;
    if (entry->credentials.member.id == device.pairing) return false;
    replaced = true;
    return true;
  };
  devices_.erase(std::remove_if(devices_.begin(), devices_.end(), retired),
                 devices_.end());
  const size_t retained = devices_.size();
  for (const radio::Entry& entry : registry_.entries()) {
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
    if (factory_ == nullptr) continue;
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

void Hub::devicesChanged() {
  refresh();
  events_.devicesChanged();
}

void Hub::enrolled(const Address& device) { events_.enrolled(device); }

void Hub::state(const Address& device, uint32_t sequence,
                const Snapshot& sample) {
  for (Device& current : devices_) {
    if (current.address != device) continue;
    if (current.adapter->update(sample.power, sample.state,
                                roo_time::Uptime::Now())) {
      notify(&tx::EventListener::newReadingsAvailable);
    }
    break;
  }
  events_.state(device, sequence, sample);
}

}  // namespace roo_comms
