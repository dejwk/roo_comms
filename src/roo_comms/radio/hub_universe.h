#pragma once

#include <vector>

#include "roo_comms/radio/hub_device.h"
#include "roo_comms/radio/hub_station.h"
#include "roo_transceivers.h"

namespace roo_comms {
namespace radio {

/// Exposes an enrolled hub to roo_transceivers, including UniverseServer.
/// Call station().begin() after loading the registry. Run the server's channel
/// callbacks and executor on the station task. Defer mutations from callbacks.
class HubUniverse final : public roo_transceivers::Universe, private HubEvents {
 public:
  /// Creates a hub on @p link using @p registry. Forwards all station events,
  /// including explicit pairing requests and command outcomes, to @p events.
  /// All three references must outlive the universe. Supply @p factory to
  /// customize the ports exposed by enrolled devices.
  HubUniverse(Registry& registry, Link& link, HubEvents& events,
              HubOptions options = {},
              HubDeviceFactory factory = MakeHubDevice);

  /// Provides local admission, removal and command control.
  HubStation& station() { return station_; }

  /// Counts enrolled terminals exposed by the device factory.
  size_t deviceCount() const override;

  /// Enumerates devices in MAC order, stopping when @p callback returns false.
  bool forEachDevice(std::function<bool(const roo_transceivers::DeviceLocator&)>
                         callback) const override;

  /// Lists the sensors and actuators advertised by an enrolled device.
  bool getDeviceDescriptor(
      const roo_transceivers::DeviceLocator& locator,
      roo_transceivers::Descriptor& descriptor) const override;

  /// Returns the last authenticated reading, or an initial measurement if
  /// unknown. Unavailable fields in a fresh snapshot have a NaN value.
  roo_transceivers::Measurement read(
      const roo_transceivers::SensorLocator& locator) const override;

  /// Returns true on local transmission success. The bounded wait only covers
  /// the radio send. A confirmed snapshot updates the reading asynchronously.
  bool write(const roo_transceivers::ActuatorLocator& locator,
             float value) override;

  /// Requests snapshots from actuators. Sensors publish independently.
  void requestUpdate() override;

  /// Subscribes @p listener until removal. The caller retains ownership.
  void addEventListener(roo_transceivers::EventListener* listener) override;

  /// Ends the subscription for @p listener.
  void removeEventListener(roo_transceivers::EventListener* listener) override;

 private:
  struct Device {
    Address address;
    Bytes<8> pairing;
    std::unique_ptr<HubDevice> adapter;
  };

  const Device* find(const roo_transceivers::DeviceLocator& locator) const;

  void refresh();

  void notify(void (roo_transceivers::EventListener::*event)());

  void devicesChanged() override;

  void enrolled(const Address& device) override;

  void state(const Address& device, uint32_t sequence, const uint32_t* ack_id,
             const PowerState& power, const State& sample) override;

  void candidate(const Address& device, const Profile& role,
                 const Selection& displayed, bool replacement) override {
    events_.candidate(device, role, displayed, replacement);
  }

  void selectionCleared(const Address& device) override {
    events_.selectionCleared(device);
  }

  void powerStateReceived(const Address& device, uint32_t generation,
                          uint32_t sequence, const PowerState& power) override {
    events_.powerStateReceived(device, generation, sequence, power);
  }

  void commandFinished(const Address& device, uint32_t id, Outcome outcome,
                       uint32_t remaining, uint32_t different) override {
    events_.commandFinished(device, id, outcome, remaining, different);
  }

  const Registry& registry_;
  HubEvents& events_;
  HubDeviceFactory factory_;
  std::vector<Device> devices_;
  std::vector<roo_transceivers::EventListener*> listeners_;
  HubStation station_;
};

}  // namespace radio
}  // namespace roo_comms
