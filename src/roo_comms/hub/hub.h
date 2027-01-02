#pragma once

#include <functional>
#include <memory>
#include <optional>
#include <vector>

#include "roo_comms/hub/hub_device.h"
#include "roo_comms/mode.h"
#include "roo_comms/radio/hub_station.h"
#include "roo_scheduler.h"
#include "roo_time.h"
#include "roo_transceivers.h"

namespace roo_comms {

/// Manages a secure hub and exposes enrolled devices to roo_transceivers.
/// Use one scheduler task for the radio, application and UniverseServer.
/// Defer mutations from callbacks.
class Hub final : public roo_transceivers::Universe, private HubEvents {
 public:
  /// Uses the default ESP-NOW link and the current installation in NVS.
  /// Keep @p scheduler and @p events alive for the lifetime of this hub.
  /// Supply @p factory to customize the transceiver ports.
  Hub(roo_scheduler::Scheduler& scheduler, HubEvents& events,
      HubOptions options = {}, HubDeviceFactory factory = MakeHubDevice);

  /// Creates a hub on @p link using @p registry. Forwards all station events,
  /// including explicit pairing requests and command outcomes, to @p events.
  /// All three references must outlive the universe. Supply @p factory to
  /// customize the ports exposed by enrolled devices.
  Hub(radio::Registry& registry, radio::Link& link, HubEvents& events,
      HubOptions options = {}, HubDeviceFactory factory = MakeHubDevice);

  ~Hub() override;

  /// Restores the saved channel and enrollments. On empty storage, use
  /// @p initial_channel or the first legal channel if zero. Set @p mode to
  /// match the devices. For an injected link, start it and load its registry
  /// first, then call begin() with no arguments. Restarting clears readings
  /// and reports outstanding commands as unconfirmed.
  bool begin(uint8_t initial_channel = 0, Mode mode = kLongRangeMode);

  /// Opens a two-minute admission window after explicit user interaction.
  bool openPairing() { return station_.openPairing(); }

  /// Closes the window and discards all pending approvals.
  void cancelPairing() { station_.cancel(); }

  /// Approves the displayed @p selection using exactly @p length decimal
  /// digits, including leading zeros. Replacing a device requires consent.
  bool approve(const PairingSelection& selection, const char* digits,
               size_t length, bool replace = false) {
    return station_.approve(selection, digits, length, replace);
  }

  /// Removes one device, including a repeater, and cancels its pending work.
  bool remove(const Address& device) { return station_.remove(device); }

  /// Removes all terminals while keeping repeaters and the signing identity.
  bool reset() { return station_.reset(); }

  /// Copies the enrolled role of @p device into @p profile if present.
  bool getProfile(const Address& device, Profile& profile) const;

  /// Returns an invalid ID on local failure. Match the ID to commandFinished()
  /// for the outcome of an accepted asynchronous read or write.
  CommandId command(const Address& device, const Command& message,
                    roo_time::Duration budget = kDefaultBudget) {
    return station_.command(device, message, budget);
  }

  /// Returns the last durable output mask, possibly from an earlier boot.
  /// Use read() for a fresh observation in the current session.
  std::optional<uint32_t> lastOutputs(const Address& device) const {
    return station_.lastOutputs(device);
  }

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

  /// Immediately requests snapshots from idle actuators, independently of
  /// background polling. Sensors publish independently.
  void requestUpdate() override;

  /// Subscribes @p listener until removal. The caller retains ownership.
  void addEventListener(roo_transceivers::EventListener* listener) override;

  /// Ends the subscription for @p listener.
  void removeEventListener(roo_transceivers::EventListener* listener) override;

 private:
  struct Device {
    Address address;
    radio::Bytes<8> pairing;
    std::unique_ptr<HubDevice> adapter;
  };

  const Device* find(const roo_transceivers::DeviceLocator& locator) const;

  const Device* find(const Address& address) const;

  bool makePollCommand(const Address& device, Command& out) const override;

  void refresh();

  void notify(void (roo_transceivers::EventListener::*event)());

  void devicesChanged() override;

  void enrolled(const Address& device) override;

  void state(const Address& device, uint32_t sequence,
             const Snapshot& sample) override;

  void candidate(const PairingSelection& selection,
                 const Profile& role) override {
    events_.candidate(selection, role);
  }

  void selectionCleared(const Address& device) override {
    events_.selectionCleared(device);
  }

  void powerStateReceived(const Address& device, uint32_t generation,
                          uint32_t sequence, const PowerState& power) override {
    events_.powerStateReceived(device, generation, sequence, power);
  }

  void commandFinished(const Address& device, CommandId id, Outcome outcome,
                       uint32_t remaining, uint32_t different) override {
    events_.commandFinished(device, id, outcome, remaining, different);
  }

  struct Resources;
  std::unique_ptr<Resources> resources_;
  const radio::Registry& registry_;
  HubEvents& events_;
  HubDeviceFactory factory_;
  std::vector<Device> devices_;
  std::vector<roo_transceivers::EventListener*> listeners_;
  radio::HubStation station_;
};

}  // namespace roo_comms
