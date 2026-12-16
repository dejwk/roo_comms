#pragma once

#include <functional>
#include <memory>

#include "roo_comms/radio/codec.h"
#include "roo_comms/radio/commissioning.h"
#include "roo_transceivers.h"

namespace roo_comms {
namespace radio {

/// Maps one enrollment to transceiver ports. The universe owns each adapter
/// until removal or replacement. The station handles all radio operations.
class HubDevice {
 public:
  virtual ~HubDevice() = default;

  /// Adds the advertised ports to an empty @p descriptor.
  virtual void getDescriptor(
      roo_transceivers::Descriptor& descriptor) const = 0;

  /// Returns the last accepted reading, or an initial measurement if unknown.
  virtual roo_transceivers::Measurement read(
      const roo_transceivers::SensorId& id) const = 0;

  /// Consumes an authenticated snapshot received at @p time. Return false to
  /// reject invalid application data without changing any readings.
  virtual bool update(const PowerState& power, const State& sample,
                      roo_time::Uptime time) = 0;

  /// Builds a command for a valid write. Read-only devices reject writes.
  virtual bool makeWrite(const roo_transceivers::ActuatorId& id, float value,
                         Command& command) const {
    return false;
  }

  /// Builds a read-only refresh command. Push-only devices skip requests.
  virtual bool makeUpdate(Command& command) const { return false; }
};

/// Creates one adapter from the device address and public enrollment profile.
/// Copy any retained fields. Returning nullptr hides the device from the
/// universe and leaves pairing and authenticated station callbacks unchanged.
using HubDeviceFactory =
    std::function<std::unique_ptr<HubDevice>(const Address&, const Profile&)>;

/// Creates the standard environmental, binary, relay or smart plug adapter.
/// Custom factories can delegate built-in roles here.
std::unique_ptr<HubDevice> MakeHubDevice(const Address& device,
                                         const Profile& profile);

}  // namespace radio
}  // namespace roo_comms
