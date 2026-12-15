#pragma once
#include "roo_comms/radio/frame.h"
namespace roo_comms {
namespace radio {
#ifndef ROO_COMMS_PIN_DIGITS
#define ROO_COMMS_PIN_DIGITS 6
#endif
#ifndef ROO_COMMS_HUB_MIN_PIN_DIGITS
#define ROO_COMMS_HUB_MIN_PIN_DIGITS 6
#endif
static_assert(ROO_COMMS_PIN_DIGITS >= 4 && ROO_COMMS_PIN_DIGITS <= 10,
              "Device PIN must have 4 to 10 digits");
static_assert(ROO_COMMS_HUB_MIN_PIN_DIGITS >= 4 &&
                  ROO_COMMS_HUB_MIN_PIN_DIGITS <= 10,
              "Hub minimum must be 4 to 10 digits");

/// Exact decimal digits, with the public profile equal to the byte count.
struct Pin {
  Bytes<10> digits{};
  uint8_t length = 0;
  ~Pin() { crypto::Wipe(digits.data(), digits.size()); }
};

using Address = Bytes<6>;
enum class Step : uint8_t {
  Ready,
  Discover,
  Invite,
  Request,
  HubProof,
  DeviceProof,
  Enroll
};

/// Direct commissioning frame. Payload fields use the order defined for the
/// step.
struct Commission {
  Step step;
  Address device;
  Bytes<16> transaction;
  Bytes<136> fields{};
  size_t size = 0;
};

/// Encodes an exact-length commissioning message.
bool Encode(const Commission& message, Packet& wire);

/// Parses and bounds direct commissioning frames. Callers check source and
/// session.
bool Decode(const Packet& wire, Commission& message);

/// Copies 4 through 10 decimal digits verbatim, preserving leading zeros.
bool ParseCode(const char* digits, size_t length, Pin& value);

/// Tracks all ready hubs observed on a complete regulatory channel sweep.
class Discovery {
 public:
  /// Records a Ready for our MAC and nonce heard on the advertised channel.
  bool observe(const Commission& ready, const Address& source, uint8_t channel,
               const Address& device, const Bytes<16>& nonce);

  /// True once a second distinct ready hub has been heard.
  bool ambiguous() const { return ambiguous_; }

  /// Returns the sole ready candidate after the caller completes a channel
  /// sweep.
  bool selected(Address& hub, Bytes<8>& network, uint8_t& channel) const;

 private:
  Address hub_{};
  Bytes<8> network_{};
  uint8_t channel_ = 0;
  bool ambiguous_ = false;
};
}  // namespace radio
}  // namespace roo_comms
