#pragma once
#include "roo_comms/radio/device_key.h"
#include "roo_comms/radio/terminal_station.h"

namespace roo_comms {
namespace radio {

/// Retain in RTC memory only on boards with a trusted deep sleep wake path.
struct PairingMemory {
  PinCache key;
  bool consumed = false;
};

/// Local button and Serial adapter for ESP32 examples. Use a button wired
/// to ground on a wake-capable pin. Never redirect Serial to a network sink.
class LocalPairing {
 public:
  /// Binds the active-low button and its application-owned retained state.
  LocalPairing(int gpio, PairingMemory& memory)
      : gpio_(gpio), memory_(memory) {}

  /// Latches power-on recovery and checks the device key with Wi-Fi off.
  /// On a failed key lookup the existing enrollment can still operate.
  void begin(Blobs& storage);

  /// Services cancellation and a two-second press. Returns true while a
  /// fresh press still needs a decision. Pass the exact advertised flags.
  bool poll(uint64_t now, TerminalStation& station,
            const Descriptor& descriptor, uint8_t flags = 0);

  /// Poll on button edges and at this monotonic millisecond, if any.
  uint64_t nextPoll() const { return button_.nextPoll(); }

  /// Arms the next button edge before sleep. A consumed press wakes on release.
  bool armWake();

  /// Samples a button wake before starting the radio. True latches a pairing
  /// request for poll(). While nextPoll() is finite, wait for an edge or that
  /// deadline before sampling again.
  bool pollPress(uint64_t now);

  /// Waits for the initial press decision before enabling the radio on a
  /// button wake. Returns true if the user requested pairing.
  bool awaitPress();

 private:
  void show(const Address& mac);
  bool down() const;
  int gpio_;
  PairingMemory& memory_;
  PairingButton button_;
  Pin pin_;
  Blobs* deferred_ = nullptr;
  Address mac_{};
  bool requested_ = false;
};

}  // namespace radio
}  // namespace roo_comms
