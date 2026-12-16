#pragma once

#include <functional>

#include "roo_comms/internal/device_key.h"
#include "roo_comms/radio/terminal_station.h"
#include "roo_scheduler.h"

namespace roo_comms {

class PairableDevice;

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
  LocalPairing(roo_scheduler::SchedulingService& scheduler, int gpio,
               PairingMemory& memory);
  ~LocalPairing();

  /// Latches power-on recovery and checks the device key with Wi-Fi off.
  /// On a failed key lookup the existing enrollment can still operate.
  void begin(Blobs& storage);

  /// Starts listening after station.begin(). Keep the station, descriptor
  /// and scheduler alive. Button events run on the station task.
  void listen(TerminalStation& station, const Descriptor& descriptor,
              uint8_t flags = 0);

 private:
  friend class ::roo_comms::PairableDevice;
  static void ButtonChanged(void* context);
  void watch(std::function<void()> changed);
  void sample(TerminalStation* station);
  void open(TerminalStation& station, const Descriptor& descriptor,
            uint8_t flags = 0);
  bool holding() const { return button_.holding(); }
  bool armWake();
  void recoverKey(bool pressed);
  void show(const Address& mac);
  bool down() const;
  roo_scheduler::SchedulingService& scheduler_;
  std::function<void()> changed_;
  roo_scheduler::Task edge_;
  roo_scheduler::SingletonTask timer_;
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
