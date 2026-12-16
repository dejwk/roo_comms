#pragma once

#include "roo_comms/internal/spake.h"
#include "roo_comms/radio/blobs.h"

namespace roo_comms {
namespace radio {

/// Caller-owned, byte-aligned copy of a checked device key. Keep private
/// and clear on cold boot. It carries no authorization to display a PIN.
struct PinCache {
  Bytes<22> bytes{};
};

/// Sources independent random bytes while provisioning a new device.
using Entropy = bool (*)(uint8_t*, size_t);

/// Reads the device-bound key or generates it only on confirmed absence.
/// Pass timer_wake only for trusted retained memory. A failed operation
/// clears the cache and PIN without altering the enrollment.
bool LoadPin(Blobs& storage, const Address& device, PinCache& cache, Pin& pin,
             bool timer_wake = false, uint8_t width = ROO_COMMS_PIN_DIGITS,
             Entropy random = detail::Random);

/// Deliberately replaces a previously provisioned device key. Existing
/// enrollments survive. Update any printed label after success.
bool ReplacePin(Blobs& storage, const Address& device, PinCache& cache,
                Pin& pin, uint8_t width = ROO_COMMS_PIN_DIGITS,
                Entropy random = detail::Random);

/// Button actions after debouncing. Only a deliberate short press
/// during the classic ESP32 BOOT prompt uses Tap.
enum class Press { None, Tap, Pair, Cancel, Forget };

/// Application-level hold timer. Sample on the station task.
class PairingButton {
 public:
  /// Restores consumption of a power-on or previously handled press.
  void consume();

  /// Returns the next action. Releasing a handled press rearms the button.
  /// A new press while pairing cancels immediately. If @p paired, continuing
  /// that second press for five seconds requests local removal once.
  Press update(uint64_t now, bool down, bool pairing, bool paired = false);

  /// Inhibit sleep until the input settles or a hold completes.
  bool holding() const { return deadline() != UINT64_MAX; }

  /// Next debounce or hold deadline in milliseconds. Wait for a GPIO edge
  /// when this returns UINT64_MAX.
  uint64_t deadline() const;

  /// While true, sleep should arm wake on release instead of another press.
  bool consumed() const { return consumed_; }

 private:
  static constexpr uint64_t kDebounceMs = 20;
  bool raw_ = false;
  bool pressed_ = false;
  bool consumed_ = false;
  uint64_t changed_at_ = 0;
  uint64_t hold_at_ = UINT64_MAX;
};

}  // namespace radio
}  // namespace roo_comms
