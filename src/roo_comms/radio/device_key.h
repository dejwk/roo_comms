#pragma once
#include "roo_comms/radio/registry.h"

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

/// Button actions emitted once per press.
enum class Press { None, Pair, Cancel };

/// Application-level hold timer. Sample on the station task.
class PairingButton {
 public:
  /// Restores consumption of a power-on or previously handled press.
  void consume() { consumed_ = true; }

  /// Returns the next action. Releasing a handled press rearms the button.
  Press update(uint64_t now, bool down, bool pairing);

  /// True while the press may still trigger pairing and should inhibit sleep.
  bool holding() const { return held_ && !consumed_; }

  /// Monotonic hold deadline in milliseconds, or UINT64_MAX until a new press.
  uint64_t nextPoll() const { return holding() ? start_ + 2000 : UINT64_MAX; }

  /// While true, sleep should arm wake on release instead of another press.
  bool consumed() const { return consumed_; }

 private:
  bool held_ = false;
  bool consumed_ = false;
  uint64_t start_ = 0;
};

}  // namespace radio
}  // namespace roo_comms
