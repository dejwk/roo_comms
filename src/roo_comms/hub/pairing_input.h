#pragma once

#include <functional>
#include <map>

#include "roo_comms/hub/hub_events.h"

namespace roo_comms {

/// Optional line editor for a trusted local hub console. Pairing commands
/// start with a verb, a 17-character MAC and the exact PIN, separated by
/// spaces. Keep one editor per console and never echo PINs.
class PairingInput {
 public:
  /// Passes a complete, mutable line to @p handle on Enter. The buffer is
  /// erased immediately after the handler returns. Never retain its address.
  explicit PairingInput(std::function<void(char*)> handle);

  ~PairingInput();

  PairingInput(const PairingInput&) = delete;
  PairingInput& operator=(const PairingInput&) = delete;

  /// Records a displayed candidate from HubEvents::candidate().
  void remember(const PairingSelection& selection);

  /// Forgets the selection and any PIN being entered for @p device.
  /// Call from HubEvents::selectionCleared().
  void discard(const Address& device);

  /// Returns a displayed selection until the next discard for @p device.
  const PairingSelection* find(const Address& device) const;

  /// Accepts one byte. Malformed or overlong lines are dropped in full.
  void push(char byte);

 private:
  void eraseLine();

  std::map<Address, PairingSelection> displayed_;
  std::function<void(char*)> handle_;
  char line_[80]{};
  size_t used_ = 0;
  bool invalid_ = false;
};

}  // namespace roo_comms
