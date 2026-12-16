#include "roo_comms/hub/pairing_input.h"

#include <cstdio>
#include <utility>

#include "roo_comms/internal/crypto.h"
#include "roo_io/net/mac_address.h"

namespace roo_comms {

PairingInput::PairingInput(std::function<void(char*)> handle)
    : handle_(std::move(handle)) {}

PairingInput::~PairingInput() { eraseLine(); }

void PairingInput::remember(const PairingSelection& selection) {
  discard(selection.device);
  displayed_[selection.device] = selection;
}

void PairingInput::discard(const Address& device) {
  displayed_.erase(device);
  if (used_ == 0) return;
  // A different device's advertisement must leave the current PIN alone.
  char address[18]{};
  roo_io::MacAddress typed;
  if (std::sscanf(line_, "%*s %17s", address) == 1 &&
      typed.parseFrom(address) && typed == roo_io::MacAddress(device.data())) {
    eraseLine();
    invalid_ = true;
  }
}

const PairingSelection* PairingInput::find(const Address& device) const {
  const auto it = displayed_.find(device);
  return it == displayed_.end() ? nullptr : &it->second;
}

void PairingInput::eraseLine() {
  radio::crypto::Wipe(line_, sizeof(line_));
  used_ = 0;
}

void PairingInput::push(char byte) {
  if (byte == '\n' || byte == '\r') {
    if (!invalid_ && used_ != 0 && handle_ != nullptr) handle_(line_);
    eraseLine();
    invalid_ = false;
  } else if (byte == 0 || used_ + 1 >= sizeof(line_)) {
    eraseLine();
    invalid_ = true;
  } else if (!invalid_) {
    line_[used_++] = byte;
  }
}

}  // namespace roo_comms
