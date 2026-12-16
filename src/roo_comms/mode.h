#pragma once

namespace roo_comms {

/// Operating mode for the communication stack.
enum Mode {
  kNormalMode = 0,
  kLongRangeMode = 1  // Activates WIFI_PROTOCOL_LR.
};

}  // namespace roo_comms
