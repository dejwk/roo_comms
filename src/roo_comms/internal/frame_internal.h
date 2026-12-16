#pragma once

#include "roo_comms/internal/frame.h"

namespace roo_comms {
namespace radio {

namespace detail {

/// Increments the hop of a privately held, outer-authenticated, eligible frame
/// and retags it.
bool ForwardAuthenticated(const Network& network, Packet& packet);
}  // namespace detail
}  // namespace radio
}  // namespace roo_comms
