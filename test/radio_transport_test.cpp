#include <gtest/gtest.h>

#include "roo_comms/transport/esp_now_transport.h"
namespace roo_comms {
namespace {
// Verifies temporary broadcast peers survive delayed send completions and
// acquisition failures preserve existing peers.
TEST(SecureTransport, PeerLifetime) {
  EspNowTransport transport;
  const auto& dest = roo_io::MacAddress::Broadcast();
  uint8_t raw[6];
  dest.writeTo(raw);
  uint8_t body = 0;
  ASSERT_TRUE(transport.sendOnceAsync(dest, &body, 1));
  ASSERT_TRUE(transport.sendOnceAsync(dest, &body, 1));
  EXPECT_FALSE(transport.idle());
  EXPECT_TRUE(esp_now_is_peer_exist(raw));
  transport.ackSent(dest, true);
  EXPECT_FALSE(transport.idle());
  EXPECT_TRUE(esp_now_is_peer_exist(raw));
  transport.ackSent(dest, false);
  EXPECT_TRUE(transport.idle());
  EXPECT_FALSE(esp_now_is_peer_exist(raw));
  EspNowPeer explicit_peer(transport, dest);
  EXPECT_FALSE(transport.sendOnceAsync(dest, &body, 1));
  EXPECT_FALSE(transport.idle());
  EXPECT_TRUE(esp_now_is_peer_exist(raw));
}
}  // namespace
}  // namespace roo_comms
