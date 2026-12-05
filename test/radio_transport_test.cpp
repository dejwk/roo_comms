#include <gtest/gtest.h>

#include "roo_comms/radio/esp_now_link.h"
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
  EXPECT_TRUE(transport.idle());
  EXPECT_TRUE(esp_now_is_peer_exist(raw));
}
TEST(SecureTransport, BoundedQueuePreservesPhysicalMetadata) {
  radio::EspNowLink link;
  ASSERT_TRUE(link.begin());
  const uint8_t mac[6] = {2, 0, 0, 0, 0, 1};
  roo_io::MacAddress source(mac);
  const auto broadcast = roo_io::MacAddress::Broadcast();
  uint8_t payload[44] = {};
  Transport().onDataRecv(source, payload, sizeof(payload), broadcast, 0);
  for (unsigned i = 0; i < 9; ++i) {
    payload[0] = i;
    Transport().onDataRecv(source, payload, sizeof(payload), broadcast,
                           link.first());
  }
  radio::EspNowLink::Received packet;
  for (unsigned i = 0; i < 8; ++i) {
    ASSERT_TRUE(link.receive(packet));
    EXPECT_EQ(packet.packet.bytes[0], i);
    EXPECT_EQ(packet.packet.size, 44u);
    EXPECT_EQ(packet.channel, link.first());
    EXPECT_EQ(roo_io::MacAddress(packet.source.data()), source);
    EXPECT_EQ(roo_io::MacAddress(packet.dest.data()), broadcast);
  }
  EXPECT_FALSE(link.receive(packet));
  SetReceiverFn({});
  End();
}
}  // namespace
}  // namespace roo_comms
