#include <gtest/gtest.h>

#include "radio_test_blobs.h"
#include "roo_comms/radio/esp_now_link.h"
#include "roo_comms/radio/hub_station.h"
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

// Verifies accepted packets wake the application after enqueue, and only the
// last send completion wakes it, even on a failed delivery.
TEST(SecureTransport, WakeOnReceiveAndDrain) {
  roo_scheduler::SchedulingService scheduler;
  radio::EspNowLink link(scheduler);
  unsigned wakes = 0;
  ASSERT_TRUE(link.begin([&wakes] {
    EXPECT_TRUE(Transport().idle());
    ++wakes;
  }));
  const auto dest = roo_io::MacAddress::Broadcast();
  uint8_t bytes[44] = {};
  Transport().onDataRecv(dest, bytes, sizeof(bytes), dest, 0);
  EXPECT_EQ(wakes, 0u);
  Transport().onDataRecv(dest, bytes, sizeof(bytes), dest, link.first());
  EXPECT_EQ(wakes, 1u);
  radio::EspNowLink::Received packet;
  EXPECT_TRUE(link.receive(packet));
  // Deliver completions manually so both sends stay pending on the emulator.
  ASSERT_EQ(esp_now_unregister_send_cb(), ESP_OK);
  ASSERT_TRUE(Transport().sendOnceAsync(dest, bytes, sizeof(bytes)));
  ASSERT_TRUE(Transport().sendOnceAsync(dest, bytes, sizeof(bytes)));
  Transport().ackSent(dest, true);
  EXPECT_EQ(wakes, 1u);
  Transport().ackSent(dest, false);
  EXPECT_EQ(wakes, 2u);
  SetReceiverFn({});
  End();
}

// Verifies an ESP-NOW callback queues work, then the scheduler delivers the
// candidate and cancels the station alarm on teardown.
TEST(SecureTransport, DispatchOnScheduler) {
  struct Events : radio::HubEvents {
    unsigned candidates = 0;
    void candidate(const radio::Address&, const radio::Profile&,
                   const radio::Selection&, bool) override {
      ++candidates;
    }
  } events;
  roo_scheduler::SchedulingService scheduler;
  radio::EspNowLink link(scheduler);
  ASSERT_TRUE(link.begin());
  radio::testing::MemoryBlobs storage;
  radio::Registry registry(storage);
  ASSERT_TRUE(registry.createHub(link.first()));
  {
    radio::HubStation hub(registry, link, events, link.first(), link.count());
    ASSERT_TRUE(hub.begin());
    ASSERT_TRUE(hub.openHub(roo_time::Uptime::Now().inMillis()));
    radio::Address sender{2};
    radio::Commission d{radio::Step::Discover, sender, {}};
    d.size = 4;
    d.fields[0] = 6;
    d.fields[2] = 42;
    radio::Packet packet;
    ASSERT_TRUE(radio::Encode(d, packet));
    Transport().onDataRecv(
        roo_io::MacAddress(sender.data()), packet.bytes.data(), packet.size,
        roo_io::MacAddress(link.address().data()), link.first());
    EXPECT_EQ(events.candidates, 0u);
    scheduler.executeEligibleTasks();
    EXPECT_EQ(events.candidates, 1u);
    EXPECT_NE(scheduler.getNearestExecutionTime(), roo_time::Uptime::Max());
  }
  EXPECT_EQ(scheduler.getNearestExecutionTime(), roo_time::Uptime::Max());
  SetReceiverFn({});
  End();
}

// Verifies the bounded queue preserves packet order and physical metadata.
TEST(SecureTransport, BoundedQueuePreservesPhysicalMetadata) {
  roo_scheduler::SchedulingService scheduler;
  radio::EspNowLink link(scheduler);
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
