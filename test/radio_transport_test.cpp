#include <esp_wifi.h>
#include <gtest/gtest.h>

#include <vector>

#include "radio_test_blobs.h"
#include "roo_comms.h"
#include "roo_comms/internal/esp_now_transport.h"
#include "roo_comms/radio/esp_now_link.h"
#include "roo_comms/radio/hub_station.h"
#include "roo_comms/radio/terminal_station.h"
#include "roo_threads/thread.h"
#include "test/radio_test_signaler.h"

namespace roo_comms {
namespace {

// Verifies the public repeater starts with empty storage, owns the radio
// exclusively and releases it on destruction.
TEST(SecureTransport, RepeaterStartup) {
  roo_scheduler::SchedulingService scheduler;
  radio::testing::MemoryBlobs storage;
  DeviceEvents events;
  digitalWrite(5, HIGH);
  radio::EspNowLink second(scheduler);
  {
    Repeater repeater(scheduler, 5, events, &storage);
    ASSERT_TRUE(repeater.begin());
    scheduler.executeEligibleTasks();
    Address mac{};
    ASSERT_EQ(esp_wifi_get_mac(WIFI_IF_STA, mac.data()), ESP_OK);
    EXPECT_EQ(repeater.address(), mac);
    EXPECT_FALSE(second.begin());
    EXPECT_TRUE(repeater.forget());
  }
  EXPECT_TRUE(second.begin());
}

// Verifies the public repeater restores the ready LED without replaying
// enrollment and forwards local removal to the application.
TEST(SecureTransport, RepeaterLedStartupAndForget) {
  radio::testing::RecordingSignaler light;
  struct Events : DeviceEvents {
    int removed = 0;

    void unpaired() override { ++removed; }
  } events;
  radio::testing::MemoryBlobs storage;
  radio::PairingStore store(storage);
  ASSERT_EQ(store.load(radio::StorageSource::CurrentInstallation),
            radio::Read::Ok);
  radio::Pairing entry;
  ASSERT_EQ(esp_wifi_get_mac(WIFI_IF_STA, entry.device.data()), ESP_OK);
  entry.channel = 1;
  Descriptor role;
  role.mutable_repeater();
  size_t size;
  ASSERT_EQ(roo_pb::Serialize(role, entry.descriptor.data(), 64, size),
            roo_pb::Status::kOk);
  entry.descriptor_size = size;
  ASSERT_TRUE(store.install(entry));

  digitalWrite(5, HIGH);
  roo_scheduler::SchedulingService scheduler;
  {
    Repeater repeater(scheduler, 5, events, &storage, &light);
    ASSERT_TRUE(repeater.begin());
    scheduler.executeEligibleTasks();
    EXPECT_EQ(light.ready, 1);
    EXPECT_EQ(light.paired, 0);
    EXPECT_EQ(light.pairing, 0);
    ASSERT_TRUE(repeater.forget());
    scheduler.executeEligibleTasks();
    EXPECT_EQ(events.removed, 1);
    EXPECT_EQ(light.unpaired, 1);
  }
  EXPECT_EQ(light.off, 1);
  EXPECT_EQ(scheduler.getNearestExecutionTime(), roo_time::Uptime::Max());
}

// Verifies a failed radio start clears the LED without leaving a pending task.
TEST(SecureTransport, RepeaterLedStartupFailure) {
  roo_scheduler::SchedulingService scheduler;
  radio::EspNowLink busy(scheduler);
  ASSERT_TRUE(busy.begin());
  radio::testing::MemoryBlobs storage;
  radio::testing::RecordingSignaler light;
  DeviceEvents events;
  digitalWrite(5, HIGH);
  {
    Repeater repeater(scheduler, 5, events, &storage, &light);
    EXPECT_FALSE(repeater.begin());
    EXPECT_EQ(light.off, 1);
  }
  EXPECT_EQ(light.off, 1);
  EXPECT_EQ(scheduler.getNearestExecutionTime(), roo_time::Uptime::Max());
}

struct RecordingLink : radio::EspNowLink {
  using EspNowLink::EspNowLink;
  std::vector<Received> frames;
  void onFrame(roo_time::Uptime, const Received& frame) override {
    frames.push_back(frame);
  }
};

// Verifies the configured Wi-Fi mode survives repeated startup and the
// default long-range link can reclaim the radio after shutdown.
TEST(SecureTransport, RadioMode) {
  roo_scheduler::SchedulingService scheduler;
  uint8_t protocols = 0;
  {
    radio::EspNowLink link(scheduler);
    ASSERT_TRUE(link.begin(kNormalMode));
    EXPECT_TRUE(link.begin(kNormalMode));
    EXPECT_FALSE(link.begin(kLongRangeMode));
    ASSERT_EQ(esp_wifi_get_protocol(WIFI_IF_STA, &protocols), ESP_OK);
    EXPECT_EQ(protocols,
              WIFI_PROTOCOL_11B | WIFI_PROTOCOL_11G | WIFI_PROTOCOL_11N);
  }
  radio::EspNowLink link(scheduler);
  ASSERT_TRUE(link.begin());
  ASSERT_EQ(esp_wifi_get_protocol(WIFI_IF_STA, &protocols), ESP_OK);
  EXPECT_EQ(protocols, WIFI_PROTOCOL_LR);
}

// Verifies temporary broadcast peers survive delayed send completions and
// acquisition failures preserve existing peers.
TEST(SecureTransport, PeerLifetime) {
  radio::EspNowTransport transport;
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
  EXPECT_EQ(transport.broadcastFailures(), 1u);
  esp_now_peer_info_t external{};
  dest.writeTo(external.peer_addr);
  ASSERT_EQ(esp_now_add_peer(&external), ESP_OK);
  EXPECT_FALSE(transport.sendOnceAsync(dest, &body, 1));
  EXPECT_TRUE(transport.idle());
  EXPECT_TRUE(esp_now_is_peer_exist(raw));
  EXPECT_EQ(esp_now_del_peer(raw), ESP_OK);
}

// Verifies an inline transmit callback leaves incoming frames queued until
// the scheduler runs.
TEST(SecureTransport, LocalCompletionWithoutSchedulerDispatch) {
  roo_scheduler::SchedulingService scheduler;
  RecordingLink link(scheduler);
  ASSERT_TRUE(link.begin());
  const auto addr = roo_io::MacAddress::Broadcast();
  Address dest;
  addr.writeTo(dest.data());
  radio::Packet packet;
  packet.size = 44;
  radio::Transport().onDataRecv(addr, packet.bytes.data(), packet.size, addr,
                                link.first());
  EXPECT_TRUE(link.sendAndWait(dest, packet, roo_time::Millis(100)));
  EXPECT_TRUE(link.idle());
  EXPECT_TRUE(link.frames.empty());
  scheduler.executeEligibleTasks();
  EXPECT_EQ(link.frames.size(), 1u);
}

// Verifies a late callback cannot satisfy a new synchronous send. Async
// sends can still share the peer.
TEST(SecureTransport, TimeoutAndLateCompletion) {
  roo_scheduler::SchedulingService scheduler;
  radio::EspNowLink link(scheduler);
  ASSERT_TRUE(link.begin());
  ASSERT_EQ(esp_now_unregister_send_cb(), ESP_OK);
  const auto addr = roo_io::MacAddress::Broadcast();
  Address dest;
  addr.writeTo(dest.data());
  radio::Packet packet;
  packet.size = 44;
  EXPECT_FALSE(link.sendAndWait(dest, packet, roo_time::Millis(0)));
  EXPECT_TRUE(link.idle());
  EXPECT_FALSE(link.sendAndWait(dest, packet, roo_time::Millis(10)));
  EXPECT_FALSE(link.idle());
  EXPECT_TRUE(esp_now_is_peer_exist(dest.data()));
  ASSERT_TRUE(link.send(dest, packet));
  EXPECT_FALSE(link.sendAndWait(dest, packet, roo_time::Millis(10)));
  radio::Transport().ackSent(addr, true);
  EXPECT_FALSE(link.idle());
  radio::Transport().ackSent(addr, false);
  EXPECT_TRUE(link.idle());
  EXPECT_FALSE(esp_now_is_peer_exist(dest.data()));
}

// Verifies that a negative SDK callback wakes the waiting sender.
TEST(SecureTransport, DelayedSendStatus) {
  radio::EspNowTransport transport;
  const auto addr = roo_io::MacAddress::Broadcast();
  uint8_t bytes[44] = {};
  for (bool success : {false, true}) {
    roo::thread driver([&] {
      const auto deadline = roo_time::Uptime::Now() + roo_time::Millis(500);
      while (transport.idle() && roo_time::Uptime::Now() < deadline) {
        roo::this_thread::sleep_for(roo_time::Millis(1));
      }
      transport.ackSent(addr, success);
    });
    const bool sent =
        transport.sendOnce(addr, bytes, sizeof(bytes), roo_time::Millis(500));
    driver.join();
    EXPECT_EQ(sent, success);
    EXPECT_TRUE(transport.idle());
  }
}

// Verifies shutdown wakes the sender without consuming a later completion.
TEST(SecureTransport, ShutdownWakesWriter) {
  radio::EspNowTransport transport;
  const auto addr = roo_io::MacAddress::Broadcast();
  uint8_t bytes[44] = {};
  bool success = true;
  roo::thread writer([&] {
    success =
        transport.sendOnce(addr, bytes, sizeof(bytes), roo_time::Millis(2000));
  });
  const auto deadline = roo_time::Uptime::Now() + roo_time::Millis(500);
  while (transport.idle() && roo_time::Uptime::Now() < deadline) {
    roo::this_thread::sleep_for(roo_time::Millis(1));
  }
  EXPECT_FALSE(transport.idle());
  transport.end();
  writer.join();
  EXPECT_FALSE(success);
  EXPECT_TRUE(transport.idle());
  EXPECT_LT(roo_time::Uptime::Now().inMillis(), deadline.inMillis() + 500);
}

// Verifies only the final send completion notifies the terminal, on its
// scheduler task, even if the last delivery failed.
TEST(SecureTransport, TransmitDrainOnScheduler) {
  struct Events : DeviceEvents {
    unsigned drained = 0;
    void transmitDrained() override { ++drained; }
  } events;
  roo_scheduler::SchedulingService scheduler;
  radio::EspNowLink link(scheduler);
  ASSERT_TRUE(link.begin());
  radio::testing::MemoryBlobs storage;
  radio::PairingStore pairing(storage);
  ASSERT_EQ(pairing.load(radio::StorageSource::CurrentInstallation),
            radio::Read::Ok);
  radio::TerminalStation terminal(pairing, link, events);
  ASSERT_TRUE(terminal.begin());
  // Deliver completions manually so both sends stay pending on the emulator.
  ASSERT_EQ(esp_now_unregister_send_cb(), ESP_OK);
  const auto dest = roo_io::MacAddress::Broadcast();
  uint8_t bytes[44] = {};
  ASSERT_TRUE(radio::Transport().sendOnceAsync(dest, bytes, sizeof(bytes)));
  ASSERT_TRUE(radio::Transport().sendOnceAsync(dest, bytes, sizeof(bytes)));
  radio::Transport().ackSent(dest, true);
  scheduler.executeEligibleTasks();
  EXPECT_FALSE(link.idle());
  EXPECT_EQ(events.drained, 0u);
  radio::Transport().ackSent(dest, false);
  EXPECT_EQ(events.drained, 0u);
  scheduler.executeEligibleTasks();
  EXPECT_TRUE(link.idle());
  EXPECT_EQ(events.drained, 1u);
}

// Verifies a failed second owner must leave the active link alone. Closing the
// owner drops queued work and temporary peers even with an outstanding send.
TEST(SecureTransport, ExclusiveOwnershipAndRestart) {
  roo_scheduler::SchedulingService scheduler;
  const auto dest = roo_io::MacAddress::Broadcast();
  uint8_t bytes[44] = {};
  {
    RecordingLink link(scheduler);
    ASSERT_TRUE(link.begin());
    ASSERT_TRUE(link.begin());
    {
      RecordingLink other(scheduler);
      EXPECT_FALSE(other.begin());
    }
    radio::Transport().onDataRecv(dest, bytes, sizeof(bytes), dest,
                                  link.first());
    scheduler.executeEligibleTasks();
    EXPECT_EQ(link.frames.size(), 1u);
    radio::Transport().onDataRecv(dest, bytes, sizeof(bytes), dest,
                                  link.first());
    ASSERT_EQ(esp_now_unregister_send_cb(), ESP_OK);
    ASSERT_TRUE(radio::Transport().sendOnceAsync(dest, bytes, sizeof(bytes)));
    EXPECT_FALSE(link.idle());
  }
  EXPECT_TRUE(radio::Transport().idle());
  radio::Transport().ackSent(dest, true);
  radio::Transport().onDataRecv(dest, bytes, sizeof(bytes), dest, 1);
  EXPECT_EQ(scheduler.getNearestExecutionTime(), roo_time::Uptime::Max());
  RecordingLink next(scheduler);
  ASSERT_TRUE(next.begin());
  radio::Transport().onDataRecv(dest, bytes, sizeof(bytes), dest, next.first());
  scheduler.executeEligibleTasks();
  EXPECT_EQ(next.frames.size(), 1u);
}

// Verifies an ESP-NOW callback queues work, then the scheduler delivers the
// candidate and cancels the station alarm on teardown.
TEST(SecureTransport, DispatchOnScheduler) {
  struct Events : HubEvents {
    unsigned candidates = 0;
    void candidate(const PairingSelection&, const Profile&) override {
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
    radio::HubStation hub(registry, link, events);
    ASSERT_TRUE(hub.begin());
    ASSERT_TRUE(hub.openPairing());
    Address sender{2};
    radio::Commission d{radio::Step::Discover, sender, {}};
    d.size = 4;
    d.fields[0] = 6;
    d.fields[2] = 42;
    radio::Packet packet;
    ASSERT_TRUE(radio::Encode(d, packet));
    radio::Transport().onDataRecv(
        roo_io::MacAddress(sender.data()), packet.bytes.data(), packet.size,
        roo_io::MacAddress(link.address().data()), link.first());
    EXPECT_EQ(events.candidates, 0u);
    scheduler.executeEligibleTasks();
    EXPECT_EQ(events.candidates, 1u);
    EXPECT_NE(scheduler.getNearestExecutionTime(), roo_time::Uptime::Max());
  }
  EXPECT_EQ(scheduler.getNearestExecutionTime(), roo_time::Uptime::Max());
}

// Verifies the bounded queue preserves packet order and physical metadata.
TEST(SecureTransport, BoundedQueuePreservesPhysicalMetadata) {
  roo_scheduler::SchedulingService scheduler;
  RecordingLink link(scheduler);
  ASSERT_TRUE(link.begin());
  const uint8_t mac[6] = {2, 0, 0, 0, 0, 1};
  roo_io::MacAddress source(mac);
  const auto broadcast = roo_io::MacAddress::Broadcast();
  uint8_t payload[44] = {};
  radio::Transport().onDataRecv(source, payload, sizeof(payload), broadcast, 0);
  for (unsigned i = 0; i < 9; ++i) {
    payload[0] = i;
    radio::Transport().onDataRecv(source, payload, sizeof(payload), broadcast,
                                  link.first());
  }
  EXPECT_TRUE(link.frames.empty());
  scheduler.executeEligibleTasks();
  ASSERT_EQ(link.frames.size(), 8u);
  for (unsigned i = 0; i < 8; ++i) {
    const auto& packet = link.frames[i];
    EXPECT_EQ(packet.packet.bytes[0], i);
    EXPECT_EQ(packet.packet.size, 44u);
    EXPECT_EQ(packet.channel, link.first());
    EXPECT_EQ(roo_io::MacAddress(packet.source.data()), source);
    EXPECT_EQ(roo_io::MacAddress(packet.dest.data()), broadcast);
  }
  EXPECT_EQ(scheduler.getNearestExecutionTime(), roo_time::Uptime::Max());
}

}  // namespace
}  // namespace roo_comms
