#include <Arduino.h>
#include <gtest/gtest.h>

#include "radio_test_blobs.h"
#include "roo_comms/radio/device_key.h"
#include "roo_comms/radio/local_pairing.h"
namespace roo_comms {
namespace radio {
namespace {
struct CountingBlobs : testing::MemoryBlobs {
  unsigned reads = 0;
  bool readable = true;
  Read read(const char* key, std::vector<uint8_t>& out) override {
    ++reads;
    return readable ? MemoryBlobs::read(key, out) : Read::Error;
  }
};

// Verifies rejection sampling, leading zeros, trusted wakes, cache damage,
// label persistence and explicit replacement under a new default.
TEST(DeviceKey, RetainedProfile) {
  CountingBlobs store;
  Address addr{7};
  PinCache cache;
  Pin pin;
  auto draw = [](uint8_t* out, size_t size) {
    static unsigned next = 250;
    *out = next++;
    return size == 1;
  };
  ASSERT_TRUE(LoadPin(store, addr, cache, pin, false, 6, draw));
  EXPECT_EQ(store.values.begin()->second.size(), 22u);
  EXPECT_EQ(pin.length, 6);
  EXPECT_EQ(pin.digits[0], '0');
  EXPECT_EQ(pin.digits[5], '5');
  ASSERT_TRUE(LoadPin(store, addr, cache, pin, true, 10));
  EXPECT_EQ(store.reads, 1u);
  cache.bytes[9] ^= 1;
  ASSERT_TRUE(LoadPin(store, addr, cache, pin, true, 10));
  EXPECT_EQ(store.reads, 2u);
  ASSERT_EQ(pin.length, 6);
  ASSERT_TRUE(ReplacePin(store, addr, cache, pin, 10));
  ASSERT_EQ(pin.length, 10);
  EXPECT_FALSE(LoadPin(store, {1}, cache, pin));
  EXPECT_EQ(pin.length, 0);
  store.values.begin()->second.back() ^= 1;
  EXPECT_FALSE(LoadPin(store, addr, cache, pin));
  EXPECT_EQ(pin.length, 0);
}

// Verifies that failed reads and commits never expose an uncommitted PIN.
TEST(DeviceKey, Interrupted) {
  CountingBlobs store;
  PinCache cache;
  Pin pin;
  store.readable = false;
  EXPECT_FALSE(LoadPin(store, {}, cache, pin));
  EXPECT_TRUE(store.values.empty());
  store.readable = true;
  store.fail = "device-pin";
  EXPECT_FALSE(LoadPin(store, {}, cache, pin));
  EXPECT_EQ(pin.length, 0);
  store.fail.clear();
  EXPECT_TRUE(LoadPin(store, {}, cache, pin, true));
  EXPECT_EQ(store.reads, 3u);
}

// Verifies an early release cancels the wake deadline and a full hold
// latches the request until the radio starts.
TEST(DeviceKey, ButtonWake) {
  constexpr int kPin = 5;
  PairingMemory memory;
  LocalPairing pairing(kPin, memory);
  pinMode(kPin, OUTPUT);
  digitalWrite(kPin, LOW);
  EXPECT_FALSE(pairing.pollPress(10));
  EXPECT_EQ(pairing.nextPoll(), 30u);
  EXPECT_FALSE(pairing.pollPress(30));
  EXPECT_EQ(pairing.nextPoll(), 2010u);
  digitalWrite(kPin, HIGH);
  EXPECT_FALSE(pairing.pollPress(100));
  EXPECT_EQ(pairing.nextPoll(), 120u);
  EXPECT_FALSE(pairing.pollPress(120));
  EXPECT_EQ(pairing.nextPoll(), UINT64_MAX);
  digitalWrite(kPin, LOW);
  EXPECT_FALSE(pairing.pollPress(200));
  EXPECT_TRUE(pairing.pollPress(2200));
  EXPECT_EQ(pairing.nextPoll(), UINT64_MAX);
  digitalWrite(kPin, HIGH);
  EXPECT_TRUE(pairing.pollPress(2210));
  pinMode(kPin, INPUT);
}

// Verifies cancellation and consumed presses across scheduled wakeups.
TEST(DeviceKey, Button) {
  PairingButton b;
  EXPECT_EQ(b.update(0, true, false), Press::None);
  EXPECT_TRUE(b.holding());
  EXPECT_EQ(b.nextPoll(), 20u);
  EXPECT_EQ(b.update(20, true, false), Press::None);
  EXPECT_EQ(b.nextPoll(), 2000u);
  EXPECT_EQ(b.update(1999, true, false), Press::None);
  EXPECT_EQ(b.update(2000, true, false), Press::Pair);
  EXPECT_EQ(b.update(5000, true, true), Press::None);
  EXPECT_FALSE(b.holding());
  EXPECT_EQ(b.nextPoll(), UINT64_MAX);
  b.update(5001, false, true);
  EXPECT_EQ(b.update(5002, true, true), Press::None);
  EXPECT_TRUE(b.consumed());
  EXPECT_EQ(b.update(5010, false, true), Press::None);
  EXPECT_EQ(b.update(5030, false, true), Press::None);
  EXPECT_FALSE(b.consumed());
  EXPECT_EQ(b.update(5100, true, true), Press::None);
  EXPECT_EQ(b.update(5120, true, true), Press::Cancel);
  EXPECT_EQ(b.update(5140, true, true), Press::None);
}

// Verifies a release wake cannot turn contact bounce into a fresh press.
TEST(DeviceKey, ConsumedWake) {
  PairingButton restored;
  restored.consume();
  EXPECT_EQ(restored.update(10000, false, false), Press::None);
  EXPECT_TRUE(restored.holding());
  EXPECT_EQ(restored.update(10002, true, false), Press::None);
  EXPECT_TRUE(restored.consumed());
  EXPECT_EQ(restored.nextPoll(), UINT64_MAX);
  restored.update(10100, false, false);
  restored.update(10120, false, false);
  EXPECT_FALSE(restored.consumed());
  restored.update(10200, true, false);
  EXPECT_EQ(restored.update(12200, true, false), Press::Pair);
}

// Verifies a glitch cannot cancel pairing or trigger a hold during release.
TEST(DeviceKey, UnstableEdges) {
  PairingButton button;
  EXPECT_EQ(button.update(1, true, true), Press::None);
  EXPECT_EQ(button.update(19, false, true), Press::None);
  EXPECT_FALSE(button.holding());
  button.update(100, true, false);
  button.update(120, true, false);
  button.update(2099, false, false);
  EXPECT_EQ(button.update(2100, false, false), Press::None);
  EXPECT_EQ(button.nextPoll(), 2119u);
  EXPECT_EQ(button.update(2119, false, false), Press::None);
  EXPECT_FALSE(button.holding());
}
}  // namespace
}  // namespace radio
}  // namespace roo_comms
