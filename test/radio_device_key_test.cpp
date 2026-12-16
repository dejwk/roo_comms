#include <Arduino.h>
#include <gtest/gtest.h>

#include "radio_test_blobs.h"
#include "roo_comms/internal/device_key.h"
#include "roo_comms/radio/local_pairing.h"
#include "test/radio_test_time.h"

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

// Verifies a first hold cannot forget, a short second press cancels, and
// only a continued second hold after cancellation forgets the pairing.
TEST(DeviceKey, ForgetGesture) {
  PairingButton button;
  button.update(At(0), true, false, true);
  button.update(At(20), true, false, true);
  EXPECT_EQ(button.update(At(2000), true, false, true), Press::Pair);
  EXPECT_EQ(button.update(At(8000), true, true, true), Press::None);
  button.update(At(8100), false, true, true);
  button.update(At(8120), false, true, true);
  button.update(At(8200), true, true, true);
  EXPECT_EQ(button.update(At(8220), true, true, true), Press::Cancel);
  EXPECT_EQ(button.deadline(), At(13200));
  button.update(At(13199), false, false, true);
  EXPECT_EQ(button.update(At(13219), false, false, true), Press::None);
  EXPECT_FALSE(button.holding());
  button.update(At(14000), true, true, true);
  EXPECT_EQ(button.update(At(14020), true, true, true), Press::Cancel);
  EXPECT_EQ(button.update(At(18999), true, false, true), Press::None);
  EXPECT_EQ(button.update(At(19000), true, false, true), Press::Forget);
  EXPECT_FALSE(button.holding());
  EXPECT_EQ(button.update(At(25000), true, false, false), Press::None);
}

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

// Verifies an early release cancels the hold and a full press yields a
// single pairing request even if dispatch was delayed.
TEST(DeviceKey, ButtonWake) {
  PairingButton button;
  EXPECT_EQ(button.update(At(10), true, false), Press::None);
  EXPECT_EQ(button.deadline(), At(30));
  EXPECT_EQ(button.update(At(30), true, false), Press::None);
  EXPECT_EQ(button.deadline(), At(2010));
  EXPECT_EQ(button.update(At(100), false, false), Press::None);
  EXPECT_EQ(button.deadline(), At(120));
  EXPECT_EQ(button.update(At(120), false, false), Press::Tap);
  EXPECT_EQ(button.deadline(), roo_time::Uptime::Max());
  EXPECT_EQ(button.update(At(200), true, false), Press::None);
  EXPECT_EQ(button.update(At(2200), true, false), Press::Pair);
  EXPECT_EQ(button.deadline(), roo_time::Uptime::Max());
  EXPECT_EQ(button.update(At(2210), true, true), Press::None);
}

// Verifies the scheduler handles cancellation without a loop and releases
// pending input work when the owner goes away.
TEST(DeviceKey, LocalButtonDispatch) {
  struct Radio : Link {
    Address address() const override { return {2}; }
    roo_time::Uptime now() const override { return roo_time::Uptime::Now(); }
    uint8_t first() const override { return 1; }
    uint8_t count() const override { return 3; }
    bool tune(uint8_t) override { return true; }
    bool send(const Address&, const Packet&) override { return true; }
    void setTimer(roo_time::Uptime) override {}
  } link;
  roo_scheduler::SchedulingService scheduler;
  testing::MemoryBlobs blobs;
  PairingStore store(blobs);
  ASSERT_EQ(store.load(StorageSource::CurrentInstallation), Read::Ok);
  DeviceEvents events;
  TerminalStation station(store, link, events);
  ASSERT_TRUE(station.begin());
  Descriptor descriptor;
  descriptor.mutable_sensor()->set_temperature_probe_count(1);
  ASSERT_TRUE(station.openPairing(descriptor, "123456", 6));
  constexpr int kPin = 5;
  PairingMemory memory;
  digitalWrite(kPin, HIGH);
  {
    LocalPairing button(scheduler, kPin, memory);
    button.begin(blobs);
    button.listen(station, descriptor);
    pinMode(kPin, OUTPUT);
    digitalWrite(kPin, LOW);
    scheduler.executeEligibleTasks();
    EXPECT_TRUE(station.pairing());
    EXPECT_NE(scheduler.getNearestExecutionTime(), roo_time::Uptime::Max());
    delay(25);
    scheduler.executeEligibleTasks();
    EXPECT_FALSE(station.pairing());
    EXPECT_EQ(scheduler.getNearestExecutionTime(), roo_time::Uptime::Max());
    digitalWrite(kPin, HIGH);
  }
  EXPECT_EQ(scheduler.getNearestExecutionTime(), roo_time::Uptime::Max());
  pinMode(kPin, INPUT);
}

// Verifies cancellation and consumed presses across scheduled wakeups.
TEST(DeviceKey, Button) {
  PairingButton b;
  EXPECT_EQ(b.update(At(0), true, false), Press::None);
  EXPECT_TRUE(b.holding());
  EXPECT_EQ(b.deadline(), At(20));
  EXPECT_EQ(b.update(At(20), true, false), Press::None);
  EXPECT_EQ(b.deadline(), At(2000));
  EXPECT_EQ(b.update(At(1999), true, false), Press::None);
  EXPECT_EQ(b.update(At(2000), true, false), Press::Pair);
  EXPECT_EQ(b.update(At(5000), true, true), Press::None);
  EXPECT_FALSE(b.holding());
  EXPECT_EQ(b.deadline(), roo_time::Uptime::Max());
  b.update(At(5001), false, true);
  EXPECT_EQ(b.update(At(5002), true, true), Press::None);
  EXPECT_TRUE(b.consumed());
  EXPECT_EQ(b.update(At(5010), false, true), Press::None);
  EXPECT_EQ(b.update(At(5030), false, true), Press::None);
  EXPECT_FALSE(b.consumed());
  EXPECT_EQ(b.update(At(5100), true, true), Press::None);
  EXPECT_EQ(b.update(At(5120), true, true), Press::Cancel);
  EXPECT_EQ(b.update(At(5140), true, true), Press::None);
}

// Verifies the BOOT prompt only sees a tap after a stable short press.
// Neither a contact glitch nor a late observation of a hold can print a PIN.
TEST(DeviceKey, RecoveryTap) {
  PairingButton button;
  button.update(At(0), true, false);
  EXPECT_EQ(button.update(At(5), false, false), Press::None);
  EXPECT_EQ(button.update(At(50), false, false), Press::None);
  button.update(At(100), true, false);
  button.update(At(120), true, false);
  EXPECT_EQ(button.update(At(150), false, false), Press::None);
  EXPECT_EQ(button.update(At(155), true, false), Press::None);
  EXPECT_EQ(button.update(At(2100), false, false), Press::None);
  EXPECT_EQ(button.update(At(2120), false, false), Press::None);
  button.update(At(3000), true, false);
  button.update(At(3020), true, false);
  EXPECT_EQ(button.update(At(3200), false, false), Press::None);
  EXPECT_EQ(button.update(At(3220), false, false), Press::Tap);
  EXPECT_EQ(button.update(At(3240), false, false), Press::None);
}

// Verifies a release wake cannot turn contact bounce into a fresh press.
TEST(DeviceKey, ConsumedWake) {
  PairingButton restored;
  restored.consume();
  EXPECT_EQ(restored.update(At(10000), false, false), Press::None);
  EXPECT_TRUE(restored.holding());
  EXPECT_EQ(restored.update(At(10002), true, false), Press::None);
  EXPECT_TRUE(restored.consumed());
  EXPECT_EQ(restored.deadline(), roo_time::Uptime::Max());
  restored.update(At(10100), false, false);
  restored.update(At(10120), false, false);
  EXPECT_FALSE(restored.consumed());
  restored.update(At(10200), true, false);
  EXPECT_EQ(restored.update(At(12200), true, false), Press::Pair);
}

// Verifies a glitch cannot cancel pairing or trigger a hold during release.
TEST(DeviceKey, UnstableEdges) {
  PairingButton button;
  EXPECT_EQ(button.update(At(1), true, true), Press::None);
  EXPECT_EQ(button.update(At(19), false, true), Press::None);
  EXPECT_FALSE(button.holding());
  button.update(At(100), true, false);
  button.update(At(120), true, false);
  button.update(At(2099), false, false);
  EXPECT_EQ(button.update(At(2100), false, false), Press::None);
  EXPECT_EQ(button.deadline(), At(2119));
  EXPECT_EQ(button.update(At(2119), false, false), Press::Tap);
  EXPECT_FALSE(button.holding());
}

}  // namespace
}  // namespace radio
}  // namespace roo_comms
