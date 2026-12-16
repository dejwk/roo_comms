#include <gtest/gtest.h>

#include "roo_comms/internal/endpoint.h"
#include "roo_comms/internal/protocol_time.h"

namespace roo_comms {
namespace radio {

namespace {

struct Store : JournalStore, Delivery {
  Journal saved;
  bool writable = true;
  bool can_apply = true;
  roo_time::Duration elapsed;
  roo_time::Uptime received;
  roo_time::WallTime time = roo_time::WallTime::Unset();
  unsigned samples = 0;
  bool save(const Journal& state) override {
    if (!writable) return false;
    saved = state;
    return true;
  }
  bool apply(uint32_t) override { return can_apply; }
  void hubTime(roo_time::WallTime utc, roo_time::Uptime now,
               roo_time::Duration duration) override {
    ++samples;
    received = now;
    time = utc;
    elapsed = duration;
  }
};

// Verifies that each generation survives loss, a restart at both peers and
// reuse of the phase bit, while preserving the committed target.
TEST(Rotation, LostOfferAndRestart) {
  Credentials c;
  Descriptor d;
  d.mutable_relay()->set_port_count(2);
  Store a;
  Store b;
  a.saved.outputs = 2;
  Packet old;
  for (unsigned gen = 0; gen < 2; ++gen) {
    a.saved.reserved = 0xfffeffff;
    Endpoint device(false, c, d, a.saved, a, a, 0);
    Endpoint hub(true, c, d, b.saved, b, b, 0);
    Packet p;
    Packet offer;
    Packet unused;
    ASSERT_TRUE(device.poll(0, p));
    if (gen == 0) old = p;
    ASSERT_TRUE(hub.receive(1, p, offer));
    ASSERT_EQ(offer.size, 80u);
    auto secret = b.saved.secret;
    ASSERT_TRUE(device.poll(160, p));
    Endpoint restarted(true, c, d, b.saved, b, b, 0);
    ASSERT_TRUE(restarted.receive(
        161, p, offer,
        roo_time::WallTime::SinceEpoch(roo_time::Millis(12345))));
    ASSERT_EQ(secret, b.saved.secret);
    auto stale = device.sleepSchedule(162);
    device.receive(163, offer, unused);
    ASSERT_EQ(device.generation(), gen + 1);
    EXPECT_EQ(device.rotationStatus(), RotationStatus::Confirming);
    EXPECT_EQ(a.saved.outputs, 2u);
    EXPECT_EQ(a.time.sinceEpoch().inMillis(), 12345u);
    EXPECT_EQ(a.elapsed, roo_time::Millis(3));
    Endpoint wake(false, c, d, a.saved, a, a, 0);
    wake.resumeChecks(0, 5, stale);
    ASSERT_TRUE(wake.poll(0, p));
    ASSERT_TRUE(restarted.receive(1, p, offer));
    EXPECT_EQ(offer.size, 48u);
    EXPECT_EQ(restarted.generation(), gen + 1);
    EXPECT_EQ(a.saved.root, b.saved.root);
    EXPECT_EQ(b.saved.secret, Bytes<32>{});
    wake.receive(2, offer, unused);
    EXPECT_EQ(wake.rotationStatus(), RotationStatus::Idle);
    EXPECT_FALSE(restarted.receive(3, old, unused));
  }
}

// Verifies an unavailable relay after rotation does not spin the scheduler
// or delay the confirmation retry.
TEST(Rotation, OutputRetryDeadline) {
  Credentials c;
  Descriptor d;
  d.mutable_relay()->set_port_count(2);
  Store a;
  Store b;
  a.saved.reserved = 0xfffeffff;
  Endpoint device(false, c, d, a.saved, a, a, 0);
  Endpoint hub(true, c, d, b.saved, b, b, 0);
  Packet packet;
  Packet offer;
  ASSERT_TRUE(device.poll(0, packet));
  ASSERT_TRUE(hub.receive(1, packet, offer));
  device.receive(2, offer, packet);
  ASSERT_TRUE(device.poll(3, packet));
  a.can_apply = false;
  ASSERT_LE(device.nextPoll(), 3u);
  EXPECT_FALSE(device.poll(3, packet));
  EXPECT_EQ(device.nextPoll(), 163u);
  ASSERT_TRUE(hub.receive(4, packet, offer));
  device.receive(5, offer, packet);
  EXPECT_EQ(device.nextPoll(), 1003u);
  a.can_apply = true;
  EXPECT_TRUE(device.poll(1003, packet));
  EXPECT_EQ(device.nextPoll(), UINT64_MAX);
}

// Verifies that a reboot cannot spend a reserve ID on the same check twice.
TEST(Rotation, EmergencyReplayFloor) {
  Credentials c;
  Descriptor d;
  d.mutable_repeater();
  Store a;
  Store b;
  b.saved.reserved = 0xfffeffff;
  Endpoint device(false, c, d, a.saved, a, a, 0);
  Packet p;
  Packet offer;
  ASSERT_TRUE(device.probe(0, p));
  for (unsigned attempt = 0; attempt < 3; ++attempt) {
    if (attempt != 0) {
      ASSERT_TRUE(device.poll(attempt * 170, p));
    }
    Endpoint hub(true, c, d, b.saved, b, b);
    ASSERT_TRUE(hub.receive(attempt * 170, p, offer));
    EXPECT_EQ(offer.size, 80u);
    EXPECT_EQ(b.saved.reserved, 0xfffeffff + 4 * (attempt + 1));
    Endpoint cold(true, c, d, b.saved, b, b);
    EXPECT_FALSE(cold.receive(5000, p, offer));
  }
}

// Verifies that the last ID can still complete rotation and no send wraps.
TEST(Rotation, LastIdAndFailedCommit) {
  Credentials c;
  Descriptor d;
  d.mutable_repeater();
  Store a;
  Store b;
  a.saved.reserved = UINT32_MAX - 1;
  b.saved.reserved = UINT32_MAX - 1;
  Endpoint device(false, c, d, a.saved, a, a, 0);
  Endpoint hub(true, c, d, b.saved, b, b, 0);
  Packet p;
  Packet answer;
  Packet unused;
  ASSERT_TRUE(device.probe(0, p));
  ASSERT_TRUE(hub.receive(1, p, answer));
  EXPECT_EQ(hub.rotationStatus(), RotationStatus::Exhausted);
  EXPECT_EQ(device.rotationStatus(), RotationStatus::Exhausted);
  device.receive(2, answer, unused);
  ASSERT_TRUE(device.poll(3, p));
  EXPECT_EQ(device.nextPoll(), 163u);
  ASSERT_TRUE(hub.receive(4, p, answer));
  EXPECT_EQ(hub.generation(), 1u);
  EXPECT_EQ(b.saved.last_probe, 1u);
  a.writable = false;
  device.receive(5, answer, unused);
  EXPECT_EQ(device.status(), RadioStatus::LocalError);
  EXPECT_TRUE(a.saved.confirming != 0);
  EXPECT_FALSE(device.probe(6, p));
}

// Verifies the configured interval and a delayed response to attempt zero.
TEST(Rotation, ClockAndCalendar) {
  Credentials c;
  Descriptor d;
  d.mutable_repeater();
  Store a;
  Store b;
  Endpoint device(false, c, d, a.saved, a, a);
  Endpoint hub(true, c, d, b.saved, b, b, 0, 1);
  Packet p;
  Packet answer;
  Packet unused;
  ASSERT_TRUE(device.probe(0, p));
  ASSERT_TRUE(hub.receive(
      1, p, answer, roo_time::WallTime::SinceEpoch(roo_time::Millis(1234))));
  ASSERT_EQ(answer.size, 48u);
  ASSERT_TRUE(device.poll(160, p));
  device.receive(200, answer, unused);
  device.receive(210, answer, unused);
  EXPECT_EQ(a.samples, 1u);
  EXPECT_EQ(a.received, roo_time::Uptime::Start() + roo_time::Millis(200));
  EXPECT_EQ(a.elapsed, roo_time::Millis(200));
  EXPECT_EQ(a.time.sinceEpoch().inMillis(), 1234u);
  ASSERT_TRUE(device.probe(220, p));
  ASSERT_TRUE(hub.receive(
      221, p, answer,
      roo_time::WallTime::SinceEpoch(roo_time::Millis(1234 + 86400000))));
  EXPECT_EQ(answer.size, 80u);
}

// Verifies late enrollment starts a new age even on a long-running hub.
// A trusted installation timestamp takes priority over boot-relative time.
TEST(Rotation, AgeStartsAtAttachment) {
  constexpr uint64_t day = 86400000;
  Credentials credentials;
  Descriptor role;
  role.mutable_repeater();
  for (bool trusted : {false, true}) {
    Store terminal;
    Store registry;
    registry.saved.installed_utc = trusted ? 1000 : 0;
    Endpoint device(false, credentials, role, terminal.saved, terminal,
                    terminal);
    Endpoint hub(true, credentials, role, registry.saved, registry, registry, 0,
                 1, day);
    Packet request;
    Packet reply;
    ASSERT_TRUE(device.probe(day, request));
    ASSERT_TRUE(hub.receive(
        day + 1, request, reply,
        trusted ? roo_time::WallTime::SinceEpoch(roo_time::Millis(1001))
                : roo_time::WallTime::Unset()));
    EXPECT_EQ(reply.size, 48u);
    ASSERT_TRUE(device.probe(2 * day, request));
    ASSERT_TRUE(hub.receive(
        2 * day, request, reply,
        trusted ? roo_time::WallTime::SinceEpoch(roo_time::Millis(1002))
                : roo_time::WallTime::Unset()));
    EXPECT_EQ(reply.size, trusted ? 48u : 80u);
  }
}

// Verifies a hard reset skips only the remaining normal-range IDs.
TEST(Rotation, ReservationStopsAtRenewal) {
  Credentials credentials;
  Descriptor role;
  role.mutable_repeater();
  Store store;
  store.saved.reserved = 0xbfffff00;
  Endpoint device(false, credentials, role, store.saved, store, store);
  Packet packet;
  ASSERT_TRUE(device.probe(1, packet));
  EXPECT_EQ(store.saved.reserved, 0xbfffffffu);
  Endpoint reboot(false, credentials, role, store.saved, store, store);
  EXPECT_EQ(reboot.rotationStatus(), RotationStatus::Due);
  ASSERT_TRUE(reboot.poll(2, packet));
  EXPECT_EQ(store.saved.reserved, 0xc00000ffu);
}

// Verifies the unsigned v1 clock cannot overflow signed microseconds, and
// a missing clock cannot enable recovery across a restart.
TEST(Rotation, WallTimeBounds) {
  constexpr uint64_t last = INT64_MAX / 1000;
  EXPECT_EQ(detail::EncodeUtc(detail::DecodeUtc(last)), last);
  EXPECT_FALSE(detail::DecodeUtc(last + 1).isSet());
  EXPECT_FALSE(detail::DecodeUtc(UINT64_MAX).isSet());
  EXPECT_FALSE(detail::DecodeUtc(0).isSet());
  EXPECT_EQ(detail::EncodeUtc(roo_time::WallTime::Unset()), 0u);
  EXPECT_EQ(detail::EncodeUtc(roo_time::WallTime::Epoch()), 0u);
  EXPECT_EQ(
      detail::EncodeUtc(roo_time::WallTime::SinceEpoch(roo_time::Micros(1999))),
      1u);
  EXPECT_FALSE(
      detail::RecoveryExpiry(detail::DecodeUtc(last), roo_time::Seconds(1))
          .isSet());
  EXPECT_FALSE(
      detail::RecoveryExpiry(roo_time::WallTime::Unset(), roo_time::Seconds(1))
          .isSet());
}

// Verifies an unrepresentable clock sample does not invalidate a receipt.
TEST(Rotation, RecognizedWithoutUsableClock) {
  Credentials c;
  Descriptor d;
  d.mutable_repeater();
  Store a;
  Endpoint device(false, c, d, a.saved, a, a);
  Packet request;
  Packet reply;
  Packet unused;
  ASSERT_TRUE(device.probe(0, request));
  Bytes<16> digest;
  ASSERT_TRUE(Fingerprint(c.network, request, digest));
  Bytes<8> utc;
  utc.fill(0xff);
  Header header{Kind::Recognized, 0, 0, false, c.member.id, 1};
  ASSERT_TRUE(Seal(c.network, c.member, header, utc.data(), utc.size(), &digest,
                   reply));
  device.receive(1, reply, unused);
  EXPECT_EQ(device.status(), RadioStatus::Recognized);
  EXPECT_EQ(a.samples, 0u);
}

}  // namespace
}  // namespace radio
}  // namespace roo_comms
