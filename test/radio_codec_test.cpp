#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>

#include "roo_comms/internal/codec.h"

namespace roo_comms {
namespace radio {

namespace {

// Verifies both directions against Google protobuf 7.37.0 including a
// missing middle probe, all optional chip readings and the six-probe bound.
TEST(RadioCodec, GoogleSensorFixture) {
  const uint8_t descriptor[] = {18, 6, 8, 1, 16, 1, 24, 6};
  Profile p;
  ASSERT_TRUE(DecodeProfile(descriptor, sizeof(descriptor), 0, p));
  Body wire = {0x12, 0x2e, 0xa,  0x18, 0x0,  0x0,  0x80, 0x3f, 0x0,  0x0,
               0xc0, 0x7f, 0x0,  0x0,  0x20, 0xc1, 0x0,  0x0,  0x70, 0x41,
               0x0,  0x0,  0x14, 0x42, 0x0,  0x0,  0x28, 0x42, 0x15, 0x0,
               0x0,  0xa0, 0x41, 0x1d, 0x0,  0x0,  0x48, 0x42, 0x25, 0x0,
               0x0,  0xa8, 0x41, 0x2d, 0x0,  0x50, 0xc3, 0x47};
  Snapshot sample;
  ASSERT_TRUE(DecodeState(p, wire, 48, sample));
  EXPECT_EQ(sample.state.sensor().probe_temperatures_celsius_size(), 6u);
  EXPECT_TRUE(std::isnan(sample.state.sensor().probe_temperatures_celsius(1)));
  EXPECT_EQ(sample.state.sensor().probe_temperatures_celsius(2), -10);
  EXPECT_EQ(sample.state.sensor().bmp280_pressure_pa(), 100000);
  EXPECT_FALSE(
      sample.state.mutable_sensor()->try_add_probe_temperatures_celsius(7));
  Body encoded{};
  size_t size;
  ASSERT_TRUE(EncodeState(p, sample, encoded, size));
  EXPECT_EQ(size, 48u);
  EXPECT_TRUE(std::equal(wire.begin(), wire.begin() + size, encoded.begin()));
  sample.state.mutable_sensor()->set_aht20_temperature_celsius(INFINITY);
  EXPECT_FALSE(EncodeState(p, sample, encoded, size));
}

// Verifies directly constructed profiles cannot bypass the 1–8 port limit.
TEST(RadioCodec, ProgrammaticPortCount) {
  Profile p;
  p.flags = kActuator;
  p.role = 3;
  p.descriptor.mutable_relay()->set_port_count(32);
  Command cmd;
  cmd.mutable_relay()->set_mask(1);
  cmd.mutable_relay()->set_outputs(1);
  Body body;
  size_t size;
  EXPECT_FALSE(EncodeCommand(p, cmd, body, size));
}

// Verifies all relay bitmaps and header layouts, including explicit zero.
TEST(RadioCodec, Relay) {
  const uint8_t relay[] = {26, 2, 8, 8};
  Profile p;
  for (unsigned flags = 0; flags < 256; ++flags) {
    ASSERT_EQ(DecodeProfile(relay, 4, flags, p), flags == 2 || flags == 3);
    if (flags != 2 && flags != 3) continue;
    for (unsigned i = 0; i < 256; ++i) {
      Snapshot sample;
      sample.has_ack = true;
      sample.ack_id = 0x01020304;
      sample.state.mutable_relay()->set_outputs(i);
      Body body;
      size_t size;
      ASSERT_TRUE(EncodeState(p, sample, body, size));
      EXPECT_EQ(size, flags == 2 ? 12u : 16u);
      EXPECT_EQ(body[flags == 2 ? 0 : 3], 1);
      Bytes<7> google{26, 5, 13, static_cast<uint8_t>(i), 0, 0, 0};
      EXPECT_TRUE(std::equal(google.begin(), google.end(),
                             body.begin() + (flags == 2 ? 4 : 7)));
      Snapshot result;
      ASSERT_TRUE(DecodeState(p, body, size, result));
      EXPECT_EQ(result.ack_id, sample.ack_id);
      EXPECT_EQ(result.state.relay().outputs(), i);
      EXPECT_FALSE(result.power.present);
      body[size - 1] = 1;
      EXPECT_FALSE(DecodeState(p, body, size, result));
    }
  }
}

// Verifies that an unknown operation never turns into a read and that
// narrowing, duplicate resolution and boolean coercion cannot change intent.
TEST(RadioCodec, Operations) {
  Profile p;
  uint8_t plug[] = {50, 0};
  ASSERT_TRUE(DecodeProfile(plug, 2, 2, p));
  Command cmd;
  ASSERT_TRUE(DecodeCommand(p, {50, 0, 0, 0}, 4, cmd));
  EXPECT_FALSE(cmd.smart_plug().has_on());
  ASSERT_TRUE(DecodeCommand(p, {50, 2, 8, 0}, 4, cmd));
  EXPECT_TRUE(cmd.smart_plug().has_on());
  EXPECT_FALSE(DecodeCommand(p, {50, 2, 8, 2}, 4, cmd));
  EXPECT_FALSE(DecodeCommand(p, {50, 2, 16, 1}, 4, cmd));
  EXPECT_FALSE(DecodeCommand(p, {50, 4, 8, 0, 8, 1}, 8, cmd));
  EXPECT_FALSE(DecodeCommand(p, {50, 0}, 8, cmd));
  uint8_t relay[] = {26, 2, 8, 8};
  ASSERT_TRUE(DecodeProfile(relay, 4, 2, p));
  EXPECT_TRUE(DecodeCommand(p, {26, 5, 8, 127, 16, 128, 1}, 8, cmd));
  EXPECT_FALSE(DecodeCommand(p, {26, 5, 8, 255, 0, 16, 0}, 8, cmd));
  EXPECT_FALSE(
      DecodeCommand(p, {26, 8, 8, 128, 128, 128, 128, 16, 16, 0}, 12, cmd));
  EXPECT_FALSE(DecodeCommand(p, {26, 2, 8, 0}, 4, cmd));
}

// Verifies compatible extensions, wrong wire types, power encodings and a
// full-width future role with a two-byte tag and length.
TEST(RadioCodec, Extensions) {
  Profile p;
  uint8_t binary[] = {42, 2, 32, 1};
  ASSERT_TRUE(DecodeProfile(binary, 4, 0, p));
  Snapshot sample;
  EXPECT_TRUE(DecodeState(p, {42, 4, 8, 0, 16, 1}, 8, sample));
  EXPECT_FALSE(DecodeState(p, {42, 4, 8, 0, 10, 0}, 8, sample));
  EXPECT_FALSE(DecodeState(p, {42, 2, 8, 2}, 4, sample));
  EXPECT_FALSE(DecodeState(p, {42, 0}, 4, sample));
  uint8_t future[] = {130, 1, 0};
  ASSERT_TRUE(DecodeProfile(future, 3, kPower, p));
  EXPECT_FALSE(p.supported());
  Body body{255, 255, 0, 130, 1, 201, 1, 10, 198, 1};
  for (unsigned i = 0; i < 256; ++i) {
    body[2] = i;
    EXPECT_EQ(DecodeState(p, body, 208, sample),
              (i & 127) <= 100 || (i & 127) == 127 || i == 126);
  }
  EXPECT_FALSE(DecodeState(p, body, 212, sample));
  body[8] = 199;
  EXPECT_FALSE(DecodeState(p, body, 208, sample));
}

}  // namespace
}  // namespace radio
}  // namespace roo_comms
