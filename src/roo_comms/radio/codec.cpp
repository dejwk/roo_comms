#include "codec.h"

#include <cmath>
#include <cstring>

namespace roo_comms {
namespace radio {
namespace {
constexpr auto kOk = roo_pb::Status::kOk;
constexpr uint32_t kCustom =
    static_cast<uint32_t>(Descriptor::RoleCase::kCustom);
enum class Schema { Descriptor, Command, State };

// Generated parsers merge duplicates and coerce scalars. Check only details
// lost during that conversion. Unknown additions still go through Input.
enum Field { Extra, Boolean, Number, Fixed, Real, Wide, Packed, Blob };

Field Expected(Schema schema, uint32_t role, uint32_t field) {
  if (schema == Schema::Descriptor) {
    if (role == kCustom && field <= 3) return field == 2 ? Blob : Number;
    if (role == 2 && field <= 3) return field == 3 ? Number : Boolean;
    if (role == 3 && field == 1) return Number;
    if (role == 5 && field <= 2) return Number;
    if (role == 6 && field <= 4) return Boolean;
  } else if (schema == Schema::Command) {
    if ((role == 3 || role == kCustom) && field <= 2) return Number;
    if (role == 6 && field == 1) return Boolean;
  } else {
    if (role == kCustom && field <= 2) return field == 1 ? Blob : Fixed;
    if (role == 2 && field <= 5) return field == 1 ? Packed : Real;
    if (role == 3 && field == 1) return Fixed;
    if (role == 5 && field == 1) return Boolean;
    if (role == 6 && field <= 5) {
      return field == 1 ? Boolean : field == 5 ? Wide : Real;
    }
  }
  return Extra;
}

bool Minimal(size_t bytes, uint64_t value) {
  return bytes == 1 ||
         (bytes <= 10 && value >= (uint64_t{1} << (7 * (bytes - 1))));
}

bool CheckFields(roo_pb::Input& input, Schema schema, uint32_t role) {
  unsigned seen = 0;
  bool canonical = schema == Schema::Command && (role == 3 || role == kCustom);
  while (input.remaining() != 0) {
    uint32_t tag;
    size_t start = input.position();
    if (input.tag(tag) != kOk ||
        (canonical && !Minimal(input.position() - start, tag))) {
      return false;
    }
    uint32_t field = tag >> 3;
    Field kind = Expected(schema, role, field);
    if (kind == Extra) {
      if (schema == Schema::Command || input.skip(tag) != kOk) return false;
      continue;
    }
    unsigned bit = 1u << field;
    if ((seen & bit) != 0) return false;
    seen |= bit;
    unsigned wire = tag & 7;
    if (kind == Boolean || kind == Number) {
      uint64_t value;
      start = input.position();
      if (wire != 0 || input.varint(value) != kOk || value > UINT32_MAX ||
          (kind == Boolean && value > 1) ||
          (canonical && !Minimal(input.position() - start, value))) {
        return false;
      }
    } else if (kind == Blob) {
      if (wire != 2 || input.skip(tag) != kOk) return false;
    } else if (kind == Packed) {
      size_t length;
      if (wire != 2 || input.length(length) != kOk || length == 0 ||
          length % 4 != 0 || input.advance(length) != kOk) {
        return false;
      }
    } else if (wire != (kind == Wide ? 1u : 5u) || input.skip(tag) != kOk) {
      return false;
    }
  }
  return true;
}

// The oneof length, never the last nonzero byte, delimits the message.
template <typename Message>
bool Decode(const uint8_t* data, size_t size, Schema schema, uint32_t& role,
            Message& msg) {
  roo_pb::Input input(data, size);
  uint32_t tag;
  size_t length;
  bool padded = schema != Schema::Descriptor;
  if (input.tag(tag) != kOk || (tag & 7) != 2 ||
      (padded && !Minimal(input.position(), tag))) {
    return false;
  }
  size_t start = input.position();
  if (input.length(length) != kOk || length > input.remaining() ||
      (padded && !Minimal(input.position() - start, length))) {
    return false;
  }
  if (padded && role != tag >> 3) return false;
  role = tag >> 3;
  auto fields = input.child(length);
  if (!CheckFields(fields, schema, role) ||
      input.remaining() > (padded ? 3u : 0u)) {
    return false;
  }
  for (size_t i = input.position(); i < size; ++i) {
    if (data[i] != 0) return false;
  }
  roo_pb::ParseOptions options;
  options.unknown_field_policy = schema == Schema::Command
                                     ? roo_pb::UnknownFieldPolicy::kReject
                                     : roo_pb::UnknownFieldPolicy::kSkip;
  return roo_pb::Parse(data, input.position(), msg, options) == kOk;
}

template <typename Message>
bool Encode(const Message& msg, size_t offset, Body& body, size_t& size) {
  size_t used;
  if (roo_pb::Serialize(msg, body.data() + offset, body.size() - offset,
                        used) != kOk) {
    return false;
  }
  size = offset + used;
  while (size % 4 != 0) body[size++] = 0;
  return true;
}

// Public codecs can also receive profiles constructed directly in C++.
bool LegalOutputs(const Profile& p, uint32_t bits) {
  unsigned ports = OutputCount(p.descriptor);
  return ports >= 1 && ports <= 8 && bits < (1u << ports);
}

bool ValidCommand(const Profile& p, const Command& cmd) {
  if (!p.supported() || (p.flags & kActuator) == 0 ||
      static_cast<uint32_t>(p.descriptor.role_case()) != p.role ||
      static_cast<uint32_t>(cmd.contents_case()) != p.role) {
    return false;
  }
  if (cmd.has_smart_plug()) return true;
  const auto& c = cmd.has_custom() ? cmd.custom() : cmd.relay();
  return (cmd.has_relay() || cmd.has_custom()) && c.has_mask() &&
         c.has_outputs() && LegalOutputs(p, c.mask()) &&
         (c.mask() != 0 || c.outputs() == 0);
}

bool ValidState(const Profile& p, const State& s) {
  if (!p.supported()) return true;
  if (static_cast<uint32_t>(s.contents_case()) != p.role) return false;
  if (s.has_custom()) {
    const auto& c = s.custom();
    return c.has_outputs() == ((p.flags & kActuator) != 0) &&
           (!c.has_outputs() || LegalOutputs(p, c.outputs()));
  }
  if (s.has_relay()) {
    return s.relay().has_outputs() && LegalOutputs(p, s.relay().outputs());
  }
  if (s.has_binary_sensor()) return s.binary_sensor().has_active();
  if (s.has_smart_plug()) {
    const auto& v = s.smart_plug();
    const auto& d = p.descriptor.smart_plug();
    return v.has_on() &&
           (!v.has_voltage_volts() ||
            (d.measures_voltage() && std::isfinite(v.voltage_volts()) &&
             v.voltage_volts() >= 0)) &&
           (!v.has_current_amps() ||
            (d.measures_current() && std::isfinite(v.current_amps()) &&
             v.current_amps() >= 0)) &&
           (!v.has_power_watts() ||
            (d.measures_power() && std::isfinite(v.power_watts()) &&
             v.power_watts() >= 0)) &&
           (!v.has_energy_wh() || d.measures_energy());
  }
  if (!s.has_sensor()) return false;
  const auto& v = s.sensor();
  const auto& d = p.descriptor.sensor();
  if (v.probe_temperatures_celsius_size() != d.temperature_probe_count()) {
    return false;
  }
  for (float value : v.probe_temperatures_celsius()) {
    if (std::isinf(value)) return false;
  }
  return (d.has_aht20() || (!v.has_aht20_temperature_celsius() &&
                            !v.has_aht20_humidity_percent())) &&
         (d.has_bmp280() || (!v.has_bmp280_temperature_celsius() &&
                             !v.has_bmp280_pressure_pa())) &&
         std::isfinite(v.aht20_temperature_celsius()) &&
         std::isfinite(v.aht20_humidity_percent()) &&
         std::isfinite(v.bmp280_temperature_celsius()) &&
         std::isfinite(v.bmp280_pressure_pa());
}

bool Charge(uint8_t percent) { return percent <= 100 || percent == 127; }
}  // namespace

unsigned OutputCount(const Descriptor& d) {
  if (d.has_smart_plug()) return 1;
  if (d.has_custom()) return d.custom().port_count();
  return d.has_relay() ? d.relay().port_count() : 0;
}

bool Profile::supported() const {
  if (role == kCustom) {
    return descriptor.has_custom() && descriptor.custom().type() >= 1024 &&
           OutputCount(descriptor) <= 8 &&
           ((flags & kActuator) != 0) == (OutputCount(descriptor) != 0);
  }
  return role >= 2 && role <= 6 &&
         (!descriptor.has_binary_sensor() ||
          static_cast<uint32_t>(descriptor.binary_sensor().type()) <= 6);
}

bool DecodeProfile(const uint8_t* data, size_t size, uint8_t flags,
                   Profile& p) {
  if (data == nullptr || size < 2 || size > 64 || flags > 3 ||
      !Decode(data, size, Schema::Descriptor, p.role, p.descriptor)) {
    return false;
  }
  p.flags = flags;
  const auto& d = p.descriptor;
  if (p.role == kCustom) return p.supported();
  if (p.role < 2 || p.role > 6) return true;
  if (((flags & kActuator) != 0) != (d.has_relay() || d.has_smart_plug())) {
    return false;
  }
  if (d.has_sensor()) {
    const auto& s = d.sensor();
    return s.temperature_probe_count() <= 6 &&
           (s.has_aht20() || s.has_bmp280() ||
            s.temperature_probe_count() != 0);
  }
  if (d.has_relay()) {
    return d.relay().port_count() >= 1 && d.relay().port_count() <= 8;
  }
  if (d.has_repeater()) return flags == 0;
  if (d.has_binary_sensor() && p.supported()) {
    const auto& b = d.binary_sensor();
    auto type = static_cast<unsigned>(b.type());
    return type == 2 || type == 6 ? b.hold_ms() > 0 && b.hold_ms() <= 60000
                                  : b.hold_ms() == 0;
  }
  return d.has_binary_sensor() || d.has_smart_plug();
}

bool EncodeCommand(const Profile& p, const Command& cmd, Body& body,
                   size_t& size) {
  return ValidCommand(p, cmd) && Encode(cmd, 0, body, size);
}

bool DecodeCommand(const Profile& p, const Body& body, size_t size,
                   Command& cmd) {
  uint32_t role = p.role;
  return size <= body.size() && size % 4 == 0 &&
         Decode(body.data(), size, Schema::Command, role, cmd) &&
         ValidCommand(p, cmd);
}

bool EncodeState(const Profile& p, const Snapshot& sample, Body& body,
                 size_t& size) {
  if (!p.supported() || !ValidState(p, sample.state) ||
      sample.has_ack != ((p.flags & kActuator) != 0)) {
    return false;
  }
  size_t offset = 0;
  const auto& power = sample.power;
  if ((p.flags & kPower) != 0) {
    if (power.present && !Charge(power.battery_percent)) return false;
    body[offset++] = power.present ? power.battery_mv >> 8 : 255;
    body[offset++] = power.present ? power.battery_mv : 255;
    body[offset++] = power.present
                         ? (power.on_battery ? 128 : 0) | power.battery_percent
                         : 126;
  } else if (power.present) {
    return false;
  }
  if (sample.has_ack) {
    for (unsigned i = 0; i < 4; ++i) {
      body[offset++] = sample.ack_id >> (24 - 8 * i);
    }
  }
  if (!sample.state.has_sensor()) {
    return Encode(sample.state, offset, body, size);
  }
  State normalized = sample.state;
  for (float& value :
       *normalized.mutable_sensor()->mutable_probe_temperatures_celsius()) {
    if (std::isnan(value)) {
      constexpr uint32_t missing = 0x7fc00000;
      memcpy(&value, &missing, sizeof(value));
    }
  }
  return Encode(normalized, offset, body, size);
}

bool DecodeState(const Profile& p, const Body& body, size_t size,
                 Snapshot& sample) {
  size_t offset = 0;
  if (size < ((p.flags & kPower) != 0 ? 3u : 0u) +
                 ((p.flags & kActuator) != 0 ? 4u : 0u) + 2u) {
    return false;
  }
  Snapshot parsed;
  if ((p.flags & kPower) != 0) {
    auto& power = parsed.power;
    power.battery_mv = (body[0] << 8) | body[1];
    if (power.battery_mv != 0xffff || body[2] != 126) {
      power.present = true;
      power.on_battery = (body[2] & 128) != 0;
      power.battery_percent = body[2] & 127;
      if (!Charge(power.battery_percent)) return false;
    }
    offset = 3;
  }
  parsed.has_ack = (p.flags & kActuator) != 0;
  if (parsed.has_ack) {
    for (unsigned i = 0; i < 4; ++i) {
      parsed.ack_id = (parsed.ack_id << 8) | body[offset++];
    }
  }
  uint32_t role = p.role;
  if (size <= offset || size > body.size() || size % 4 != 0 ||
      !Decode(body.data() + offset, size - offset, Schema::State, role,
              parsed.state) ||
      !ValidState(p, parsed.state)) {
    return false;
  }
  sample = parsed;
  return true;
}
}  // namespace radio
}  // namespace roo_comms
