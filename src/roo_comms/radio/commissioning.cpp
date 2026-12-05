#include "commissioning.h"

#include <algorithm>
#include <cstring>
namespace roo_comms {
namespace radio {
namespace {
bool Length(Step step, const uint8_t* data, size_t n) {
  switch (step) {
    case Step::Ready:
      return n == 15;
    case Step::Discover:
      return n >= 2 && n <= 65 && data[0] == n - 1;
    case Step::Invite:
      return n == 96;
    case Step::Request:
      return n == 81;
    case Step::HubProof:
    case Step::DeviceProof:
      return n == 48;
    case Step::Enroll:
      return n == 136;
    default:
      return false;
  }
}
}  // namespace
bool Encode(const Commission& m, Packet& p) {
  p.size = 0;
  if (!Length(m.step, m.fields.data(), m.size)) return false;
  std::copy_n("ROOP", 4, p.bytes.begin());
  p.bytes[4] = 1;
  p.bytes[5] = static_cast<uint8_t>(m.step);
  std::copy(m.device.begin(), m.device.end(), p.bytes.begin() + 6);
  std::copy(m.transaction.begin(), m.transaction.end(), p.bytes.begin() + 12);
  std::copy_n(m.fields.begin(), m.size, p.bytes.begin() + 28);
  p.size = 28 + m.size;
  return true;
}
bool Decode(const Packet& p, Commission& m) {
  if (p.size < 28 || p.size > 164 || memcmp(p.bytes.data(), "ROOP", 4) != 0 ||
      p.bytes[4] != 1)
    return false;
  Step step = static_cast<Step>(p.bytes[5]);
  size_t n = p.size - 28;
  if (!Length(step, p.bytes.data() + 28, n)) return false;
  m.step = step;
  m.size = n;
  std::copy_n(p.bytes.begin() + 6, 6, m.device.begin());
  std::copy_n(p.bytes.begin() + 12, 16, m.transaction.begin());
  std::copy_n(p.bytes.begin() + 28, n, m.fields.begin());
  return true;
}
bool ParseCode(const char* digits, size_t length, Bytes<4>& value) {
  if (digits == nullptr || length != 10) return false;
  uint64_t number = 0;
  for (size_t i = 0; i < length; ++i) {
    if (digits[i] < '0' || digits[i] > '9') return false;
    number = 10 * number + (digits[i] - '0');
  }
  if (number > UINT32_MAX) return false;
  for (unsigned i = 0; i < 4; ++i) value[i] = number >> (24 - 8 * i);
  return true;
}
bool Discovery::observe(const Commission& m, const Address& source,
                        uint8_t channel, const Address& device,
                        const Bytes<16>& nonce) {
  if (m.step != Step::Ready || m.size != 15 || m.device != device ||
      m.transaction != nonce || channel == 0 || channel > 14 ||
      m.fields[14] != channel ||
      !std::equal(source.begin(), source.end(), m.fields.begin()))
    return false;
  Bytes<8> id;
  std::copy_n(m.fields.begin() + 6, 8, id.begin());
  if (channel_ != 0 && (hub_ != source || network_ != id)) {
    ambiguous_ = true;
    return false;
  }
  hub_ = source;
  network_ = id;
  channel_ = channel;
  return !ambiguous_;
}
bool Discovery::selected(Address& hub, Bytes<8>& network,
                         uint8_t& channel) const {
  if (channel_ == 0 || ambiguous_) return false;
  hub = hub_;
  network = network_;
  channel = channel_;
  return true;
}
}  // namespace radio
}  // namespace roo_comms
