#include "roo_comms/internal/device_key.h"

#include <algorithm>
#include <vector>

namespace roo_comms {
namespace radio {

namespace {

constexpr char kRecord[] = "device-pin";
constexpr size_t kPayload = 18;

bool Valid(const PinCache& cache, const Address& device, Pin& pin) {
  const auto& b = cache.bytes;
  Bytes<32> sum;
  if (b[0] != 1 || !std::equal(device.begin(), device.end(), b.begin() + 1) ||
      !crypto::Hash(b.data(), kPayload, sum) ||
      !crypto::Equal(b.data() + kPayload, sum.data(), 4) ||
      !ParseCode(reinterpret_cast<const char*>(b.data() + 8), b[7], pin)) {
    return false;
  }
  for (size_t i = pin.length; i < pin.digits.size(); ++i) {
    if (b[8 + i] != 0) return false;
  }
  return true;
}

bool Create(Blobs& store, const Address& device, PinCache& cache, Pin& pin,
            uint8_t width, Entropy random) {
  if (width < 4 || width > 10 || random == nullptr) return false;
  Pin candidate;
  candidate.length = width;
  for (;;) {
    for (size_t i = 0; i < width;) {
      uint8_t byte;
      if (!random(&byte, 1)) return false;
      if (byte < 250) candidate.digits[i++] = '0' + byte % 10;
    }
    detail::Scalars scalars;
    bool zero;
    if (detail::Start(candidate, device, scalars, &zero)) break;
    if (!zero) return false;
  }
  auto& b = cache.bytes;
  b[0] = 1;
  std::copy(device.begin(), device.end(), b.begin() + 1);
  b[7] = width;
  std::copy(candidate.digits.begin(), candidate.digits.end(), b.begin() + 8);
  Bytes<32> sum;
  if (!crypto::Hash(b.data(), kPayload, sum)) return false;
  std::copy_n(sum.begin(), 4, b.begin() + kPayload);
  if (!store.put(kRecord, b.data(), b.size())) return false;
  pin = candidate;
  return true;
}

bool Access(Blobs& store, const Address& device, PinCache& cache, Pin& pin,
            bool timer, bool replace, uint8_t width, Entropy random) {
  pin = {};
  if (timer && Valid(cache, device, pin)) return true;
  pin = {};
  cache = {};
  std::vector<uint8_t> data;
  Read result = store.read(kRecord, data);
  if (result == Read::Error) return false;
  if (result == Read::Ok) {
    bool exact = data.size() == cache.bytes.size();
    if (exact) std::copy(data.begin(), data.end(), cache.bytes.begin());
    if (!data.empty()) crypto::Wipe(data.data(), data.size());
    bool valid = exact && Valid(cache, device, pin);
    if (valid && !replace) return true;
    cache = {};
    pin = {};
    if (!valid) return false;
  } else if (replace) {
    return false;
  }
  if (Create(store, device, cache, pin, width, random)) return true;
  cache = {};
  pin = {};
  return false;
}

}  // namespace

bool LoadPin(Blobs& store, const Address& device, PinCache& cache, Pin& pin,
             bool timer, uint8_t width, Entropy random) {
  return Access(store, device, cache, pin, timer, false, width, random);
}

bool ReplacePin(Blobs& store, const Address& device, PinCache& cache, Pin& pin,
                uint8_t width, Entropy random) {
  return Access(store, device, cache, pin, false, true, width, random);
}

void PairingButton::consume() {
  raw_ = true;
  pressed_ = true;
  consumed_ = true;
  hold_at_ = roo_time::Uptime::Max();
}

roo_time::Uptime PairingButton::deadline() const {
  return raw_ != pressed_ ? changed_at_ + kDebounce : hold_at_;
}

Press PairingButton::update(roo_time::Uptime now, bool down, bool pairing,
                            bool paired) {
  if (down != raw_) {
    raw_ = down;
    changed_at_ = now;
  }
  if (raw_ != pressed_) {
    if (now - changed_at_ < kDebounce) return Press::None;
    pressed_ = raw_;
    if (!pressed_) {
      // A late sample of an already released hold must never reveal a PIN.
      const bool tap = !consumed_ && changed_at_ < hold_at_;
      consumed_ = false;
      hold_at_ = roo_time::Uptime::Max();
      return tap ? Press::Tap : Press::None;
    }
    if (pairing) {
      consume();
      if (paired) hold_at_ = changed_at_ + roo_time::Seconds(5);
      return Press::Cancel;
    }
    // Count the debounce interval toward the two-second hold.
    hold_at_ = changed_at_ + roo_time::Seconds(2);
  }
  if (!pressed_ || hold_at_ == roo_time::Uptime::Max() || now < hold_at_)
    return Press::None;
  const Press action = consumed_ ? Press::Forget : Press::Pair;
  consume();
  return action;
}

}  // namespace radio
}  // namespace roo_comms
