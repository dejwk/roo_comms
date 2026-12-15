#include "device_key.h"

#include <algorithm>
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
      !crypto::Equal(b.data() + kPayload, sum.data(), sum.size()) ||
      !ParseCode(reinterpret_cast<const char*>(b.data() + 8), b[7], pin))
    return false;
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
  std::copy(sum.begin(), sum.end(), b.begin() + kPayload);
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
  } else if (replace)
    return false;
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

Press PairingButton::update(uint64_t now, bool down, bool pairing) {
  if (!down) {
    held_ = false;
    consumed_ = false;
    return Press::None;
  }
  if (consumed_) return Press::None;
  if (!held_) {
    held_ = true;
    start_ = now;
    if (pairing) {
      consume();
      return Press::Cancel;
    }
  }
  if (now - start_ < 2000) return Press::None;
  consume();
  return Press::Pair;
}
}  // namespace radio
}  // namespace roo_comms
