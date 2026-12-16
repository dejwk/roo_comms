#include "esp_now_link.h"

#include <esp_wifi.h>

#include <algorithm>
#include <atomic>

#include "roo_comms/internal/esp_now_transport.h"

namespace roo_comms {
namespace radio {

namespace {

std::atomic_flag radio_in_use = ATOMIC_FLAG_INIT;

}  // namespace

EspNowLink::EspNowLink(roo_scheduler::Scheduler& scheduler)
    : incoming_(scheduler, [this] { dispatch(); }),
      drained_(scheduler,
               [this] {
                 if (idle()) transmitDrained();
               }),
      timer_(scheduler, [this] {
        due_ = UINT64_MAX;
        timerExpired(now());
      }) {}

EspNowLink::~EspNowLink() {
  if (count_ == 0) return;
  End();
  radio_in_use.clear();
}

bool EspNowLink::begin(Mode mode) {
  if (count_ != 0) return mode == mode_;
  if (radio_in_use.test_and_set()) return false;
  mode_ = mode;
  Begin(mode);
  wifi_country_t country{};
  if (esp_wifi_get_mac(WIFI_IF_STA, own_.data()) != ESP_OK ||
      esp_wifi_get_country(&country) != ESP_OK || country.schan < 1 ||
      country.nchan == 0 || country.schan + country.nchan > 15) {
    End();
    radio_in_use.clear();
    return false;
  }
  first_ = country.schan;
  count_ = country.nchan;
  Transport().setAsyncIdleFn([this] {
    if (!drained_.is_scheduled()) drained_.scheduleNow();
  });
  Transport().setReceiverFn(
      [this](const Source& from, const void* bytes, size_t size) {
        if (size < 28 || size > 250 || from.channel == 0) return;
        roo::unique_lock<roo::mutex> lock(mutex_);
        if (queued_ == queue_.size()) return;
        Received& q = queue_[(head_ + queued_) % queue_.size()];
        from.addr.writeTo(q.source.data());
        from.destination.writeTo(q.dest.data());
        q.channel = from.channel;
        q.packet.size = size;
        std::copy_n(static_cast<const uint8_t*>(bytes), size,
                    q.packet.bytes.begin());
        ++queued_;
        lock.unlock();
        if (!incoming_.is_scheduled()) incoming_.scheduleNow();
      });
  return true;
}

uint64_t EspNowLink::now() const { return roo_time::Uptime::Now().inMillis(); }

bool EspNowLink::tune(uint8_t ch) {
  if (ch < first_ || ch >= first_ + count_) return false;
  Transport().setChannel(ch);
  return true;
}

bool EspNowLink::send(const Address& dest, const Packet& p) {
  return count_ != 0 && p.size <= 250 && p.size > 0 &&
         Transport().sendOnceAsync(roo_io::MacAddress(dest.data()),
                                   p.bytes.data(), p.size);
}

bool EspNowLink::sendAndWait(const Address& dest, const Packet& p,
                             uint16_t timeout_ms) {
  return count_ != 0 && p.size <= 250 && p.size > 0 &&
         Transport().sendOnce(roo_io::MacAddress(dest.data()), p.bytes.data(),
                              p.size, timeout_ms);
}

bool EspNowLink::idle() { return Transport().idle(); }

uint32_t EspNowLink::broadcastFailures() {
  return Transport().broadcastFailures();
}

void EspNowLink::setTimer(uint64_t due) {
  if (due == due_) return;
  due_ = due;
  if (due == UINT64_MAX) {
    timer_.cancel();
  } else {
    timer_.scheduleOn(roo_time::Uptime::Start() + roo_time::Millis(due));
  }
}

void EspNowLink::onFrame(uint64_t now, const Received& frame) {
  received(now, roo_time::WallTime::Unset(), frame.source, frame.dest,
           frame.channel, frame.packet);
}

void EspNowLink::dispatch() {
  // Bound each turn so a continuous stream of frames cannot starve timers.
  for (size_t i = 0; i < queue_.size(); ++i) {
    roo::unique_lock<roo::mutex> lock(mutex_);
    if (queued_ == 0) return;
    Received frame = queue_[head_];
    head_ = (head_ + 1) % queue_.size();
    --queued_;
    lock.unlock();
    onFrame(now(), frame);
  }
}

}  // namespace radio
}  // namespace roo_comms
