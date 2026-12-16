#include "esp_now_link.h"

#include <esp_wifi.h>

#include <algorithm>

#include "roo_comms.h"
#include "roo_comms/transport/esp_now_transport.h"
namespace roo_comms {
namespace radio {
EspNowLink::EspNowLink(roo_scheduler::Scheduler& scheduler)
    : incoming_(scheduler, [this] { dispatch(); }),
      drained_(scheduler,
               [this] {
                 if (idle()) transmitDrained();
               }),
      timer_(scheduler, [this] {
        due_ = UINT64_MAX;
        timerExpired(roo_time::Uptime::Now().inMillis());
      }) {}

bool EspNowLink::begin(std::function<void()> wake) {
  Begin(kLongRangeMode);
  wifi_country_t country{};
  if (esp_wifi_get_mac(WIFI_IF_STA, own_.data()) != ESP_OK ||
      esp_wifi_get_country(&country) != ESP_OK || country.schan < 1 ||
      country.nchan == 0 || country.schan + country.nchan > 15) {
    End();
    return false;
  }
  first_ = country.schan;
  count_ = country.nchan;
  Transport().setAsyncIdleFn([this, wake] {
    if (!drained_.is_scheduled()) drained_.scheduleNow();
    if (wake != nullptr) wake();
  });
  SetReceiverFn(
      [this, wake](const Source& from, const void* bytes, size_t size) {
        if (size < 28 || size > 250 || from.channel == 0) return;
        roo::unique_lock<roo::mutex> lock(mutex_);
        if (queued_ == 8) return;
        Received& q = queue_[(head_ + queued_) % 8];
        from.addr.writeTo(q.source.data());
        from.destination.writeTo(q.dest.data());
        q.channel = from.channel;
        q.packet.size = size;
        std::copy_n(static_cast<const uint8_t*>(bytes), size,
                    q.packet.bytes.begin());
        ++queued_;
        lock.unlock();
        if (!incoming_.is_scheduled()) incoming_.scheduleNow();
        if (wake != nullptr) wake();
      });
  return true;
}
bool EspNowLink::tune(uint8_t ch) {
  if (ch < first_ || ch >= first_ + count_) return false;
  SetWiFiChannel(ch);
  return true;
}
bool EspNowLink::send(const Address& dest, const Packet& p) {
  return p.size <= 250 && p.size > 0 &&
         SendAsync(roo_io::MacAddress(dest.data()), p.bytes.data(), p.size);
}
bool EspNowLink::idle() { return Transport().idle(); }
bool EspNowLink::receive(Received& packet) {
  roo::lock_guard<roo::mutex> lock(mutex_);
  if (queued_ == 0) return false;
  packet = queue_[head_];
  head_ = (head_ + 1) % 8;
  --queued_;
  return true;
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
  received(now, 0, frame.source, frame.dest, frame.channel, frame.packet);
}

void EspNowLink::dispatch() {
  Received frame;
  for (unsigned i = 0; i < 8 && receive(frame); ++i) {
    onFrame(roo_time::Uptime::Now().inMillis(), frame);
  }
}

}  // namespace radio
}  // namespace roo_comms
