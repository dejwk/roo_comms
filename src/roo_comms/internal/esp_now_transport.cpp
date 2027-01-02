#include "esp_now_transport.h"

#include <utility>

#include "WiFi.h"
#include "esp_err.h"
#include "esp_wifi.h"
#include "roo_comms/internal/protocol_time.h"
#include "roo_logging.h"

#if !defined(MLOG_roo_esp_now_transport)
#define MLOG_roo_esp_now_transport 0
#endif

namespace roo_comms {
namespace radio {

void EspNowTransport::begin(Mode mode) {
  WiFi.mode(WIFI_STA);
  esp_wifi_set_protocol(
      WIFI_IF_STA, mode == kNormalMode ? WIFI_PROTOCOL_11B | WIFI_PROTOCOL_11G |
                                             WIFI_PROTOCOL_11N
                                       : WIFI_PROTOCOL_LR);
  ESP_ERROR_CHECK(esp_now_init());
}

void EspNowTransport::end() {
  // End() has unregistered the SDK hooks. Wait for in-flight handlers before
  // releasing the owner, and discard sends whose completions won't arrive.
  {
    roo::lock_guard<roo::mutex> lock(callback_mutex_);
    receiver_fn_ = {};
    async_idle_fn_ = {};
  }
  {
    roo::lock_guard<roo::mutex> lock(pending_send_mutex_);
    ++session_;
    pending_.clear();
    pending_emptied_.notify_all();
  }
  // The SDK drops all peers, including those from abandoned sends.
  esp_now_deinit();
}

void EspNowTransport::setReceiverFn(ReceiverFn receiver_fn) {
  roo::lock_guard<roo::mutex> lock(callback_mutex_);
  receiver_fn_ = std::move(receiver_fn);
}

void EspNowTransport::setChannel(uint8_t channel) {
  ESP_ERROR_CHECK(esp_wifi_set_channel(channel, WIFI_SECOND_CHAN_NONE));
}

bool EspNowTransport::idle() {
  roo::lock_guard<roo::mutex> lock(pending_send_mutex_);
  return pending_.empty();
}

uint32_t EspNowTransport::broadcastFailures() {
  roo::lock_guard<roo::mutex> lock(pending_send_mutex_);
  return broadcast_failures_;
}

void EspNowTransport::setAsyncIdleFn(std::function<void()> fn) {
  roo::lock_guard<roo::mutex> lock(callback_mutex_);
  async_idle_fn_ = std::move(fn);
}

namespace {

// A channel of zero follows the current channel during discovery.
bool AddPeer(const roo_io::MacAddress& addr) {
  esp_now_peer_info_t peer{};
  addr.writeTo(peer.peer_addr);
  return esp_now_add_peer(&peer) == ESP_OK;
}

void ReleasePeer(const roo_io::MacAddress& addr) {
  uint8_t bytes[6];
  addr.writeTo(bytes);
  ESP_ERROR_CHECK(esp_now_del_peer(bytes));
}

}  // namespace

bool EspNowTransport::sendOnce(const roo_io::MacAddress& addr, const void* data,
                               size_t len, roo_time::Duration timeout) {
  const auto now = roo_time::Uptime::Now();
  if (!detail::ValidBudget(now, timeout)) return false;
  const auto deadline = now + timeout;
  roo::unique_lock<roo::mutex> lock(pending_send_mutex_);
  const auto session = session_;
  // The SDK identifies completions only by destination. Drain older requests
  // to this peer before reserving its next completion for this caller.
  if (!pending_emptied_.wait_until(
          lock, deadline,
          [&] {
            return session != session_ || pending_.find(addr) == pending_.end();
          }) ||
      session != session_ || roo_time::Uptime::Now() >= deadline) {
    return false;
  }
  if (!AddPeer(addr)) return false;
  pending_[addr] = Outbox(Outbox::kSyncPending);

  // The Wi-Fi callback can run before esp_now_send returns.
  lock.unlock();
  uint8_t destination[6];
  addr.writeTo(destination);
  esp_err_t result =
      esp_now_send(destination, static_cast<const uint8_t*>(data), len);
  lock.lock();
  if (session != session_) return false;
  if (result == ESP_OK) {
    const bool completed = pending_emptied_.wait_until(lock, deadline, [&] {
      return session != session_ ||
             pending_.find(addr)->second.status != Outbox::kSyncPending;
    });
    if (session != session_) return false;
    if (!completed) {
      // The SDK still owes a callback. Leave the peer and its reference in
      // the asynchronous outbox until then, even if a later send starts.
      pending_.find(addr)->second.status = Outbox::kAsyncPending;
      return false;
    }
  }
  const bool success =
      pending_.find(addr)->second.status == Outbox::kSyncSuccessful;
  pending_.erase(addr);
  ReleasePeer(addr);
  pending_emptied_.notify_all();
  return success;
}

bool EspNowTransport::sendOnceAsync(const roo_io::MacAddress& addr,
                                    const void* data, size_t len) {
  roo::unique_lock<roo::mutex> lock(pending_send_mutex_);
  auto it = pending_.find(addr);
  // Never block a scheduler or Wi-Fi callback behind a synchronous writer.
  if (it != pending_.end() && it->second.status != Outbox::kAsyncPending) {
    return false;
  }
  if (it == pending_.end()) {
    if (!AddPeer(addr)) return false;
    pending_[addr] = Outbox(Outbox::kAsyncPending);
  } else {
    ++it->second.count;
  }
  const auto session = session_;
  lock.unlock();

  uint8_t destination[6];
  addr.writeTo(destination);
  esp_err_t result =
      esp_now_send(destination, static_cast<const uint8_t*>(data), len);
  if (result != ESP_OK) {
    LOG(ERROR) << "ESP-NOW sending data message failed with code "
               << (int)result;
    lock.lock();
    if (session != session_) return false;
    Outbox& pending = pending_[addr];
    CHECK_EQ(Outbox::kAsyncPending, pending.status);
    pending.count--;
    if (pending.count == 0) {
      ReleasePeer(addr);
      pending_.erase(addr);
      pending_emptied_.notify_all();
    }
    return false;
  }
  MLOG(roo_esp_now_transport)
      << "Sent async packet of " << len << " bytes to: " << addr;
  return true;
}

void EspNowTransport::ackSent(const roo_io::MacAddress& addr, bool success) {
  MLOG(roo_esp_now_transport)
      << "Delivery status for " << addr << ": " << success;
  roo::unique_lock<roo::mutex> lock(pending_send_mutex_);
  auto it = pending_.find(addr);
  if (it == pending_.end()) return;  // Completion racing teardown.
  Outbox& pending = it->second;
  if (!success && pending.status == Outbox::kAsyncPending &&
      addr == roo_io::MacAddress::Broadcast()) {
    ++broadcast_failures_;
  }
  CHECK_GT(pending.count, 0);
  if (--pending.count == 0) {
    switch (pending.status) {
      case Outbox::kAsyncPending: {
        ReleasePeer(addr);
        pending_.erase(addr);
        break;
      }
      case Outbox::kSyncPending: {
        pending.status =
            success ? Outbox::kSyncSuccessful : Outbox::kSyncFailed;
        break;
      }
      default: {
        LOG(ERROR) << "Unexpected status: " << (int)pending.status;
        pending_.erase(addr);
      }
    }
    pending_emptied_.notify_all();
    MLOG(roo_esp_now_transport) << "No more calls pending for " << addr;
    if (pending_.empty()) {
      lock.unlock();
      roo::lock_guard<roo::mutex> callback_lock(callback_mutex_);
      if (async_idle_fn_ != nullptr) async_idle_fn_();
    }
  }
}

void EspNowTransport::onDataRecv(const roo_io::MacAddress& addr,
                                 const void* data, size_t len,
                                 const roo_io::MacAddress& destination,
                                 uint8_t channel) {
  roo::lock_guard<roo::mutex> lock(callback_mutex_);
  if (receiver_fn_ == nullptr) return;
  Source source{addr, destination, channel};
  receiver_fn_(source, data, len);
}

}  // namespace radio
}  // namespace roo_comms