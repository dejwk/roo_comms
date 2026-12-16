#include "esp_now_transport.h"

#include "WiFi.h"
#include "esp_err.h"
#include "esp_wifi.h"
#include "roo_logging.h"

#if !defined(MLOG_roo_esp_now_transport)
#define MLOG_roo_esp_now_transport 0
#endif

namespace roo_comms {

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
    pending_.clear();
    for (auto& peer : auto_peers_) delete peer.second;
    auto_peers_.clear();
  }
  // The SDK drops all peers, including those from abandoned sends.
  esp_now_deinit();
}

void EspNowTransport::setReceiverFn(ReceiverFn receiver_fn) {
  roo::lock_guard<roo::mutex> lock(callback_mutex_);
  receiver_fn_ = std::move(receiver_fn);
}

void EspNowTransport::setChannel(uint8_t channel) {
  channel_ = channel;
  ESP_ERROR_CHECK(esp_wifi_set_channel(channel, WIFI_SECOND_CHAN_NONE));
}

EspNowPeer::EspNowPeer(EspNowTransport& transport,
                       const roo_io::MacAddress& addr)
    : transport_(transport), peer_{} {
  addr.writeTo(peer_.peer_addr);
  peer_.channel = transport.channel_;
  peer_.encrypt = 0;  // no encryption
  ESP_ERROR_CHECK(esp_now_add_peer(&peer_));
}

EspNowPeer::~EspNowPeer() {
  ESP_ERROR_CHECK(esp_now_del_peer(peer_.peer_addr));
}

bool EspNowPeer::send(const void* data, size_t len) {
  return transport_.send(*this, data, len);
}

bool EspNowPeer::sendAsync(const void* data, size_t len) {
  return transport_.sendAsync(*this, data, len);
}

bool EspNowTransport::send(const EspNowPeer& peer, const void* data,
                           size_t len) {
  return sendImpl(peer.peer_.peer_addr, &peer.peer_, data, len);
}

bool EspNowTransport::sendAsync(const EspNowPeer& peer, const void* data,
                                size_t len) {
  return sendAsyncImpl(peer.peer_.peer_addr, &peer.peer_, data, len);
}

bool EspNowTransport::sendOnce(const roo_io::MacAddress& addr, const void* data,
                               size_t len) {
  return sendImpl(addr, nullptr, data, len);
}

bool EspNowTransport::sendOnceAsync(const roo_io::MacAddress& addr,
                                    const void* data, size_t len) {
  return sendAsyncImpl(addr, nullptr, data, len);
}

bool EspNowTransport::idle() {
  roo::lock_guard<roo::mutex> lock(pending_send_mutex_);
  return pending_.empty();
}

void EspNowTransport::setAsyncIdleFn(std::function<void()> fn) {
  roo::lock_guard<roo::mutex> lock(callback_mutex_);
  async_idle_fn_ = std::move(fn);
}

void EspNowTransport::broadcastAsync(const void* data, size_t len) {
  sendAsyncImpl(roo_io::MacAddress::Broadcast(), nullptr, data, len);
}

esp_now_peer_info_t* EspNowTransport::getOrCreateAutoPeer(
    const roo_io::MacAddress& addr) {
  auto itr = auto_peers_.find(addr);
  if (itr != auto_peers_.end()) {
    itr->second->refcount++;
    return &itr->second->peer;
  }
  AutoPeer* auto_peer = new AutoPeer();
  auto_peer->refcount = 1;
  addr.writeTo(auto_peer->peer.peer_addr);
  auto_peer->peer.channel = 0;  // Follow the current channel during discovery.
  auto_peer->peer.encrypt = 0;  // no encryption
  if (esp_now_add_peer(&auto_peer->peer) != ESP_OK) {
    delete auto_peer;
    return nullptr;
  }
  auto_peers_[addr] = auto_peer;
  return &auto_peer->peer;
}

void EspNowTransport::releaseAutoPeer(const roo_io::MacAddress& addr) {
  auto itr = auto_peers_.find(addr);
  if (itr == auto_peers_.end()) {
    LOG(ERROR) << "Releasing non-existing auto peer: " << addr;
    return;
  }
  AutoPeer* auto_peer = itr->second;
  auto_peer->refcount--;
  if (auto_peer->refcount == 0) {
    ESP_ERROR_CHECK(esp_now_del_peer(auto_peer->peer.peer_addr));
    auto_peers_.erase(addr);
    delete auto_peer;
  }
}

bool EspNowTransport::sendImpl(const roo_io::MacAddress& addr,
                               const esp_now_peer_info_t* peer,
                               const void* data, size_t len) {
  bool autopeer = (peer == nullptr);
  {
    roo::unique_lock<roo::mutex> lock(pending_send_mutex_);
    if (peer == nullptr) {
      peer = getOrCreateAutoPeer(addr);
      if (peer == nullptr) return false;
    }
    while (true) {
      auto itr = pending_.find(addr);
      if (itr == pending_.end()) {
        pending_[addr] = Outbox(Outbox::kSyncPending);
        break;
      }
      pending_emptied_.wait(lock);
    }
  }
  uint8_t destination[6];
  addr.writeTo(destination);
  esp_err_t result = esp_now_send(destination, (const uint8_t*)data, len);
  if (result != ESP_OK) {
    LOG(ERROR) << "ESP-NOW sending data message failed with code "
               << (int)result;
    roo::unique_lock<roo::mutex> lock(pending_send_mutex_);
    pending_.erase(addr);
    pending_emptied_.notify_all();
    if (autopeer) releaseAutoPeer(addr);
    return false;
  }
  // Wait for the send to be acknowledged.
  // Note: since we released the mutex above, the ack may have already been
  // delivered before we reacquire it. Therefore we check the state before
  // waiting.
  {
    roo::unique_lock<roo::mutex> lock(pending_send_mutex_);
    bool is_success = false;
    while (true) {
      Outbox& pending = pending_[addr];
      if (pending.status == Outbox::kSyncSuccessful) {
        is_success = true;
        break;
      } else if (pending.status == Outbox::kSyncFailed) {
        break;
      } else if (pending.count == 0) {
        LOG(ERROR) << "Unexpected status: " << pending.status;
        break;
      }
      CHECK_EQ(pending.status, Outbox::kSyncPending);
      pending_emptied_.wait(lock);
    }
    MLOG(roo_esp_now_transport)
        << "Sent sync packet of " << len << " bytes to: " << addr
        << ", success=" << is_success;
    pending_.erase(addr);
    pending_emptied_.notify_all();
    if (autopeer) releaseAutoPeer(addr);
    return is_success;
  }
}

bool EspNowTransport::sendAsyncImpl(const roo_io::MacAddress& addr,
                                    const esp_now_peer_info_t* peer,
                                    const void* data, size_t len) {
  bool autopeer = (peer == nullptr);
  while (true) {
    roo::unique_lock<roo::mutex> lock(pending_send_mutex_);
    if (peer == nullptr) {
      peer = getOrCreateAutoPeer(addr);
      if (peer == nullptr) return false;
    }
    auto itr = pending_.find(addr);
    if (itr == pending_.end()) {
      pending_[addr] = Outbox(Outbox::kAsyncPending);
      pending_[addr].auto_refs = autopeer ? 1 : 0;
      break;
    } else if (itr->second.status == Outbox::kAsyncPending) {
      itr->second.count++;
      if (autopeer) ++itr->second.auto_refs;
      break;
    }

    // If there are any synchronous requests, wait for them to finish before
    // sending new async requests. This is so that we can attribute delivery
    // failures properly.
    pending_emptied_.wait(lock);
  }
  uint8_t destination[6];
  addr.writeTo(destination);
  esp_err_t result = esp_now_send(destination, (const uint8_t*)data, len);
  if (result != ESP_OK) {
    LOG(ERROR) << "ESP-NOW sending data message failed with code "
               << (int)result;
    roo::unique_lock<roo::mutex> lock(pending_send_mutex_);
    Outbox& pending = pending_[addr];
    CHECK_EQ(Outbox::kAsyncPending, pending.status);
    pending.count--;
    if (autopeer) --pending.auto_refs;
    if (pending.count == 0) {
      for (int i = 0; i < pending.auto_refs; ++i) releaseAutoPeer(addr);
      pending_.erase(addr);
      pending_emptied_.notify_all();
    }
    if (autopeer) releaseAutoPeer(addr);
    return false;
  }
  // Not waiting for send ack.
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
  CHECK_GT(pending.count, 0);
  if (--pending.count == 0) {
    switch (pending.status) {
      case Outbox::kAsyncPending: {
        for (int i = 0; i < pending.auto_refs; ++i) releaseAutoPeer(addr);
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

}  // namespace roo_comms