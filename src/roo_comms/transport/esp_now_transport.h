#pragma once

#include <functional>

#include "WiFi.h"
#include "comms.pb.h"
#include "esp_now.h"
#include "roo_backport.h"
#include "roo_backport/byte.h"
#include "roo_collections.h"
#include "roo_collections/flat_small_hash_map.h"
#include "roo_collections/flat_small_hash_set.h"
#include "roo_comms.h"
#include "roo_io.h"
#include "roo_io/memory/memory_output_iterator.h"
#include "roo_io/net/mac_address.h"
#include "roo_logging.h"
#include "roo_scheduler.h"
#include "roo_threads.h"
#include "roo_threads/condition_variable.h"
#include "roo_threads/mutex.h"

/// ESP-NOW transport abstraction for easier testing and convenience helpers.

namespace roo_comms {

/// Parses a payload as a control message.
bool TryParsingAsControlMessage(const uint8_t* incoming_data, size_t len,
                                roo::comms::ControlMessage& msg);

class EspNowPeer;

class EspNowTransport {
 public:
  EspNowTransport() : channel_(0) {}

  /// Initializes ESP-NOW and optional protocol mode.
  void begin(Mode mode);
  /// Stops ESP-NOW and wakes blocked senders. Stop producing new traffic
  /// and unregister SDK callbacks before shutdown.
  void end();

  /// Returns the current Wi-Fi channel.
  uint8_t channel() const { return channel_; }

  /// Sets the Wi-Fi channel (call after Wi-Fi initialization).
  void setChannel(uint8_t channel);

  /// Registers a Wi-Fi task callback. Handlers should enqueue work and
  /// return promptly. Do not change handlers or stop the radio from one.
  void setReceiverFn(ReceiverFn receiver_fn);

  /// Sends and waits for delivery to the recipient ESP service.
  ///
  /// Usually takes a few ms. Returns true if delivery was successful; false
  /// otherwise. FIFO delivery order is guaranteed per recipient.
  bool send(const EspNowPeer& peer, const void* data, size_t len);

  /// Sends without waiting for delivery.
  ///
  /// Returns true if the message was enqueued; false otherwise.
  bool sendAsync(const EspNowPeer& peer, const void* data, size_t len);

  /// Waits for local completion on a temporary peer. The timeout covers
  /// earlier traffic to the same address and this packet's SDK callback.
  bool sendOnce(const roo_io::MacAddress& addr, const void* data, size_t len,
                uint16_t timeout_ms = 1000);

  /// Like sendAsync(), but for a raw MAC address without a configured peer.
  bool sendOnceAsync(const roo_io::MacAddress& addr, const void* data,
                     size_t len);

  /// True once all enqueued frames have received a local radio completion.
  bool idle();

  /// Number of negative asynchronous SDK completions for broadcast frames.
  uint32_t broadcastFailures();

  /// Called on the Wi-Fi task when an asynchronous send completion leaves
  /// the transport idle. Pass nullptr to disable notifications.
  void setAsyncIdleFn(std::function<void()> fn);

  /// Broadcasts a message without waiting for delivery.
  void broadcastAsync(const void* data, size_t len);

  /// Must be called by the ESP-NOW send callback to release pending sends.
  void ackSent(const roo_io::MacAddress& addr, bool success);

  /// Must be called by the ESP-NOW receive callback.
  void onDataRecv(const roo_io::MacAddress& addr, const void* data, size_t len,
                  const roo_io::MacAddress& destination = {},
                  uint8_t channel = 0);

 private:
  struct Outbox {
    enum Status {
      kDone,
      kAsyncPending,
      kSyncPending,
      kSyncSuccessful,
      kSyncFailed
    };
    Outbox() : status(kDone), count(0) {}

    Outbox(Status status) : status(status), count(1) {}

    Status status;
    // Count of pending requests.
    int count;
    // Keep auto-registered destinations alive through the last send callback.
    int auto_refs = 0;
  };

  struct AutoPeer {
    int refcount;
    esp_now_peer_info_t peer;
  };

  // Guarded by the pending_send_mutex_.
  esp_now_peer_info_t* getOrCreateAutoPeer(const roo_io::MacAddress& addr);

  // Guarded by the pending_send_mutex_.
  void releaseAutoPeer(const roo_io::MacAddress& addr);

  bool sendImpl(const roo_io::MacAddress& addr, const esp_now_peer_info_t* peer,
                const void* data, size_t len, uint16_t timeout_ms = 1000);

  bool sendAsyncImpl(const roo_io::MacAddress& addr,
                     const esp_now_peer_info_t* peer, const void* data,
                     size_t len);

  // Serialize dispatch and removal so neither callback can outlive its owner.
  // Never acquire while holding pending_send_mutex_.
  roo::mutex callback_mutex_;
  ReceiverFn receiver_fn_;
  std::function<void()> async_idle_fn_;

  friend class EspNowPeer;
  roo::mutex pending_send_mutex_;
  roo::condition_variable pending_emptied_;
  uint32_t broadcast_failures_ = 0;
  uint32_t session_ =
      0;  // A waiter must never consume a restarted radio's ACK.

  // Map of pending outboxes (unacknowledged requests).
  roo_collections::FlatSmallHashMap<roo_io::MacAddress, Outbox> pending_;

  // Map of auto-created peers, used by sendOnce/sendOnceAsync.
  roo_collections::FlatSmallHashMap<roo_io::MacAddress, AutoPeer*> auto_peers_;

  uint8_t channel_;
};

class EspNowPeer {
 public:
  EspNowPeer(EspNowTransport& transport, const roo_io::MacAddress& addr);

  ~EspNowPeer();
  /// Sends and waits for delivery to the peer ESP service.
  ///
  /// Usually takes a few ms. Returns true if delivery was successful; false
  /// otherwise. FIFO delivery order is guaranteed per peer.
  bool send(const void* data, size_t len);

  /// Sends without waiting for delivery.
  ///
  /// Returns true if the message was enqueued; false otherwise.
  bool sendAsync(const void* data, size_t len);

 private:
  friend class EspNowTransport;

  EspNowTransport& transport_;
  esp_now_peer_info_t peer_;
};

// using Magic = roo_io::byte[8];

}  // namespace roo_comms
