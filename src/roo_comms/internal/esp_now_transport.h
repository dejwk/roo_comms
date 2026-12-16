#pragma once

#include <functional>

#include "esp_now.h"
#include "roo_collections/flat_small_hash_map.h"
#include "roo_comms/mode.h"
#include "roo_io/net/mac_address.h"
#include "roo_threads/condition_variable.h"
#include "roo_threads/mutex.h"
#include "roo_time.h"

namespace roo_comms {
namespace radio {

/// Packet source information.
struct Source {
  roo_io::MacAddress addr;
  roo_io::MacAddress destination{};
  uint8_t channel = 0;
};

/// Callback type for received payloads.
using ReceiverFn =
    std::function<void(const Source&, const void* data, size_t len)>;

/// Serializes ESP-NOW completions by destination.
class EspNowTransport {
 public:
  /// Initializes ESP-NOW and optional protocol mode.
  void begin(Mode mode);

  /// Releases SDK callbacks and wakes blocked senders.
  void end();

  /// Sets the Wi-Fi channel (call after Wi-Fi initialization).
  void setChannel(uint8_t channel);

  /// Registers a Wi-Fi task callback. Handlers should enqueue work and
  /// return promptly. Do not change handlers or stop the radio from one.
  void setReceiverFn(ReceiverFn receiver_fn);

  /// Waits for local completion on a temporary peer. The timeout covers
  /// earlier traffic to the same address and this packet's SDK callback.
  bool sendOnce(const roo_io::MacAddress& addr, const void* data, size_t len,
                roo_time::Duration timeout = roo_time::Seconds(1));

  /// Enqueues a frame and holds the destination until its last completion.
  bool sendOnceAsync(const roo_io::MacAddress& addr, const void* data,
                     size_t len);

  /// True once all enqueued frames have received a local radio completion.
  bool idle();

  /// Number of negative asynchronous SDK completions for broadcast frames.
  uint32_t broadcastFailures();

  /// Called on the Wi-Fi task when an asynchronous send completion leaves
  /// the transport idle. Pass nullptr to disable notifications.
  void setAsyncIdleFn(std::function<void()> fn);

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

    explicit Outbox(Status status) : status(status), count(1) {}

    Status status;
    // Count of pending requests.
    int count;
  };

  // Serialize dispatch and removal so neither callback can outlive its owner.
  // Never acquire while holding pending_send_mutex_.
  roo::mutex callback_mutex_;
  ReceiverFn receiver_fn_;
  std::function<void()> async_idle_fn_;

  roo::mutex pending_send_mutex_;
  roo::condition_variable pending_emptied_;
  uint32_t broadcast_failures_ = 0;
  uint32_t session_ =
      0;  // A waiter must never consume a restarted radio's ACK.

  // Map of pending outboxes (unacknowledged requests).
  roo_collections::FlatSmallHashMap<roo_io::MacAddress, Outbox> pending_;
};

/// Returns the single transport used by the SDK callbacks.
EspNowTransport& Transport();

/// Starts the global transport and registers the SDK callbacks.
void Begin(Mode mode);

/// Detaches the SDK callbacks before stopping the global transport.
void End();

}  // namespace radio
}  // namespace roo_comms
