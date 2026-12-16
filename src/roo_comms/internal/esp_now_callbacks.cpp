#include "roo_comms/internal/esp_now_transport.h"

namespace roo_comms {
namespace radio {

EspNowTransport& Transport() {
  static EspNowTransport transport;
  return transport;
}

namespace {

#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 5, 0)

void OnDataSent(const wifi_tx_info_t* tx_info, esp_now_send_status_t status) {
  Transport().ackSent(roo_io::MacAddress(tx_info->des_addr),
                      status == ESP_NOW_SEND_SUCCESS);
}

#else

// Legacy API.

void OnDataSent(const uint8_t* mac_addr, esp_now_send_status_t status) {
  Transport().ackSent(roo_io::MacAddress(mac_addr),
                      status == ESP_NOW_SEND_SUCCESS);
}

#endif
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
void OnDataRecv(const esp_now_recv_info* info, const uint8_t* data, int len) {
  Transport().onDataRecv(roo_io::MacAddress(info->src_addr), data, len,
                         roo_io::MacAddress(info->des_addr),
                         info->rx_ctrl == nullptr ? 0 : info->rx_ctrl->channel);
}
#else
void OnDataRecv(const uint8_t* mac_addr, const uint8_t* data, int len) {
  Transport().onDataRecv(roo_io::MacAddress(mac_addr), data, len);
}

#endif

}  // namespace

void Begin(Mode mode) {
  Transport().begin(mode);
  esp_now_register_send_cb(OnDataSent);
  esp_now_register_recv_cb(OnDataRecv);
}

void End() {
  esp_now_unregister_send_cb();
  esp_now_unregister_recv_cb();
  Transport().end();
}

}  // namespace radio
}  // namespace roo_comms
