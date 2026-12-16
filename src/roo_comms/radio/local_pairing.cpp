#include "local_pairing.h"

#include <Arduino.h>
#include <esp_timer.h>
#ifndef ROO_TESTING
#include <bootloader_random.h>
#include <esp_mac.h>
#endif

#include "roo_comms/radio/sleep.h"

namespace roo_comms {
namespace radio {
namespace {
uint64_t Now() { return esp_timer_get_time() / 1000; }
}  // namespace

bool LocalPairing::down() const { return digitalRead(gpio_) == LOW; }

void LocalPairing::show(const Address& mac) {
  if (pin_.length == 0) return;
  Serial.printf("%02X:%02X:%02X:%02X:%02X:%02X  %u digits  %.*s\n", mac[0],
                mac[1], mac[2], mac[3], mac[4], mac[5], unsigned(pin_.length),
                int(pin_.length),
                reinterpret_cast<const char*>(pin_.digits.data()));
  Serial.flush();
}

void LocalPairing::begin(Blobs& storage) {
  pinMode(gpio_, INPUT_PULLUP);
  bool pressed = down();
  bool power = esp_reset_reason() == ESP_RST_POWERON;
  bool wake = esp_reset_reason() == ESP_RST_DEEPSLEEP;
  if (!wake) memory_ = {};
  if (memory_.consumed || (power && pressed)) button_.consume();
  Address& mac = mac_;
#ifndef ROO_TESTING
  if (esp_read_mac(mac.data(), ESP_MAC_WIFI_STA) != ESP_OK) return;
#endif
  if (IsTimerWake()) {
    // A routine report never needs a PIN, even after damage to its cache.
    deferred_ = &storage;
    return;
  }
#ifndef ROO_TESTING
  // Use hardware entropy while the radio is off. Release the ADC before
  // starting sensors or Wi-Fi.
  bootloader_random_enable();
#endif
  bool ready = LoadPin(storage, mac, memory_.key, pin_);
#ifndef ROO_TESTING
  bootloader_random_disable();
#endif
  if (!ready) {
    Serial.println("Pairing key unavailable.");
    return;
  }
  if (!power) return;
#if defined(CONFIG_IDF_TARGET_ESP32)
  if (gpio_ == 0) {
    Serial.println("Tap BOOT within two seconds for local key recovery.");
    uint64_t start = Now();
    while (!down() && Now() - start < 2000) delay(5);
    if (!down()) return;
    button_.consume();
    start = Now();
    while (down() && Now() - start < 2000) delay(5);
    if (Now() - start >= 2000) {
      requested_ = true;
    } else {
      show(mac);
    }
    return;
  }
#endif
  if (!pressed) return;
  while (Now() < 15000) {
#if defined(ARDUINO_USB_CDC_ON_BOOT) && ARDUINO_USB_CDC_ON_BOOT
    if (Serial) {
      show(mac);
      return;
    }
#else
    if (Serial.available() > 0) {
      int c = Serial.read();
      if (c == '\r' || c == '\n') {
        show(mac);
        return;
      }
    }
#endif
    delay(5);
  }
}

bool LocalPairing::pollPress(uint64_t now) {
  if (button_.update(now, down(), false) == Press::Pair) requested_ = true;
  return requested_;
}

bool LocalPairing::awaitPress() {
  while (!pollPress(Now()) && button_.holding()) delay(5);
  return requested_;
}

bool LocalPairing::poll(uint64_t now, TerminalStation& station,
                        const Descriptor& descriptor, uint8_t flags) {
  Press action = button_.update(now, down(), station.pairing());
  if (action == Press::Cancel) {
    station.cancel();
  } else if (requested_ || action == Press::Pair) {
    requested_ = false;
    if (deferred_ != nullptr) {
      LoadPin(*deferred_, mac_, memory_.key, pin_, true);
      deferred_ = nullptr;
    }
    bool opened =
        pin_.length != 0 &&
        station.openDevice(now, descriptor,
                           reinterpret_cast<const char*>(pin_.digits.data()),
                           pin_.length, flags);
    Serial.println(opened ? "Searching for ready hub."
                          : "Cannot start pairing.");
  }
  return button_.holding();
}

bool LocalPairing::armWake() {
  memory_.consumed = button_.consumed();
#if defined(ROO_TESTING)
  return true;
#elif defined(CONFIG_IDF_TARGET_ESP32C3)
  const uint64_t mask = uint64_t{1} << gpio_;
  const auto level =
      memory_.consumed ? ESP_GPIO_WAKEUP_GPIO_HIGH : ESP_GPIO_WAKEUP_GPIO_LOW;
#if ESP_IDF_VERSION_MAJOR >= 6
  return esp_sleep_enable_gpio_wakeup_on_hp_periph_powerdown(mask, level) ==
         ESP_OK;
#else
  return esp_deep_sleep_enable_gpio_wakeup(mask, level) == ESP_OK;
#endif
#elif SOC_PM_SUPPORT_EXT0_WAKEUP
  return esp_sleep_enable_ext0_wakeup(static_cast<gpio_num_t>(gpio_),
                                      memory_.consumed ? 1 : 0) == ESP_OK;
#else
  return false;
#endif
}
}  // namespace radio
}  // namespace roo_comms
