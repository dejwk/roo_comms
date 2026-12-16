#include "local_pairing.h"

#include <Arduino.h>

#include <utility>
#ifndef ROO_TESTING
#include <bootloader_random.h>
#include <esp_mac.h>
#endif

#include "roo_comms/radio/sleep.h"

namespace roo_comms {
namespace radio {

LocalPairing::LocalPairing(roo_scheduler::SchedulingService& scheduler,
                           int gpio, PairingMemory& memory)
    : scheduler_(scheduler),
      edge_([this] { changed_(); }),
      timer_(scheduler, [this] { changed_(); }),
      gpio_(gpio),
      memory_(memory) {}

LocalPairing::~LocalPairing() {
  if (changed_ == nullptr) return;
  detachInterrupt(digitalPinToInterrupt(gpio_));
  scheduler_.cancelAndWait(edge_);
}

void ARDUINO_ISR_ATTR LocalPairing::ButtonChanged(void* context) {
  auto* pairing = static_cast<LocalPairing*>(context);
#if ROO_THREADS_HAS_ISR_SUPPORT
  pairing->scheduler_.tryScheduleNowFromIsr(pairing->edge_);
#elif defined(ROO_TESTING)
  pairing->scheduler_.scheduleNow(pairing->edge_);
#else
#error "LocalPairing requires ISR support from roo_threads"
#endif
}

void LocalPairing::watch(std::function<void()> changed) {
  if (changed_ != nullptr) return;
  changed_ = std::move(changed);
  attachInterruptArg(digitalPinToInterrupt(gpio_), ButtonChanged, this, CHANGE);
  timer_.scheduleNow();
}

void LocalPairing::listen(TerminalStation& station,
                          const Descriptor& descriptor, uint8_t flags) {
  watch([this, &station, &descriptor, flags] {
    sample(&station);
    if (requested_) open(station, descriptor, flags);
  });
}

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
  if (power) recoverKey(pressed);
}

// Keep the power-on recovery gesture distinct from ordinary pairing.
void LocalPairing::recoverKey(bool pressed) {
#if defined(CONFIG_IDF_TARGET_ESP32)
  if (gpio_ == 0) {
    Serial.println("Tap BOOT within two seconds for local key recovery.");
    const roo_time::Uptime until =
        roo_time::Uptime::Now() + roo_time::Seconds(2);
    while (roo_time::Uptime::Now() < until || button_.holding()) {
      const Press action =
          button_.update(roo_time::Uptime::Now(), down(), false);
      if (action == Press::Pair) {
        requested_ = true;
        break;
      }
      if (action == Press::Tap) {
        show(mac_);
        break;
      }
      delay(5);
    }
    return;
  }
#endif
  if (!pressed) return;
  while (roo_time::Uptime::Now() <
         roo_time::Uptime::Start() + roo_time::Seconds(15)) {
#if defined(ARDUINO_USB_CDC_ON_BOOT) && ARDUINO_USB_CDC_ON_BOOT
    if (Serial) {
      show(mac_);
      return;
    }
#else
    if (Serial.available() > 0) {
      int c = Serial.read();
      if (c == '\r' || c == '\n') {
        show(mac_);
        return;
      }
    }
#endif
    delay(5);
  }
}

void LocalPairing::sample(TerminalStation* station) {
  const Press action = button_.update(
      roo_time::Uptime::Now(), down(), station != nullptr && station->pairing(),
      station != nullptr && station->hasPairing());
  if (action == Press::Cancel) {
    station->cancel();
  } else if (action == Press::Forget) {
    station->forget();
  } else if (action == Press::Pair) {
    requested_ = true;
  }
  if (button_.holding()) {
    timer_.scheduleOn(button_.deadline());
  } else {
    timer_.cancel();
  }
}

void LocalPairing::open(TerminalStation& station, const Descriptor& descriptor,
                        uint8_t flags) {
  requested_ = false;
  if (deferred_ != nullptr) {
    LoadPin(*deferred_, mac_, memory_.key, pin_, true);
    deferred_ = nullptr;
  }
  bool opened =
      pin_.length != 0 &&
      station.openPairing(descriptor,
                          reinterpret_cast<const char*>(pin_.digits.data()),
                          pin_.length, flags);
  Serial.println(opened ? "Searching for ready hub." : "Cannot start pairing.");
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
