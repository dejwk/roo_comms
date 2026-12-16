#pragma once

#include <esp_idf_version.h>
#include <esp_sleep.h>
#include <esp_system.h>

namespace roo_comms {
namespace radio {

namespace detail {

// A simultaneous button wake must discard the retained sender checkpoint.
constexpr bool TimerOnly(uint32_t causes) {
  return causes == (uint32_t{1} << ESP_SLEEP_WAKEUP_TIMER);
}

}  // namespace detail

/// Checks whether a scheduled deep sleep ended solely on the report timer.
inline bool IsTimerWake() {
  if (esp_reset_reason() != ESP_RST_DEEPSLEEP) return false;
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 5, 2) && !defined(ROO_TESTING)
  return detail::TimerOnly(esp_sleep_get_wakeup_causes());
#else
  // Early IDF 5.5 releases and the host shim expose only the single cause.
  return esp_sleep_get_wakeup_cause() == ESP_SLEEP_WAKEUP_TIMER;
#endif
}

}  // namespace radio
}  // namespace roo_comms
