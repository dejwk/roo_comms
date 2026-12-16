#include "roo_comms/device/pairable_device.h"

#include <Arduino.h>

#include <algorithm>
#include <utility>

#include "roo_comms/internal/protocol_time.h"
#include "roo_comms/radio/sleep.h"

namespace roo_comms {

PairableDevice::PairableDevice(roo_scheduler::SchedulingService& scheduler,
                               int button_gpio, Memory& memory,
                               StateSignaler* signaler, radio::Blobs* storage)
    : memory_(memory),
      signaler_(signaler),
      storage_(storage == nullptr ? radio::DefaultDeviceStorage() : *storage),
      store_(storage_),
      link_(scheduler),
      work_(scheduler, [this] { service(); }),
      timer_(scheduler, [this] { service(); }),
      pairing_(scheduler, button_gpio, memory.pairing) {}

void PairableDevice::begin(const Descriptor& descriptor,
                           std::function<void(DeviceState)> on_state,
                           Options options) {
  if (descriptor_ != nullptr) return;
  descriptor_ = &descriptor;
  on_state_ = std::move(on_state);
  options_ = options;
  flags_ = options.reports_power ? kPower : 0;
  if (OutputCount(descriptor) != 0) {
    flags_ |= kActuator;
    options_.always_on = true;
  }
  button_wake_ =
      esp_reset_reason() == ESP_RST_DEEPSLEEP && !radio::IsTimerWake();
  if (!radio::IsTimerWake()) memory_.schedule = {};
  pairing_.begin(storage_);
  pairing_.watch([this] { service(); });
}

void PairableDevice::wake() {
  // A deadline update must never replace a concurrent ESP-NOW notification.
  if (!work_.is_scheduled()) work_.scheduleNow();
}

void PairableDevice::transition(DeviceState state) {
  if (state_ == state) return;
  state_ = state;
  if (signaler_ != nullptr) {
    if (state == DeviceState::Pairing) {
      signaler_->signalPairing();
    } else if (state == DeviceState::Unpaired ||
               state == DeviceState::Incompatible) {
      signaler_->signalUnpaired();
    } else if (state == DeviceState::Ready) {
      signaler_->signalReady();
    } else {
      signaler_->turnOff();
    }
  }
  if (done_ != nullptr) finish(ReportResult::Interrupted);
  if (on_state_ != nullptr) on_state_(state);
}

bool PairableDevice::forget() {
  if (!store_.ready()) return false;
  const bool paired = store_.current() != nullptr;
  const bool ok = station_ == nullptr ? store_.forget() : station_->forget();
  if (ok && paired && station_ == nullptr) unpaired();
  if (!ok) {
    transition(DeviceState::Error);
  } else {
    transition(DeviceState::Unpaired);
  }
  armTimer();
  return ok;
}

bool PairableDevice::setLocalOutputs(uint32_t outputs, Check check) {
  return state_ == DeviceState::Ready && (flags_ & kActuator) != 0 &&
         station_ != nullptr && station_->setLocalOutputs(outputs, check);
}

PowerState PairableDevice::powerState() {
  return options_.events == nullptr ? PowerState{}
                                    : options_.events->powerState();
}

void PairableDevice::plugMeasurements(roo::comms::SmartPlugState& sample) {
  if (options_.events != nullptr) options_.events->plugMeasurements(sample);
}

void PairableDevice::customMeasurements(roo::comms::CustomState& sample) {
  if (options_.events != nullptr) options_.events->customMeasurements(sample);
}

void PairableDevice::hubTime(roo_time::WallTime utc, roo_time::Uptime now,
                             roo_time::Duration elapsed) {
  if (options_.events != nullptr) options_.events->hubTime(utc, now, elapsed);
}

bool PairableDevice::apply(uint32_t outputs) {
  return options_.events != nullptr && options_.events->apply(outputs);
}

void PairableDevice::statusChanged(RadioStatus status) {
  // A rotation receipt can immediately trigger a separate probe. Preserve
  // the result of the report before the probe changes the endpoint status.
  if (awaiting_receipt_ && status != RadioStatus::Pending) {
    awaiting_receipt_ = false;
    if (status == RadioStatus::Recognized) {
      result_ = ReportResult::Confirmed;
    } else if (status == RadioStatus::Unconfirmed) {
      result_ = ReportResult::Unconfirmed;
    } else {
      result_ = ReportResult::Failed;
    }
  }
  if (options_.events != nullptr) options_.events->statusChanged(status);
  wake();
}

void PairableDevice::pairingChanged(bool active) {
  if (options_.events != nullptr) options_.events->pairingChanged(active);
  wake();
}

void PairableDevice::transmitDrained() {
  if (options_.events != nullptr) options_.events->transmitDrained();
  if (done_ != nullptr) {
    drained_ = true;
    wake();
  }
}

void PairableDevice::unpaired() {
  memory_.schedule = {};
  paired_until_ = roo_time::Uptime::Max();
  if (options_.events != nullptr) options_.events->unpaired();
  wake();
}

void PairableDevice::enrolled(const Address& device) {
  if (options_.events != nullptr) options_.events->enrolled(device);
  if (signaler_ == nullptr) return;
  signaler_->signalPaired();
  paired_until_ = radio::detail::Deadline(roo_time::Uptime::Now(),
                                          signaler_->pairedDuration());
}

bool PairableDevice::startRadio() {
  if (station_ != nullptr) return true;
  if (!link_.begin(options_.mode)) return false;
  auto station = std::make_unique<radio::TerminalStation>(
      store_, link_, static_cast<DeviceEvents&>(*this),
      radio::TerminalOptions{options_.check_interval, options_.always_on});
  if (!station->begin(*descriptor_, flags_)) return false;
  if (radio::IsTimerWake() && memory_.sleep_start_us >= 0) {
    // Only the system clock spans deep sleep. It need not be synchronized.
    const auto now = roo_time::SystemClock().now();
    const auto start = roo_time::WallTime::SinceEpoch(
        roo_time::Micros(memory_.sleep_start_us));
    if (now.isSet() && now >= start) {
      station->resumeChecks(now - start, memory_.schedule);
    }
  }
  memory_.schedule = {};
  station_ = std::move(station);
  return true;
}

// Keep Wi-Fi off while waiting for a hold, initial pairing or a fresh sample.
void PairableDevice::serviceBeforeRadio() {
  if (!radio::detail::ValidCheckInterval(options_.check_interval) ||
      ((flags_ & kActuator) != 0 && options_.events == nullptr)) {
    transition(DeviceState::Error);
    return;
  }
  if (pairing_.holding()) return;
  const bool request = pairing_.requested_;
  if (button_wake_) {
    button_wake_ = false;
    const auto now = roo_time::SystemClock().now();
    const auto due =
        roo_time::WallTime::SinceEpoch(roo_time::Micros(memory_.due_us));
    if (!request && memory_.sleep_start_us >= 0 && now.isSet() && due.isSet() &&
        now.sinceEpoch() >= roo_time::Micros(memory_.sleep_start_us) &&
        now < due) {
      if (!sleepFor(due - now)) {
        transition(DeviceState::Error);
      }
      return;
    }
  }
  if (!store_.ready() &&
      store_.load(radio::StorageSource::CurrentInstallation) !=
          radio::Read::Ok) {
    transition(DeviceState::Error);
    return;
  }
  if (request || options_.always_on) {
    if (!startRadio()) transition(DeviceState::Error);
    return;
  }
  if (state_ != DeviceState::Startup) return;
  const radio::Pairing* stored = store_.current();
  if (stored == nullptr || store_.journal().lost != 0) {
    transition(DeviceState::Unpaired);
  } else {
    transition(stored->matches(*descriptor_, flags_)
                   ? DeviceState::Ready
                   : DeviceState::Incompatible);
  }
}

void PairableDevice::service() {
  if (state_ == DeviceState::Error) return;
  pairing_.sample(station_.get());
  if (station_ == nullptr) serviceBeforeRadio();
  if (station_ != nullptr) {
    if (pairing_.requested_) pairing_.open(*station_, *descriptor_, flags_);
    const bool holding = pairing_.holding();
    const radio::Endpoint* endpoint = station_->endpoint();
    const roo_time::Uptime now = roo_time::Uptime::Now();
    if (!store_.ready()) {
      transition(DeviceState::Error);
    } else if (station_->pairing()) {
      paired_until_ = roo_time::Uptime::Max();
      transition(DeviceState::Pairing);
    } else if (endpoint == nullptr && station_->hasPairing() &&
               store_.journal().lost == 0) {
      transition(DeviceState::Incompatible);
    } else if (endpoint == nullptr ||
               endpoint->status() == RadioStatus::PairingLost) {
      paired_until_ = roo_time::Uptime::Max();
      transition(DeviceState::Unpaired);
    } else if (paired_until_ == roo_time::Uptime::Max() ||
               now >= paired_until_) {
      paired_until_ = roo_time::Uptime::Max();
      if (!holding) transition(DeviceState::Ready);
      if (done_ != nullptr) serviceReport(roo_time::Uptime::Now(), holding);
    }
  }
  armTimer();
}

void PairableDevice::armTimer() {
  roo_time::Uptime due = paired_until_;
  if (!pairing_.holding()) {
    due = std::min({due, report_deadline_, feedback_until_});
  }
  if (due == roo_time::Uptime::Max() || state_ == DeviceState::Error) {
    timer_.cancel();
  } else {
    timer_.scheduleOn(due);
  }
}

bool PairableDevice::publishState(const State& reading,
                                  std::function<void(ReportResult)> done,
                                  Check check, roo_time::Duration budget) {
  constexpr auto kDrainTime = roo_time::Millis(100);
  if (state_ != DeviceState::Ready || done_ != nullptr || done == nullptr ||
      budget <= roo_time::Duration()) {
    return false;
  }
  if (!startRadio()) {
    transition(DeviceState::Error);
    return false;
  }
  const auto now = roo_time::Uptime::Now();
  const auto deadline = radio::detail::Deadline(now + kDrainTime, budget);
  if (deadline == roo_time::Uptime::Max()) return false;
  drained_ = false;
  flashed_ = false;
  done_ = std::move(done);
  const bool pending = station_->endpoint()->status() == RadioStatus::Pending;
  failures_before_ = link_.broadcastFailures();
  const bool queued = station_->publishState(reading, check, budget);
  result_ = queued ? ReportResult::Sent : ReportResult::Failed;
  awaiting_receipt_ = queued && !pending &&
                      station_->endpoint()->status() == RadioStatus::Pending;
  report_deadline_ = deadline;
  wake();
  return true;
}

bool PairableDevice::reportReady(roo_time::Uptime now) {
  const bool idle = link_.idle();
  const bool failed = link_.broadcastFailures() != failures_before_;
  const bool probing =
      !options_.always_on && station_->endpoint()->probePending(now);
  if (now < report_deadline_ && (!idle || awaiting_receipt_ || probing)) {
    if (drained_ && idle && !failed && signaler_ != nullptr) {
      drained_ = false;
      flashed_ = true;
      feedback_until_ =
          radio::detail::Deadline(now, signaler_->signalReport(true));
    }
    return false;
  }
  if (result_ != ReportResult::Confirmed &&
      (!idle || failed || awaiting_receipt_)) {
    result_ = ReportResult::Failed;
  }
  return true;
}

void PairableDevice::serviceReport(roo_time::Uptime now, bool holding) {
  if (holding) {
    if (feedback_until_ != roo_time::Uptime::Max() && signaler_ != nullptr) {
      signaler_->signalReady();
    }
    return;
  }
  if (feedback_until_ <= now) {
    if (signaler_ != nullptr) signaler_->signalReady();
    feedback_until_ = roo_time::Uptime::Max();
  }
  if (report_deadline_ != roo_time::Uptime::Max()) {
    if (!reportReady(now)) return;
    report_deadline_ = roo_time::Uptime::Max();
    const bool ok =
        result_ == ReportResult::Sent || result_ == ReportResult::Confirmed;
    if (signaler_ != nullptr && (!ok || !flashed_)) {
      feedback_until_ =
          radio::detail::Deadline(now, signaler_->signalReport(ok));
    }
  }
  if (feedback_until_ != roo_time::Uptime::Max()) {
    if (now < feedback_until_) return;
    if (signaler_ != nullptr) signaler_->signalReady();
  }
  finish(result_);
}

void PairableDevice::finish(ReportResult result) {
  report_deadline_ = roo_time::Uptime::Max();
  feedback_until_ = roo_time::Uptime::Max();
  awaiting_receipt_ = false;
  auto done = std::move(done_);
  done_ = {};
  done(result);
}

bool PairableDevice::sleepFor(roo_time::Duration duration) {
  if (options_.always_on || duration <= roo_time::Duration() ||
      done_ != nullptr || state_ == DeviceState::Pairing ||
      (state_ != DeviceState::Error && pairing_.holding()) ||
      !pairing_.armWake() ||
      esp_sleep_enable_timer_wakeup(duration.inMicros()) != ESP_OK) {
    return false;
  }
  if (signaler_ != nullptr) signaler_->turnOff();
  memory_.schedule = {};
  if (state_ == DeviceState::Ready && station_ != nullptr &&
      station_->endpoint() != nullptr) {
    memory_.schedule =
        station_->endpoint()->sleepSchedule(roo_time::Uptime::Now());
  }
  // If the sleep clock is unavailable, the hardware timer still works.
  // Discard the checkpoint and start a fresh check on wake.
  const auto start = roo_time::SystemClock().now();
  if (start.isSet() && start >= roo_time::WallTime::Epoch() &&
      duration <= roo_time::Duration::Max() - start.sinceEpoch()) {
    memory_.sleep_start_us = start.sinceEpoch().inMicros();
    memory_.due_us = (start + duration).sinceEpoch().inMicros();
  } else {
    memory_.schedule = {};
    memory_.sleep_start_us = -1;
    memory_.due_us = 0;
  }
  esp_deep_sleep_start();
  return true;
}

}  // namespace roo_comms
