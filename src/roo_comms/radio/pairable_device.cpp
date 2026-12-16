#include "pairable_device.h"

#include <Arduino.h>
#include <sys/time.h>

#include <algorithm>
#include <utility>

#include "sleep.h"

namespace roo_comms {
namespace radio {
namespace {

Blobs& DefaultStorage() {
  static PreferenceBlobs primary("roo-v1-device");
  static PreferenceBlobs alternate("roo-v1-device-b");
  static PreferenceBlobs heads("roo-v1-device-h");
  static WitnessedBlobs storage(primary, alternate, heads);
  return storage;
}

uint64_t NowMs() { return roo_time::Uptime::Now().inMillis(); }

// This clock continues across deep sleep.
int64_t WallUs() {
  timeval t{};
  gettimeofday(&t, nullptr);
  return int64_t(t.tv_sec) * 1000000 + t.tv_usec;
}

}  // namespace

PairableDevice::PairableDevice(roo_scheduler::SchedulingService& scheduler,
                               int button_gpio, Memory& memory,
                               StateSignaler* signaler, Blobs* storage)
    : memory_(memory),
      signaler_(signaler),
      storage_(storage == nullptr ? DefaultStorage() : *storage),
      store_(storage_),
      link_(scheduler),
      work_(scheduler, [this] { service(); }),
      timer_(scheduler, [this] { service(); }),
      pairing_(scheduler, button_gpio, memory.pairing) {}

void PairableDevice::begin(const Descriptor& descriptor,
                           std::function<void(DeviceState)> on_state,
                           uint32_t check_interval_ms) {
  if (descriptor_ != nullptr) return;
  descriptor_ = &descriptor;
  on_state_ = std::move(on_state);
  check_interval_ms_ = check_interval_ms;
  button_wake_ = esp_reset_reason() == ESP_RST_DEEPSLEEP && !IsTimerWake();
  if (!IsTimerWake()) memory_.schedule = {};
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
    } else if (state == DeviceState::Unpaired) {
      signaler_->signalUnpaired();
    } else {
      signaler_->turnOff();
    }
  }
  if (done_ != nullptr) finish(ReportResult::Interrupted);
  if (on_state_ != nullptr) on_state_(state);
}

void PairableDevice::enrolled(const Address&) {
  if (signaler_ == nullptr) return;
  signaler_->signalPaired();
  paired_until_ = NowMs() + signaler_->pairedDuration().inMillis();
}

bool PairableDevice::startRadio() {
  if (station_ != nullptr) return true;
  if (!link_.begin()) return false;
  auto station = std::make_unique<TerminalStation>(
      store_, link_, static_cast<TerminalEvents&>(*this),
      TerminalOptions{check_interval_ms_});
  if (!station->begin()) return false;
  if (IsTimerWake()) {
    const int64_t elapsed = WallUs() - memory_.sleep_start_us;
    if (elapsed >= 0) {
      station->resumeChecks(elapsed / 1000, memory_.schedule);
    }
  }
  memory_.schedule = {};
  station_ = std::move(station);
  return true;
}

// Keep Wi-Fi off while waiting for a hold, initial pairing or a fresh sample.
void PairableDevice::serviceBeforeRadio() {
  if (pairing_.holding()) return;
  const bool request = pairing_.requested_;
  if (button_wake_) {
    button_wake_ = false;
    const int64_t remaining = memory_.due_us - WallUs();
    if (!request && remaining > 0 &&
        remaining <= memory_.due_us - memory_.sleep_start_us) {
      if (!sleepFor(roo_time::Micros(remaining))) {
        transition(DeviceState::Error);
      }
      return;
    }
  }
  if (!store_.ready() &&
      store_.load(StorageSource::CurrentInstallation) != Read::Ok) {
    transition(DeviceState::Error);
    return;
  }
  if (request) {
    if (!startRadio()) transition(DeviceState::Error);
    return;
  }
  if (state_ != DeviceState::Startup) return;
  const bool paired = store_.current() != nullptr && store_.journal().lost == 0;
  transition(paired ? DeviceState::Ready : DeviceState::Unpaired);
}

void PairableDevice::service() {
  if (state_ == DeviceState::Error) return;
  pairing_.sample(station_.get());
  if (station_ == nullptr) serviceBeforeRadio();
  if (station_ != nullptr) {
    if (pairing_.requested_) pairing_.open(*station_, *descriptor_);
    const bool holding = pairing_.holding();
    const Endpoint* endpoint = station_->endpoint();
    const uint64_t now = NowMs();
    if (!store_.ready()) {
      transition(DeviceState::Error);
    } else if (station_->pairing()) {
      paired_until_ = 0;
      transition(DeviceState::Pairing);
    } else if (endpoint == nullptr ||
               endpoint->status() == Status::PairingLost) {
      paired_until_ = 0;
      transition(DeviceState::Unpaired);
    } else if (now >= paired_until_) {
      paired_until_ = 0;
      if (!holding) transition(DeviceState::Ready);
      if (done_ != nullptr) serviceReport(NowMs(), holding);
    }
  }
  armTimer();
}

void PairableDevice::armTimer() {
  uint64_t due = paired_until_ != 0 ? paired_until_ : UINT64_MAX;
  if (!pairing_.holding()) {
    due = std::min({due, report_deadline_, feedback_until_});
  }
  if (due == UINT64_MAX || state_ == DeviceState::Error) {
    timer_.cancel();
  } else {
    timer_.scheduleOn(roo_time::Uptime::Start() + roo_time::Millis(due));
  }
}

bool PairableDevice::publishState(const State& reading,
                                  std::function<void(ReportResult)> done,
                                  Check check, uint16_t budget_ms) {
  if (state_ != DeviceState::Ready || done_ != nullptr || done == nullptr) {
    return false;
  }
  if (!startRadio()) {
    transition(DeviceState::Error);
    return false;
  }
  drained_ = false;
  flashed_ = false;
  done_ = std::move(done);
  const uint64_t now = NowMs();
  const bool pending = station_->endpoint()->status() == Status::Pending;
  queued_ = station_->publishState(reading, check, budget_ms);
  checked_ = !pending && station_->endpoint()->status() == Status::Pending;
  report_deadline_ = now + budget_ms + 100;
  wake();
  return true;
}

void PairableDevice::serviceReport(uint64_t now, bool holding) {
  if (holding) {
    if (feedback_until_ != UINT64_MAX && signaler_ != nullptr) {
      signaler_->turnOff();
    }
    return;
  }
  if (feedback_until_ <= now) {
    if (signaler_ != nullptr) signaler_->turnOff();
    feedback_until_ = UINT64_MAX;
  }
  if (report_deadline_ != UINT64_MAX) {
    const Status status = station_->endpoint()->status();
    const bool waiting = checked_ && status == Status::Pending;
    const bool idle = link_.idle();
    if (queued_ && (waiting || !idle) && now < report_deadline_) {
      // Flash once for each completed attempt, with no extra radio traffic
      // or animation timer between retries.
      if (drained_ && idle && signaler_ != nullptr) {
        drained_ = false;
        flashed_ = true;
        feedback_until_ = now + signaler_->signalReport(true).inMillis();
      }
      return;
    }
    report_deadline_ = UINT64_MAX;
    if (!queued_ || !idle || waiting ||
        (checked_ && status == Status::LocalError)) {
      result_ = ReportResult::Failed;
    } else if (checked_ && status == Status::Unconfirmed) {
      result_ = ReportResult::Unconfirmed;
    } else {
      result_ = checked_ && status == Status::Recognized
                    ? ReportResult::Confirmed
                    : ReportResult::Sent;
    }
    const bool ok =
        result_ == ReportResult::Sent || result_ == ReportResult::Confirmed;
    if (signaler_ != nullptr && (!ok || !flashed_)) {
      feedback_until_ = now + signaler_->signalReport(ok).inMillis();
    }
  }
  if (feedback_until_ != UINT64_MAX) {
    if (now < feedback_until_) return;
    if (signaler_ != nullptr) signaler_->turnOff();
  }
  finish(result_);
}

void PairableDevice::finish(ReportResult result) {
  report_deadline_ = UINT64_MAX;
  feedback_until_ = UINT64_MAX;
  auto done = std::move(done_);
  done_ = {};
  done(result);
}

bool PairableDevice::sleepFor(roo_time::Duration duration) {
  if (duration.inMicros() <= 0 || done_ != nullptr ||
      state_ == DeviceState::Pairing ||
      (state_ != DeviceState::Error && pairing_.holding()) ||
      !pairing_.armWake() ||
      esp_sleep_enable_timer_wakeup(duration.inMicros()) != ESP_OK) {
    return false;
  }
  if (signaler_ != nullptr) signaler_->turnOff();
  memory_.schedule = {};
  if (state_ == DeviceState::Ready && station_ != nullptr &&
      station_->endpoint() != nullptr) {
    memory_.schedule = station_->endpoint()->sleepSchedule(NowMs());
  }
  memory_.sleep_start_us = WallUs();
  memory_.due_us = memory_.sleep_start_us + duration.inMicros();
  esp_deep_sleep_start();
  return true;
}

}  // namespace radio
}  // namespace roo_comms
