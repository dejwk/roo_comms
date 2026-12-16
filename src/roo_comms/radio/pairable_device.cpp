#include "pairable_device.h"

#include <Arduino.h>
#include <sys/time.h>

#include <algorithm>
#include <utility>

#include "roo_comms.h"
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

PairableDevice::PairableDevice(roo_scheduler::Scheduler& scheduler,
                               int button_gpio, Memory& memory,
                               StateSignaler* signaler, Blobs* storage)
    : scheduler_(scheduler),
      button_gpio_(button_gpio),
      memory_(memory),
      signaler_(signaler),
      storage_(storage == nullptr ? DefaultStorage() : *storage),
      registry_(storage_),
      pairing_(button_gpio, memory.pairing),
      link_(scheduler),
      work_(scheduler, [this] { service(); }),
      timer_(scheduler, [this] { service(); }) {}

PairableDevice::~PairableDevice() {
  if (descriptor_ != nullptr) {
    detachInterrupt(digitalPinToInterrupt(button_gpio_));
  }
  if (radio_started_) {
    End();
    SetReceiverFn({});
  }
}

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
  attachInterruptArg(digitalPinToInterrupt(button_gpio_), ButtonChanged, this,
                     CHANGE);
  wake();
}

void ARDUINO_ISR_ATTR PairableDevice::ButtonChanged(void* context) {
  auto* device = static_cast<PairableDevice*>(context);
#if ROO_THREADS_HAS_ISR_SUPPORT
  // A full queue already contains earlier edges that resample this pin.
  device->scheduler_.tryScheduleNowFromIsr(*device);
#elif defined(ROO_TESTING)
  // The host GPIO shim invokes callbacks in ordinary thread context.
  device->wake();
#else
#error "PairableDevice requires ISR support from roo_threads"
#endif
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
  if (radio_started_ || !link_.begin()) return false;
  radio_started_ = true;
  auto station = std::make_unique<TerminalStation>(
      registry_, link_, static_cast<TerminalEvents&>(*this), link_.first(),
      link_.count(), check_interval_ms_);
  if (!station->begin()) return false;
  if (IsTimerWake()) {
    const int64_t elapsed = WallUs() - memory_.sleep_start_us;
    if (elapsed >= 0) {
      station->resumeChecks(NowMs(), elapsed / 1000, memory_.schedule);
    }
  }
  memory_.schedule = {};
  station_ = std::move(station);
  return true;
}

// Keep Wi-Fi off while waiting for a hold, initial pairing or a fresh sample.
void PairableDevice::serviceBeforeRadio(uint64_t now) {
  const bool request = pairing_.pollPress(now);
  if (pairing_.nextPoll() != UINT64_MAX) return;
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
  if (!registry_.ready() &&
      registry_.load(false, Registry::Source::CurrentInstallation) !=
          Read::Ok) {
    transition(DeviceState::Error);
    return;
  }
  if (request) {
    if (!startRadio()) transition(DeviceState::Error);
    return;
  }
  if (state_ != DeviceState::Startup) return;
  if (registry_.entries().empty()) {
    transition(DeviceState::Unpaired);
    return;
  }
  Journal journal;
  if (!registry_.restore(registry_.entries().front().credentials.member.id,
                         journal)) {
    transition(DeviceState::Error);
    return;
  }
  transition(journal.lost == 0 ? DeviceState::Ready : DeviceState::Unpaired);
}

void PairableDevice::service() {
  if (state_ == DeviceState::Error) return;
  if (station_ == nullptr) serviceBeforeRadio(NowMs());
  if (station_ != nullptr) {
    const bool holding = pairing_.poll(NowMs(), *station_, *descriptor_);
    const Endpoint* endpoint = station_->endpoint();
    const uint64_t now = NowMs();
    if (!registry_.ready()) {
      transition(DeviceState::Error);
    } else if (station_->pairing()) {
      transition(DeviceState::Pairing);
    } else if (endpoint == nullptr ||
               endpoint->status() == Status::PairingLost) {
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
  uint64_t due = pairing_.nextPoll();
  if (paired_until_ != 0) due = std::min(due, paired_until_);
  if (pairing_.nextPoll() == UINT64_MAX) {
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
  done_ = std::move(done);
  const uint64_t now = NowMs();
  const bool pending = station_->endpoint()->status() == Status::Pending;
  queued_ = station_->publishState(now, reading, check, budget_ms);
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
  if (feedback_until_ == UINT64_MAX) {
    const Status status = station_->endpoint()->status();
    const bool drained = status != Status::Pending && link_.idle();
    if (!drained && now < report_deadline_) return;
    report_deadline_ = UINT64_MAX;
    if (!queued_ || !drained || (checked_ && status == Status::LocalError)) {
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
    feedback_until_ = now;
    if (signaler_ != nullptr) {
      feedback_until_ += signaler_->signalReport(ok).inMillis();
    }
  }
  if (now < feedback_until_) return;
  if (signaler_ != nullptr) signaler_->turnOff();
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
      state_ == DeviceState::Pairing || pairing_.nextPoll() != UINT64_MAX ||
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
