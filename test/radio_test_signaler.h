#pragma once

#include "roo_comms/device/state_signaler.h"

namespace roo_comms {
namespace radio {
namespace testing {

/// Records indications independently of LED hardware and blink animations.
struct RecordingSignaler : StateSignaler {
  int ready = 0;
  int paired = 0;
  int pairing = 0;
  int unpaired = 0;
  int off = 0;
  int reports = 0;
  bool success = false;
  roo_time::Duration hold;

  void signalReady() override { ++ready; }
  void signalPaired() override { ++paired; }
  void signalPairing() override { ++pairing; }
  void signalUnpaired() override { ++unpaired; }
  void turnOff() override { ++off; }
  roo_time::Duration pairedDuration() const override { return hold; }

  roo_time::Duration signalReport(bool ok) override {
    ++reports;
    success = ok;
    return {};
  }
};

}  // namespace testing
}  // namespace radio
}  // namespace roo_comms
