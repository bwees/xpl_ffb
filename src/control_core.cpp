#include "control_core.hpp"

#include <Arduino.h>
#include <hardware/watchdog.h>

#include <algorithm>
#include <limits>

#include "hot.hpp"

namespace {

constexpr uint kMessageQueueLength = 8;
constexpr uint32_t kTickMicroseconds = 1000000 / ffb::kLoopHz;
constexpr uint32_t kLateAfterMicroseconds = 5 * kTickMicroseconds / 2;
constexpr uint32_t kUsbCoreTimeoutMicroseconds = 100000;
constexpr uint32_t kTicksPerReport = ffb::kLoopHz / 1000;
constexpr uint32_t kTicksPerStatisticsWindow = ffb::kLoopHz / 10;

}  // namespace

void ControlCore::prepare(const ffb::StoredState& state) {
  queue_init(&messages_, sizeof(ffb::ControlMessage), kMessageQueueLength);
  control_.emplace(MotorOutputs::presence(), state.settings, state.calibrations, state.rippleCorrections);
}

void ControlCore::begin() {
  encoders_.begin();
  outputs_.begin();
  usbCoreAliveAt_ = time_us_32();
  lastTickAt_ = time_us_32();
  watchdog_enable(kWatchdogMilliseconds, false);
}

FFB_HOT void ControlCore::runTick() {
  outputs_.waitForPeriod();
  const uint32_t start = time_us_32();
  const bool late = start - lastTickAt_ > kLateAfterMicroseconds;
  lastTickAt_ = start;

  if (ffb::ControlMessage message; queue_try_remove(&messages_, &message)) {
    control_->handle(message);
  }
  outputs_.write(control_->tick({encoders_.read(), late}));

  updateStatistics(start, time_us_32(), late);
  if (ticks_ % kTicksPerReport == 0) {
    report_.write({control_->telemetry(), statistics_});
  }
  const uint32_t usbCoreAliveAt = usbCoreAliveAt_;
  if (time_us_32() - usbCoreAliveAt < kUsbCoreTimeoutMicroseconds) {
    watchdog_update();
  }
}

FFB_HOT void ControlCore::updateStatistics(uint32_t start, uint32_t end, bool late) {
  longestInWindow_ = std::max<uint16_t>(longestInWindow_, end - start);
  if (late && statistics_.lateTicks < std::numeric_limits<uint16_t>::max()) {
    ++statistics_.lateTicks;
  }
  if (++ticks_ % kTicksPerStatisticsWindow == 0) {
    statistics_.longestTickMicroseconds = longestInWindow_;
    longestInWindow_ = 0;
  }
}
