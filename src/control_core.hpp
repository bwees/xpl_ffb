#pragma once

#include <atomic>
#include <cstdint>
#include <optional>

#include <pico/util/queue.h>

#include "encoder_bus.hpp"
#include "force_feedback.hpp"
#include "motor_outputs.hpp"
#include "protocol.hpp"
#include "shared.hpp"
#include "stored_state.hpp"

struct ControlReport {
  ffb::Telemetry telemetry;
  ffb::protocol::LoopStatistics loop;
};

// Runs the control loop on core 1. Core 0 talks to it only through post(), report() and calibrations().
class ControlCore {
 public:
  static constexpr uint32_t kWatchdogMilliseconds = 10;

  void prepare(const ffb::StoredState& state);
  void begin();
  void runTick();

  bool post(const ffb::ControlMessage& message) { return queue_try_add(&messages_, &message); }
  ControlReport report() { return report_.read(); }
  void reportUsbCoreAlive(uint32_t nowMicroseconds) { usbCoreAliveAt_ = nowMicroseconds; }

  // Only in State::CalibrationDone, when the control loop does not change them.
  ffb::CalibrationSet calibrations() const { return control_->calibrations(); }

 private:
  void updateStatistics(uint32_t start, uint32_t end, bool late);

  queue_t messages_;
  Shared<ControlReport> report_;
  std::atomic<uint32_t> usbCoreAliveAt_{0};
  std::optional<ffb::ForceFeedback> control_;
  EncoderBus encoders_;
  MotorOutputs outputs_;

  uint32_t lastTickAt_ = 0;
  uint32_t ticks_ = 0;
  uint16_t longestInWindow_ = 0;
  ffb::protocol::LoopStatistics statistics_;
};
