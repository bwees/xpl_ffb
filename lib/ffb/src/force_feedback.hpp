#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <variant>

#include "axis_controller.hpp"
#include "calibration_routine.hpp"
#include "ripple_correction.hpp"
#include "motor_check.hpp"
#include "settings.hpp"

namespace ffb {

enum class State : uint8_t { MotorsOff, NotCalibrated, MotorCheck, Active, Calibrating, CalibrationDone, Fault };

enum class Fault : uint8_t {
  None,
  EncoderLost,
  LoopLate,
  UnusedTooFast,
  OutsideTravel,
  MotorNoResponse,
  MotorMisaligned,
  CalibrationNoMotion,
  CalibrationNoEndStop,
  CalibrationInconsistent,
  CalibrationHostLost,
};

struct MotorsOn {};
struct MotorsOff {};
struct StartCalibration {};
struct HostAlive {};
struct ChangeSetting {
  SettingId id;
  int32_t value;
};
using ControlMessage = std::variant<HostAlive, EffectSet, MotorsOn, MotorsOff, StartCalibration, ChangeSetting,
                                    RippleChunk>;

struct TickInput {
  std::array<EncoderSample, kAxisCount> encoders;
  bool late = false;
};

struct TickOutput {
  bool driversEnabled = false;
  std::array<CoilVoltages, kAxisCount> coils{};
};

struct AxisTelemetry {
  Q16 position = 0;
  Q16 velocity = 0;
  Q16 torque = 0;
  uint16_t rawEncoder = 0;
  uint32_t encoderErrors = 0;
  Angle electricalAngle = 0;
};

struct Telemetry {
  State state = State::MotorsOff;
  Fault fault = Fault::None;
  bool hostActive = false;
  std::array<AxisTelemetry, kAxisCount> axes{};
};

using MotorPresence = std::array<bool, kAxisCount>;
using CalibrationSet = std::array<AxisCalibration, kAxisCount>;

// Owns the motor state. The outputs are on only in MotorCheck, Active and Calibrating.
class ForceFeedback {
 public:
  ForceFeedback(const MotorPresence& motors, const Settings& settings, const CalibrationSet& calibrations,
                const RippleCorrections& rippleCorrections);

  void handle(const ControlMessage& message);
  TickOutput tick(const TickInput& input);

  Telemetry telemetry() const;
  CalibrationSet calibrations() const;

  static constexpr bool isEnergised(State state) {
    return state == State::MotorCheck || state == State::Active || state == State::Calibrating;
  }

 private:
  void apply(const HostAlive&) {}
  void apply(const EffectSet& effects);
  void apply(const MotorsOn&);
  void apply(const MotorsOff&);
  void apply(const StartCalibration&);
  void apply(const ChangeSetting& change);
  void apply(const RippleChunk& chunk) { chunk.copyTo(rippleCorrections_); }

  void configureAxes();
  void stop(State state, Fault fault);
  void beginMotorCheck();
  void beginCalibrationStep();
  void holdForCalibration();
  Fault findFault(const TickInput& input) const;
  bool hostIsRecent(int32_t limitTicks) const { return ticksSinceHost_ < limitTicks; }

  TickOutput tickMotorCheck();
  TickOutput tickActive();
  TickOutput tickCalibration();

  MotorPresence motors_;
  Settings settings_;
  RippleCorrections rippleCorrections_;
  std::array<AxisController, kAxisCount> axes_;
  EffectSet hostEffects_{};

  State state_ = State::MotorsOff;
  Fault fault_ = Fault::None;
  bool startPending_ = true;
  int32_t ticksInState_ = 0;
  int32_t ticksSinceHost_;
  int32_t ticksSinceEffects_;

  std::array<std::optional<MotorCheck>, kAxisCount> motorChecks_;

  // Each sweep needs the other axis near its centre, so the first axis is measured again after the second one.
  std::array<size_t, kAxisCount + 1> calibrationOrder_{};
  size_t calibrationSteps_ = 0;
  size_t calibrationStep_ = 0;
  std::optional<CalibrationRoutine> calibration_;
  std::array<VoltageVector, kAxisCount> held_{};
  CalibrationSet measured_{};
};

}  // namespace ffb
