#pragma once

#include <array>
#include <functional>

#include "force_feedback.hpp"
#include "simulated_axis.hpp"

struct SimulatedMachine {
  ffb::MotorPresence motors{true, true};
  std::array<SimulatedAxis, ffb::kAxisCount> axes{};
  ffb::ForceFeedback control;
  std::function<void(ffb::TickInput&)> disturb = [](ffb::TickInput&) {};
  ffb::TickOutput last;
  double highestCurrent = 0;
  bool armsTouch = true;
  bool hostConnected = true;

  explicit SimulatedMachine(ffb::MotorPresence presence = {true, true}, ffb::Settings settings = {},
                            ffb::CalibrationSet calibrations = {}, const ffb::RippleCorrections& rippleCorrections = {})
      : motors(presence), control(motors, settings, calibrations, rippleCorrections) {}

  // CAD curve: the travel of one axis when the other axis is at a given angle, in degrees at the stick.
  static double stickLimit(double other) {
    static constexpr double kCurve[][2] = {{0, 25}, {8.2, 24}, {10, 23.7}, {15, 22.8}, {18, 21.4}, {20, 20.4},
                                           {21.4, 18}, {22, 16.6}, {23.7, 10}, {24, 8.2}, {25, 0}};
    for (size_t i = 1; i < std::size(kCurve); ++i) {
      if (other <= kCurve[i][0]) {
        const double part = (other - kCurve[i - 1][0]) / (kCurve[i][0] - kCurve[i - 1][0]);
        return kCurve[i - 1][1] + part * (kCurve[i][1] - kCurve[i - 1][1]);
      }
    }
    return 0;
  }

  void coupleGimbalArms() {
    constexpr double kMotorRadiansPerStickDegree = ffb::kBeltRatio * M_PI / 180;
    for (size_t i = 0; i < axes.size(); ++i) {
      const double other = std::abs(axes[1 - i].angle) / kMotorRadiansPerStickDegree;
      axes[i].halfTravel = stickLimit(other) * kMotorRadiansPerStickDegree;
    }
  }

  void tick() {
    if (armsTouch) {
      coupleGimbalArms();
    }
    ffb::TickInput input;
    for (size_t i = 0; i < axes.size(); ++i) {
      input.encoders[i] = axes[i].sample();
    }
    disturb(input);
    if (hostConnected) {
      control.handle(ffb::HostAlive{});
    }
    last = control.tick(input);
    for (size_t i = 0; i < axes.size(); ++i) {
      axes[i].step(last.coils[i], last.driversEnabled && motors[i]);
      highestCurrent = std::max(highestCurrent, axes[i].peakCurrent());
    }
  }

  void run(double seconds) {
    for (int i = 0; i < seconds * ffb::kLoopHz; ++i) {
      tick();
    }
  }

  bool runUntil(ffb::State state, double maximumSeconds) {
    for (int i = 0; i < maximumSeconds * ffb::kLoopHz; ++i) {
      tick();
      if (control.telemetry().state == state) {
        return true;
      }
    }
    return false;
  }

  bool calibrate() {
    run(0.5);
    control.handle(ffb::StartCalibration{});
    return runUntil(ffb::State::CalibrationDone, 120);
  }

  bool calibrateAndStart() {
    if (!calibrate()) {
      return false;
    }
    control.handle(ffb::MotorsOn{});
    return runUntil(ffb::State::Active, 5);
  }

  double positionOf(size_t axis) const { return control.telemetry().axes[axis].position / double(ffb::kOne); }
  double velocityOf(size_t axis) const { return control.telemetry().axes[axis].velocity / double(ffb::kOne); }
  double torqueOf(size_t axis) const { return control.telemetry().axes[axis].torque / double(ffb::kOne); }
};
