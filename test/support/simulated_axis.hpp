#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <random>
#include <utility>

#include "axis_controller.hpp"
#include "machine.hpp"

// A hybrid stepper with H-bridges, a stick, two end stops and an AS5048A with a non-linearity error.
struct SimulatedAxis {
  static constexpr double kDeadTimeSeconds = 4.2e-6;

  double encoderDirection = 1;
  double wiringDirection = 1;
  double encoderOffset = 2.1;
  double encoderErrorDegrees = 0.8;
  double encoderErrorCyclesPerTurn = 1;
  double halfTravel = ffb::kNominalStickHalfTravelDegrees * ffb::kBeltRatio * M_PI / 180;
  double stopStiffness = 60;
  double inertia = 1.0e-3;
  double friction = 0.04;
  double detent = 0.04;
  double load = 0;
  double deadTimeVolts = kDeadTimeSeconds * ffb::kLoopHz * ffb::kSupplyMillivolts / 1000.0;
  bool powered = true;
  double externalTorque = 0;

  double angle = 0.3;
  double speed = 0;
  double motorTorque = 0;
  double currentA = 0;
  double currentB = 0;

  static constexpr double kResistance = 0.9;
  static constexpr double kInductance = 2.6e-3;
  static constexpr double kTorqueConstant = 0.33;

  ffb::EncoderSample sample() {
    std::normal_distribution<double> noise(0, 0.06 * M_PI / 180);
    const double error = encoderErrorDegrees * M_PI / 180 * std::sin(encoderErrorCyclesPerTurn * delayedAngle_ + 0.7);
    const double measured = encoderDirection * delayedAngle_ + encoderOffset + error + noise(random_);
    const double turns = measured / (2 * M_PI);
    delayedAngle_ = newerAngle_;
    newerAngle_ = angle;
    return {static_cast<uint16_t>(static_cast<int64_t>(std::floor((turns - std::floor(turns)) * 16384)) & 0x3FFF), true};
  }

  void step(const ffb::CoilVoltages& next, bool enabled) {
    const ffb::CoilVoltages coils = std::exchange(latched_, next);
    constexpr int kSubsteps = 10;
    const double dt = 1.0 / ffb::kLoopHz / kSubsteps;
    for (int i = 0; i < kSubsteps; ++i) {
      const double electrical = ffb::kPolePairs * angle;
      const double sine = std::sin(electrical);
      const double cosine = std::cos(electrical);
      if (enabled && powered) {
        const double a = bridge(coils.a / 1000.0, currentA);
        const double b = bridge(coils.b / 1000.0 * wiringDirection, currentB);
        currentA += dt / kInductance * (a - kResistance * currentA + kTorqueConstant * speed * sine);
        currentB += dt / kInductance * (b - kResistance * currentB - kTorqueConstant * speed * cosine);
      } else {
        currentA = currentB = 0;
      }
      motorTorque = kTorqueConstant * (currentB * cosine - currentA * sine);
      double torque = motorTorque;
      torque -= detent * std::sin(4 * electrical);
      torque -= friction * std::tanh(speed / 0.02);
      torque += load * std::sin(angle / ffb::kBeltRatio) + externalTorque;
      if (std::abs(angle) > halfTravel) {
        torque -= stopStiffness * (angle - std::copysign(halfTravel, angle)) + 0.2 * speed;
      }
      speed += dt * torque / inertia;
      angle += dt * speed;
    }
  }

  double peakCurrent() const { return std::hypot(currentA, currentB); }

 private:
  double bridge(double volts, double current) const { return volts - deadTimeVolts * std::tanh(current / 0.05); }

  // The control reads an angle that is two ticks old, and the PWM uses the new voltage one tick later.
  double delayedAngle_ = angle;
  double newerAngle_ = angle;
  ffb::CoilVoltages latched_;
  std::mt19937 random_{7};
};
