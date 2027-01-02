#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include <doctest.h>

#include "../support/simulated_machine.hpp"

using namespace ffb;

namespace {

constexpr double kFrictionBand = 0.2;
constexpr double kHalfTravelDegrees = kNominalStickHalfTravelDegrees * kBeltRatio;
constexpr double kFullScaleDegrees = kFreeStickDegrees * kBeltRatio;

AxisEffect spring(double stiffness, double centre = 0, double damping = 0.1) {
  AxisEffect effect;
  effect.stiffness = toQ16(stiffness);
  effect.centre = toQ16(centre);
  effect.damping = toQ16(damping);
  return effect;
}

double electricalErrorDegrees(const AxisCalibration& calibration, SimulatedAxis axis, double angle) {
  axis.angle = angle;
  axis.sample();
  double total = 0;
  constexpr int kSamples = 50;
  for (int i = 0; i < kSamples; ++i) {
    const Angle estimated = calibration.electricalAngle(angleFromEncoder(axis.sample().raw));
    const Angle actual = static_cast<Angle>(static_cast<int64_t>(std::llround(kPolePairs * axis.wiringDirection * angle / (2 * M_PI) * kTurn)));
    total += toDegrees(difference(estimated, actual));
  }
  return total / kSamples;
}

struct Slip {
  double weakestTorque = INFINITY;
  double fastestTurnsPerSecond = 0;
};

// A hand with a springy grip pushes the stick away from the centre with more force than the motor has.
Slip pushTheStickAway(double secondsToFullPush, double fullPush = 2, double inertia = 3e-4) {
  constexpr double kHandInertia = 1.2e-3;
  constexpr double kGripStiffness = 8;
  constexpr double kGripDamping = 0.02;
  Settings settings;
  settings.set(SettingId::TorqueLimitMillivolts, 3000);
  settings.set(SettingId::BackEmfMillivoltsPerTurnPerSecond, 1500);
  SimulatedMachine machine({true, false}, settings);
  REQUIRE(machine.calibrateAndStart());
  machine.run(3);
  SimulatedAxis& axis = machine.axes[0];
  axis.inertia = inertia;
  double hand = axis.angle;
  double handSpeed = 0;
  Slip slip;
  for (int i = 0; axis.angle < 1; ++i) {
    REQUIRE(i < 2 * kLoopHz);
    const double push = fullPush * std::min(i / (secondsToFullPush * kLoopHz), 1.0);
    axis.externalTorque = kGripStiffness * (hand - axis.angle) + kGripDamping * (handSpeed - axis.speed);
    handSpeed += (push - axis.externalTorque) / kHandInertia / kLoopHz;
    hand += handSpeed / kLoopHz;
    machine.tick();
    if (machine.torqueOf(0) < -0.99) {
      slip.weakestTorque = std::min(slip.weakestTorque, -axis.motorTorque);
      slip.fastestTurnsPerSecond = std::max(slip.fastestTurnsPerSecond, axis.speed / (2 * M_PI));
    }
  }
  return slip;
}

}  // namespace

TEST_CASE("calibration finds travel, centre and electrical angle for each wiring and encoder direction") {
  for (const double encoderDirection : {1.0, -1.0}) {
    for (const double wiringDirection : {1.0, -1.0}) {
      for (const double start : {0.3, -2.3, 2.3}) {
        CAPTURE(encoderDirection);
        CAPTURE(wiringDirection);
        CAPTURE(start);
        SimulatedMachine machine({true, false});
        machine.axes[0].encoderDirection = encoderDirection;
        machine.axes[0].wiringDirection = wiringDirection;
        machine.axes[0].angle = start;

        REQUIRE(machine.calibrate());

        const AxisCalibration calibration = machine.control.calibrations()[0];
        CHECK(toDegrees(calibration.halfTravel) == doctest::Approx(kHalfTravelDegrees).epsilon(0.02));
        CHECK(std::abs(machine.positionOf(0)) < 0.05);
        for (double angle = -1.9; angle <= 1.9; angle += 0.1) {
          CHECK(std::abs(electricalErrorDegrees(calibration, machine.axes[0], angle)) < 15);
        }
      }
    }
  }
}

TEST_CASE("calibration corrects a large encoder error with its peak at an end stop") {
  for (const double wiringDirection : {1.0, -1.0}) {
    CAPTURE(wiringDirection);
    SimulatedMachine machine({true, false});
    machine.axes[0].wiringDirection = wiringDirection;
    machine.axes[0].friction = 0.07;
    machine.axes[0].encoderErrorDegrees = -1.6;
    machine.axes[0].encoderErrorCyclesPerTurn = 3.6;
    REQUIRE(machine.calibrate());
    const AxisCalibration calibration = machine.control.calibrations()[0];
    for (double angle = -1.9; angle <= 1.9; angle += 0.1) {
      CHECK(std::abs(electricalErrorDegrees(calibration, machine.axes[0], angle)) < 15);
    }
  }
}

TEST_CASE("calibration accepts a flexible end stop that makes the rotor slip back") {
  SimulatedMachine machine({true, false});
  machine.axes[0].stopStiffness = 5;
  REQUIRE(machine.calibrate());
  const AxisCalibration calibration = machine.control.calibrations()[0];
  CHECK(toDegrees(calibration.halfTravel) == doctest::Approx(kHalfTravelDegrees).epsilon(0.08));
  for (double angle = -1.9; angle <= 1.9; angle += 0.1) {
    CHECK(std::abs(electricalErrorDegrees(calibration, machine.axes[0], angle)) < 15);
  }
}

TEST_CASE("both axes get their full travel when the stick does not start at the centre") {
  SimulatedMachine machine;
  machine.axes[0].angle = 0.5;
  machine.axes[1].angle = -0.7;
  REQUIRE(machine.calibrate());
  for (const AxisCalibration& calibration : machine.control.calibrations()) {
    CHECK(toDegrees(calibration.halfTravel) == doctest::Approx(kHalfTravelDegrees).epsilon(0.03));
  }
}

TEST_CASE("the soft stop holds the stick before the end stop against the full host force") {
  SimulatedMachine machine;
  REQUIRE(machine.calibrateAndStart());
  AxisEffect push;
  push.constantTorque = kOne;
  for (int i = 0; i < 100; ++i) {
    machine.control.handle(EffectSet{push, push});
    machine.run(0.04);
  }
  for (size_t i = 0; i < kAxisCount; ++i) {
    CHECK(machine.positionOf(i) > 0.9);
    CHECK(machine.positionOf(i) < 1.08);
    CHECK(std::abs(machine.axes[i].speed) < 0.5);
  }
}

TEST_CASE("the spring returns each axis to the centre after calibration") {
  SimulatedMachine machine;
  machine.axes[1].encoderDirection = -1;
  machine.axes[1].wiringDirection = -1;
  REQUIRE(machine.calibrateAndStart());
  for (SimulatedAxis& axis : machine.axes) {
    axis.externalTorque = 0.35;
  }
  machine.run(4);
  CHECK(machine.axes[0].angle > 0.3);
  CHECK(machine.axes[1].angle > 0.3);
  for (SimulatedAxis& axis : machine.axes) {
    axis.externalTorque = 0;
  }
  machine.run(3);
  CHECK(std::abs(machine.positionOf(0)) < kFrictionBand);
  CHECK(std::abs(machine.positionOf(1)) < kFrictionBand);
}

TEST_CASE("an inverted axis changes the sign of the position and keeps the spring stable") {
  Settings settings;
  settings.set(SettingId::PitchInverted, 1);
  SimulatedMachine machine({true, false}, settings);
  REQUIRE(machine.calibrateAndStart());
  machine.run(2);
  machine.axes[0].externalTorque = 0.35;
  machine.run(3);
  CHECK(machine.positionOf(0) < -0.2);
  CHECK(machine.torqueOf(0) > 0.1);
}

TEST_CASE("the ripple correction makes slow motion smoother") {
  constexpr double kDetent = 0.08;
  const auto roughness = [](double correction) {
    RippleCorrections corrections{};
    auto& constant = corrections[0].parts[static_cast<size_t>(RippleCorrection::Part::Constant)];
    for (size_t i = 0; i < constant.size(); ++i) {
      const double torque = correction * kDetent * std::sin(4 * 2 * M_PI * i / constant.size());
      const double volts = torque / SimulatedAxis::kTorqueConstant * SimulatedAxis::kResistance;
      constant[i] = static_cast<int8_t>(std::lround(volts * 1000 / RippleCorrection::kMillivoltsPerStep));
    }
    SimulatedMachine machine({true, false}, {}, {}, corrections);
    machine.axes[0].friction = 0.02;
    machine.axes[0].detent = kDetent;
    REQUIRE(machine.calibrateAndStart());
    machine.run(3);
    constexpr int kTicks = 4 * kLoopHz;
    double sumOfSquares = 0;
    for (int i = 0; i < kTicks; ++i) {
      machine.axes[0].externalTorque = 0.4 * i / kTicks;
      machine.tick();
      sumOfSquares += machine.axes[0].speed * machine.axes[0].speed;
    }
    return std::sqrt(sumOfSquares / kTicks);
  };
  CHECK(roughness(1) < 0.8 * roughness(0));
}

TEST_CASE("the back-EMF compensation keeps the force when the hand moves the stick against it") {
  constexpr double kPull = 0.5;
  constexpr double kHeavy = 100;
  constexpr double kSpeedStep = 0.02;
  Settings settings;
  const double backEmf = 1000 * 2 * M_PI * SimulatedAxis::kTorqueConstant;
  settings.set(SettingId::BackEmfMillivoltsPerTurnPerSecond, static_cast<int32_t>(0.9 * backEmf));
  SimulatedMachine machine({true, false}, settings);
  REQUIRE(machine.calibrateAndStart());
  machine.run(2.5);
  SimulatedAxis& axis = machine.axes[0];
  axis.inertia = kHeavy;
  axis.friction = axis.detent = 0;
  AxisEffect effect;
  effect.constantTorque = toQ16(-kPull);
  double speed = 0;
  const auto forceAt = [&](double wantedSpeed) {
    speed += std::clamp(wantedSpeed - speed, -kSpeedStep, kSpeedStep);
    axis.speed = speed;
    machine.control.handle(EffectSet{effect, effect});
    machine.tick();
    return (axis.speed - speed) * kHeavy * kLoopHz;
  };
  while (axis.angle > -1.0) {
    forceAt(-1.5);
  }
  double total = 0;
  int samples = 0;
  while (axis.angle < 0.9) {
    const double force = forceAt(M_PI);
    if (axis.angle > -0.3) {
      total += force;
      ++samples;
    }
  }
  const double amperes = kPull * settings.get(SettingId::TorqueLimitMillivolts) / 1000.0 / SimulatedAxis::kResistance;
  CHECK(-total / samples > 0.8 * amperes * SimulatedAxis::kTorqueConstant);
}

TEST_CASE("the motor keeps its torque when a fast push is stronger than the motor") {
  const double stalled = 3.0 / SimulatedAxis::kResistance * SimulatedAxis::kTorqueConstant;
  CHECK(pushTheStickAway(0.2).weakestTorque > 0.8 * stalled);
}

TEST_CASE("a very hard push does not reverse the motor torque") {
  CHECK(pushTheStickAway(0.1, 6, 1e-4).weakestTorque > 0);
}

TEST_CASE("the stick yields slowly when a slow push is stronger than the motor") {
  CHECK(pushTheStickAway(1).fastestTurnsPerSecond < 0.4);
}

TEST_CASE("a released stick with a stiff spring stays slow and does not go to the other end stop") {
  constexpr double kRadiansPerFullScale = kFullScaleDegrees * M_PI / 180;
  constexpr double kFastestDegreesPerSecondAtStick = 450;
  Settings settings;
  settings.set(SettingId::TorqueLimitMillivolts, 3000);
  settings.set(SettingId::BackEmfMillivoltsPerTurnPerSecond, 1500);
  SimulatedMachine machine({true, false}, settings);
  REQUIRE(machine.calibrateAndStart());
  SimulatedAxis& axis = machine.axes[0];
  axis.inertia = 5e-4;
  const EffectSet stiff{spring(1.9, 0, 0), spring(1)};
  for (int i = 0; i < 3 * kLoopHz; ++i) {
    axis.externalTorque = 20 * (-0.95 * kRadiansPerFullScale - axis.angle) - 0.1 * axis.speed;
    if (i % 200 == 0) {
      machine.control.handle(stiff);
    }
    machine.tick();
  }
  axis.externalTorque = 0;
  double fastest = 0;
  double farthest = 0;
  for (int i = 0; i < kLoopHz / 4; ++i) {
    machine.tick();
    fastest = std::max(fastest, axis.speed);
    farthest = std::max(farthest, machine.positionOf(0));
  }
  CHECK(fastest / kBeltRatio * 180 / M_PI < kFastestDegreesPerSecondAtStick);
  CHECK(farthest < 1);
}

TEST_CASE("a free stick does not oscillate with high damping") {
  Settings settings;
  settings.set(SettingId::TorqueLimitMillivolts, 3000);
  settings.set(SettingId::BackEmfMillivoltsPerTurnPerSecond, 1500);
  SimulatedMachine machine({true, false}, settings);
  REQUIRE(machine.calibrateAndStart());
  machine.run(2.5);
  SimulatedAxis& axis = machine.axes[0];
  axis.inertia = 5e-4;
  double lowest = INFINITY;
  double highest = -INFINITY;
  for (int i = 0; i < 3 * kLoopHz; ++i) {
    if (i % 200 == 0) {
      machine.control.handle(EffectSet{spring(2, 0, 0.267), spring(1)});
    }
    if (i == kLoopHz) {
      axis.speed += 5;
    }
    machine.tick();
    if (i > 2 * kLoopHz) {
      lowest = std::min(lowest, axis.angle);
      highest = std::max(highest, axis.angle);
    }
  }
  CHECK((highest - lowest) * 180 / M_PI < 1);
}

TEST_CASE("the centre force returns a stick with much friction to the centre") {
  Settings settings;
  settings.set(SettingId::TorqueLimitMillivolts, kAbsoluteMaxMillivolts);
  SimulatedMachine machine({true, false}, settings);
  REQUIRE(machine.calibrateAndStart());
  machine.axes[0].friction = 0.07;
  AxisEffect effect = spring(0.3, 0, 0);
  effect.centreForce = toQ16(0.1);
  for (int i = 0; i < 40; ++i) {
    machine.control.handle(EffectSet{effect, effect});
    machine.axes[0].externalTorque = i < 20 ? 0.5 : 0;
    machine.run(0.1);
  }
  CHECK(std::abs(machine.positionOf(0)) < 0.03);
  CHECK(std::abs(machine.velocityOf(0)) < 0.02);
}

TEST_CASE("the friction effect resists a motion and does not act as high damping") {
  AxisEffect effect;
  effect.friction = toQ16(0.03);
  EffectModel model;
  for (int i = 0; i < 2 * kLoopHz; ++i) {
    model.blendToward(effect, EffectBlend::Quick);
  }
  CHECK(model.torque(0, kOne) == doctest::Approx(toQ16(-0.03)).epsilon(0.02));
  CHECK(model.torque(0, toQ16(0.1)) >= toQ16(-0.016));
}

TEST_CASE("the host centre moves the stick and the force changes smoothly") {
  SimulatedMachine machine({true, false});
  REQUIRE(machine.calibrateAndStart());
  machine.run(2);
  double previous = machine.torqueOf(0);
  double largestStep = 0;
  for (int i = 0; i < 3 * kLoopHz; ++i) {
    if (i % 500 == 0) {
      machine.control.handle(EffectSet{spring(2.0, 0.5), spring(1)});
    }
    machine.tick();
    largestStep = std::max(largestStep, std::abs(machine.torqueOf(0) - previous));
    previous = machine.torqueOf(0);
  }
  CHECK(machine.positionOf(0) == doctest::Approx(0.5).epsilon(0.1));
  CHECK(largestStep <= 0.0101);
}

TEST_CASE("the host cannot exceed the torque limit") {
  SimulatedMachine machine({true, false});
  REQUIRE(machine.calibrateAndStart());
  machine.highestCurrent = 0;
  AxisEffect extreme = spring(6.5, 1.0, 6.5);
  extreme.constantTorque = toQ16(3.2);
  extreme.shakeAmplitude = toQ16(6.5);
  extreme.shakeStep = fromDegrees(1);
  for (int i = 0; i < 100; ++i) {
    machine.control.handle(EffectSet{extreme, extreme});
    machine.run(0.03);
    CHECK(std::abs(machine.torqueOf(0)) <= 1.0);
  }
  const double limitAmperes = Settings{}.get(SettingId::TorqueLimitMillivolts) / 1000.0 / SimulatedAxis::kResistance;
  CHECK(machine.highestCurrent < limitAmperes * 1.6);
}

TEST_CASE("the motors are on only while a host is connected") {
  SimulatedMachine calibrated({true, false});
  REQUIRE(calibrated.calibrate());
  SimulatedMachine machine({true, false}, {}, calibrated.control.calibrations());
  machine.axes = calibrated.axes;
  machine.hostConnected = false;
  const auto staysOff = [&] {
    for (int i = 0; i < 3 * kLoopHz; ++i) {
      machine.tick();
      REQUIRE_FALSE(machine.last.driversEnabled);
    }
  };
  staysOff();
  machine.hostConnected = true;
  CHECK(machine.runUntil(State::Active, 3));
  machine.hostConnected = false;
  machine.run(3.1);
  staysOff();
  machine.hostConnected = true;
  CHECK(machine.runUntil(State::Active, 3));
}

TEST_CASE("the motors stay off after a stop command when a host connects again") {
  SimulatedMachine machine({true, false});
  REQUIRE(machine.calibrateAndStart());
  machine.control.handle(MotorsOff{});
  machine.hostConnected = false;
  machine.run(4);
  machine.hostConnected = true;
  machine.run(1);
  CHECK(machine.control.telemetry().state == State::MotorsOff);
  CHECK_FALSE(machine.last.driversEnabled);
}

TEST_CASE("without host effects the default spring returns slowly") {
  SimulatedMachine machine({true, false});
  REQUIRE(machine.calibrateAndStart());
  for (int i = 0; i < 60; ++i) {
    machine.control.handle(EffectSet{spring(2.0, 0.6), spring(1)});
    machine.run(0.05);
  }
  REQUIRE(machine.positionOf(0) > 0.45);
  machine.run(0.6);
  CHECK_FALSE(machine.control.telemetry().hostActive);
  CHECK(machine.positionOf(0) > 0.35);
  machine.run(6);
  CHECK(machine.control.telemetry().state == State::Active);
  CHECK(std::abs(machine.positionOf(0)) < kFrictionBand);
}

TEST_CASE("without calibration the motors stay off and the joystick works") {
  SimulatedMachine machine({true, false});
  machine.run(1);
  CHECK(machine.control.telemetry().state == State::NotCalibrated);
  CHECK_FALSE(machine.last.driversEnabled);
  machine.axes[0].angle += 0.5;
  machine.axes[0].speed = 0;
  machine.disturb = [](TickInput&) {};
  machine.run(0.5);
  CHECK(machine.positionOf(0) == doctest::Approx(0.5 / (kFullScaleDegrees * M_PI / 180)).epsilon(0.05));
}

TEST_CASE("a bad encoder on an axis without a motor does not stop the other axis") {
  SimulatedMachine machine({true, false});
  machine.disturb = [](TickInput& input) { input.encoders[1].valid = false; };
  CHECK(machine.calibrateAndStart());
}

TEST_CASE("a fast move of the stick does not stop the motors") {
  SimulatedMachine machine({true, false});
  REQUIRE(machine.calibrateAndStart());
  machine.axes[0].speed = 50;
  double fastest = 0;
  for (int i = 0; i < 200; ++i) {
    machine.tick();
    fastest = std::max(fastest, std::abs(machine.velocityOf(0)));
    REQUIRE(machine.last.driversEnabled);
  }
  CHECK(fastest * kFullScaleDegrees > 2000);
}

TEST_CASE("the measured speed does not overflow") {
  constexpr int32_t kStep = fromDegrees(0.8);
  AngleObserver observer;
  Angle angle = 0;
  observer.reset(angle);
  for (int i = 0; i < 10000; ++i) {
    angle += kStep;
    observer.predict();
    observer.correct(angle);
    REQUIRE(observer.velocity() >= 0);
  }
  CHECK(std::abs(toDegrees(observer.innovation(angle))) < 5);
}

TEST_CASE("faults switch the outputs off in one tick") {
  SimulatedMachine machine;
  REQUIRE(machine.calibrateAndStart());
  machine.run(1);
  REQUIRE(machine.last.driversEnabled);

  SUBCASE("late loop") {
    machine.disturb = [](TickInput& input) { input.late = true; };
    machine.tick();
    CHECK(machine.control.telemetry().fault == Fault::LoopLate);
  }
  SUBCASE("encoder does not reply") {
    machine.disturb = [](TickInput& input) { input.encoders[1] = {1234, false}; };
    machine.run(0.0005);
    CHECK(machine.control.telemetry().fault == Fault::EncoderLost);
    CHECK(machine.control.telemetry().axes[1].rawEncoder == 1234);
  }
  SUBCASE("encoder jumps") {
    machine.disturb = [](TickInput& input) { input.encoders[0].raw ^= 0x2000; };
    machine.run(0.0005);
    CHECK(machine.control.telemetry().fault == Fault::EncoderLost);
  }
  CHECK_FALSE(machine.last.driversEnabled);
  machine.disturb = [](TickInput&) {};
  machine.run(1);
  CHECK_FALSE(machine.last.driversEnabled);
}

TEST_CASE("the joystick position does not drift when the encoder stops during motion") {
  SimulatedMachine machine({true, false});
  machine.armsTouch = false;
  machine.run(0.1);
  machine.axes[0].speed = 5;
  machine.run(0.02);
  machine.disturb = [](TickInput& input) { input.encoders[0].valid = false; };
  machine.run(0.01);
  const double stopped = machine.positionOf(0);
  machine.run(1);
  CHECK(machine.positionOf(0) == stopped);
}

TEST_CASE("one bad encoder frame does not stop the motors") {
  SimulatedMachine machine;
  REQUIRE(machine.calibrateAndStart());
  machine.disturb = [tick = 0](TickInput& input) mutable { input.encoders[0].valid = ++tick % 10 != 0; };
  machine.run(2);
  CHECK(machine.control.telemetry().state == State::Active);
  CHECK(machine.control.telemetry().axes[0].encoderErrors > 1000);
}

TEST_CASE("a skipped belt tooth keeps the motors off when the position is outside the travel") {
  SimulatedMachine machine({true, false});
  REQUIRE(machine.calibrateAndStart());
  machine.control.handle(MotorsOff{});
  machine.axes[0].encoderOffset += 22.5 * M_PI / 180;
  machine.axes[0].angle = machine.axes[0].halfTravel;
  machine.axes[0].speed = 0;
  SimulatedMachine restarted({true, false}, {}, machine.control.calibrations());
  restarted.axes = machine.axes;
  restarted.run(3);
  CHECK(restarted.control.telemetry().state == State::NotCalibrated);
  CHECK(restarted.control.telemetry().fault == Fault::OutsideTravel);
  CHECK_FALSE(restarted.last.driversEnabled);
}

TEST_CASE("the motor check finds a wrong electrical angle and does not start") {
  SimulatedMachine machine({true, false});
  REQUIRE(machine.calibrate());
  CalibrationSet calibrations = machine.control.calibrations();
  for (const int errorDegrees : {90, 180, 270}) {
    CAPTURE(errorDegrees);
    CalibrationSet wrong = calibrations;
    for (uint16_t& offset : wrong[0].electricalOffset) {
      offset += static_cast<uint16_t>(errorDegrees * 65536 / 360);
    }
    SimulatedMachine restarted({true, false}, {}, wrong);
    restarted.axes = machine.axes;
    CHECK_FALSE(restarted.runUntil(State::Active, 6));
    CHECK(restarted.control.telemetry().state == State::MotorCheck);
    CHECK(restarted.control.telemetry().fault == Fault::MotorMisaligned);
  }
}

TEST_CASE("the motors start when the motor supply comes on late") {
  SimulatedMachine machine({true, false});
  REQUIRE(machine.calibrate());
  machine.axes[0].powered = false;
  machine.control.handle(MotorsOn{});
  machine.run(5);
  CHECK(machine.control.telemetry().state == State::MotorCheck);
  CHECK(machine.control.telemetry().fault == Fault::MotorNoResponse);
  machine.axes[0].powered = true;
  CHECK(machine.runUntil(State::Active, 3));
}

TEST_CASE("the motors start when the stick rests at an end stop") {
  SimulatedMachine machine({true, false});
  REQUIRE(machine.calibrate());
  for (const double side : {-1.0, 1.0}) {
    CAPTURE(side);
    SimulatedMachine restarted({true, false}, {}, machine.control.calibrations());
    restarted.axes = machine.axes;
    restarted.axes[0].angle = side * restarted.axes[0].halfTravel;
    restarted.axes[0].speed = 0;
    restarted.axes[0].load = 0.3;
    CHECK(restarted.runUntil(State::Active, 3));
  }
}

TEST_CASE("calibration stops with a reason when it cannot finish") {
  SimulatedMachine machine({true, false});
  machine.run(0.5);
  machine.control.handle(StartCalibration{});
  SUBCASE("no motor supply") {
    machine.axes[0].powered = false;
    CHECK(machine.runUntil(State::Fault, 10));
    CHECK(machine.control.telemetry().fault == Fault::CalibrationNoMotion);
  }
  SUBCASE("no end stop") {
    machine.armsTouch = false;
    machine.axes[0].halfTravel = 100;
    CHECK(machine.runUntil(State::Fault, 60));
    CHECK(machine.control.telemetry().fault == Fault::CalibrationNoEndStop);
  }
  SUBCASE("host stops") {
    machine.hostConnected = false;
    machine.run(1.1);
    CHECK(machine.control.telemetry().fault == Fault::CalibrationHostLost);
  }
  CHECK_FALSE(machine.control.telemetry().state == State::Calibrating);
  machine.tick();
  CHECK_FALSE(machine.last.driversEnabled);
}
