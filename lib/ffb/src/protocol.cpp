#include "protocol.hpp"

#include <algorithm>
#include <limits>

#include "effect_units.hpp"

namespace ffb::protocol {
namespace {

constexpr int32_t kVelocityWireOne = 1000;

int16_t saturate(int32_t value) {
  return static_cast<int16_t>(std::clamp<int32_t>(value, std::numeric_limits<int16_t>::min(),
                                                  std::numeric_limits<int16_t>::max()));
}

}  // namespace

AxisEffect toEffect(const AxisEffectPayload& payload) {
  AxisEffect effect;
  effect.stiffness = fromWire(payload.stiffness);
  effect.centre = fromWire(payload.centre);
  effect.damping = fromWire(payload.damping);
  effect.friction = fromWire(payload.friction);
  effect.centreForce = fromWire(payload.centreForce);
  effect.constantTorque = fromWire(payload.constantTorque);
  effect.shakeAmplitude = fromWire(payload.shakeAmplitude);
  effect.shakeStep = shakeStepFromDecihertz(payload.shakeDecihertz);
  return effect;
}

StatePayload toState(const Telemetry& telemetry, const LoopStatistics& loop, const RawButtons& buttons,
                     uint8_t effectsSequence) {
  StatePayload state{};
  state.state = static_cast<uint8_t>(telemetry.state);
  state.fault = static_cast<uint8_t>(telemetry.fault);
  state.hostActive = telemetry.hostActive;
  state.effectsSequence = effectsSequence;
  for (size_t i = 0; i < kAxisCount; ++i) {
    const AxisTelemetry& axis = telemetry.axes[i];
    state.axes[i] = {saturate(toWire(axis.position)),
                     saturate(static_cast<int32_t>((static_cast<int64_t>(axis.velocity) * kVelocityWireOne) >> 16)),
                     saturate(toWire(axis.torque)), axis.rawEncoder, axis.encoderErrors};
    state.electricalAngles[i] = static_cast<uint16_t>(axis.electricalAngle >> 16);
  }
  state.rawButtonsTop = buttons.top;
  state.rawButtonsBottom = buttons.bottom;
  state.longestTickMicroseconds = loop.longestTickMicroseconds;
  state.lateTicks = loop.lateTicks;
  return state;
}

}  // namespace ffb::protocol
