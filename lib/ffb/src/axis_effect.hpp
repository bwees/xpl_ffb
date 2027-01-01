#pragma once

#include <array>
#include <cstdint>

#include "angle.hpp"
#include "fixed_point.hpp"
#include "machine.hpp"

namespace ffb {

// Position 1.0 is full joystick scale, 20 degrees at the stick. Torque 1.0 is the torque limit.
// Speed 1.0 is full scale in one second. The centre force overcomes the friction of the bearings and the belt.
struct AxisEffect {
  Q16 stiffness = 0;
  Q16 centre = 0;
  Q16 centreForce = 0;
  Q16 damping = 0;
  Q16 friction = 0;
  Q16 constantTorque = 0;
  Q16 shakeAmplitude = 0;
  Angle shakeStep = 0;
};

using EffectSet = std::array<AxisEffect, kAxisCount>;

enum class EffectBlend : uint8_t { Quick = 9, Slow = 13 };

class EffectModel {
 public:
  void blendToward(const AxisEffect& target, EffectBlend blend);
  Q16 torque(Q16 position, Q16 velocity);

 private:
  class Blended {
   public:
    void toward(Q16 target, int shift) { state_ += ((target << kExtraBits) - state_) >> shift; }
    Q16 value() const { return state_ >> kExtraBits; }

   private:
    static constexpr int kExtraBits = 8;
    int32_t state_ = 0;
  };

  Blended stiffness_;
  Blended centre_;
  Blended centreForce_;
  Blended damping_;
  Blended friction_;
  Blended constantTorque_;
  Blended shakeAmplitude_;
  Angle shakeStep_ = 0;
  Angle shakePhase_ = 0;
};

}  // namespace ffb
