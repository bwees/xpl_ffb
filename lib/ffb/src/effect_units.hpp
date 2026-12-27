#pragma once

#include "axis_effect.hpp"

namespace ffb {

inline constexpr int32_t kWireOne = 10000;

constexpr Q16 fromWire(int32_t value) { return static_cast<Q16>(static_cast<int64_t>(value) * kOne / kWireOne); }

constexpr int32_t toWire(Q16 value) { return static_cast<int32_t>((static_cast<int64_t>(value) * kWireOne) >> 16); }

constexpr Angle shakeStepFromDecihertz(uint32_t decihertz) {
  return static_cast<Angle>((static_cast<uint64_t>(decihertz) << 32) / (10u * kLoopHz));
}

}  // namespace ffb
