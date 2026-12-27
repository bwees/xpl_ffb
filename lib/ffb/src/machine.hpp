#pragma once

#include <cstddef>
#include <cstdint>

#include "angle.hpp"

namespace ffb {

inline constexpr int32_t kLoopHz = 10000;
inline constexpr int32_t kPolePairs = 50;
inline constexpr double kBeltRatio = 44.0 / 16.0;

// CAD values. One axis alone stops at 25 degrees. The two gimbal arms do not touch in a square of 20 degrees.
inline constexpr double kNominalStickHalfTravelDegrees = 25.0;
inline constexpr double kFreeStickDegrees = 20.0;
inline constexpr double kFullScalePerHalfTravel = kFreeStickDegrees / kNominalStickHalfTravelDegrees;
inline constexpr int32_t kNominalHalfTravel = fromDegrees(kNominalStickHalfTravelDegrees * kBeltRatio);

// The host cannot change these two values. A wrong supply value makes the real motor voltage wrong.
inline constexpr int32_t kSupplyMillivolts = 12000;
inline constexpr int32_t kAbsoluteMaxMillivolts = 4500;

// STEPPERONLINE 23HS22-2804S: 2.6 mH and 0.9 ohm.
inline constexpr double kCoilTimeConstantSeconds = 2.6e-3 / 0.9;

enum class AxisId : uint8_t { Pitch, Roll };
inline constexpr size_t kAxisCount = 2;

constexpr int32_t ticksFromMilliseconds(int32_t milliseconds) { return milliseconds * (kLoopHz / 1000); }

}  // namespace ffb
