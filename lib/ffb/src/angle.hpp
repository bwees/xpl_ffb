#pragma once

#include <cstdint>

namespace ffb {

// One turn is 2^32, so that unsigned overflow is the wrap at 360 degrees.
using Angle = uint32_t;

inline constexpr double kTurn = 4294967296.0;
inline constexpr int kEncoderBits = 14;

constexpr int32_t fromDegrees(double value) { return static_cast<int32_t>(value / 360.0 * kTurn); }

constexpr double toDegrees(int32_t difference) { return difference / kTurn * 360.0; }

constexpr Angle angleFromEncoder(uint16_t raw) { return static_cast<Angle>(raw) << (32 - kEncoderBits); }

constexpr int32_t difference(Angle to, Angle from) { return static_cast<int32_t>(to - from); }

constexpr bool isWithin(int64_t value, int64_t limit) { return value > -limit && value < limit; }

int32_t sineQ15(Angle angle);

inline int32_t cosineQ15(Angle angle) { return sineQ15(angle + (1u << 30)); }

}  // namespace ffb
