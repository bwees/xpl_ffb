#pragma once

#include <algorithm>
#include <cstdint>

namespace ffb {

using Q16 = int32_t;

inline constexpr Q16 kOne = 1 << 16;

constexpr Q16 toQ16(double value) { return static_cast<Q16>(value * kOne); }

constexpr int32_t multiply(int32_t value, Q16 factor) {
  return static_cast<int32_t>((static_cast<int64_t>(value) * factor) >> 16);
}

constexpr int32_t clampMagnitude(int32_t value, int32_t limit) { return std::clamp(value, -limit, limit); }

constexpr int32_t approach(int32_t current, int32_t target, int32_t step) {
  return current + clampMagnitude(target - current, step);
}

}  // namespace ffb
