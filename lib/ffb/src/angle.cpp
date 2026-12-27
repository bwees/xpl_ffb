#include "angle.hpp"

#include <array>
#include <cmath>

#include "hot.hpp"

namespace ffb {
namespace {

constexpr int kTableBits = 10;
constexpr int kTableSize = 1 << kTableBits;
constexpr int kFractionBits = 15;
constexpr int32_t kAmplitude = 32767;

std::array<int16_t, kTableSize + 1> makeSineTable() {
  std::array<int16_t, kTableSize + 1> table{};
  for (int i = 0; i <= kTableSize; ++i) {
    table[i] = static_cast<int16_t>(std::lround(kAmplitude * std::sin(2.0 * M_PI * i / kTableSize)));
  }
  return table;
}

const std::array<int16_t, kTableSize + 1> kSine = makeSineTable();

}  // namespace

FFB_HOT int32_t sineQ15(Angle angle) {
  const uint32_t index = angle >> (32 - kTableBits);
  const int32_t fraction = (angle >> (32 - kTableBits - kFractionBits)) & ((1 << kFractionBits) - 1);
  const int32_t left = kSine[index];
  return left + (((kSine[index + 1] - left) * fraction) >> kFractionBits);
}

}  // namespace ffb
