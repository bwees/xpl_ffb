#pragma once

#include <array>
#include <cstdint>

#include "angle.hpp"
#include "fixed_point.hpp"
#include "machine.hpp"

namespace ffb {

struct AxisCalibration {
  static constexpr int kBinBits = 6;
  static constexpr int kBins = 1 << kBinBits;
  static constexpr uint32_t kBinWidth = 1u << (32 - kBinBits);
  static constexpr int32_t kMinHalfTravel = fromDegrees(30);
  static constexpr int32_t kMaxHalfTravel = fromDegrees(110);

  Angle centre = 0;
  int32_t halfTravel = 0;
  int32_t motorDirection = 0;
  std::array<uint16_t, kBins> electricalOffset{};

  bool isValid() const {
    return (motorDirection == 1 || motorDirection == -1) && halfTravel >= kMinHalfTravel &&
           halfTravel <= kMaxHalfTravel;
  }

  bool isInsideTravel(Angle angle, int32_t margin) const {
    const int32_t offset = difference(angle, centre);
    return offset >= -(halfTravel + margin) && offset <= halfTravel + margin;
  }

  Angle electricalAngle(Angle mechanical) const;
};

constexpr Angle idealElectricalAngle(Angle mechanical, int32_t motorDirection) {
  return mechanical * static_cast<uint32_t>(motorDirection * kPolePairs);
}

}  // namespace ffb
