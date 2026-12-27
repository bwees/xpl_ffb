#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

#include "angle.hpp"
#include "machine.hpp"

namespace ffb {

// The voltage that cancels the torque ripple of the motor and its driver. The ripple repeats in each electrical cycle.
class RippleCorrection {
 public:
  enum class Part : uint8_t { Constant, WithTorque, Count };

  static constexpr int kPointBits = 6;
  static constexpr size_t kPoints = 1u << kPointBits;
  static constexpr int32_t kMillivoltsPerStep = 4;
  static constexpr size_t kPartCount = static_cast<size_t>(Part::Count);

  int32_t millivoltsAt(Angle electrical, int32_t torqueMillivolts) const;

  std::array<std::array<int8_t, kPoints>, kPartCount> parts{};

 private:
  int32_t read(Part part, Angle electrical) const;
};

using RippleCorrections = std::array<RippleCorrection, kAxisCount>;

struct RippleChunk {
  static constexpr size_t kPoints = 32;

  uint8_t axis;
  uint8_t part;
  uint8_t first;
  std::array<int8_t, kPoints> points;

  bool isValid() const {
    return axis < kAxisCount && part < RippleCorrection::kPartCount && first % kPoints == 0 &&
           first < RippleCorrection::kPoints;
  }

  void copyTo(RippleCorrections& corrections) const;
};

}  // namespace ffb
