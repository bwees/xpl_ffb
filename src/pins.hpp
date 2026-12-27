#pragma once

#include <array>
#include <cstdint>
#include <optional>

#include "machine.hpp"

namespace pins {

struct Coil {
  uint8_t positive;
  uint8_t negative;
};

struct Motor {
  Coil a;
  Coil b;
  uint8_t enable;
};

// The roll motor pins are not in the repository history. The roll motor stays off until they are here.
inline constexpr std::array<std::optional<Motor>, ffb::kAxisCount> kMotors{{
    Motor{{10, 11}, {12, 13}, 26},
    std::nullopt,
}};

inline constexpr std::array<uint8_t, ffb::kAxisCount> kEncoderSelect{20, 21};
inline constexpr uint8_t kSpiMiso = 16;
inline constexpr uint8_t kSpiClock = 18;
inline constexpr uint8_t kSpiMosi = 19;

inline constexpr std::array<uint8_t, 4> kMuxSelect{4, 3, 2, 7};
inline constexpr uint8_t kMuxSignalTop = 5;
inline constexpr uint8_t kMuxSignalBottom = 6;

}  // namespace pins
