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
};

inline constexpr std::array<std::optional<Motor>, ffb::kAxisCount> kMotors{{
    Motor{{12, 13}, {19, 20}},
    Motor{{8, 9}, {15, 14}},
}};

// Each pair of drivers has one coil of each motor, so a motor needs both pairs.
inline constexpr std::array<uint8_t, 2> kDriverSupply{10, 17};
inline constexpr std::array<uint8_t, 2> kDriverEnable{11, 18};

inline constexpr std::array<uint8_t, ffb::kAxisCount> kEncoderSelect{21, 22};
inline constexpr uint8_t kSpiMiso = 28;
inline constexpr uint8_t kSpiClock = 26;
inline constexpr uint8_t kSpiMosi = 27;

inline constexpr std::array<uint8_t, 4> kMuxSelect{3, 1, 4, 2};
inline constexpr uint8_t kMuxSupply = 0;
inline constexpr uint8_t kMuxSignalTop = 6;
inline constexpr uint8_t kMuxSignalBottom = 5;

}  // namespace pins
