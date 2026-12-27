#pragma once

#include <bit>
#include <cstdint>
#include <optional>

namespace ffb::as5048a {

inline constexpr uint16_t kReadAngle = 0xFFFF;
inline constexpr uint16_t kReadDiagnostics = 0x7FFD;
inline constexpr uint16_t kClearError = 0x4001;

inline constexpr uint16_t kErrorFlag = 1u << 14;
inline constexpr uint16_t kDataMask = 0x3FFF;
inline constexpr uint16_t kOffsetCompensationFinished = 1u << 8;
inline constexpr uint16_t kCordicOverflow = 1u << 9;
inline constexpr uint16_t kFieldTooWeak = 1u << 11;

constexpr std::optional<uint16_t> dataFrom(uint16_t response) {
  if (std::popcount(response) % 2 != 0 || (response & kErrorFlag) != 0) {
    return std::nullopt;
  }
  return response & kDataMask;
}

constexpr bool isHealthy(uint16_t diagnostics) {
  return (diagnostics & kOffsetCompensationFinished) != 0 && (diagnostics & (kCordicOverflow | kFieldTooWeak)) == 0;
}

}  // namespace ffb::as5048a
