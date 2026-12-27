#pragma once

#include <array>
#include <cstdint>

#include "protocol.hpp"

namespace ffb {

enum class Board : uint8_t { Top, Bottom };

struct ButtonSource {
  Board board;
  uint8_t channel;
};

// The order is the USB button order. The channels come from the schematics.
// Main hat 2 is turned 180 degrees from the schematic.
// Not measured: that Top is the main PCB, and that S2 and S3 are not swapped at one PCB.
inline constexpr std::array<ButtonSource, 22> kButtonMap{{
    {Board::Top, 9},     // Main hat 1 up
    {Board::Top, 11},    // Main hat 1 down
    {Board::Top, 10},    // Main hat 1 left
    {Board::Top, 8},     // Main hat 1 right
    {Board::Top, 5},     // Main hat 2 up
    {Board::Top, 7},     // Main hat 2 down
    {Board::Top, 4},     // Main hat 2 left
    {Board::Top, 6},     // Main hat 2 right
    {Board::Top, 2},     // Main hat 3 up
    {Board::Top, 3},     // Main hat 3 down
    {Board::Top, 1},     // Main hat 3 left
    {Board::Top, 0},     // Main hat 3 right
    {Board::Bottom, 2},  // Side hat up
    {Board::Bottom, 3},  // Side hat down
    {Board::Bottom, 1},  // Side hat left
    {Board::Bottom, 0},  // Side hat right
    {Board::Top, 12},    // T1
    {Board::Top, 13},    // T2
    {Board::Top, 14},    // T3
    {Board::Top, 15},    // T4
    {Board::Bottom, 4},  // E1
    {Board::Bottom, 5},  // E2
}};

constexpr uint32_t toUsbButtons(const protocol::RawButtons& raw) {
  uint32_t buttons = 0;
  for (size_t i = 0; i < kButtonMap.size(); ++i) {
    const uint16_t board = kButtonMap[i].board == Board::Top ? raw.top : raw.bottom;
    buttons |= static_cast<uint32_t>((board >> kButtonMap[i].channel) & 1u) << i;
  }
  return buttons;
}

class ButtonDebouncer {
 public:
  uint16_t update(uint16_t scan) {
    history_ = {scan, history_[0], history_[1]};
    const uint16_t allPressed = history_[0] & history_[1] & history_[2];
    const uint16_t anyPressed = history_[0] | history_[1] | history_[2];
    stable_ = (stable_ | allPressed) & anyPressed;
    return stable_;
  }

 private:
  std::array<uint16_t, 3> history_{};
  uint16_t stable_ = 0;
};

}  // namespace ffb
