#pragma once

#include <array>
#include <cstdint>

#include "force_feedback.hpp"

// The two AS5048A sensors. Each SPI frame returns the answer to the frame before it.
class EncoderBus {
 public:
  void begin();
  std::array<ffb::EncoderSample, ffb::kAxisCount> read();

 private:
  ffb::EncoderSample readAxis(size_t axis);
  void checkDiagnostics(size_t axis);

  std::array<bool, ffb::kAxisCount> healthy_{};
  uint32_t reads_ = 0;
};
