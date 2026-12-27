#pragma once

#include <cstdint>

#include "force_feedback.hpp"
#include "settings.hpp"

namespace ffb {

struct StoredState {
  Settings settings;
  CalibrationSet calibrations{};
  RippleCorrections rippleCorrections{};
};

struct StoredImage {
  uint32_t magic;
  uint32_t size;
  StoredState state;
  uint32_t checksum;
};

StoredImage toImage(const StoredState& state);

// Null if the image is not valid.
const StoredState* stateOf(const StoredImage& image);

}  // namespace ffb
