#include "axis_calibration.hpp"

#include "hot.hpp"

namespace ffb {

FFB_HOT Angle AxisCalibration::electricalAngle(Angle mechanical) const {
  const Angle fromFirstBinCentre = mechanical - kBinWidth / 2;
  const uint32_t bin = fromFirstBinCentre >> (32 - kBinBits);
  const int32_t fraction = (fromFirstBinCentre >> (32 - kBinBits - 15)) & 0x7FFF;
  const uint16_t left = electricalOffset[bin];
  const uint16_t right = electricalOffset[(bin + 1) % kBins];
  const int32_t step = static_cast<int16_t>(right - left);
  const Angle offset = (static_cast<uint32_t>(left) << 16) + static_cast<uint32_t>(step * fraction) * 2u;
  return idealElectricalAngle(mechanical, motorDirection) + offset;
}

}  // namespace ffb
