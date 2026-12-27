#include "ripple_correction.hpp"

#include <algorithm>

#include "fixed_point.hpp"
#include "hot.hpp"

namespace ffb {
namespace {

constexpr int32_t kFullTorquePartMillivolts = 128;

}  // namespace

FFB_HOT int32_t RippleCorrection::millivoltsAt(Angle electrical, int32_t torqueMillivolts) const {
  const int32_t torque = clampMagnitude(torqueMillivolts, kFullTorquePartMillivolts);
  return read(Part::Constant, electrical) + read(Part::WithTorque, electrical) * torque / kFullTorquePartMillivolts;
}

FFB_HOT int32_t RippleCorrection::read(Part part, Angle electrical) const {
  const auto& points = parts[static_cast<size_t>(part)];
  const uint32_t index = electrical >> (32 - kPointBits);
  const int32_t fraction = (electrical >> (32 - kPointBits - 15)) & 0x7FFF;
  const int32_t left = points[index] * kMillivoltsPerStep;
  const int32_t right = points[(index + 1) % kPoints] * kMillivoltsPerStep;
  return left + (((right - left) * fraction) >> 15);
}

void RippleChunk::copyTo(RippleCorrections& corrections) const {
  std::copy(points.begin(), points.end(), corrections[axis].parts[part].begin() + first);
}

}  // namespace ffb
