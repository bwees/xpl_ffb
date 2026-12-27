#include "motor_check.hpp"

#include "hot.hpp"

namespace ffb {
namespace {

constexpr int32_t kRampEnd = ticksFromMilliseconds(100);
constexpr int32_t kSettleEnd = kRampEnd + ticksFromMilliseconds(150);
constexpr int32_t kMoveEnd = kSettleEnd + ticksFromMilliseconds(100);
constexpr int32_t kHoldEnd = kMoveEnd + ticksFromMilliseconds(150);

constexpr int32_t kMove = fromDegrees(60);
constexpr int32_t kTolerance = fromDegrees(40);
constexpr int32_t kNoMotion = fromDegrees(12);

}  // namespace

FFB_HOT VoltageVector MotorCheck::tick(Angle electricalAngle) {
  if (status_ != MotorCheckStatus::Running) {
    return {};
  }
  ++ticks_;
  const int64_t moved = static_cast<int64_t>(difference(electricalAngle, start_)) * direction_;

  if (ticks_ <= kRampEnd) {
    return {start_, millivolts_ * ticks_ / kRampEnd};
  }
  if (ticks_ <= kSettleEnd) {
    settled_ = moved;
    return {start_, millivolts_};
  }
  if (ticks_ <= kMoveEnd) {
    const int32_t progress = (kMove / (kMoveEnd - kSettleEnd)) * (ticks_ - kSettleEnd);
    return {start_ + static_cast<uint32_t>(progress * direction_), millivolts_};
  }
  if (ticks_ <= kHoldEnd) {
    return {start_ + static_cast<uint32_t>(kMove * direction_), millivolts_};
  }

  if (isWithin(settled_, kNoMotion) && isWithin(moved, kNoMotion)) {
    status_ = MotorCheckStatus::NoResponse;
  } else if (isWithin(settled_, kTolerance) && isWithin(moved - kMove, kTolerance)) {
    status_ = MotorCheckStatus::Passed;
  } else {
    status_ = MotorCheckStatus::Misaligned;
  }
  return {};
}

}  // namespace ffb
