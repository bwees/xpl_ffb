#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

#include "axis_effect.hpp"

namespace ffb {

enum class SettingId : uint8_t {
  TorqueLimitMillivolts,
  BackEmfMillivoltsPerTurnPerSecond,
  DeadTimeNanoseconds,
  CalibrationMillivolts,
  PitchInverted,
  RollInverted,
  DefaultStiffness,
  DefaultDamping,
  DefaultFriction,
  Count,
};

inline constexpr size_t kSettingCount = static_cast<size_t>(SettingId::Count);

struct SettingRange {
  int32_t initial;
  int32_t minimum;
  int32_t maximum;
};

SettingRange settingRange(SettingId id);

class Settings {
 public:
  Settings();

  int32_t get(SettingId id) const { return values_[static_cast<size_t>(id)]; }
  bool set(SettingId id, int32_t value);
  bool isValid() const;

  bool isInverted(size_t axis) const;
  AxisEffect defaultEffect() const;

 private:
  std::array<int32_t, kSettingCount> values_;
};

}  // namespace ffb
