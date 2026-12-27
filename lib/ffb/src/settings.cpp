#include "settings.hpp"

#include "effect_units.hpp"
#include "hot.hpp"

namespace ffb {
namespace {

constexpr std::array<SettingRange, kSettingCount> kRanges{{
    {2500, 0, kAbsoluteMaxMillivolts},
    {0, 0, 5000},
    {3500, 0, 6000},
    {2500, 500, kAbsoluteMaxMillivolts},
    {0, 0, 1},
    {0, 0, 1},
    {10000, 0, 20000},
    {500, 0, 5000},
    {0, 0, 5000},
}};

}  // namespace

SettingRange settingRange(SettingId id) { return kRanges[static_cast<size_t>(id)]; }

Settings::Settings() {
  for (size_t i = 0; i < kSettingCount; ++i) {
    values_[i] = kRanges[i].initial;
  }
}

bool Settings::set(SettingId id, int32_t value) {
  if (id >= SettingId::Count) {
    return false;
  }
  const SettingRange range = settingRange(id);
  if (value < range.minimum || value > range.maximum) {
    return false;
  }
  values_[static_cast<size_t>(id)] = value;
  return true;
}

bool Settings::isValid() const {
  for (size_t i = 0; i < kSettingCount; ++i) {
    if (values_[i] < kRanges[i].minimum || values_[i] > kRanges[i].maximum) {
      return false;
    }
  }
  return true;
}

bool Settings::isInverted(size_t axis) const {
  return get(axis == static_cast<size_t>(AxisId::Pitch) ? SettingId::PitchInverted : SettingId::RollInverted) != 0;
}

FFB_HOT AxisEffect Settings::defaultEffect() const {
  AxisEffect effect;
  effect.stiffness = fromWire(get(SettingId::DefaultStiffness));
  effect.damping = fromWire(get(SettingId::DefaultDamping));
  effect.friction = fromWire(get(SettingId::DefaultFriction));
  return effect;
}

}  // namespace ffb
