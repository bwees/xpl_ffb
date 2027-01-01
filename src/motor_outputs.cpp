#include "motor_outputs.hpp"

#include <Arduino.h>
#include <hardware/clocks.h>
#include <hardware/gpio.h>
#include <hardware/pwm.h>

#include "hot.hpp"
#include "pins.hpp"

namespace {

constexpr uint32_t kTimeBaseSlice = (pins::kMotors[0]->a.positive >> 1u) & 7u;

FFB_HOT void setDrivers(bool enabled) {
  for (const uint8_t pin : pins::kDriverEnable) {
    gpio_put(pin, enabled);
  }
}

FFB_HOT void setCoil(const pins::Coil& coil, int32_t millivolts, int32_t period) {
  const int32_t offset = millivolts * period / (2 * ffb::kSupplyMillivolts);
  pwm_set_gpio_level(coil.positive, static_cast<uint16_t>(period / 2 + offset));
  pwm_set_gpio_level(coil.negative, static_cast<uint16_t>(period / 2 - offset));
}

}  // namespace

void MotorOutputs::disableDrivers() {
  for (const uint8_t pin : pins::kDriverEnable) {
    gpio_init(pin);
    gpio_put(pin, false);
    gpio_set_dir(pin, GPIO_OUT);
  }
  for (const uint8_t pin : pins::kDriverSupply) {
    gpio_init(pin);
    gpio_set_drive_strength(pin, GPIO_DRIVE_STRENGTH_12MA);
    gpio_put(pin, true);
    gpio_set_dir(pin, GPIO_OUT);
  }
}

ffb::MotorPresence MotorOutputs::presence() {
  ffb::MotorPresence presence{};
  for (size_t i = 0; i < ffb::kAxisCount; ++i) {
    presence[i] = pins::kMotors[i].has_value();
  }
  return presence;
}

void MotorOutputs::begin() {
  period_ = static_cast<int32_t>(clock_get_hz(clk_sys) / (2 * ffb::kLoopHz));
  pwm_config config = pwm_get_default_config();
  pwm_config_set_phase_correct(&config, true);
  pwm_config_set_wrap(&config, static_cast<uint16_t>(period_ - 1));

  uint32_t slices = 0;
  for (const auto& motor : pins::kMotors) {
    if (!motor) {
      continue;
    }
    for (const uint8_t pin : {motor->a.positive, motor->a.negative, motor->b.positive, motor->b.negative}) {
      const uint slice = pwm_gpio_to_slice_num(pin);
      pwm_init(slice, &config, false);
      slices |= 1u << slice;
    }
  }
  write({});
  for (const auto& motor : pins::kMotors) {
    if (motor) {
      for (const uint8_t pin : {motor->a.positive, motor->a.negative, motor->b.positive, motor->b.negative}) {
        gpio_set_function(pin, GPIO_FUNC_PWM);
      }
    }
  }
  pwm_clear_irq(kTimeBaseSlice);
  pwm_set_mask_enabled(slices);
}

FFB_HOT void MotorOutputs::waitForPeriod() {
  while ((pwm_hw->intr & (1u << kTimeBaseSlice)) == 0) {
    tight_loop_contents();
  }
  pwm_clear_irq(kTimeBaseSlice);
}

FFB_HOT void MotorOutputs::write(const ffb::TickOutput& output) {
  if (!output.driversEnabled) {
    setDrivers(false);
  }
  for (size_t i = 0; i < ffb::kAxisCount; ++i) {
    if (const auto& motor = pins::kMotors[i]) {
      setCoil(motor->a, output.coils[i].a, period_);
      setCoil(motor->b, output.coils[i].b, period_);
    }
  }
  if (output.driversEnabled) {
    setDrivers(true);
  }
}
