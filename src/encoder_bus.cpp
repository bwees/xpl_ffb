#include "encoder_bus.hpp"

#include <Arduino.h>
#include <hardware/gpio.h>
#include <hardware/spi.h>

#include "as5048a.hpp"
#include "hot.hpp"
#include "pins.hpp"

namespace {

constexpr uint32_t kClockHz = 2000000;
constexpr uint32_t kSelectDelayCycles = 50;
constexpr uint32_t kReadsPerDiagnostics = 100;

FFB_HOT uint16_t transfer(size_t axis, uint16_t command) {
  uint16_t response = 0;
  gpio_put(pins::kEncoderSelect[axis], false);
  busy_wait_at_least_cycles(kSelectDelayCycles);
  spi_write16_read16_blocking(spi1, &command, &response, 1);
  gpio_put(pins::kEncoderSelect[axis], true);
  busy_wait_at_least_cycles(kSelectDelayCycles);
  return response;
}

}  // namespace

void EncoderBus::begin() {
  for (const uint8_t pin : pins::kEncoderSelect) {
    gpio_init(pin);
    gpio_put(pin, true);
    gpio_set_dir(pin, GPIO_OUT);
  }
  spi_init(spi1, kClockHz);
  spi_set_format(spi1, 16, SPI_CPOL_0, SPI_CPHA_1, SPI_MSB_FIRST);
  gpio_set_function(pins::kSpiMiso, GPIO_FUNC_SPI);
  gpio_set_function(pins::kSpiClock, GPIO_FUNC_SPI);
  gpio_set_function(pins::kSpiMosi, GPIO_FUNC_SPI);
  gpio_pull_up(pins::kSpiMiso);
  for (size_t axis = 0; axis < ffb::kAxisCount; ++axis) {
    transfer(axis, ffb::as5048a::kReadAngle);
  }
}

FFB_HOT std::array<ffb::EncoderSample, ffb::kAxisCount> EncoderBus::read() {
  std::array<ffb::EncoderSample, ffb::kAxisCount> samples;
  const uint32_t phase = reads_++ % kReadsPerDiagnostics;
  for (size_t axis = 0; axis < ffb::kAxisCount; ++axis) {
    samples[axis] = readAxis(axis);
    if (phase == axis) {
      checkDiagnostics(axis);
    }
    samples[axis].valid &= healthy_[axis];
  }
  return samples;
}

FFB_HOT ffb::EncoderSample EncoderBus::readAxis(size_t axis) {
  const auto angle = ffb::as5048a::dataFrom(transfer(axis, ffb::as5048a::kReadAngle));
  if (!angle) {
    transfer(axis, ffb::as5048a::kClearError);
    transfer(axis, ffb::as5048a::kReadAngle);
  }
  return {angle.value_or(0), angle.has_value()};
}

FFB_HOT void EncoderBus::checkDiagnostics(size_t axis) {
  transfer(axis, ffb::as5048a::kReadDiagnostics);
  const auto diagnostics = ffb::as5048a::dataFrom(transfer(axis, ffb::as5048a::kReadAngle));
  healthy_[axis] = diagnostics && ffb::as5048a::isHealthy(*diagnostics);
}
