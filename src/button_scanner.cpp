#include "button_scanner.hpp"

#include <hardware/gpio.h>

#include "pins.hpp"

namespace {

constexpr uint8_t kChannels = 16;
constexpr uint32_t kSettleMicroseconds = 100;

void sample(uint16_t& scan, uint8_t channel, uint8_t pin) {
  const uint16_t mask = static_cast<uint16_t>(1u << channel);
  scan = gpio_get(pin) ? scan & ~mask : scan | mask;
}

}  // namespace

void ButtonScanner::begin() {
  gpio_init(pins::kMuxSupply);
  gpio_put(pins::kMuxSupply, true);
  gpio_set_dir(pins::kMuxSupply, GPIO_OUT);
  for (const uint8_t pin : pins::kMuxSelect) {
    gpio_init(pin);
    gpio_set_dir(pin, GPIO_OUT);
  }
  for (const uint8_t pin : {pins::kMuxSignalTop, pins::kMuxSignalBottom}) {
    gpio_init(pin);
    gpio_pull_up(pin);
  }
  select(0);
}

void ButtonScanner::poll(uint32_t nowMicroseconds) {
  if (nowMicroseconds - selectedAt_ < kSettleMicroseconds) {
    return;
  }
  sample(scan_.top, channel_, pins::kMuxSignalTop);
  sample(scan_.bottom, channel_, pins::kMuxSignalBottom);
  if (channel_ == kChannels - 1) {
    stable_ = {top_.update(scan_.top), bottom_.update(scan_.bottom)};
  }
  select((channel_ + 1) % kChannels);
  selectedAt_ = nowMicroseconds;
}

void ButtonScanner::select(uint8_t channel) {
  channel_ = channel;
  for (size_t bit = 0; bit < pins::kMuxSelect.size(); ++bit) {
    gpio_put(pins::kMuxSelect[bit], (channel >> bit) & 1u);
  }
}
