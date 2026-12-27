#pragma once

#include <cstdint>

#include "button_map.hpp"
#include "protocol.hpp"

// Reads one multiplexer channel in each call, so that the USB loop does not wait.
class ButtonScanner {
 public:
  void begin();
  void poll(uint32_t nowMicroseconds);
  const ffb::protocol::RawButtons& buttons() const { return stable_; }

 private:
  void select(uint8_t channel);

  uint8_t channel_ = 0;
  uint32_t selectedAt_ = 0;
  ffb::protocol::RawButtons scan_;
  ffb::protocol::RawButtons stable_;
  ffb::ButtonDebouncer top_;
  ffb::ButtonDebouncer bottom_;
};
