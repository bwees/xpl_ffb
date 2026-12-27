#pragma once

#include <optional>

#include "protocol.hpp"

// One USB device with two HID interfaces: a joystick and the control protocol.
class UsbLink {
 public:
  void begin();
  void sendJoystick(ffb::Q16 roll, ffb::Q16 pitch, uint32_t buttons);

  bool canSend();
  void send(const ffb::protocol::Frame& frame);
  std::optional<ffb::protocol::Frame> receive();
};
