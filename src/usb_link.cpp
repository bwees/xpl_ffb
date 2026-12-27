#include "usb_link.hpp"

#include <Adafruit_TinyUSB.h>
#include <pico/util/queue.h>

#include <algorithm>

#include "button_map.hpp"
#include "firmware_version.hpp"

namespace {

using ffb::protocol::Frame;

// The pid.codes test ID. It is only for private use.
constexpr uint16_t kVendorId = 0x1209;
constexpr uint16_t kProductId = 0x0001;
constexpr uint8_t kPollMilliseconds = 1;
constexpr uint kReceiveQueueLength = 8;
constexpr int kAxisMaximum = 32767;

constexpr uint8_t kButtonCount = ffb::kButtonMap.size();
constexpr uint8_t kButtonPadding = 24 - kButtonCount;

struct __attribute__((packed)) JoystickReport {
  uint8_t buttons[3];
  int16_t x;
  int16_t y;
};

const uint8_t kJoystickDescriptor[] = {
    HID_USAGE_PAGE(HID_USAGE_PAGE_DESKTOP),
    HID_USAGE(HID_USAGE_DESKTOP_JOYSTICK),
    HID_COLLECTION(HID_COLLECTION_APPLICATION),
    HID_USAGE_PAGE(HID_USAGE_PAGE_BUTTON),
    HID_USAGE_MIN(1),
    HID_USAGE_MAX(kButtonCount),
    HID_LOGICAL_MIN(0),
    HID_LOGICAL_MAX(1),
    HID_REPORT_COUNT(kButtonCount),
    HID_REPORT_SIZE(1),
    HID_INPUT(HID_DATA | HID_VARIABLE | HID_ABSOLUTE),
    HID_REPORT_COUNT(1),
    HID_REPORT_SIZE(kButtonPadding),
    HID_INPUT(HID_CONSTANT),
    HID_USAGE_PAGE(HID_USAGE_PAGE_DESKTOP),
    HID_USAGE(HID_USAGE_DESKTOP_X),
    HID_USAGE(HID_USAGE_DESKTOP_Y),
    HID_LOGICAL_MIN_N(-kAxisMaximum, 2),
    HID_LOGICAL_MAX_N(kAxisMaximum, 2),
    HID_REPORT_COUNT(2),
    HID_REPORT_SIZE(16),
    HID_INPUT(HID_DATA | HID_VARIABLE | HID_ABSOLUTE),
    HID_COLLECTION_END,
};

const uint8_t kControlDescriptor[] = {
    HID_USAGE_PAGE_N(ffb::protocol::kUsagePage, 2),
    HID_USAGE(ffb::protocol::kUsage),
    HID_COLLECTION(HID_COLLECTION_APPLICATION),
    HID_LOGICAL_MIN(0),
    HID_LOGICAL_MAX_N(0xFF, 2),
    HID_REPORT_SIZE(8),
    HID_REPORT_COUNT(ffb::protocol::kFrameSize),
    HID_USAGE(0x02),
    HID_INPUT(HID_DATA | HID_VARIABLE | HID_ABSOLUTE),
    HID_USAGE(0x03),
    HID_OUTPUT(HID_DATA | HID_VARIABLE | HID_ABSOLUTE),
    HID_COLLECTION_END,
};

Adafruit_USBD_HID joystick(kJoystickDescriptor, sizeof(kJoystickDescriptor), HID_ITF_PROTOCOL_NONE, kPollMilliseconds,
                           false);
Adafruit_USBD_HID control(kControlDescriptor, sizeof(kControlDescriptor), HID_ITF_PROTOCOL_NONE, kPollMilliseconds,
                          true);
queue_t receivedFrames;

void onControlReport(uint8_t, hid_report_type_t, const uint8_t* data, uint16_t size) {
  Frame frame{};
  std::copy_n(data, std::min<size_t>(size, frame.size()), frame.begin());
  queue_try_add(&receivedFrames, &frame);
}

int16_t toAxis(ffb::Q16 position) {
  return static_cast<int16_t>(ffb::multiply(ffb::clampMagnitude(position, ffb::kOne), kAxisMaximum));
}

}  // namespace

void UsbLink::begin() {
  queue_init(&receivedFrames, sizeof(Frame), kReceiveQueueLength);
  TinyUSBDevice.clearConfiguration();
  TinyUSBDevice.setID(kVendorId, kProductId);
  TinyUSBDevice.setDeviceVersion(ffb::kFirmwareMajor << 8 | ffb::kFirmwareMinor);
  TinyUSBDevice.setManufacturerDescriptor("xpl_ffb");
  TinyUSBDevice.setProductDescriptor("xpl_ffb Force Feedback Stick");
  joystick.setStringDescriptor("xpl_ffb Joystick");
  control.setStringDescriptor("xpl_ffb Control");
  control.setReportCallback(nullptr, onControlReport);
  joystick.begin();
  control.begin();
  if (TinyUSBDevice.mounted()) {
    TinyUSBDevice.detach();
    delay(10);
  }
  TinyUSBDevice.attach();
}

void UsbLink::sendJoystick(ffb::Q16 roll, ffb::Q16 pitch, uint32_t buttons) {
  if (joystick.ready()) {
    const JoystickReport report{{static_cast<uint8_t>(buttons), static_cast<uint8_t>(buttons >> 8),
                                 static_cast<uint8_t>(buttons >> 16)},
                                toAxis(roll),
                                toAxis(pitch)};
    joystick.sendReport(0, &report, sizeof(report));
  }
}

bool UsbLink::canSend() { return control.ready(); }

void UsbLink::send(const Frame& frame) { control.sendReport(0, frame.data(), frame.size()); }

std::optional<Frame> UsbLink::receive() {
  Frame frame;
  return queue_try_remove(&receivedFrames, &frame) ? std::optional(frame) : std::nullopt;
}
