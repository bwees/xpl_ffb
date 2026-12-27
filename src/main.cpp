#include <Arduino.h>
#include <hardware/watchdog.h>

#include <atomic>
#include <optional>

#include "button_map.hpp"
#include "button_scanner.hpp"
#include "control_core.hpp"
#include "flash_store.hpp"
#include "host_service.hpp"
#include "motor_outputs.hpp"
#include "usb_link.hpp"

bool core1_separate_stack = true;
bool core1_disable_systick = true;

namespace {

constexpr uint32_t kStateIntervalMicroseconds = 10000;
constexpr uint32_t kFlashWatchdogMilliseconds = 2000;
constexpr uint32_t kMotorsOffDelayMilliseconds = 2;
constexpr uint32_t kBootloaderReplyDelayMilliseconds = 20;

ControlCore controlCore;
ButtonScanner buttonScanner;
UsbLink usb;
ffb::StoredState stored;
std::atomic<bool> controlReady{false};

class PicoActions : public ffb::DeviceActions {
 public:
  bool sendToControl(const ffb::ControlMessage& message) override { return controlCore.post(message); }

  void saveSettings() override {
    controlCore.post(ffb::MotorsOff{});
    delay(kMotorsOffDelayMilliseconds);
    watchdog_enable(kFlashWatchdogMilliseconds, false);
    flash_store::save(stored);
    controlCore.reportUsbCoreAlive(time_us_32());
    watchdog_enable(ControlCore::kWatchdogMilliseconds, false);
  }

  void enterBootloader() override { bootloaderRequested_ = true; }

  void runPendingBootloaderEntry() {
    if (bootloaderRequested_) {
      controlCore.post(ffb::MotorsOff{});
      delay(kBootloaderReplyDelayMilliseconds);
      watchdog_disable();
      rp2040.rebootToBootloader();
    }
  }

 private:
  bool bootloaderRequested_ = false;
};

PicoActions actions;
ffb::HostService hostService(stored.settings, stored.rippleCorrections, MotorOutputs::presence(), actions);

void saveNewCalibration(ffb::State state) {
  static ffb::State previous = ffb::State::MotorsOff;
  if (state == ffb::State::CalibrationDone && previous != state) {
    stored.calibrations = controlCore.calibrations();
    actions.saveSettings();
    controlCore.post(ffb::MotorsOn{});
  }
  previous = state;
}

void serveHost(const ControlReport& report, uint32_t now) {
  static uint32_t stateSentAt = 0;
  static std::optional<ffb::protocol::Frame> reply;
  if (!reply) {
    if (const auto request = usb.receive()) {
      reply = hostService.handle(*request, report.telemetry, stored.calibrations);
    }
  }
  if (!usb.canSend()) {
    return;
  }
  if (reply) {
    usb.send(*reply);
    reply.reset();
  } else if (now - stateSentAt >= kStateIntervalMicroseconds) {
    stateSentAt = now;
    usb.send(ffb::protocol::encode(ffb::protocol::MessageType::State, 0,
                                   ffb::protocol::toState(report.telemetry, report.loop, buttonScanner.buttons(),
                                                          hostService.effectsSequence())));
  }
}

}  // namespace

void setup() {
  MotorOutputs::disableDrivers();
  flash_store::loadInto(stored);
  controlCore.prepare(stored);
  controlReady = true;
  buttonScanner.begin();
  usb.begin();
}

void loop() {
  const uint32_t now = time_us_32();
  controlCore.reportUsbCoreAlive(now);
  buttonScanner.poll(now);

  const ControlReport report = controlCore.report();
  const auto& axes = report.telemetry.axes;
  usb.sendJoystick(axes[static_cast<size_t>(ffb::AxisId::Roll)].position,
                   axes[static_cast<size_t>(ffb::AxisId::Pitch)].position,
                   ffb::toUsbButtons(buttonScanner.buttons()));
  serveHost(report, now);
  saveNewCalibration(report.telemetry.state);
  actions.runPendingBootloaderEntry();
}

void setup1() {
  while (!controlReady) {
    tight_loop_contents();
  }
  controlCore.begin();
}

void loop1() { controlCore.runTick(); }
