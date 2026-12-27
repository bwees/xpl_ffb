#pragma once

#include <optional>

#include "force_feedback.hpp"
#include "protocol.hpp"
#include "settings.hpp"

namespace ffb {

class DeviceActions {
 public:
  virtual ~DeviceActions() = default;
  virtual bool sendToControl(const ControlMessage& message) = 0;
  virtual void saveSettings() = 0;
  virtual void enterBootloader() = 0;
};

class HostService {
 public:
  HostService(Settings& settings, RippleCorrections& rippleCorrections, const MotorPresence& motors, DeviceActions& actions)
      : settings_(settings), rippleCorrections_(rippleCorrections), motors_(motors), actions_(actions) {}

  std::optional<protocol::Frame> handle(const protocol::Frame& request, const Telemetry& telemetry,
                                        const CalibrationSet& calibrations);

  uint8_t effectsSequence() const { return effectsSequence_; }

 private:
  protocol::ResultCode setEffects(const protocol::Frame& request);
  protocol::ResultCode runCommand(protocol::CommandCode command, State state);
  protocol::ResultCode changeSetting(const protocol::SettingRequestPayload& request, State state);
  protocol::ResultCode changeRipple(const RippleChunk& chunk);
  protocol::ResultCode send(const ControlMessage& message);
  protocol::SettingPayload describeSetting(SettingId id) const;
  protocol::RipplePayload describeRipple(const RippleChunk& place) const;
  protocol::InfoPayload describeDevice(const CalibrationSet& calibrations) const;

  Settings& settings_;
  RippleCorrections& rippleCorrections_;
  MotorPresence motors_;
  DeviceActions& actions_;
  uint8_t effectsSequence_ = 0;
};

}  // namespace ffb
