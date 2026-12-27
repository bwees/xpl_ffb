#include "host_service.hpp"

#include <algorithm>
#include <array>
#include <cmath>

#include "firmware_version.hpp"

namespace ffb {

using namespace protocol;

namespace {

RippleChunk toChunk(const RipplePayload& payload) {
  return {payload.axis, payload.part, payload.first, std::to_array(payload.points)};
}

}  // namespace

std::optional<Frame> HostService::handle(const Frame& request, const Telemetry& telemetry,
                                         const CalibrationSet& calibrations) {
  const Header head = header(request);
  const auto reply = [&](ResultCode result) {
    return encode(MessageType::Result, head.sequence, ResultPayload{head.type, static_cast<uint8_t>(result)});
  };
  if (head.version != kVersion) {
    return reply(ResultCode::WrongVersion);
  }

  const auto type = static_cast<MessageType>(head.type);
  if (type != MessageType::SetEffects) {
    actions_.sendToControl(HostAlive{});
  }
  switch (type) {
    case MessageType::SetEffects: {
      const ResultCode result = setEffects(request);
      return result == ResultCode::Ok ? std::nullopt : std::optional(reply(result));
    }
    case MessageType::Command:
      return reply(runCommand(static_cast<CommandCode>(payload<CommandPayload>(request).command), telemetry.state));
    case MessageType::SetSetting:
      return reply(changeSetting(payload<SettingRequestPayload>(request), telemetry.state));
    case MessageType::GetSetting: {
      const auto id = static_cast<SettingId>(payload<SettingRequestPayload>(request).id);
      return id < SettingId::Count ? encode(MessageType::Setting, head.sequence, describeSetting(id))
                                   : reply(ResultCode::InvalidValue);
    }
    case MessageType::GetInfo:
      return encode(MessageType::Info, head.sequence, describeDevice(calibrations));
    case MessageType::GetRipple: {
      const RippleChunk place = toChunk(payload<RipplePayload>(request));
      return place.isValid() ? encode(MessageType::Ripple, head.sequence, describeRipple(place))
                             : reply(ResultCode::InvalidValue);
    }
    case MessageType::SetRipple:
      return reply(changeRipple(toChunk(payload<RipplePayload>(request))));
    default:
      return reply(ResultCode::UnknownMessage);
  }
}

ResultCode HostService::send(const ControlMessage& message) {
  return actions_.sendToControl(message) ? ResultCode::Ok : ResultCode::Busy;
}

ResultCode HostService::setEffects(const Frame& request) {
  const auto wire = payload<SetEffectsPayload>(request);
  EffectSet effects;
  for (size_t i = 0; i < kAxisCount; ++i) {
    effects[i] = toEffect(wire.axes[i]);
  }
  const ResultCode result = send(effects);
  if (result == ResultCode::Ok) {
    effectsSequence_ = header(request).sequence;
  }
  return result;
}

ResultCode HostService::runCommand(CommandCode command, State state) {
  switch (command) {
    case CommandCode::MotorsOn:
      return send(MotorsOn{});
    case CommandCode::MotorsOff:
      return send(MotorsOff{});
    case CommandCode::Calibrate:
      return ForceFeedback::isEnergised(state) ? ResultCode::MotorsAreOn : send(StartCalibration{});
    case CommandCode::SaveSettings:
      if (ForceFeedback::isEnergised(state)) {
        return ResultCode::MotorsAreOn;
      }
      actions_.saveSettings();
      return ResultCode::Ok;
    case CommandCode::EnterBootloader:
      if (ForceFeedback::isEnergised(state)) {
        return ResultCode::MotorsAreOn;
      }
      actions_.enterBootloader();
      return ResultCode::Ok;
    default:
      return ResultCode::InvalidValue;
  }
}

ResultCode HostService::changeSetting(const SettingRequestPayload& request, State state) {
  const auto id = static_cast<SettingId>(request.id);
  const bool changesDirection = id == SettingId::PitchInverted || id == SettingId::RollInverted;
  if (changesDirection && ForceFeedback::isEnergised(state)) {
    return ResultCode::MotorsAreOn;
  }
  if (!settings_.set(id, request.value)) {
    return ResultCode::InvalidValue;
  }
  return send(ChangeSetting{id, request.value});
}

ResultCode HostService::changeRipple(const RippleChunk& chunk) {
  if (!chunk.isValid()) {
    return ResultCode::InvalidValue;
  }
  chunk.copyTo(rippleCorrections_);
  return send(chunk);
}

RipplePayload HostService::describeRipple(const RippleChunk& place) const {
  RipplePayload payload{place.axis, place.part, place.first, 0, {}};
  std::copy_n(rippleCorrections_[place.axis].parts[place.part].begin() + place.first, RippleChunk::kPoints, payload.points);
  return payload;
}

SettingPayload HostService::describeSetting(SettingId id) const {
  const SettingRange range = settingRange(id);
  return {static_cast<uint8_t>(id), {}, settings_.get(id), range.minimum, range.maximum};
}

InfoPayload HostService::describeDevice(const CalibrationSet& calibrations) const {
  InfoPayload info{kFirmwareMajor, kFirmwareMinor,
                   static_cast<uint16_t>(settings_.get(SettingId::TorqueLimitMillivolts)),
                   static_cast<uint16_t>(kAbsoluteMaxMillivolts), {}};
  for (size_t i = 0; i < kAxisCount; ++i) {
    const bool calibrated = calibrations[i].isValid();
    info.axes[i] = {motors_[i], calibrated,
                    static_cast<uint16_t>(calibrated ? std::lround(toDegrees(calibrations[i].halfTravel) * 100) : 0)};
  }
  return info;
}

}  // namespace ffb
