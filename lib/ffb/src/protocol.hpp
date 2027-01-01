#pragma once

#include <array>
#include <cstdint>
#include <cstring>
#include <type_traits>

#include "axis_effect.hpp"
#include "force_feedback.hpp"

// The wire format of docs/protocol.md. Each value is little-endian, as on both the RP2040 and the host.
namespace ffb::protocol {

inline constexpr uint8_t kVersion = 2;
inline constexpr size_t kFrameSize = 64;
inline constexpr uint16_t kUsagePage = 0xFF00;
inline constexpr uint8_t kUsage = 0x01;

using Frame = std::array<uint8_t, kFrameSize>;

enum class MessageType : uint8_t {
  SetEffects = 0x01,
  Command = 0x02,
  GetSetting = 0x03,
  SetSetting = 0x04,
  GetInfo = 0x05,
  GetRipple = 0x06,
  SetRipple = 0x07,
  State = 0x81,
  Info = 0x82,
  Setting = 0x83,
  Result = 0x84,
  Ripple = 0x85,
};

enum class CommandCode : uint8_t {
  MotorsOn = 1,
  MotorsOff = 2,
  Calibrate = 3,
  SaveSettings = 4,
  EnterBootloader = 5,
};

enum class ResultCode : uint8_t { Ok, WrongVersion, UnknownMessage, InvalidValue, MotorsAreOn, Busy };

#pragma pack(push, 1)

struct Header {
  uint8_t version;
  uint8_t type;
  uint8_t sequence;
  uint8_t reserved;
};

struct AxisEffectPayload {
  uint16_t stiffness;
  int16_t centre;
  uint16_t damping;
  uint16_t friction;
  int16_t constantTorque;
  uint16_t shakeAmplitude;
  uint16_t shakeDecihertz;
  uint16_t centreForce;
};

struct SetEffectsPayload {
  AxisEffectPayload axes[kAxisCount];
};

struct CommandPayload {
  uint8_t command;
};

struct SettingRequestPayload {
  uint8_t id;
  uint8_t reserved[3];
  int32_t value;
};

struct AxisStatePayload {
  int16_t position;
  int16_t velocity;
  int16_t torque;
  uint16_t rawEncoder;
  uint32_t encoderErrors;
};

struct StatePayload {
  uint8_t state;
  uint8_t fault;
  uint8_t hostActive;
  uint8_t effectsSequence;
  AxisStatePayload axes[kAxisCount];
  uint16_t rawButtonsTop;
  uint16_t rawButtonsBottom;
  uint16_t longestTickMicroseconds;
  uint16_t lateTicks;
  uint16_t electricalAngles[kAxisCount];
};

struct AxisInfoPayload {
  uint8_t hasMotor;
  uint8_t isCalibrated;
  uint16_t halfTravelCentidegrees;
};

struct InfoPayload {
  uint8_t firmwareMajor;
  uint8_t firmwareMinor;
  uint16_t torqueLimitMillivolts;
  uint16_t maximumMillivolts;
  AxisInfoPayload axes[kAxisCount];
};

struct SettingPayload {
  uint8_t id;
  uint8_t reserved[3];
  int32_t value;
  int32_t minimum;
  int32_t maximum;
};

struct RipplePayload {
  uint8_t axis;
  uint8_t part;
  uint8_t first;
  uint8_t reserved;
  int8_t points[RippleChunk::kPoints];
};

struct ResultPayload {
  uint8_t requestType;
  uint8_t result;
};

#pragma pack(pop)

template <typename Payload>
Frame encode(MessageType type, uint8_t sequence, const Payload& payload) {
  static_assert(std::is_trivially_copyable_v<Payload> && sizeof(Header) + sizeof(Payload) <= kFrameSize);
  Frame frame{};
  const Header header{kVersion, static_cast<uint8_t>(type), sequence, 0};
  std::memcpy(frame.data(), &header, sizeof(header));
  std::memcpy(frame.data() + sizeof(header), &payload, sizeof(payload));
  return frame;
}

inline Header header(const Frame& frame) {
  Header result;
  std::memcpy(&result, frame.data(), sizeof(result));
  return result;
}

template <typename Payload>
Payload payload(const Frame& frame) {
  static_assert(std::is_trivially_copyable_v<Payload> && sizeof(Header) + sizeof(Payload) <= kFrameSize);
  Payload result;
  std::memcpy(&result, frame.data() + sizeof(Header), sizeof(result));
  return result;
}

struct LoopStatistics {
  uint16_t longestTickMicroseconds = 0;
  uint16_t lateTicks = 0;
};

struct RawButtons {
  uint16_t top = 0;
  uint16_t bottom = 0;
};

AxisEffect toEffect(const AxisEffectPayload& payload);
StatePayload toState(const Telemetry& telemetry, const LoopStatistics& loop, const RawButtons& buttons,
                     uint8_t effectsSequence);

}  // namespace ffb::protocol
