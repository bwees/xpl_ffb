#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include <doctest.h>

#include <fstream>
#include <string>
#include <vector>

#include "as5048a.hpp"
#include "button_map.hpp"
#include "effect_units.hpp"
#include "host_service.hpp"
#include "protocol.hpp"
#include "stored_state.hpp"

using namespace ffb;
using namespace ffb::protocol;

namespace {

Frame golden(const std::string& name) {
  std::ifstream file(GOLDEN_FRAMES);
  std::string key;
  std::string hex;
  while (file >> key >> hex) {
    if (key == name) {
      Frame frame{};
      REQUIRE(hex.size() == 2 * kFrameSize);
      for (size_t i = 0; i < kFrameSize; ++i) {
        frame[i] = static_cast<uint8_t>(std::stoul(hex.substr(2 * i, 2), nullptr, 16));
      }
      return frame;
    }
  }
  FAIL("no golden frame " << name);
  return {};
}

struct RecordedActions : DeviceActions {
  std::vector<ControlMessage> messages;
  int saves = 0;
  int bootloaderEntries = 0;
  bool accepts = true;

  bool sendToControl(const ControlMessage& message) override {
    messages.push_back(message);
    return accepts;
  }
  void saveSettings() override { ++saves; }
  void enterBootloader() override { ++bootloaderEntries; }
};

struct Fixture {
  Settings settings;
  RecordedActions actions;
  RippleCorrections rippleCorrections{};
  HostService service{settings, rippleCorrections, {true, false}, actions};
  Telemetry telemetry;
  CalibrationSet calibrations{};

  std::optional<Frame> handle(const Frame& frame) { return service.handle(frame, telemetry, calibrations); }

  ResultCode resultOf(const Frame& frame) {
    const auto reply = handle(frame);
    REQUIRE(reply);
    REQUIRE(header(*reply).type == static_cast<uint8_t>(MessageType::Result));
    CHECK(header(*reply).sequence == header(frame).sequence);
    return static_cast<ResultCode>(payload<ResultPayload>(*reply).result);
  }
};

Frame command(CommandCode code) {
  return encode(MessageType::Command, 1, CommandPayload{static_cast<uint8_t>(code)});
}

}  // namespace

TEST_CASE_FIXTURE(Fixture, "effects reach the control loop in control units") {
  CHECK_FALSE(handle(golden("set_effects")));
  REQUIRE(actions.messages.size() == 1);
  const EffectSet effects = std::get<EffectSet>(actions.messages[0]);
  CHECK(effects[0].stiffness == 2 * kOne);
  CHECK(effects[0].centre == -kOne / 4);
  CHECK(effects[0].damping == toQ16(0.15));
  CHECK(effects[0].friction == toQ16(0.03));
  CHECK(effects[0].constantTorque == toQ16(-0.4));
  CHECK(effects[0].shakeAmplitude == toQ16(0.08));
  CHECK(effects[0].shakeStep == shakeStepFromDecihertz(125));
  CHECK(effects[0].centreForce == toQ16(0.06));
  CHECK(effects[1].centre == kOne);
  CHECK(service.effectsSequence() == 7);
}

TEST_CASE_FIXTURE(Fixture, "settings are read, changed and limited") {
  CHECK(*handle(golden("get_setting")) == golden("setting"));
  CHECK(resultOf(golden("set_setting")) == ResultCode::Ok);
  CHECK(settings.get(SettingId::BackEmfMillivoltsPerTurnPerSecond) == 250);
  CHECK(std::get<ChangeSetting>(actions.messages.back()).value == 250);

  const auto torqueLimit = static_cast<uint8_t>(SettingId::TorqueLimitMillivolts);
  CHECK(resultOf(encode(MessageType::SetSetting, 1,
                        SettingRequestPayload{torqueLimit, {}, kAbsoluteMaxMillivolts + 1})) == ResultCode::InvalidValue);
  CHECK(resultOf(encode(MessageType::SetSetting, 1, SettingRequestPayload{200, {}, 0})) == ResultCode::InvalidValue);
  CHECK(resultOf(encode(MessageType::GetSetting, 1, SettingRequestPayload{200, {}, 0})) == ResultCode::InvalidValue);
}

TEST_CASE_FIXTURE(Fixture, "a part of the ripple correction is changed and read back") {
  CHECK(resultOf(golden("set_ripple")) == ResultCode::Ok);
  CHECK(rippleCorrections[1].parts[1][32] == -100);
  CHECK(std::get<RippleChunk>(actions.messages.back()).points[31] == 117);
  CHECK(*handle(golden("get_ripple")) == golden("ripple"));

  for (const RipplePayload place : {RipplePayload{2, 0, 0, 0, {}}, {0, 2, 0, 0, {}}, {0, 0, 16, 0, {}}, {0, 0, 64, 0, {}}}) {
    CHECK(resultOf(encode(MessageType::GetRipple, 1, place)) == ResultCode::InvalidValue);
    CHECK(resultOf(encode(MessageType::SetRipple, 1, place)) == ResultCode::InvalidValue);
  }
}

TEST_CASE_FIXTURE(Fixture, "commands that need the motors off are refused while they are on") {
  telemetry.state = State::Active;
  CHECK(resultOf(golden("calibrate")) == ResultCode::MotorsAreOn);
  CHECK(resultOf(command(CommandCode::SaveSettings)) == ResultCode::MotorsAreOn);
  CHECK(resultOf(command(CommandCode::EnterBootloader)) == ResultCode::MotorsAreOn);
  const auto inverted = static_cast<uint8_t>(SettingId::PitchInverted);
  CHECK(resultOf(encode(MessageType::SetSetting, 1, SettingRequestPayload{inverted, {}, 1})) ==
        ResultCode::MotorsAreOn);
  CHECK(actions.saves + actions.bootloaderEntries == 0);

  telemetry.state = State::MotorsOff;
  CHECK(resultOf(golden("calibrate")) == ResultCode::Ok);
  CHECK(std::holds_alternative<StartCalibration>(actions.messages.back()));
  CHECK(resultOf(command(CommandCode::SaveSettings)) == ResultCode::Ok);
  CHECK(actions.saves == 1);
}

TEST_CASE_FIXTURE(Fixture, "bad frames get a reason") {
  Frame wrongVersion = golden("calibrate");
  wrongVersion[0] = 9;
  CHECK(resultOf(wrongVersion) == ResultCode::WrongVersion);
  CHECK(actions.messages.empty());
  CHECK(resultOf(encode(MessageType::State, 1, CommandPayload{0})) == ResultCode::UnknownMessage);
  CHECK(resultOf(command(static_cast<CommandCode>(99))) == ResultCode::InvalidValue);
  actions.accepts = false;
  CHECK(resultOf(golden("set_effects")) == ResultCode::Busy);
}

TEST_CASE_FIXTURE(Fixture, "device frames have the documented bytes") {
  calibrations[0].motorDirection = 1;
  calibrations[0].halfTravel = fromDegrees(74.5);
  CHECK(*handle(golden("get_info")) == golden("info"));

  telemetry.state = State::Active;
  telemetry.hostActive = true;
  telemetry.axes[0] = {-kOne / 2, 3 * kOne / 2, -kOne, 16383, 70000, 0x40000000};
  telemetry.axes[1] = {kOne, -40 * kOne, kOne / 4, 1, 0, 0xC0000000};
  const StatePayload state = toState(telemetry, {42, 3}, {0x8001, 0x0020}, 7);
  CHECK(encode(MessageType::State, 0, state) == golden("state"));
}

TEST_CASE("each schematic channel gives one different USB button") {
  uint32_t seen = 0;
  for (int channel = 0; channel < 16; ++channel) {
    const uint32_t top = toUsbButtons({static_cast<uint16_t>(1u << channel), 0});
    const uint32_t bottom = toUsbButtons({0, static_cast<uint16_t>(1u << channel)});
    CHECK(std::popcount(top) == 1);
    CHECK(std::popcount(bottom) == (channel < 6 ? 1 : 0));
    CHECK((seen & (top | bottom)) == 0);
    seen |= top | bottom;
  }
  CHECK(seen == (1u << kButtonMap.size()) - 1);
}

TEST_CASE("a button changes only after three equal scans") {
  ButtonDebouncer debouncer;
  CHECK(debouncer.update(1) == 0);
  CHECK(debouncer.update(0) == 0);
  CHECK(debouncer.update(1) == 0);
  CHECK(debouncer.update(1) == 0);
  CHECK(debouncer.update(1) == 1);
  CHECK(debouncer.update(0) == 1);
  CHECK(debouncer.update(1) == 1);
  CHECK(debouncer.update(0) == 1);
  CHECK(debouncer.update(0) == 1);
  CHECK(debouncer.update(0) == 0);
}

TEST_CASE("stored state survives a restart and a damaged image is refused") {
  StoredState state;
  state.settings.set(SettingId::DeadTimeNanoseconds, 4000);
  state.calibrations[1].halfTravel = fromDegrees(60);
  StoredImage image = toImage(state);

  const StoredState* restored = stateOf(image);
  REQUIRE(restored);
  CHECK(restored->settings.get(SettingId::DeadTimeNanoseconds) == 4000);
  CHECK(restored->calibrations[1].halfTravel == fromDegrees(60));

  image.state.calibrations[1].halfTravel ^= 1;
  CHECK_FALSE(stateOf(image));
}

TEST_CASE("a disconnected or faulty encoder does not give an angle") {
  CHECK(as5048a::dataFrom(0x9234).value_or(0) == 0x1234);
  CHECK_FALSE(as5048a::dataFrom(0x1234));
  CHECK_FALSE(as5048a::dataFrom(0xFFFF));
  CHECK(as5048a::isHealthy(0x0180));
  CHECK(as5048a::isHealthy(0x0400));
  CHECK_FALSE(as5048a::isHealthy(0x0000));
  CHECK_FALSE(as5048a::isHealthy(0x0980));
  CHECK_FALSE(as5048a::isHealthy(0x0380));
}
