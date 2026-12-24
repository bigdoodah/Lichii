// SPDX-License-Identifier: GPL-3.0-or-later

#include <memory>

#include <catch2/catch_test_macros.hpp>

#include "hid_core/frontend/motion_input.h"
#include "input_common/input_engine.h"
#include "input_common/input_poller.h"

namespace {
class TestMotionEngine final : public InputCommon::InputEngine {
public:
    TestMotionEngine() : InputEngine("winmotion-test") {}
    using InputEngine::SetMotion;
};
}

TEST_CASE("Native motion reset clears stored sample during configuration without mapping",
          "[input][winmotion]") {
    using namespace InputCommon;
    TestMotionEngine engine;
    const PadIdentifier native{}, other{.port = 1};
    for (const auto& pad : {native, other}) {
        engine.PreSetController(pad);
        engine.PreSetMotion(pad, 0);
    }
    const BasicMotion sample{.gyro_x = 1.0f, .accel_z = 1.0f, .delta_timestamp = 10000};
    engine.SetMotion(native, 0, sample);
    engine.SetMotion(other, 0, sample);

    unsigned updates = 0;
    unsigned mappings = 0;
    engine.SetCallback({native, EngineInputType::Motion, 0, {[&] { ++updates; }}});
    engine.SetMappingCallback({[&](const MappingData&) { ++mappings; }});
    engine.BeginConfiguration();
    engine.SetMotion(native, 0, sample); // Establish mapping baseline.
    updates = 0;
    engine.ResetControllerInput(native, false);
    const auto cleared = engine.GetMotion(native, 0);
    CHECK(cleared.gyro_x == 0.0f);
    CHECK(cleared.gyro_y == 0.0f);
    CHECK(cleared.gyro_z == 0.0f);
    CHECK(cleared.accel_x == 0.0f);
    CHECK(cleared.accel_y == 0.0f);
    CHECK(cleared.accel_z == 0.0f);
    CHECK(cleared.delta_timestamp == 0);
    CHECK_FALSE(cleared.available);
    CHECK(updates == 1);
    CHECK(mappings == 0);
    CHECK(engine.GetMotion(other, 0).gyro_x == sample.gyro_x);
    CHECK(engine.GetMotion(other, 0).available);
    engine.EndConfiguration();
    CHECK(engine.GetMotion(native, 0).gyro_x == 0.0f);
    engine.SetMotion(native, 0, sample);
    CHECK(engine.GetMotion(native, 0).gyro_x == sample.gyro_x);
    CHECK(engine.GetMotion(native, 0).accel_z == sample.accel_z);
    CHECK(engine.GetMotion(native, 0).delta_timestamp == sample.delta_timestamp);
    CHECK(engine.GetMotion(native, 0).available);
    CHECK(updates == 2);
}

TEST_CASE("Native motion reconnect establishes a baseline only for the lost controller",
          "[input][winmotion]") {
    using namespace InputCommon;
    TestMotionEngine engine;
    const PadIdentifier native{}, other{.port = 1};
    for (const auto& pad : {native, other}) {
        engine.PreSetController(pad);
        engine.PreSetMotion(pad, 0);
    }
    const BasicMotion before{.accel_z = 1.0f, .delta_timestamp = 10000};
    const BasicMotion after{.gyro_x = 2.0f, .accel_z = 1.0f, .delta_timestamp = 10000};
    unsigned native_mappings = 0;
    unsigned other_mappings = 0;
    engine.SetMappingCallback({[&](const MappingData& data) {
        if (data.pad == native) {
            ++native_mappings;
        } else if (data.pad == other) {
            ++other_mappings;
        }
    }});
    engine.BeginConfiguration();
    engine.SetMotion(native, 0, before);
    engine.SetMotion(other, 0, before);
    engine.ResetControllerInput(native, false);
    CHECK(native_mappings == 0);
    engine.SetMotion(native, 0, after); // New session: do not interpret it as a gesture.
    CHECK(native_mappings == 0);
    CHECK_FALSE(engine.GetMotion(native, 0).available);
    engine.SetMotion(other, 0, after); // Other controller's baseline remains intact.
    CHECK(other_mappings == 1);
    engine.SetMotion(native, 0, before); // A subsequent genuine gesture is still recognized.
    CHECK(native_mappings == 1);
    engine.EndConfiguration();
    engine.SetMotion(native, 0, before);
    CHECK(engine.GetMotion(native, 0).available);
}

TEST_CASE("Motion poller propagates explicit unavailability and live zero gyro",
          "[input][winmotion]") {
    using namespace InputCommon;
    auto engine = std::make_shared<TestMotionEngine>();
    InputFactory factory{engine};
    const PadIdentifier native{};
    Common::ParamPackage params{"engine:winmotion-test,motion:0"};
    params.Set("guid", native.guid.RawString());
    auto device = factory.Create(params);
    REQUIRE(device);
    Common::Input::MotionStatus reported{};
    unsigned events = 0;
    device->SetCallback({[&](const Common::Input::CallbackStatus& status) {
        reported = status.motion_status;
        ++events;
    }});
    engine->ResetControllerInput(native, false);
    CHECK(events == 1);
    CHECK_FALSE(reported.available);
    CHECK(reported.accel.z.raw_value == 0.0f);
    CHECK(reported.gyro.x.raw_value == 0.0f);
    engine->SetMotion(native, 0, BasicMotion{.accel_z = -1.0f, .delta_timestamp = 10000});
    CHECK(events == 2);
    CHECK(reported.available);
    CHECK(reported.accel.z.raw_value == -1.0f);
    CHECK(reported.gyro.x.raw_value == 0.0f);
    engine->ResetControllerInput(native); // Default reset for existing providers is unchanged.
    CHECK(events == 3);
    CHECK(reported.available);
    CHECK(reported.accel.z.raw_value == 0.0f);
}

TEST_CASE("Unavailable motion is at rest without bias or pose integration",
          "[input][winmotion]") {
    Core::HID::MotionInput sensor;
    sensor.SetAcceleration({0.0f, 0.0f, -1.0f});
    sensor.SetGyroBias({0.05f, 0.0f, 0.0f});
    sensor.SetGyroscope({1.0f, 0.0f, 0.0f});
    sensor.UpdateRotation(10000);
    REQUIRE(sensor.IsMoving(0.01f));
    const auto orientation = sensor.GetQuaternion();
    const auto rotation = sensor.GetRotations();
    sensor.SetUnavailable();
    CHECK_FALSE(sensor.IsMoving(0.01f));
    CHECK(sensor.GetAcceleration()[2] == -1.0f);
    CHECK(sensor.GetGyroscope().Length() == 0.0f);
    CHECK(sensor.GetRotations()[0] == rotation[0]);
    for (std::size_t i = 0; i < 4; ++i) {
        CHECK(sensor.GetQuaternion()[i] == orientation[i]);
    }
    sensor.SetAcceleration({0.0f, 0.0f, -1.0f});
    sensor.SetGyroscope({1.0f, 0.0f, 0.0f});
    CHECK(sensor.IsMoving(0.01f));
}
