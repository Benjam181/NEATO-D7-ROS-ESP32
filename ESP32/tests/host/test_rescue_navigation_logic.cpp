#include "RescueNavigationLogic.h"
#include "TestAssertions.h"

namespace {
robot::RescueNavigationInput input_at(uint64_t now_ms)
{
    robot::RescueNavigationInput input{};
    input.rescue_enabled = true;
    input.now_ms = now_ms;
    return input;
}
}

int main()
{
    robot::RescueNavigationLogic logic;

    auto input = input_at(0);
    auto step = logic.update(input);
    expect(step.motion == robot::RescueMotion::Advance,
           "rescue begins advancing without a client");

    input = input_at(100);
    input.obstacle_detected = true;
    step = logic.update(input);
    expect(step.motion == robot::RescueMotion::Reverse,
           "front obstacle starts reversing");

    input = input_at(399);
    step = logic.update(input);
    expect(step.motion == robot::RescueMotion::None,
           "reverse continues until the backup interval expires");

    input = input_at(400);
    step = logic.update(input);
    expect(step.motion == robot::RescueMotion::BeginRotation,
           "rotation starts after 300 milliseconds");

    input = input_at(401);
    input.rotation_active = true;
    step = logic.update(input);
    expect(step.motion == robot::RescueMotion::None,
           "active rotation is allowed to continue");

    input = input_at(500);
    input.rotation_active = false;
    step = logic.update(input);
    expect(step.motion == robot::RescueMotion::Advance,
           "navigation advances after rotation finishes");

    input = input_at(600);
    input.remote_client_connected = true;
    step = logic.update(input);
    expect(step.stop && step.motion == robot::RescueMotion::None,
           "remote connection stops rescue navigation");

    input = input_at(700);
    input.remote_client_connected = true;
    step = logic.update(input);
    expect(!step.stop && step.motion == robot::RescueMotion::None,
           "connected remote client keeps rescue idle");

    input = input_at(800);
    input.remote_client_connected = false;
    step = logic.update(input);
    expect(step.stop && step.motion == robot::RescueMotion::Advance,
           "disconnect stops remote motion before resuming rescue");

    robot::RescueNavigationLogic timeout_logic;
    input = input_at(0);
    expect(timeout_logic.update(input).motion == robot::RescueMotion::Advance,
           "timeout case starts advancing");
    input = input_at(1);
    input.obstacle_detected = true;
    expect(timeout_logic.update(input).motion == robot::RescueMotion::Reverse,
           "timeout case starts reversing");
    input = input_at(301);
    expect(timeout_logic.update(input).motion == robot::RescueMotion::BeginRotation,
           "timeout case begins rotation");
    input = input_at(5301);
    input.rotation_active = true;
    step = timeout_logic.update(input);
    expect(step.stop && step.disable_rescue,
           "stuck rotation stops and disables rescue mode");

    input = input_at(6000);
    step = timeout_logic.update(input);
    expect(step.motion == robot::RescueMotion::None && !step.disable_rescue,
           "timed-out rescue mode remains disabled");

    robot::RescueNavigationLogic disabled_logic;
    input = input_at(0);
    input.rescue_enabled = false;
    step = disabled_logic.update(input);
    expect(step.motion == robot::RescueMotion::None && !step.stop,
           "disabled rescue mode does not move");
}
