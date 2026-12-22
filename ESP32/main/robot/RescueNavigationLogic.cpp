#include "RescueNavigationLogic.h"

namespace robot {

namespace {
constexpr uint64_t BACKUP_DURATION_MS = 300;
constexpr uint64_t ROTATION_TIMEOUT_MS = 5000;

uint64_t elapsed_ms(uint64_t now_ms, uint64_t start_ms)
{
    return now_ms >= start_ms ? now_ms - start_ms : 0;
}
}

RescueNavigationStep RescueNavigationLogic::update(
    const RescueNavigationInput &input)
{
    RescueNavigationStep step{};
    if (input.remote_client_connected != last_remote_client_connected_) {
        last_remote_client_connected_ = input.remote_client_connected;
        state_ = State::Idle;
        state_started_at_ms_ = input.now_ms;
        step.stop = true;
    }

    if (input.remote_client_connected) {
        return step;
    }

    if (!input.rescue_enabled || faulted_) {
        if (state_ != State::Idle) {
            step.stop = true;
            state_ = State::Idle;
        }
        return step;
    }

    switch (state_) {
    case State::Idle:
        step.motion = RescueMotion::Advance;
        state_ = State::Advancing;
        state_started_at_ms_ = input.now_ms;
        break;
    case State::Advancing:
        if (input.obstacle_detected) {
            step.motion = RescueMotion::Reverse;
            state_ = State::BackingUp;
            state_started_at_ms_ = input.now_ms;
        }
        break;
    case State::BackingUp:
        if (elapsed_ms(input.now_ms, state_started_at_ms_) >= BACKUP_DURATION_MS) {
            step.motion = RescueMotion::BeginRotation;
            state_ = State::Rotating;
            state_started_at_ms_ = input.now_ms;
        }
        break;
    case State::Rotating:
        if (!input.rotation_active) {
            step.motion = RescueMotion::Advance;
            state_ = State::Advancing;
            state_started_at_ms_ = input.now_ms;
        } else if (elapsed_ms(input.now_ms, state_started_at_ms_) >=
                   ROTATION_TIMEOUT_MS) {
            step.stop = true;
            step.disable_rescue = true;
            faulted_ = true;
            state_ = State::Idle;
        }
        break;
    }

    return step;
}

}
