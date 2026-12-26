#pragma once

#include <cstdint>

namespace robot {

enum class RescueMotion {
    None,
    Advance,
    Reverse,
    BeginRotation,
};

struct RescueNavigationInput {
    bool remote_client_connected = false;
    bool rescue_enabled = false;
    bool obstacle_detected = false;
    bool rotation_active = false;
    uint64_t now_ms = 0;
};

struct RescueNavigationStep {
    bool stop = false;
    bool disable_rescue = false;
    RescueMotion motion = RescueMotion::None;
};

class RescueNavigationLogic {
public:
    RescueNavigationStep update(const RescueNavigationInput &input);

private:
    enum class State {
        Idle,
        Advancing,
        BackingUp,
        Rotating,
    };

    State state_ = State::Idle;
    bool last_remote_client_connected_ = false;
    bool faulted_ = false;
    uint64_t state_started_at_ms_ = 0;
};

}
