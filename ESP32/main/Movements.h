#pragma once

#include <atomic>
#include <cstdint>

#include "Wheel.h"

namespace motor {

class Movements {
public:
    Movements(Wheel &left_wheel, Wheel &right_wheel);

    void move_straight(uint8_t target_speed, bool forward);
    void rotate(int16_t target_angle);
    void update_control_loop();
    void stop();
    bool is_rotation_active() const;

private:
    static constexpr uint8_t ROTATION_SPEED = 100;
    static constexpr float PULSES_PER_DEGREE = 2.54f;

    Wheel &left_wheel_;
    Wheel &right_wheel_;
    PID balance_pid_;
    uint8_t straight_target_speed_;
    bool straight_forward_;
    bool straight_active_;
    std::atomic<bool> rotation_active_;
    std::atomic<uint32_t> left_start_pulses_;
    std::atomic<uint32_t> right_start_pulses_;
    std::atomic<uint32_t> target_rotation_pulses_;
};

}
