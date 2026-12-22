#include "Movements.h"

#include <cmath>

namespace motor {

Movements::Movements(Wheel &left_wheel, Wheel &right_wheel)
    : left_wheel_(left_wheel),
      right_wheel_(right_wheel),
      rotation_active_(false),
      left_start_pulses_(0),
      right_start_pulses_(0),
      target_rotation_pulses_(0)
{
}

void Movements::move_straight(uint8_t target_speed, bool forward)
{
    rotation_active_.store(false, std::memory_order_relaxed);
    left_wheel_.set_target_speed(target_speed, !forward); //Invert the direction for the left wheel to match the wiring
    right_wheel_.set_target_speed(target_speed, forward);
}

void Movements::rotate(int16_t target_angle)
{
    if (target_angle == 0) {
        stop();
        return;
    }

    const bool clockwise = target_angle > 0;
    const float pulse_count = std::roundf(
        std::fabs(static_cast<float>(target_angle)) * PULSES_PER_DEGREE);
    const uint32_t target_pulses = pulse_count < 1.0f
                                       ? 1
                                       : static_cast<uint32_t>(pulse_count);

    left_start_pulses_.store(left_wheel_.get_pulse_count(), std::memory_order_relaxed);
    right_start_pulses_.store(right_wheel_.get_pulse_count(), std::memory_order_relaxed);
    target_rotation_pulses_.store(target_pulses, std::memory_order_relaxed);
    rotation_active_.store(true, std::memory_order_relaxed);

    left_wheel_.set_target_speed(ROTATION_SPEED, clockwise); // No need to invert the direction for the left wheel here, as the wiring is already accounted for in move_straight
    right_wheel_.set_target_speed(ROTATION_SPEED, clockwise);
}

void Movements::update_control_loop()
{
    if (rotation_active_.load(std::memory_order_relaxed)) {
        const uint32_t left_progress =
            left_wheel_.get_pulse_count() -
            left_start_pulses_.load(std::memory_order_relaxed);
        const uint32_t right_progress =
            right_wheel_.get_pulse_count() -
            right_start_pulses_.load(std::memory_order_relaxed);
        const uint32_t average_progress = (left_progress + right_progress) / 2;

        if (average_progress >= target_rotation_pulses_.load(std::memory_order_relaxed)) {
            stop();
            return;
        }
    }

    left_wheel_.update_control();
    right_wheel_.update_control();
}

void Movements::stop()
{
    rotation_active_.store(false, std::memory_order_relaxed);
    target_rotation_pulses_.store(0, std::memory_order_relaxed);
    left_wheel_.stop();
    right_wheel_.stop();
}

bool Movements::is_rotation_active() const
{
    return rotation_active_.load(std::memory_order_relaxed);
}

}
