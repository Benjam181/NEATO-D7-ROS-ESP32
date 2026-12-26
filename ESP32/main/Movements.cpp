#include "Movements.h"

#include <algorithm>
#include <cmath>

namespace motor {

Movements::Movements(Wheel &left_wheel, Wheel &right_wheel)
    : left_wheel_(left_wheel),
      right_wheel_(right_wheel),
      balance_pid_(0.5f, 0.8f, 0.0f,
                   0.01f, -40.0f,
                   40.0f),
      straight_target_speed_(0),
      straight_forward_(true),
      straight_active_(false),
      rotation_active_(false),
      left_start_pulses_(0),
      right_start_pulses_(0),
      target_rotation_pulses_(0)
{
}

void Movements::move_straight(uint8_t target_speed, bool forward)
{
    rotation_active_.store(false, std::memory_order_relaxed);
    straight_target_speed_ = target_speed;
    straight_forward_ = forward;
    straight_active_ = true;
    balance_pid_.reset();
    left_wheel_.set_target_speed(target_speed, !forward); //Invert the direction for the left wheel to match the wiring
    right_wheel_.set_target_speed(target_speed, forward);
}

void Movements::rotate(int16_t target_angle)
{
    if (target_angle == 0) {
        stop();
        return;
    }

    straight_active_ = false;
    balance_pid_.reset();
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

    if (straight_active_) {
        if (straight_target_speed_ == 0) {
            balance_pid_.reset();
            left_wheel_.set_target_speed(0, !straight_forward_);
            right_wheel_.set_target_speed(0, straight_forward_);
        } else {
            const float speed_difference =
                static_cast<float>(left_wheel_.get_measured_speed()) -
                static_cast<float>(right_wheel_.get_measured_speed());
            const float correction = balance_pid_.compute_signed_error(speed_difference);
            const auto left_target = static_cast<uint8_t>(std::clamp(
                static_cast<float>(straight_target_speed_) - correction,
                0.0f, 255.0f));
            const auto right_target = static_cast<uint8_t>(std::clamp(
                static_cast<float>(straight_target_speed_) + correction,
                0.0f, 255.0f));
            left_wheel_.set_target_speed(left_target, !straight_forward_);
            right_wheel_.set_target_speed(right_target, straight_forward_);
        }
    }

    left_wheel_.update_control();
    right_wheel_.update_control();
}

void Movements::stop()
{
    straight_active_ = false;
    balance_pid_.reset();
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
