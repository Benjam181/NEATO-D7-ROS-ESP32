#include "PID.h"

#include <algorithm>
#include <cmath>

namespace motor {

PID::PID(float kp, float ki, float kd, float dt, float u_min, float u_max)
    : kp_(kp),
      ki_(ki),
      kd_(kd),
      dt_(dt),
      u_min_(u_min),
      u_max_(u_max),
      integral_(0.0f),
      previous_error_(0.0f),
      anti_windup_(std::max(std::fabs(u_min), std::fabs(u_max)))
{
}

uint8_t PID::compute(uint8_t setpoint, uint8_t measured_value)
{
    const float error = static_cast<float>(setpoint) - static_cast<float>(measured_value);
    return static_cast<uint8_t>(compute_error(error));
}

float PID::compute_signed_error(float error)
{
    return compute_error(error);
}

float PID::compute_error(float error)
{
    const float proportional = kp_ * error;

    integral_ += ki_ * error * dt_;
    integral_ = std::clamp(integral_, -anti_windup_, anti_windup_);

    const float derivative = dt_ > 0.0f ? kd_ * (error - previous_error_) / dt_ : 0.0f;
    previous_error_ = error;

    return std::clamp(proportional + integral_ + derivative, u_min_, u_max_);
}

uint8_t PID::low_pass_filter(uint8_t input, uint8_t previous_output, float alpha)
{
    const float bounded_alpha = std::clamp(alpha, 0.0f, 1.0f);
    return static_cast<uint8_t>(bounded_alpha * input + (1.0f - bounded_alpha) * previous_output);
}

void PID::reset()
{
    integral_ = 0.0f;
    previous_error_ = 0.0f;
}

}
